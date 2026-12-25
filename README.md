# Paillier 同态加法的 FPGA 实现

用 Verilog 从零实现 radix-2 Montgomery 模乘，在此基础上搭出 Paillier 同态加法算子，再把它封装成 Vitis RTL Kernel（AXI4-Lite 控制 + 512-bit AXI4 主接口），并写了配套的 XRT Host 程序，在 Alveo U250 上跑通了硬件仿真（hw_emu）。

这是 `docs/FPGA测试.pdf` 中四道题目的完整解答，题目原文见 [`docs/FPGA测试.pdf`](docs/FPGA测试.pdf)。

## 四问与仓库内容对应

| 题目要求 | 实现文件 | 验证方式 |
| --- | --- | --- |
| 1. Verilog 实现 Montgomery 模乘 | `rtl/montgomery_mul.v` | 由第 2 问测试台端到端验证（仓库没有单独的 Montgomery 测试台） |
| 2. 用 Montgomery 实现 Paillier 同态加法 | `rtl/paillier_hadd.v`、`sim/tb_paillier_hadd*.v` | Vivado 2022.2 xsim 前仿 |
| 3. 打包为 Vitis Kernel | `rtl/krnl_paillier.sv`、`vitis/package_kernel.tcl` | `ipx::package_project` + `package_xo` 生成 `.xo` |
| 4. Host 代码部署到 Alveo | `vitis/host.cpp` | Alveo U250 hw_emu 运行通过 |

## 目录结构

```
.
├── docs/
│   └── FPGA测试.pdf                       任务书（题目原文）
├── rtl/
│   ├── montgomery_mul.v                   radix-2 位串行 Montgomery 模乘器
│   ├── paillier_hadd.v                    Paillier 同态加法算子（4 次 MonPro 的状态机）
│   └── krnl_paillier.sv                   Vitis RTL kernel 顶层（AXI4-Lite + AXI4 512-bit）
├── sim/
│   ├── tb_paillier_hadd.v                 256-bit 测试台，20 组随机向量
│   └── tb_paillier_hadd_512.v             512-bit 测试台，10 组随机向量
├── vitis/
│   ├── host.cpp                           XRT Host 程序（Boost cpp_int 生成并比对测试向量）
│   ├── package_kernel.tcl                 Vivado 打包 kernel 为 .xo 的脚本
│   └── logs/
│       ├── run_hw_emu_check.log           hw_emu 运行输出（PASS）
│       └── simulate_hw_emu.log            hw_emu 的 xsim 详细日志
├── reports/
│   └── paillier_hadd_utilization_synth.rpt  256-bit 综合资源利用率报告
├── LICENSE
└── README.md
```

## 实现说明

### 1. Montgomery 模乘（`rtl/montgomery_mul.v`）

计算 `MonPro(a, b) = a · b · R⁻¹ mod n`，其中 `R = 2^WIDTH`，`n` 为奇数，输入满足 `0 ≤ a, b < n`。

采用 radix-2 位串行结构，每拍处理 `a` 的最低位，循环 `WIDTH` 拍：

```
T = 0
for i = 0 .. WIDTH-1:
    if a[0] == 1:  T = T + b
    if T[0] == 1:  T = T + n        // 保证 T 为偶数，可以右移一位
    T = T >> 1
    a = a >> 1
if T >= n: T = T - n                // 最后一次条件减法，把结果压回 [0, n-1]
```

全程只有加法、移位和比较，没有除法；`a`、`b`、`n` 在 `start` 上升沿锁存，`ready` 在空闲/结果有效时为高，可用 `start` 重新触发。累加寄存器 `T` 取 `WIDTH+1` 位，下标计数器位宽为 `$clog2(WIDTH+1)`。

### 2. Paillier 同态加法算子（`rtl/paillier_hadd.v`）

Paillier 加密满足“密文相乘对应明文相加”，本算子接收两个密文 `c1`、`c2`，输出 `c_add = c1 · c2 mod n²`。全部模乘都借 `montgomery_mul` 完成，共 4 次 MonPro：

| 步骤 | MonPro 调用 | 得到 | 含义 |
| --- | --- | --- | --- |
| 1 | `MonPro(c1, R² mod n²)` | `c1M = c1·R mod n²` | 进入 Montgomery 域 |
| 2 | `MonPro(c2, R² mod n²)` | `c2M = c2·R mod n²` | 进入 Montgomery 域 |
| 3 | `MonPro(c1M, c2M)` | `prodM = c1·c2·R mod n²` | 域内相乘 |
| 4 | `MonPro(prodM, 1)` | `c_add = c1·c2 mod n²` | 退回普通域 |

状态机只有 6 个状态（`IDLE → C1_WAIT → C2_WAIT → MUL_WAIT → OUT_WAIT → DONE`），每次 `launch_mon` 打一拍 `mon_start` 脉冲，并用 `seen_busy` 标志确认 `montgomery_mul` 确实进入过忙状态再等它 `ready`。`WIDTH=512` 时一次同态加法约 `4 × WIDTH` 拍量级。

**调试记录：** 初版在 `S_C2_WAIT` / `S_MUL_WAIT` 里把刚算出的 `mon_result` 先赋给 `c2M` / `prodM`，下一拍又把 `c2M` / `prodM` 传回 `launch_mon`。由于非阻塞赋值要到时钟沿之后才生效，`launch_mon` 读到的是复位后的旧值 0，10 组随机向量全部失败。改为直接把 `mon_result` 作为下一次 MonPro 的输入后，10/10 通过。仓库里的 `paillier_hadd.v` 是修正后的版本，相关位置已加注释说明。

### 3. Vitis RTL Kernel（`rtl/krnl_paillier.sv`）

顶层 `krnl_paillier` 内部实例化一个 `WIDTH=512` 的 `paillier_hadd`（对应 `n` 为 256-bit、`n²` 为 512-bit 的用例），对外提供两个 AXI 接口：

- `S_AXI_CONTROL`：32-bit AXI4-Lite 从接口，寄存器映射如下

| 地址 | 名称 | 说明 |
| --- | --- | --- |
| `0x00` | `CTRL` | bit0 `ap_start`（写 1 启动）；bit1 `ap_done`（读清）；bit2 `ap_idle`；bit3 `ap_ready` |
| `0x10` / `0x14` | `in_ptr` | 输入缓冲区基址的低 / 高 32 位 |
| `0x1C` / `0x20` | `out_ptr` | 输出缓冲区基址的低 / 高 32 位 |
| `0x28` | `num_ops` | 一次调用处理的算子个数（0 按 1 处理） |

- `m_axi_gmem`：512-bit AXI4 主接口，单拍读写（`ARLEN/AWLEN=0`，`ARSIZE/AWSIZE=3'b110` 即 64 字节，`BURST=INCR`）。

每次算子（op）在全局内存中的布局：

```
in_ptr  + op*256 +   0 : c1          (512-bit = 8 个 64-bit word)
in_ptr  + op*256 +  64 : c2
in_ptr  + op*256 + 128 : n2  = n^2
in_ptr  + op*256 + 192 : r2_mod_n2 = R^2 mod n^2
out_ptr + op*64  +   0 : c_add = c1*c2 mod n^2
```

kernel 状态机按 `读 c1 → 读 c2 → 读 n2 → 读 r2 → 启动 core → 等 ready → 写结果 → 下一 op` 顺序执行，全部完成后置 `ap_done`。

`vitis/package_kernel.tcl` 是 Vivado 2022.2 批处理脚本：创建临时工程（打包阶段用 `xc7z020clg400-1` 即可）→ 读入 `krnl_paillier.sv`、`paillier_hadd.v`、`montgomery_mul.v` → `ipx::package_project` 标记为 RTL kernel → 自动推断总线接口并补齐 `FREQ_HZ=250000000`、`ASSOCIATED_BUSIF` 等元数据 → `package_xo` 输出 `.xo`。

### 4. Host 程序（`vitis/host.cpp`）

基于 XRT 的 C++ Host，流程如下：

1. `xrt::device(0)` 打开设备，`load_xclbin` 加载 `.xclbin`，按名字 `krnl_paillier` 取 kernel 对象；
2. 按 `group_id(0)/(1)` 分配输入/输出 buffer（每个 op 输入 32 个 `uint64_t`、输出 8 个）；
3. 用 `boost::multiprecision::cpp_int` 构造测试向量：固定种子 LCG 生成随机 256-bit 奇数 `n`，算 `n2 = n²`、`r2 = (2^512)² mod n²`，随机取 `c1, c2 ∈ [0, n2)`，软件算出期望值 `(c1*c2) % n2`；
4. 按小端 word 顺序打包写入 input buffer，`in_bo.sync(TO_DEVICE)`，调 `krnl(in_bo, out_bo, num_ops)` 并等待；
5. `out_bo.sync(FROM_DEVICE)` 读回并逐 word 比对，一致打印 `PASS`，否则打印 `EXP` / `GOT`。

用法：`./host <xclbin路径> [num_ops]`，`num_ops` 缺省为 1。

## 验证结果

| 项目 | 条件 | 结果 |
| --- | --- | --- |
| 前仿（512-bit） | Vivado 2022.2 xsim，`tb_paillier_hadd_512`，10 组随机向量 | `ALL PASS.`，10/10 |
| 前仿（256-bit） | `tb_paillier_hadd`，20 组随机向量 | 测试台与工程已保留（日志未随压缩包保留） |
| 综合 | `paillier_hadd`，`WIDTH=256`，器件 `xc7s6ftgb196-1` | LUT 2169（57.84%）、FF 2587（34.49%）、DSP 0、BRAM 0 |
| 硬件仿真 | Alveo U250，平台 `xilinx_u250_gen3x16_xdma_4_1_202210_1`，Vitis 2022.2 hw_emu，默认 `num_ops=1` | `PASS` |

hw_emu 输出的首个结果（见 `vitis/logs/run_hw_emu_check.log`）：

```
OUT[0] = 0x6c882b64c8a5c7aa, 0xfeea0759ad8d90fd, 0xc389064a8dba0f13, 0xee4130020db46948,
         0x86179c5f60fac224, 0x4181665dd395dab0, 0xb06791bf3e7fd880, 0x1c57e5a888a4ebff
PASS
```

综合报告只做了 `synth_design`，未做布局布线和时序签核，资源数字仅作规模参考。

## 复现步骤

### 前仿

在 Vivado 2022.2 中新建 RTL 工程，把 `rtl/montgomery_mul.v`、`rtl/paillier_hadd.v` 加到 Design Sources，把对应测试台加到 Simulation Sources，设测试台为顶层后 Run Behavioral Simulation。也可以直接用 xsim 命令行：

```bash
xvlog rtl/montgomery_mul.v rtl/paillier_hadd.v sim/tb_paillier_hadd_512.v
xelab -debug typical tb_paillier_hadd_512 -s sim
xsim sim -R
```

### Vitis 硬件仿真

1. `vivado -mode batch -source vitis/package_kernel.tcl` 生成 `pack_out/krnl_paillier.xo`（脚本默认 `./rtl` 与 `./kernel.xml` 在当前目录下）；
2. 参考 Xilinx `Vitis-Tutorials/.../05-bottom_up_rtl_kernel` 的 Makefile，用 `v++` 以平台 `xilinx_u250_gen3x16_xdma_4_1_202210_1` 将 `.xo` 链接成 hw_emu 的 `.xclbin`；
3. 用 XRT 头文件与库编译 `vitis/host.cpp`，在 `XCL_EMULATION_MODE=hw_emu` 下运行 `./host <xclbin> 1`。

原始压缩包里没有带 `kernel.xml`、Makefile 和编译好的 `.xo` / `.xclbin`，其中 `kernel.xml` 需按教程格式自行补一份（argument 顺序对应 `in_ptr`、`out_ptr`、`num_ops`）。

## 可优化方向

- **算子级并行**：题目第 3 问提示可以同时实例化多个 engine，本实现只放了 1 个 `paillier_hadd`，吞吐受限于单引擎；可例化多份并按 `op_idx` 轮转或分块。
- **更宽的 radix / 流水线**：当前是 radix-2 位串行，单次模乘 `WIDTH` 拍；可以改 radix-4、word-serial（每次处理 k 位）或多级流水展开。
- **总线利用率**：`m_axi_gmem` 只用单拍读写，未用 burst；连续多个 op 时可合并成 burst 传输或加预取。
- **时序与器件**：没有做时序约束与上板实测，也未尝试把 256-bit 全加器映射到 DSP48 或做 retiming。

## 参考资料

- 任务书：[`docs/FPGA测试.pdf`](docs/FPGA测试.pdf)
- Xilinx Vitis Tutorials, `Hardware_Acceleration/Design_Tutorials/05-bottom_up_rtl_kernel`
- Elrori/4096bit-IDDMM-Verilog（Montgomery 模乘的 Verilog 参考实现）

## License

[MIT](LICENSE)
