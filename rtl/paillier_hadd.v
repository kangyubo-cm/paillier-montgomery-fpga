`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// paillier_hadd —— Paillier 同态加法算子（c_add = c1 * c2 mod n^2）
//
// 设计思路：
//   Paillier 的密文加法对应明文域的“密文相乘再模 n^2”，所以核心运算是一次
//   大整数模乘。这里复用 montgomery_mul（radix-2 MonPro）完成全部运算，
//   共 4 步，由状态机依次拉起 4 次 MonPro：
//     1) MonPro(c1, R^2 mod n^2)  -> c1M = c1 * R     mod n^2  （进入 Montgomery 域）
//     2) MonPro(c2, R^2 mod n^2)  -> c2M = c2 * R     mod n^2
//     3) MonPro(c1M, c2M)         -> prodM = c1*c2*R  mod n^2  （域内相乘）
//     4) MonPro(prodM, 1)         -> c_add = c1*c2    mod n^2  （退回普通域）
//
// 参数：
//   WIDTH = n^2 的位宽。n 为 1024-bit 时 WIDTH = 2048（本工程 512-bit 用例取 512）
// 接口：
//   start 拉高/脉冲均可，内部靠 ready 握手：空闲时 ready=1，计算期间 ready=0。
// -----------------------------------------------------------------------------

module paillier_hadd #(
    parameter WIDTH = 256  // 这里的 WIDTH 是 n^2 的位宽（如果 n 是 1024-bit，则 WIDTH=2048）
)(
    input  wire             clk,
    input  wire             rst,        // synchronous reset
    input  wire             start,      // 拉高/脉冲均可，本模块内部用脉冲去触发 monpro
    input  wire [WIDTH-1:0] c1,
    input  wire [WIDTH-1:0] c2,
    input  wire [WIDTH-1:0] n2,         // M = n^2 (odd)
    input  wire [WIDTH-1:0] r2_mod_n2,  // R^2 mod n^2 , R=2^WIDTH
    output reg  [WIDTH-1:0] c_add,
    output reg              ready
);

    // ---- reuse your monpro ----
    reg              mon_start;
    reg  [WIDTH-1:0] mon_a, mon_b, mon_n;
    wire [WIDTH-1:0] mon_result;
    wire             mon_ready;

    montgomery_mul #(.WIDTH(WIDTH)) u_mon (
        .clk(clk),
        .rst(rst),
        .start(mon_start),
        .a(mon_a),
        .b(mon_b),
        .n(mon_n),
        .result(mon_result),
        .ready(mon_ready)
    );

    // ---- FSM ----
    localparam S_IDLE    = 3'd0;
    localparam S_C1_WAIT = 3'd1;
    localparam S_C2_WAIT = 3'd2;
    localparam S_MUL_WAIT= 3'd3;
    localparam S_OUT_WAIT= 3'd4;
    localparam S_DONE    = 3'd5;

    reg [2:0] state;

    reg [WIDTH-1:0] c1M, c2M, prodM;

    // 用于确保 monpro 真正开始过（因为monpro 需要检测 start 上升沿）
    reg seen_busy;

    task launch_mon;
        input [WIDTH-1:0] a_in;
        input [WIDTH-1:0] b_in;
    begin
        mon_a     <= a_in;
        mon_b     <= b_in;
        mon_n     <= n2;
        mon_start <= 1'b1;   // 打 1 拍脉冲
        seen_busy <= 1'b0;
    end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            ready     <= 1'b1;
            c_add     <= {WIDTH{1'b0}};
            mon_start <= 1'b0;
            mon_a     <= {WIDTH{1'b0}};
            mon_b     <= {WIDTH{1'b0}};
            mon_n     <= {WIDTH{1'b0}};
            c1M       <= {WIDTH{1'b0}};
            c2M       <= {WIDTH{1'b0}};
            prodM     <= {WIDTH{1'b0}};
            seen_busy <= 1'b0;
        end else begin
            mon_start <= 1'b0; // 默认不触发

            case (state)
                S_IDLE: begin
                    ready <= 1'b1;
                    if (start) begin
                        ready <= 1'b0;
                        // 1) c1 -> Montgomery: MonPro(c1, R^2 mod M)
                        launch_mon(c1, r2_mod_n2);
                        state <= S_C1_WAIT;
                    end
                end

                S_C1_WAIT: begin
                    if (!seen_busy) begin
                        if (!mon_ready) seen_busy <= 1'b1;
                    end else if (mon_ready) begin
                        c1M <= mon_result;

                        // 2) c2 -> Montgomery
                        launch_mon(c2, r2_mod_n2);
                        state <= S_C2_WAIT;
                    end
                end

                S_C2_WAIT: begin
                    if (!seen_busy) begin
                        if (!mon_ready) seen_busy <= 1'b1;
                    end else if (mon_ready) begin
                        c2M <= mon_result;

                        // 3) Montgomery multiply
                        // 注意：这里必须直接传 mon_result，不能传 c2M。
                        // 原因：c2M <= mon_result 是非阻塞赋值，本拍 launch_mon 读到的
                        // c2M 仍是上一拍的旧值（复位后为 0），会导致乘积恒为 0。
                        launch_mon(c1M, mon_result);
                        state <= S_MUL_WAIT;
                    end
                end

                S_MUL_WAIT: begin
                    if (!seen_busy) begin
                        if (!mon_ready) seen_busy <= 1'b1;
                    end else if (mon_ready) begin
                        prodM <= mon_result;

                        // 4) out of Montgomery: MonPro(prodM, 1)
                        // 同理，直接传 mon_result（即刚算出的 prodM），避免读到旧 prodM。
                        launch_mon(mon_result, {{(WIDTH-1){1'b0}},1'b1});
                        state <= S_OUT_WAIT;
                    end
                end

                S_OUT_WAIT: begin
                    if (!seen_busy) begin
                        if (!mon_ready) seen_busy <= 1'b1;
                    end else if (mon_ready) begin
                        c_add <= mon_result;
                        state <= S_DONE;
                    end
                end

                S_DONE: begin
                    ready <= 1'b1;
                    if (!start) state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
