`timescale 1ns/1ps
// ------------------------------------------------------------
// krnl_paillier.sv  (AXI-MM m_axi_gmem + AXI-Lite S_AXI_CONTROL)
// Vitis RTL kernel (bottom-up) for Alveo (hw_emu).
//
// Kernel arguments expected by kernel.xml:
//   in_ptr  (uint64_t*)  -> m_axi_gmem
//   out_ptr (uint64_t*)  -> m_axi_gmem
//   num_ops (uint32_t)   -> S_AXI_CONTROL
//
// Per op layout in global memory (512-bit = 64 bytes):
//   in_ptr [op*4 + 0] : c1
//   in_ptr [op*4 + 1] : c2
//   in_ptr [op*4 + 2] : n2
//   in_ptr [op*4 + 3] : r2_mod_n2
//   out_ptr[op*1 + 0] : c_add
//
// Notes:
// - Uses single-beat AXI reads/writes (AXI4, burst len=0) for simplicity.
// - ap_ctrl_hs control on AXI-Lite (0x00 CTRL).
// ------------------------------------------------------------

module krnl_paillier #(
  parameter int C_S_AXI_ADDR_WIDTH = 6,
  parameter int C_S_AXI_DATA_WIDTH = 32,

  parameter int C_M_AXI_ADDR_WIDTH = 64,
  parameter int C_M_AXI_DATA_WIDTH = 512
)(
  input  wire ap_clk,
  input  wire ap_rst_n,

  // ---------------- AXI4-Lite control: S_AXI_CONTROL ----------------
  input  wire [C_S_AXI_ADDR_WIDTH-1:0] S_AXI_CONTROL_AWADDR,
  input  wire                          S_AXI_CONTROL_AWVALID,
  output reg                           S_AXI_CONTROL_AWREADY,

  input  wire [C_S_AXI_DATA_WIDTH-1:0] S_AXI_CONTROL_WDATA,
  input  wire [C_S_AXI_DATA_WIDTH/8-1:0] S_AXI_CONTROL_WSTRB,
  input  wire                          S_AXI_CONTROL_WVALID,
  output reg                           S_AXI_CONTROL_WREADY,

  output reg  [1:0]                    S_AXI_CONTROL_BRESP,
  output reg                           S_AXI_CONTROL_BVALID,
  input  wire                          S_AXI_CONTROL_BREADY,

  input  wire [C_S_AXI_ADDR_WIDTH-1:0] S_AXI_CONTROL_ARADDR,
  input  wire                          S_AXI_CONTROL_ARVALID,
  output reg                           S_AXI_CONTROL_ARREADY,

  output reg  [C_S_AXI_DATA_WIDTH-1:0] S_AXI_CONTROL_RDATA,
  output reg  [1:0]                    S_AXI_CONTROL_RRESP,
  output reg                           S_AXI_CONTROL_RVALID,
  input  wire                          S_AXI_CONTROL_RREADY,

  // ---------------- AXI4 master: m_axi_gmem ----------------
  output reg  [C_M_AXI_ADDR_WIDTH-1:0] m_axi_gmem_AWADDR,
  output reg  [7:0]                    m_axi_gmem_AWLEN,
  output reg  [2:0]                    m_axi_gmem_AWSIZE,
  output reg  [1:0]                    m_axi_gmem_AWBURST,
  output reg                           m_axi_gmem_AWVALID,
  input  wire                          m_axi_gmem_AWREADY,

  output reg  [C_M_AXI_DATA_WIDTH-1:0] m_axi_gmem_WDATA,
  output reg  [C_M_AXI_DATA_WIDTH/8-1:0] m_axi_gmem_WSTRB,
  output reg                           m_axi_gmem_WLAST,
  output reg                           m_axi_gmem_WVALID,
  input  wire                          m_axi_gmem_WREADY,

  input  wire [1:0]                    m_axi_gmem_BRESP,
  input  wire                          m_axi_gmem_BVALID,
  output reg                           m_axi_gmem_BREADY,

  output reg  [C_M_AXI_ADDR_WIDTH-1:0] m_axi_gmem_ARADDR,
  output reg  [7:0]                    m_axi_gmem_ARLEN,
  output reg  [2:0]                    m_axi_gmem_ARSIZE,
  output reg  [1:0]                    m_axi_gmem_ARBURST,
  output reg                           m_axi_gmem_ARVALID,
  input  wire                          m_axi_gmem_ARREADY,

  input  wire [C_M_AXI_DATA_WIDTH-1:0] m_axi_gmem_RDATA,
  input  wire [1:0]                    m_axi_gmem_RRESP,
  input  wire                          m_axi_gmem_RLAST,
  input  wire                          m_axi_gmem_RVALID,
  output reg                           m_axi_gmem_RREADY
);

  wire clk = ap_clk;
  wire rst = ~ap_rst_n;

  // ---------------- AXI-Lite register map ----------------
  // 0x00 CTRL (ap_ctrl_hs):
  //   bit0 ap_start (W1S)
  //   bit1 ap_done  (RO, clear-on-read)
  //   bit2 ap_idle  (RO)
  //   bit3 ap_ready (RO)
  // 0x10 in_ptr  (64-bit)  low 32
  // 0x14 in_ptr  (64-bit)  high 32
  // 0x1C out_ptr (64-bit)  low 32
  // 0x20 out_ptr (64-bit)  high 32
  // 0x28 num_ops (32-bit)
  localparam int ADDR_CTRL      = 6'h00;
  localparam int ADDR_INPTR_L   = 6'h10;
  localparam int ADDR_INPTR_H   = 6'h14;
  localparam int ADDR_OUTPTR_L  = 6'h1C;
  localparam int ADDR_OUTPTR_H  = 6'h20;
  localparam int ADDR_NUMOPS    = 6'h28;

  reg         ap_start_reg;
  reg         ap_done_reg;   // sticky until CTRL read
  wire        ap_idle_wire;
  wire        ap_ready_wire;

  reg [63:0]  in_ptr_reg;
  reg [63:0]  out_ptr_reg;
  reg [31:0]  num_ops_reg;

  reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_latched;
  reg [C_S_AXI_ADDR_WIDTH-1:0] araddr_latched;

  wire write_fire = S_AXI_CONTROL_AWREADY & S_AXI_CONTROL_AWVALID &
                    S_AXI_CONTROL_WREADY  & S_AXI_CONTROL_WVALID;
  wire read_fire  = S_AXI_CONTROL_ARREADY & S_AXI_CONTROL_ARVALID;

  // AXI-Lite simple single-beat
  // Accept AW and W independently; complete write when both captured.
  reg aw_hold;
  reg w_hold;
  reg [C_S_AXI_DATA_WIDTH-1:0]     wdata_latched;
  reg [C_S_AXI_DATA_WIDTH/8-1:0]   wstrb_latched;

  wire aw_hs = S_AXI_CONTROL_AWVALID & S_AXI_CONTROL_AWREADY;
  wire w_hs  = S_AXI_CONTROL_WVALID  & S_AXI_CONTROL_WREADY;

  always_ff @(posedge clk) begin
    if (rst) begin
      S_AXI_CONTROL_AWREADY <= 1'b0;
      S_AXI_CONTROL_WREADY  <= 1'b0;
      S_AXI_CONTROL_BVALID  <= 1'b0;
      S_AXI_CONTROL_BRESP   <= 2'b00;

      S_AXI_CONTROL_ARREADY <= 1'b0;
      S_AXI_CONTROL_RVALID  <= 1'b0;
      S_AXI_CONTROL_RRESP   <= 2'b00;
      S_AXI_CONTROL_RDATA   <= '0;

      awaddr_latched        <= '0;
      araddr_latched        <= '0;
      wdata_latched         <= '0;
      wstrb_latched         <= '0;
      aw_hold               <= 1'b0;
      w_hold                <= 1'b0;

      ap_start_reg          <= 1'b0;
      ap_done_reg           <= 1'b0;

      in_ptr_reg            <= 64'd0;
      out_ptr_reg           <= 64'd0;
      num_ops_reg           <= 32'd1;
    end else begin
      // AW channel
      S_AXI_CONTROL_AWREADY <= (!aw_hold && !S_AXI_CONTROL_BVALID);
      if (aw_hs) begin
        awaddr_latched <= S_AXI_CONTROL_AWADDR;
        aw_hold <= 1'b1;
      end

      // W channel
      S_AXI_CONTROL_WREADY <= (!w_hold && !S_AXI_CONTROL_BVALID);
      if (w_hs) begin
        wdata_latched <= S_AXI_CONTROL_WDATA;
        wstrb_latched <= S_AXI_CONTROL_WSTRB;
        w_hold <= 1'b1;
      end

      // B channel (write response)
      if (!S_AXI_CONTROL_BVALID && aw_hold && w_hold) begin
        S_AXI_CONTROL_BVALID <= 1'b1;
        S_AXI_CONTROL_BRESP  <= 2'b00;
        aw_hold <= 1'b0;
        w_hold  <= 1'b0;

        unique case (awaddr_latched)
          ADDR_CTRL: begin
            if (wstrb_latched[0]) ap_start_reg <= wdata_latched[0];
          end
          ADDR_INPTR_L: begin
            if (|wstrb_latched) in_ptr_reg[31:0] <= wdata_latched;
          end
          ADDR_INPTR_H: begin
            if (|wstrb_latched) in_ptr_reg[63:32] <= wdata_latched;
          end
          ADDR_OUTPTR_L: begin
            if (|wstrb_latched) out_ptr_reg[31:0] <= wdata_latched;
          end
          ADDR_OUTPTR_H: begin
            if (|wstrb_latched) out_ptr_reg[63:32] <= wdata_latched;
          end
          ADDR_NUMOPS: begin
            if (|wstrb_latched) num_ops_reg <= wdata_latched;
          end
          default: begin end
        endcase

      end else if (S_AXI_CONTROL_BVALID && S_AXI_CONTROL_BREADY) begin
        S_AXI_CONTROL_BVALID <= 1'b0;
      end

      // AR channel
      S_AXI_CONTROL_ARREADY <= (!S_AXI_CONTROL_RVALID);
      if (S_AXI_CONTROL_ARVALID && S_AXI_CONTROL_ARREADY) begin
        araddr_latched <= S_AXI_CONTROL_ARADDR;
        S_AXI_CONTROL_RVALID <= 1'b1;
        S_AXI_CONTROL_RRESP  <= 2'b00;

        unique case (S_AXI_CONTROL_ARADDR)
          ADDR_CTRL: begin
            S_AXI_CONTROL_RDATA <= {
              24'd0,
              1'b0, 3'd0,
              ap_ready_wire,
              ap_idle_wire,
              ap_done_reg,
              ap_start_reg
            };
            ap_done_reg <= 1'b0; // clear-on-read
          end
          ADDR_INPTR_L:  S_AXI_CONTROL_RDATA <= in_ptr_reg[31:0];
          ADDR_INPTR_H:  S_AXI_CONTROL_RDATA <= in_ptr_reg[63:32];
          ADDR_OUTPTR_L: S_AXI_CONTROL_RDATA <= out_ptr_reg[31:0];
          ADDR_OUTPTR_H: S_AXI_CONTROL_RDATA <= out_ptr_reg[63:32];
          ADDR_NUMOPS:   S_AXI_CONTROL_RDATA <= num_ops_reg;
          default:       S_AXI_CONTROL_RDATA <= 32'd0;
        endcase
      end else if (S_AXI_CONTROL_RVALID && S_AXI_CONTROL_RREADY) begin
        S_AXI_CONTROL_RVALID <= 1'b0;
      end

      // ap_start self-clear when accepted
      if (ap_start_reg && ap_ready_wire) begin
        ap_start_reg <= 1'b0;
      end
    end
  end

// ---------------- Compute core ----------------
  localparam int WIDTH = 512;

  reg  [WIDTH-1:0] c1_reg, c2_reg, n2_reg, r2_reg;
  wire [WIDTH-1:0] cadd_wire;
  reg              core_start_pulse;
  wire             core_ready;

  paillier_hadd #(.WIDTH(WIDTH)) u_hadd (
    .clk(clk),
    .rst(rst),
    .start(core_start_pulse),
    .c1(c1_reg),
    .c2(c2_reg),
    .n2(n2_reg),
    .r2_mod_n2(r2_reg),
    .c_add(cadd_wire),
    .ready(core_ready)
  );

  // ---------------- AXI-MM helpers ----------------
  // single-beat: len=0, size=log2(64)=6 => 3'b110, burst=INCR
  localparam [2:0] AXI_SIZE_64B = 3'b110;
  localparam [1:0] AXI_BURST_INCR = 2'b01;

  // ---------------- Kernel FSM ----------------
  typedef enum logic [3:0] {
    ST_IDLE   = 4'd0,
    ST_R0_A   = 4'd1,
    ST_R0_D   = 4'd2,
    ST_R1_A   = 4'd3,
    ST_R1_D   = 4'd4,
    ST_R2_A   = 4'd5,
    ST_R2_D   = 4'd6,
    ST_R3_A   = 4'd7,
    ST_R3_D   = 4'd8,
    ST_START  = 4'd9,
    ST_WAIT   = 4'd10,
    ST_W_A    = 4'd11,
    ST_W_D    = 4'd12,
    ST_W_B    = 4'd13,
    ST_DONE   = 4'd14
  } state_t;

  state_t state;

  reg [31:0] op_idx;
  reg        saw_busy;

  // address calc
  function automatic [63:0] in_addr(input [31:0] idx, input int word);
    // word: 0..3, each 64 bytes
    in_addr = in_ptr_reg + (idx * 32'd256) + (word * 64);
  endfunction

  function automatic [63:0] out_addr(input [31:0] idx);
    out_addr = out_ptr_reg + (idx * 32'd64);
  endfunction

  assign ap_idle_wire  = (state == ST_IDLE);
  assign ap_ready_wire = (state == ST_IDLE);

  // Default AXI signals
  always_ff @(posedge clk) begin
    if (rst) begin
      state <= ST_IDLE;
      op_idx <= 32'd0;
      saw_busy <= 1'b0;

      c1_reg <= '0; c2_reg <= '0; n2_reg <= '0; r2_reg <= '0;
      core_start_pulse <= 1'b0;

      // AXI read defaults
      m_axi_gmem_ARADDR  <= '0;
      m_axi_gmem_ARLEN   <= 8'd0;
      m_axi_gmem_ARSIZE  <= AXI_SIZE_64B;
      m_axi_gmem_ARBURST <= AXI_BURST_INCR;
      m_axi_gmem_ARVALID <= 1'b0;
      m_axi_gmem_RREADY  <= 1'b0;

      // AXI write defaults
      m_axi_gmem_AWADDR  <= '0;
      m_axi_gmem_AWLEN   <= 8'd0;
      m_axi_gmem_AWSIZE  <= AXI_SIZE_64B;
      m_axi_gmem_AWBURST <= AXI_BURST_INCR;
      m_axi_gmem_AWVALID <= 1'b0;

      m_axi_gmem_WDATA   <= '0;
      m_axi_gmem_WSTRB   <= { (C_M_AXI_DATA_WIDTH/8){1'b1} };
      m_axi_gmem_WLAST   <= 1'b1;
      m_axi_gmem_WVALID  <= 1'b0;

      m_axi_gmem_BREADY  <= 1'b0;

      ap_done_reg <= 1'b0;
    end else begin
      // one-cycle pulse default
      core_start_pulse <= 1'b0;

      // keep constant fields
      m_axi_gmem_ARLEN   <= 8'd0;
      m_axi_gmem_ARSIZE  <= AXI_SIZE_64B;
      m_axi_gmem_ARBURST <= AXI_BURST_INCR;

      m_axi_gmem_AWLEN   <= 8'd0;
      m_axi_gmem_AWSIZE  <= AXI_SIZE_64B;
      m_axi_gmem_AWBURST <= AXI_BURST_INCR;

      m_axi_gmem_WSTRB   <= { (C_M_AXI_DATA_WIDTH/8){1'b1} };
      m_axi_gmem_WLAST   <= 1'b1;

      unique case (state)

        ST_IDLE: begin
          m_axi_gmem_ARVALID <= 1'b0;
          m_axi_gmem_RREADY  <= 1'b0;
          m_axi_gmem_AWVALID <= 1'b0;
          m_axi_gmem_WVALID  <= 1'b0;
          m_axi_gmem_BREADY  <= 1'b0;

          op_idx <= 32'd0;
          saw_busy <= 1'b0;

          if (ap_start_reg) begin
            // sanitize num_ops=0 => treat as 1
            if (num_ops_reg == 0) num_ops_reg <= 32'd1;
            state <= ST_R0_A;
          end
        end

        // ---- Read c1 ----
        ST_R0_A: begin
          m_axi_gmem_ARADDR  <= in_addr(op_idx, 0);
          m_axi_gmem_ARVALID <= 1'b1;
          if (m_axi_gmem_ARVALID && m_axi_gmem_ARREADY) begin
            m_axi_gmem_ARVALID <= 1'b0;
            m_axi_gmem_RREADY  <= 1'b1;
            state <= ST_R0_D;
          end
        end
        ST_R0_D: begin
          if (m_axi_gmem_RVALID && m_axi_gmem_RREADY) begin
            c1_reg <= m_axi_gmem_RDATA;
            m_axi_gmem_RREADY <= 1'b0;
            state <= ST_R1_A;
          end
        end

        // ---- Read c2 ----
        ST_R1_A: begin
          m_axi_gmem_ARADDR  <= in_addr(op_idx, 1);
          m_axi_gmem_ARVALID <= 1'b1;
          if (m_axi_gmem_ARVALID && m_axi_gmem_ARREADY) begin
            m_axi_gmem_ARVALID <= 1'b0;
            m_axi_gmem_RREADY  <= 1'b1;
            state <= ST_R1_D;
          end
        end
        ST_R1_D: begin
          if (m_axi_gmem_RVALID && m_axi_gmem_RREADY) begin
            c2_reg <= m_axi_gmem_RDATA;
            m_axi_gmem_RREADY <= 1'b0;
            state <= ST_R2_A;
          end
        end

        // ---- Read n2 ----
        ST_R2_A: begin
          m_axi_gmem_ARADDR  <= in_addr(op_idx, 2);
          m_axi_gmem_ARVALID <= 1'b1;
          if (m_axi_gmem_ARVALID && m_axi_gmem_ARREADY) begin
            m_axi_gmem_ARVALID <= 1'b0;
            m_axi_gmem_RREADY  <= 1'b1;
            state <= ST_R2_D;
          end
        end
        ST_R2_D: begin
          if (m_axi_gmem_RVALID && m_axi_gmem_RREADY) begin
            n2_reg <= m_axi_gmem_RDATA;
            m_axi_gmem_RREADY <= 1'b0;
            state <= ST_R3_A;
          end
        end

        // ---- Read r2 ----
        ST_R3_A: begin
          m_axi_gmem_ARADDR  <= in_addr(op_idx, 3);
          m_axi_gmem_ARVALID <= 1'b1;
          if (m_axi_gmem_ARVALID && m_axi_gmem_ARREADY) begin
            m_axi_gmem_ARVALID <= 1'b0;
            m_axi_gmem_RREADY  <= 1'b1;
            state <= ST_R3_D;
          end
        end
        ST_R3_D: begin
          if (m_axi_gmem_RVALID && m_axi_gmem_RREADY) begin
            r2_reg <= m_axi_gmem_RDATA;
            m_axi_gmem_RREADY <= 1'b0;
            state <= ST_START;
          end
        end

        // ---- Start core ----
        ST_START: begin
          core_start_pulse <= 1'b1; // 1-cycle pulse
          saw_busy <= 1'b0;
          state <= ST_WAIT;
        end

        ST_WAIT: begin
          if (!core_ready) saw_busy <= 1'b1;
          if (core_ready && saw_busy) begin
            state <= ST_W_A;
          end
        end

        // ---- Write result ----
        ST_W_A: begin
          m_axi_gmem_AWADDR  <= out_addr(op_idx);
          m_axi_gmem_AWVALID <= 1'b1;
          if (m_axi_gmem_AWVALID && m_axi_gmem_AWREADY) begin
            m_axi_gmem_AWVALID <= 1'b0;
            state <= ST_W_D;
          end
        end

        ST_W_D: begin
          m_axi_gmem_WDATA  <= cadd_wire;
          m_axi_gmem_WVALID <= 1'b1;
          if (m_axi_gmem_WVALID && m_axi_gmem_WREADY) begin
            m_axi_gmem_WVALID <= 1'b0;
            m_axi_gmem_BREADY <= 1'b1;
            state <= ST_W_B;
          end
        end

        ST_W_B: begin
          if (m_axi_gmem_BVALID && m_axi_gmem_BREADY) begin
            m_axi_gmem_BREADY <= 1'b0;

            // next op or done
            if (op_idx + 1 < num_ops_reg) begin
              op_idx <= op_idx + 1;
              state <= ST_R0_A;
            end else begin
              state <= ST_DONE;
            end
          end
        end

        ST_DONE: begin
          ap_done_reg <= 1'b1;
          state <= ST_IDLE;
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule
