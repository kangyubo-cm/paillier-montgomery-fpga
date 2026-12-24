`timescale 1ns/1ps

module tb_paillier_hadd;

  parameter WIDTH = 256;

  reg clk;
  reg rst;
  reg start;

  reg  [WIDTH-1:0] c1;
  reg  [WIDTH-1:0] c2;
  reg  [WIDTH-1:0] n2;
  reg  [WIDTH-1:0] r2_mod_n2;

  wire [WIDTH-1:0] c_add;
  wire             ready;

  // DUT
  paillier_hadd #(.WIDTH(WIDTH)) dut (
    .clk(clk),
    .rst(rst),
    .start(start),
    .c1(c1),
    .c2(c2),
    .n2(n2),
    .r2_mod_n2(r2_mod_n2),
    .c_add(c_add),
    .ready(ready)
  );

  // clock
  initial clk = 1'b0;
  always #5 clk = ~clk;

  // ---------------------------------------
  // helpers (pure Verilog)
  // ---------------------------------------

  // random 256-bit by concatenating 8 x 32-bit $random
  task rand256(output reg [WIDTH-1:0] x);
    begin
      x = { $random, $random, $random, $random,
            $random, $random, $random, $random };
    end
  endtask

  // (a*b) % mod, using 512-bit intermediate
  // NOTE: XSim generally supports wide mul/mod; if your sim complains,
  // tell me and I'll give you a shift-add modular multiply version.
  function [WIDTH-1:0] mul_mod;
    input [WIDTH-1:0] a;
    input [WIDTH-1:0] b;
    input [WIDTH-1:0] mod;
    reg   [2*WIDTH-1:0] prod;
    begin
      prod   = a * b;
      mul_mod = prod % mod;
    end
  endfunction

  // ---------------------------------------
  // test
  // ---------------------------------------
  integer t;
  integer errors;

  reg [WIDTH-1:0] expect;
  reg [WIDTH-1:0] tmp;

  initial begin
    errors = 0;

    // init
    rst   = 1'b1;
    start = 1'b0;
    c1    = {WIDTH{1'b0}};
    c2    = {WIDTH{1'b0}};

    // modulus (odd)
    n2 = 256'hF3A5_7C9D_E1B3_5A7F_9D21_44B6_7E3A_1C55_C8D0_9F77_1A2B_3C4D_5566_7788_99AA_BBFD;

    // R^2 mod n2 (YOU PROVIDED, 256-bit / 64 hex digits)
    r2_mod_n2 = 256'hE384_2049_8227_B3E2_FA43_4115_C553_365E_43B4_FCB4_2550_54F2_064B_AE61_B3CE_A181;

    $display("n2        = 0x%h", n2);
    $display("r2_mod_n2 = 0x%h", r2_mod_n2);

    // reset release
    repeat (5) @(posedge clk);
    rst = 1'b0;

    // wait ready=1
    @(posedge clk);
    while (ready !== 1'b1) @(posedge clk);

    // run tests
    for (t = 0; t < 20; t = t + 1) begin
      // random c1,c2 then reduce into [0, n2-1]
      rand256(tmp); c1 = tmp % n2;
      rand256(tmp); c2 = tmp % n2;

      expect = mul_mod(c1, c2, n2);

      // start pulse 1 cycle
      @(posedge clk);
      start = 1'b1;
      @(posedge clk);
      start = 1'b0;

      // wait busy then done
      while (ready !== 1'b0) @(posedge clk);
      while (ready !== 1'b1) @(posedge clk);
      @(posedge clk); // settle

      if (c_add !== expect) begin
        errors = errors + 1;
        $display("[FAIL] t=%0d", t);
        $display("  c1     = 0x%h", c1);
        $display("  c2     = 0x%h", c2);
        $display("  expect = 0x%h", expect);
        $display("  got    = 0x%h", c_add);
      end else begin
        $display("[PASS] t=%0d", t);
      end
    end

    if (errors == 0)
      $display("ALL PASS.");
    else
      $display("TOTAL FAIL = %0d", errors);

    $finish;
  end

endmodule
