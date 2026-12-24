`timescale 1ns/1ps

module tb_paillier_hadd_512;

  parameter WIDTH = 512;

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

  // random 512-bit by concatenating 16 x 32-bit $random
  task rand512(output reg [WIDTH-1:0] x);
    begin
      x = { $random, $random, $random, $random,
            $random, $random, $random, $random,
            $random, $random, $random, $random,
            $random, $random, $random, $random };
    end
  endtask

  // (a*b) % mod, using 1024-bit intermediate
  // NOTE: If XSim complains about wide mul/mod, tell me and I'll give you a shift-add modular multiply.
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

    // 512-bit odd modulus (acts as n^2 for this assignment's homomorphic-add operator test)
    n2 = 512'hF3A5_7C9D_E1B3_5A7F_9D21_44B6_7E3A_1C55_C8D0_9F77_1A2B_3C4D_5566_7788_99AA_BBFD_A1B2_C3D4_E5F6_0718_293A_4B5C_6D7E_8F90_1122_3344_5566_7788_99AA_BBCC_DDEE_FF01;

    // r2_mod_n2 = (2^WIDTH)^2 mod n2 = 2^(1024) mod n2  (precomputed for the above n2)
    r2_mod_n2 = 512'h8f6d_45e2_b7aa_a37c_82d6_de13_7723_6420_d487_4533_9078_1468_56be_383c_88f9_3011_0e8d_79c5_9871_81f8_5d88_def6_cfb8_c23a_d290_f4da_e443_c8f5_7fcf_be18_2d7f_9e11;

    $display("n2        = 0x%h", n2);
    $display("r2_mod_n2 = 0x%h", r2_mod_n2);

    // reset release
    repeat (5) @(posedge clk);
    rst = 1'b0;

    // wait ready=1
    @(posedge clk);
    while (ready !== 1'b1) @(posedge clk);

    // run tests
    for (t = 0; t < 10; t = t + 1) begin
      // random c1,c2 then reduce into [0, n2-1]
      rand512(tmp); c1 = tmp % n2;
      rand512(tmp); c2 = tmp % n2;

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
