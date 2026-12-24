// montgomery_mul.v
// Montgomery modular multiplier (radix-2, bit-serial MonPro)
// Computes: result = a * b * R^{-1} mod n, where R = 2^WIDTH
// Assumes: n is odd, and 0 <= a,b < n (already reduced)

`timescale 1ns / 1ps

module montgomery_mul #(
    parameter WIDTH = 256
) (
    input  wire                 clk,
    input  wire                 rst,    // synchronous reset
    input  wire                 start,  // pulse/level accepted; internally edge-detected
    input  wire [WIDTH-1:0]     a,
    input  wire [WIDTH-1:0]     b,
    input  wire [WIDTH-1:0]     n,      // odd modulus
    output reg  [WIDTH-1:0]     result,
    output reg                  ready   // high when idle/result valid
);

    localparam LOGW = $clog2(WIDTH+1);

    reg [WIDTH-1:0] a_reg;
    reg [WIDTH-1:0] b_reg;
    reg [WIDTH-1:0] n_reg;

    // T is WIDTH+1 bits
    reg [WIDTH:0]   t_reg;
    reg [LOGW-1:0]  idx;
    reg             busy;

    // start edge detect
    reg  start_d;
    wire start_edge = start & ~start_d;

    // --- One MonPro iteration combinational ---
    wire [WIDTH+1:0] t_reg_ext = {1'b0, t_reg};

    // if (a0) t += b
    wire [WIDTH+1:0] t_add_ab =
        t_reg_ext + (a_reg[0] ? {2'b0, b_reg} : {(WIDTH+2){1'b0}});

    // if (t0) t += n
    wire [WIDTH+1:0] t_cond_n =
        (t_add_ab[0] ? (t_add_ab + {2'b0, n_reg}) : t_add_ab);

    // t = t >> 1
    wire [WIDTH:0] t_next = t_cond_n[WIDTH+1:1];

    wire last_iter = (idx == (WIDTH-1));

    // final conditional subtract (after last iteration)
    wire [WIDTH:0] sub_val = t_next - {1'b0, n_reg};
    wire [WIDTH-1:0] final_res =
        (t_next >= {1'b0, n_reg}) ? sub_val[WIDTH-1:0] : t_next[WIDTH-1:0];

    always @(posedge clk) begin
        if (rst) begin
            a_reg   <= {WIDTH{1'b0}};
            b_reg   <= {WIDTH{1'b0}};
            n_reg   <= {WIDTH{1'b0}};
            t_reg   <= {(WIDTH+1){1'b0}};
            idx     <= {LOGW{1'b0}};
            busy    <= 1'b0;
            ready   <= 1'b1;
            result  <= {WIDTH{1'b0}};
            start_d <= 1'b0;
        end else begin
            // sample start for edge detection
            start_d <= start;

            // accept a new job only when idle
            if (start_edge && !busy) begin
                a_reg  <= a;
                b_reg  <= b;
                n_reg  <= n;
                t_reg  <= {(WIDTH+1){1'b0}};
                idx    <= {LOGW{1'b0}};
                busy   <= 1'b1;
                ready  <= 1'b0;
            end else if (busy) begin
                // (Optional safety) if n==0, output 0 and finish
                if (n_reg == {WIDTH{1'b0}}) begin
                    busy   <= 1'b0;
                    ready  <= 1'b1;
                    result <= {WIDTH{1'b0}};
                end else begin
                    // perform one MonPro iteration
                    t_reg <= t_next;
                    a_reg <= (a_reg >> 1);
                    idx   <= idx + 1'b1;

                    if (last_iter) begin
                        // finish: output final result and go idle
                        busy   <= 1'b0;
                        ready  <= 1'b1;
                        result <= final_res;
                    end
                end
            end else begin
                // idle
                busy  <= 1'b0;
                ready <= 1'b1;
            end
        end
    end

endmodule
