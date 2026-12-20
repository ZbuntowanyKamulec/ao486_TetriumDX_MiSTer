// Glitch-free switch between two free-running, unrelated clocks (sel = 0: clk0, 1: clk1; sel may
// come from any clock domain). A clock is turned on only after the other one is off, each at its
// own falling edge, so clk_out makes no short pulses. Both clocks must run for a switch to finish.
module clk_switch
(
	input  clk0,
	input  clk1,
	input  sel,
	output clk_out
);

(* preserve *) reg [1:0] s0 = 2'b00, s1 = 2'b00;
(* preserve *) reg       en0 = 1'b0, en1 = 1'b0;

always @(posedge clk0) s0  <= {s0[0], ~sel & ~en1};
always @(negedge clk0) en0 <= s0[1];
always @(posedge clk1) s1  <= {s1[0],  sel & ~en0};
always @(negedge clk1) en1 <= s1[1];

(* keep *) wire mux = (clk0 & en0) | (clk1 & en1);
assign clk_out = mux;

endmodule
