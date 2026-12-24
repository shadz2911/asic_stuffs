`default_nettype none

module bit_stuffer (
    input wire clk,
    input wire rst_n,
    input wire new_packet,

    // STUFF_COUNT will eventually be configurable on startup via host
    // BOTH also will be, refers to if just 1 or both 1s and 0s to look for
    input wire [2:0] STUFF_COUNT,
    input wire BOTH,

    input wire data,
    input wire w_pulse,
    input wire inhibit,  // stuffing off: no stuffed bits, and the run count starts again

    output wire out,
    output wire stuff
);

localparam COUNTING=0, STUFF=1;
reg state, next_state;

wire last_bit, run_done;

// Counts the bit that actually goes out, so the stuffed bit starts the next run
bit_counter u_counter (
    .clk        (clk),
    .rst_n      (rst_n),
    .new_packet (new_packet),
    .STUFF_COUNT(STUFF_COUNT),
    .BOTH       (BOTH),
    .data       (out),
    .w_pulse    (w_pulse),
    .restart    ((state == STUFF) || inhibit),
    .run_done   (run_done),
    .last_bit   (last_bit)
);

// 2 state SM: COUNTING passes data through and moves to STUFF when this bit
// completes a run; STUFF sends the stuffed bit for one slot while the SM stalls

always @(*) begin
    case (state)
        COUNTING: next_state = run_done ? STUFF : COUNTING;
        STUFF:    next_state = COUNTING;
    endcase
end

always @(posedge clk) begin
    if (!rst_n || new_packet) begin
        state <= COUNTING;
    end else if (w_pulse) begin
        state <= next_state;
    end
end

assign out = state == STUFF ? !last_bit : data;
assign stuff = state == STUFF;

endmodule
