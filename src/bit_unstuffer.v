`default_nettype none

module bit_unstuffer (
    input wire clk,
    input wire rst_n,
    input wire end_packet,

    input wire [2:0] STUFF_COUNT,
    input wire BOTH,

    input wire data,
    input wire w_pulse,

    // out passes the bits through, valid says whether it was a stuff or not
    // error goes high (until end_packet) if the bit after a run isn't the stuffed bit
    output wire out,
    output wire valid,
    output wire error,
    output wire stuff_next  // the next bit is a stuffed one
);

localparam COUNTING=0, DROP=1;
reg state, next_state;
reg error_reg;

wire last_bit, run_done;

bit_counter u_counter (
    .clk        (clk),
    .rst_n      (rst_n),
    .new_packet (end_packet),
    .STUFF_COUNT(STUFF_COUNT),
    .BOTH       (BOTH),
    .data       (data),
    .w_pulse    (w_pulse),
    .restart    (state == DROP),
    .run_done   (run_done),
    .last_bit   (last_bit)
);

// 2 state SM: COUNTING passes bits on and moves to DROP when this bit completes
// a run; DROP swallows the next bit, which should be the stuffed bit
always @(*) begin
    case (state)
        COUNTING: next_state = run_done ? DROP : COUNTING;
        DROP:     next_state = COUNTING;
    endcase
end

always @(posedge clk) begin
    if (!rst_n || end_packet) begin
        state <= COUNTING;
        error_reg <= 1'b0;
    end else if (w_pulse) begin
        state <= next_state;
        if (state == DROP && data != !last_bit)
            error_reg <= 1'b1;
    end
end

assign out = data;
assign valid = w_pulse && (state == COUNTING);
assign error = error_reg;
assign stuff_next = (state == DROP);

endmodule
