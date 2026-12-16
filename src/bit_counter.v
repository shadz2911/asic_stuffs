`default_nettype none

module bit_counter (
    input wire clk,
    input wire rst_n,
    input wire new_packet,

    // STUFF_COUNT will eventually be configurable on startup via host
    // BOTH also will be, refers to if just 1 or both 1s and 0s to look for
    input wire [2:0] STUFF_COUNT,
    input wire BOTH,

    input wire data,
    input wire w_pulse,
    input wire restart,      // this bit starts a fresh run (it is the stuffed bit)

    output wire run_done,    // with this bit, the run reaches STUFF_COUNT
    output reg  last_bit
);

reg [2:0] counter;  // run length - 1
reg fresh;          // no bit seen since reset/new_packet, so the next bit starts a run

// A bit continues the run if it matches the last one (and is a 1, unless BOTH)
wire [2:0] next_counter = !fresh && (last_bit == data) && (BOTH || data) ? counter + 3'd1 : 3'd0;

always @(posedge clk) begin
    if (!rst_n || new_packet) begin
        counter <= 3'd0;
        last_bit <= 1'b0;
        fresh <= 1'b1;
    end else if (w_pulse) begin
        counter <= restart ? 3'd0 : next_counter;
        last_bit <= data;
        fresh <= 1'b0;
    end
end

assign run_done = !restart && (next_counter == (STUFF_COUNT - 3'd1));

endmodule
