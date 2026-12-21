`default_nettype none

// Compares each sent bit with the level on the bus (CAN 2.0 B 7.1, bit error). In CAN,
// sending recessive (1) and seeing dominant (0) means a higher-priority node won arbitration.
module bit_monitor (
    input wire clk,
    input wire rst_n,

    input wire enable,            // config: single-ended (CAN) mode is on
    input wire [15:0] bit_period, // config: clocks per bit

    input wire w_pulse,           // one pulse per bit slot, stuffed bits included
    input wire start,             // this w_pulse is the first bit of a frame
    input wire tx_level,          // the bit being sent, valid from the clock after w_pulse
    input wire rx_level,          // RX pin after sync2

    output wire mismatch          // high from the first mismatch until the next frame starts
);

reg [15:0] counter;
reg counting;
reg mismatch_hold;

always @(posedge clk) begin
    if (!rst_n) begin
        counting <= 1'b0;
        mismatch_hold <= 1'b0;
    end else begin
        if (w_pulse) begin
            if (start) mismatch_hold <= 1'b0;
            counter <= (bit_period >> 1) + (bit_period >> 3);
            counting <= 1'b1;
        end else if (counting && (counter == 16'd0) && !mismatch_hold) begin
            mismatch_hold <= tx_level != rx_level;
            counting <= 1'b0;
        end else if (counting) begin
            counter <= counter - 16'd1;
        end
    end
end

assign mismatch = mismatch_hold && enable;

endmodule
