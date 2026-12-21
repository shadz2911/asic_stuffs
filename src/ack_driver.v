`default_nettype none

// Acknowledges a received CAN frame: drives dominant for the ACK slot, the second bit
// after the CRC (CAN 2.0 B 3.2.1). The program says where the frame ends by turning listen
// off, which it does during the last CRC bit.
module ack_driver (
    input wire clk,
    input wire rst_n,

    input wire enable,            // config: ACKs are on
    input wire [15:0] bit_period, // config: clocks per bit
    input wire [15:0] sample_at,  // config: clocks from a bit's start to its sample

    input wire sample,            // one pulse per received bit, at its sample point
    input wire frame_end,         // pulse: the program turned listen off
    input wire frame_ok,          // valid with frame_end: the frame deserves an ACK
    input wire stuff_next,        // valid with frame_end: a stuffed bit follows the last CRC bit

    output wire ack               // 1 = drive the bus dominant
);

localparam IDLE=0, WAIT=1, ACK=2;
reg [1:0] state, next_state;

reg [17:0] counter;
wire [17:0] bit_len = {2'd0, bit_period};
wire [17:0] slot_delay = (bit_len << 1) - {2'd0, sample_at};  // from a sample to the end of the next bit

always @(*) begin
    case (state)
        IDLE: next_state = frame_end && frame_ok && (counter != 18'd0) ? WAIT : IDLE;
        WAIT: next_state = counter == 0 ? ACK : WAIT;
        ACK : next_state = counter == 0 ? IDLE : ACK;
        default: next_state = IDLE;
    endcase
end

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        counter <= 18'd0;
        state <= IDLE;
    end else begin
        state <= next_state;
        if (sample && state == IDLE)
            counter <= slot_delay;
        else if (state == IDLE && next_state == WAIT && stuff_next)
            counter <= counter - 18'd1 + bit_len;  // the stuffed bit comes first
        else if (state == WAIT && next_state == ACK)
            counter <= bit_len;
        else if (counter != 18'd0)
            counter <= counter - 18'd1;
    end
end

assign ack = state == ACK;

endmodule
