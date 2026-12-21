`default_nettype none

// Drives a differential pair (USB D+/D-) from the NRZI encoder's J/K output,
// sends the EOP (SE0 for 2 bit slots, then J for 1), and releases the bus after.
module line_driver (
    input wire clk,
    input wire rst_n,

    input wire low_speed,   // config: 1 = low-speed (J = D- high), 0 = full-speed (J = D+ high)
    input wire [15:0] bit_period, // config: clocks per bit
    input wire single_ended, // config: 1 = CAN, where the end of a frame is just one recessive bit

    input wire line,        // from the NRZI encoder: J = 1, K = 0
    input wire w_pulse,     // one pulse per bit slot
    input wire sending,     // the SM is transmitting, so drive the pins
    input wire send_eop,    // end this packet with an EOP

    output wire dp,         // D+ value
    output wire dm,         // D- value
    output wire oe,         // 1 = drive both pins, 0 = release them
    output wire new_packet  // pulse after the EOP: resets the encoder and stuffer
);

localparam IDLE=0, DATA=1, SE0_1=2, SE0_2=3, EOP_J=4;
reg [2:0] state, next_state;
reg [15:0] counter;  // clocks spent in the current EOP bit

// CAN has no SE0: its frame ends with the recessive CRC delimiter, which is EOP_J's bit
wire [2:0] eop_start = single_ended ? EOP_J : SE0_1;

always @(*) begin
    case (state)
        // send_eop from idle is a bare EOP: the low-speed keep-alive (USB 2.0 11.8.4.1)
        IDLE: next_state = sending ? DATA : (send_eop ? eop_start : IDLE);
        DATA: next_state = send_eop && w_pulse ? eop_start : DATA;  // start on a bit boundary
        SE0_1: next_state = counter == bit_period - 16'd1 ? SE0_2 : SE0_1;
        SE0_2: next_state = counter == bit_period - 16'd1 ? EOP_J : SE0_2;
        EOP_J: next_state = counter == bit_period - 16'd1 ? IDLE : EOP_J;
        default: next_state = IDLE;
    endcase
end

always @(posedge clk) begin
    if (!rst_n) begin
        state <= IDLE;
        counter <= 16'd0;
    end else begin
        state <= next_state;
        counter <= (counter == bit_period - 16'd1) || (state == IDLE) || (state == DATA) ?
            16'd0 : counter + 16'd1;
    end
end

assign dp = ((state == DATA) && (line ^ low_speed)) || ((state == EOP_J) && !low_speed);
assign dm = ((state == DATA) && !dp) || ((state == EOP_J) && low_speed);
assign oe = !(state == IDLE);
assign new_packet = state == EOP_J;  // held for the whole final J bit, not a 1-clock pulse

endmodule
