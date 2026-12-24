`default_nettype none

// The protocol helper chain for one state machine:
//   send:    SM bit -> bit_stuffer -> nrzi_encoder -> line_driver -> D+/D-
//   receive: D+/D- -> line_receiver -> nrzi_decoder -> bit_unstuffer -> mailbox -> SM
// with crc_engine tapping whichever direction is active (listening = receive).
// pio_sm reaches it through helper pins 8-12 and MOV's reserved CRC codes.
module helper_chain (
    input wire clk,
    input wire rst_n,
    input wire enable,            // the SM is enabled

    // Config (HELPERCTRL and the CRC registers)
    input wire helper_en,
    input wire nrzi_en,           // 0 = plain NRZ
    input wire low_speed,
    input wire single_ended,      // 1 = one RX pin (dp_pin + 1), not a D+/D- pair (CAN)
    input wire ack_en,            // CAN: acknowledge good frames
    input wire [2:0] stuff_count, // 0 = no stuffing
    input wire both,
    input wire [2:0] dp_pin,      // D+ pin; D- is dp_pin + 1
    input wire [15:0] bit_period, // clocks per bit: must match the program's bit time
    input wire [3:0] sample_point, // where to sample a bit, in 1/16ths. 0 = the middle
    input wire [5:0] crc_width,
    input wire [31:0] crc_poly,

    // From the SM
    input wire tx_slot,           // an attempted write to pin 8 (one bit slot)
    input wire tx_bit,
    input wire eop_slot,          // an attempted write of 1 to pin 9, even one that stalls
    input wire eop_req,           // pin 9 written with 1
    input wire crc_en_wr,         // pin 10 written
    input wire crc_en_val,
    input wire listen_wr,         // pin 11 written
    input wire listen_val,
    input wire stuff_off_wr,      // pin 12 written: 1 = stuffing off (stuffing errors, CAN error flags)
    input wire stuff_off_val,
    input wire rx_consume,        // an IN read pin 8
    input wire crc_load,          // mov crc, <src>
    input wire [31:0] crc_load_val,
    input wire [7:0] pins_in,
    input wire other_sending,     // the other SM is sending a CAN frame, so don't ACK it

    // To the SM
    output wire tx_hold,          // stall: a stuffed bit is on the line
    output wire [5:0] rd_pins,    // helper pins 8-13 as the SM reads them
    output wire [31:0] crc,
    output wire can_sending,      // sending a CAN frame, and arbitration isn't lost
    output wire drv_dp,
    output wire drv_dm,
    output wire drv_oe
);

reg crc_en, listen, rx_bit, rx_ready, eop_seen, rx_error, stuff_off;
reg [15:0] stuff_timer;  // holds the SM for the rest of a stuffed bit's slot
wire stuff_en = (stuff_count != 3'd0);

// Clocks from the start of a bit to its sample
wire [19:0] scaled_period = bit_period * sample_point;
wire _unused = &{scaled_period[3:0], 1'b0};
wire [15:0] sample_at = (sample_point == 4'd0) ? (bit_period >> 1) : scaled_period[19:4];
// Our own bit comes back late through the transceiver, so by default compare at 5/8
wire [15:0] compare_at = (sample_point == 4'd0) ? (bit_period >> 1) + (bit_period >> 3) : sample_at;

// ---- Send ----
wire st_out, st_stuff, enc_line, drv_new_packet, drv_level, line_oe, tx_mismatch, ack;
wire dp, dm;  // line levels as received
wire in_stuff = stuff_en && st_stuff;
// A pending stuffed bit also goes out on an EOP attempt (USB 2.0 8.3.5: stuff to the end)
wire tx_pulse = (tx_slot || (eop_slot && in_stuff)) && (stuff_timer == 16'd0);
wire tx_line_bit = stuff_en ? st_out : tx_bit;
assign tx_hold = in_stuff || (stuff_timer != 16'd0);

bit_stuffer u_stuffer (
    .clk        (clk),
    .rst_n      (rst_n),
    .new_packet (drv_new_packet),
    .STUFF_COUNT(stuff_count),
    .BOTH       (both),
    .data       (tx_bit),
    .w_pulse    (tx_pulse && stuff_en),
    .inhibit    (stuff_off_wr ? stuff_off_val : stuff_off),  // a write applies to a bit sent by the same instruction
    .out        (st_out),
    .stuff      (st_stuff)
);

nrzi_encoder u_encoder (
    .clk       (clk),
    .rst_n     (rst_n),
    .new_packet(drv_new_packet),
    .w_pulse   (tx_pulse),
    .data      (tx_line_bit),
    .enc       (enc_line)
);

// tx_line_bit is only valid during tx_pulse. NRZI holds its level in the encoder;
// plain NRZ holds it here. Idles at 1 (recessive in CAN)
reg nrz_line;
always @(posedge clk) begin
    if (!rst_n || drv_new_packet)
        nrz_line <= 1'b1;
    else if (tx_pulse)
        nrz_line <= tx_line_bit;
end

line_driver u_driver (
    .clk       (clk),
    .rst_n     (rst_n),
    .low_speed (low_speed),
    .bit_period(bit_period),
    .single_ended(single_ended),
    .line      (nrzi_en ? enc_line : nrz_line),
    .w_pulse   (tx_pulse || eop_req),
    .sending   (tx_pulse),
    .send_eop  (eop_req),
    .dp        (drv_level),
    .dm        (drv_dm),
    .oe        (line_oe),
    .new_packet(drv_new_packet)
);

// Compare what we send with the bus
bit_monitor u_monitor (
    .clk       (clk),
    .rst_n     (rst_n),
    .enable    (helper_en && single_ended),
    .compare_at(compare_at),
    .w_pulse   (tx_pulse),
    .start     (tx_pulse && !line_oe),
    .tx_level  (drv_level),
    .rx_level  (dp),
    .mismatch  (tx_mismatch)
);
// After a mismatch, stay recessive for the rest of the frame (CAN 2.0 B, arbitration)
assign drv_dp = (drv_level || tx_mismatch) && !ack;
assign drv_oe = line_oe || ack;
assign can_sending = helper_en && single_ended && line_oe && !tx_mismatch;

// A stuffed bit takes the slot of the SM's stalled write, which retries every tick,
// so hold the stall for a whole bit_period before the SM's bit can go out
always @(posedge clk) begin
    if (!rst_n || !enable)
        stuff_timer <= 16'd0;
    else if (tx_pulse && in_stuff)
        stuff_timer <= bit_period - 16'd1;
    else if (stuff_timer != 16'd0)
        stuff_timer <= stuff_timer - 16'd1;
end

// ---- Receive ----
wire rcv_line, rcv_sample, rcv_end, rcv_active, dec_bit, us_out, us_valid, us_error, us_stuff_next;
wire [2:0] dm_pin = dp_pin + 3'd1;
// Decoder and un-stuffer start fresh after an EOP, and also whenever we aren't listening,
// so a packet cut off by the SM can't leave a stale line level behind
wire rx_reset = rcv_end || !(helper_en && listen);

assign dp = single_ended ? pins_in[dm_pin] : pins_in[dp_pin];
assign dm = single_ended ? !dp             : pins_in[dm_pin];

line_receiver u_receiver (
    .clk       (clk),
    .rst_n     (rst_n),
    .low_speed (low_speed),
    .bit_period(bit_period),
    .dp        (dp),
    .dm        (dm),
    .k_edges_only(single_ended),
    .sample_at (sample_at),
    .enable    (helper_en && listen),
    .line      (rcv_line),
    .sample    (rcv_sample),
    .end_packet(rcv_end),
    .active    (rcv_active)
);

// Bus idle: rx recessive for 9 bit times. The earliest start of frame comes after 10
// (CAN 2.0 B 3.2.5). Runs even when not listening
reg [19:0] counter_idle;
wire [19:0] idle_limit = 20'd9 * {4'd0, bit_period};
always @(posedge clk) begin
    if (!rst_n || !dp)
        counter_idle <= 20'd0;
    else if (counter_idle < idle_limit)  // hold at the limit, so bus_idle stays high
        counter_idle <= counter_idle + 20'd1;
end
wire bus_idle = helper_en && single_ended && (counter_idle >= idle_limit);

nrzi_decoder u_decoder (
    .clk       (clk),
    .rst_n     (rst_n),
    .end_packet(rx_reset),
    .w_pulse   (rcv_sample),
    .data      (rcv_line),
    .dec       (dec_bit)
);

wire rx_line_bit = nrzi_en ? dec_bit : rcv_line;

bit_unstuffer u_unstuffer (
    .clk        (clk),
    .rst_n      (rst_n),
    .end_packet (rx_reset),
    .STUFF_COUNT(stuff_count),
    .BOTH       (both),
    .data       (rx_line_bit),
    .w_pulse    (rcv_sample && stuff_en),
    .out        (us_out),
    .valid      (us_valid),
    .error      (us_error),
    .stuff_next (us_stuff_next)
);

// ACK a frame that ends with a good CRC and no stuffing error, unless this chip sent it
ack_driver u_ack (
    .clk       (clk),
    .rst_n     (rst_n),
    .enable    (helper_en && single_ended && ack_en),
    .bit_period(bit_period),
    .sample_at (sample_at),
    .sample    (rcv_sample),
    .frame_end (listen && listen_wr && !listen_val),
    .frame_ok  ((crc == 32'd0) && !rx_error && !other_sending),
    .stuff_next(us_stuff_next),
    .ack       (ack)
);

wire rx_valid = stuff_en ? us_valid : rcv_sample;
wire rx_out = stuff_en ? us_out : rx_line_bit;

// Mailbox: one received bit waits here until the SM reads pin 8
always @(posedge clk) begin
    if (!rst_n || !enable) begin
        crc_en <= 1'b0;
        listen <= 1'b0;
        stuff_off <= 1'b0;
        rx_bit <= 1'b0;
        rx_ready <= 1'b0;
        eop_seen <= 1'b0;
        rx_error <= 1'b0;
    end else begin
        if (crc_en_wr)
            crc_en <= crc_en_val;
        if (listen_wr)
            listen <= listen_val;
        if (stuff_off_wr)
            stuff_off <= stuff_off_val;

        if (listen_wr && listen_val) begin
            // starting to listen: forget the last packet
            rx_ready <= 1'b0;
            eop_seen <= 1'b0;
            rx_error <= 1'b0;
        end else begin
            if (rcv_end)
                eop_seen <= 1'b1;
            if (us_error)
                rx_error <= 1'b1;
            if (rx_valid) begin
                rx_bit <= rx_out;
                rx_ready <= 1'b1;  // a new bit wins over a same-clock read
            end else if (rx_consume) begin
                rx_ready <= 1'b0;
            end
        end
    end
end

// ---- CRC: fed by received bits while listening, otherwise by sent data bits ----
crc_engine u_crc (
    .clk    (clk),
    .rst_n  (rst_n),
    .width  (crc_width),
    .poly   (crc_poly),
    .init   (crc_load_val),
    .clear  (crc_load),
    .data   (listen ? rx_out : tx_bit),
    .w_pulse(listen ? rx_valid : (tx_pulse && !in_stuff)),
    .enable (crc_en),
    .crc    (crc)
);

// Pin 8: received bit, 9: bit ready or packet over, 10: packet over (EOP),
// (single-ended: bus idle), 11: packet in progress, 12: stuffing error in this packet,
// 13: a sent bit didn't match the bus (arbitration lost, or a bit error)
assign rd_pins = {tx_mismatch, rx_error, rcv_active, single_ended ? bus_idle : eop_seen, rx_ready || eop_seen, rx_bit};

endmodule
