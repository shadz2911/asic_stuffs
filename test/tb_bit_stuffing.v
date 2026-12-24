`default_nettype none
`timescale 1ns / 1ps

/* Module-level testbench for the bit stuffer and un-stuffer. Both are instantiated
   side by side with their own inputs, so the cocotb tests can drive either one on
   its own, or pass the stuffer's output into the un-stuffer for a round trip.
*/
module tb_bit_stuffing ();

  initial begin
    $dumpfile("tb_bit_stuffing.fst");
    $dumpvars(0, tb_bit_stuffing);
    #1;
  end

  reg clk;
  reg rst_n;
  reg [2:0] stuff_count;
  reg both;

  // Stuffer side (st_pulse = one bit slot, as pio_sm would generate it)
  reg  st_new_packet, st_data, st_pulse;
  wire st_out, st_stuff;

  // Un-stuffer side
  reg  un_end_packet, un_data, un_pulse;
  wire un_out, un_valid, un_error;

  bit_stuffer u_stuffer (
      .clk        (clk),
      .rst_n      (rst_n),
      .new_packet (st_new_packet),
      .STUFF_COUNT(stuff_count),
      .BOTH       (both),
      .data       (st_data),
      .w_pulse    (st_pulse),
      .inhibit    (1'b0),
      .out        (st_out),
      .stuff      (st_stuff)
  );

  bit_unstuffer u_unstuffer (
      .clk        (clk),
      .rst_n      (rst_n),
      .end_packet (un_end_packet),
      .STUFF_COUNT(stuff_count),
      .BOTH       (both),
      .data       (un_data),
      .w_pulse    (un_pulse),
      .out        (un_out),
      .valid      (un_valid),
      .error      (un_error)
  );

endmodule
