`default_nettype none

// FIFO links: two fixed pairs, so a man in the middle can forward both ways
// without the host. Each needs one 32-bit bus; any-to-any links didn't route.
//   link[0]: SM1's RX FIFO feeds SM2's TX FIFO
//   link[1]: SM3's RX FIFO feeds SM0's TX FIFO
// A word moves when the source isn't empty and the destination has room, one
// word per clock. While linked, host writes to that TX FIFO and host reads
// from that RX FIFO are blocked here; host_regs flags them in FDEBUG.
module fifo_link (
    input  wire [1:0]   link,

    // RX FIFOs (sources), SM0 in the lowest bits
    input  wire [127:0] rx_dout,
    input  wire [3:0]   rx_empty,
    input  wire [3:0]   host_rx_pop,
    output wire [3:0]   rx_pop,
    output wire [3:0]   src_linked,  // a TX FIFO reads this RX FIFO

    // TX FIFOs (destinations)
    input  wire [3:0]   tx_full,
    input  wire [3:0]   host_tx_push,
    input  wire [127:0] host_tx_din,
    output wire [3:0]   tx_push,
    output wire [127:0] tx_din
);

  wire move_1to2 = link[0] && !rx_empty[1] && !tx_full[2];
  wire move_3to0 = link[1] && !rx_empty[3] && !tx_full[0];

  assign src_linked = {link[1], 1'b0, link[0], 1'b0};

  assign rx_pop = {link[1] ? move_3to0 : host_rx_pop[3],
                   host_rx_pop[2],
                   link[0] ? move_1to2 : host_rx_pop[1],
                   host_rx_pop[0]};

  assign tx_push = {host_tx_push[3],
                    link[0] ? move_1to2 : host_tx_push[2],
                    host_tx_push[1],
                    link[1] ? move_3to0 : host_tx_push[0]};

  assign tx_din = {host_tx_din[127:96],
                   link[0] ? rx_dout[63:32] : host_tx_din[95:64],
                   host_tx_din[63:32],
                   link[1] ? rx_dout[127:96] : host_tx_din[31:0]};

  // SM0's and SM2's RX FIFOs, and SM1's and SM3's TX FIFOs, aren't in a pair
  wire _unused = &{1'b0, rx_dout[31:0], rx_dout[95:64], rx_empty[2], rx_empty[0],
                   tx_full[3], tx_full[1], 1'b0};

endmodule
