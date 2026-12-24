`default_nettype none

// FIFO links: each SM's TX FIFO is fed by the host or by any SM's RX FIFO.
// LINK holds 3 bits per TX FIFO: [2] linked, [1:0] the source SM.
// Several TX FIFOs may pick one source: a word moves only when all of them
// have room, and every one gets it. One word per clock, per source.
// While linked, host writes to that TX FIFO and host reads from that RX FIFO
// are blocked here; host_regs flags them in FDEBUG.
module fifo_link (
    input  wire [11:0]  link,

    // RX FIFOs (sources), SM0 in the lowest bits
    input  wire [127:0] rx_dout,
    input  wire [3:0]   rx_empty,
    input  wire [3:0]   host_rx_pop,
    output reg  [3:0]   rx_pop,
    output reg  [3:0]   src_linked,  // some TX FIFO reads this RX FIFO

    // TX FIFOs (destinations)
    input  wire [3:0]   tx_full,
    input  wire [3:0]   host_tx_push,
    input  wire [127:0] host_tx_din,
    output reg  [3:0]   tx_push,
    output reg  [127:0] tx_din
);

  reg [3:0] dst_full_for;  // a destination of this source has no room
  reg [3:0] move;
  reg [1:0] src;
  integer d, s;

  always @(*) begin
    src_linked = 4'd0;
    dst_full_for = 4'd0;
    for (d = 0; d < 4; d = d + 1) begin
      src = link[3*d +: 2];
      if (link[3*d + 2]) begin
        src_linked[src] = 1'b1;
        if (tx_full[d]) dst_full_for[src] = 1'b1;
      end
    end

    for (s = 0; s < 4; s = s + 1) begin
      move[s] = src_linked[s] && !rx_empty[s] && !dst_full_for[s];
      rx_pop[s] = src_linked[s] ? move[s] : host_rx_pop[s];
    end

    for (d = 0; d < 4; d = d + 1) begin
      src = link[3*d +: 2];
      tx_push[d] = link[3*d + 2] ? move[src] : host_tx_push[d];
      tx_din[32*d +: 32] = link[3*d + 2] ? rx_dout[32*src +: 32] : host_tx_din[32*d +: 32];
    end
  end

endmodule
