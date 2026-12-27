/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// PIO instruction memory: 32 x 16-bit. SM0 and SM1 have one each; SM2 and SM3 share one,
// as all four SMs share one on the RP2040 (see 3.2 Programmer's Model). One write port and
// READ_PORTS combinational read ports, one per SM, so each fetches the instruction at its
// pc every cycle. A second port costs only a read mux (~1.2k GE); a second memory ~5.1k.
module instr_mem #(
    // Hex image loaded in simulation only (scripts/assemble.py output). "" = zeroed.
    /* verilator lint_off UNUSEDPARAM */
    parameter INIT_FILE = "",
    /* verilator lint_on UNUSEDPARAM */
    parameter READ_PORTS = 1
) (
    input  wire        clk,

    // Write port (future program loader)
    input  wire        we,
    input  wire [4:0]  waddr,
    input  wire [15:0] wdata,

    // Read ports, packed: port r is raddr[5r +: 5] -> rdata[16r +: 16]
    input  wire [5*READ_PORTS-1:0]  raddr,
    output wire [16*READ_PORTS-1:0] rdata
);

  // Storage. Declared now because the SIM preload below needs it.
  // No SRAM macro on Tiny Tapeout, so this becomes 512 flops.
  reg [15:0] mem [0:31];

  always @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
  end

  genvar r;
  generate
    for (r = 0; r < READ_PORTS; r = r + 1) begin : g_read
      assign rdata[16*r +: 16] = mem[raddr[5*r +: 5]];
    end
  endgenerate

`ifdef SIM
  // Simulation-only preload, since there is no loader yet.
  // Zero first so unprogrammed words read 0 rather than X, then overlay the file.
  integer i;
  initial begin
    for (i = 0; i < 32; i = i + 1) mem[i] = 16'h0000;
    if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
  end
`endif

endmodule
