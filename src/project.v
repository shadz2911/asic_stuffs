/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_shadz2911_pio #(
    // Simulation-only instruction memory image (scripts/assemble.py output), set by the testbench
    parameter PROGRAM_HEX = ""
) (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // Four state machines, each with its own instruction memory and TX/RX FIFOs.
  // SM0 and SM1 have the protocol helpers; SM2 and SM3 are plain.

  // ---- Instruction fetch ----
  wire [4:0]  sm0_instr_addr, sm1_instr_addr, sm2_instr_addr, sm3_instr_addr;
  wire [15:0] sm0_instr_data, sm1_instr_data, sm2_instr_data, sm3_instr_data;

  // ---- FIFOs: smN_tx = system -> SM, smN_rx = SM -> system ----
  wire        sm0_tx_pop, sm0_tx_empty, sm0_tx_full, sm0_rx_push, sm0_rx_empty, sm0_rx_full;
  wire [31:0] sm0_tx_dout, sm0_rx_din, sm0_rx_dout;
  wire [2:0]  sm0_tx_level, sm0_rx_level;
  wire        sm1_tx_pop, sm1_tx_empty, sm1_tx_full, sm1_rx_push, sm1_rx_empty, sm1_rx_full;
  wire [31:0] sm1_tx_dout, sm1_rx_din, sm1_rx_dout;
  wire [2:0]  sm1_tx_level, sm1_rx_level;
  wire        sm2_tx_pop, sm2_tx_empty, sm2_tx_full, sm2_rx_push, sm2_rx_empty, sm2_rx_full;
  wire [31:0] sm2_tx_dout, sm2_rx_din, sm2_rx_dout;
  wire [1:0]  sm2_tx_level, sm2_rx_level;   // SM2/SM3 FIFOs are 2 deep (area)
  wire        sm3_tx_pop, sm3_tx_empty, sm3_tx_full, sm3_rx_push, sm3_rx_empty, sm3_rx_full;
  wire [31:0] sm3_tx_dout, sm3_rx_din, sm3_rx_dout;
  wire [1:0]  sm3_tx_level, sm3_rx_level;

  // ---- Pins ----
  wire [7:0] pins_in;  // uio_in after the synchroniser; PIO pin N = uio[N]
  wire [7:0] sm0_pins_out, sm0_pins_oe, sm1_pins_out, sm1_pins_oe;
  wire [7:0] sm2_pins_out, sm2_pins_oe, sm3_pins_out, sm3_pins_oe;
  wire [7:0] pio_pins_oe;  // combined PIO enables, before the per-pin inversion
  wire [7:0] oe_invert;

  // ---- IRQ flags ----
  wire [2:0] sm0_addr_irq, sm1_addr_irq, sm2_addr_irq, sm3_addr_irq;
  wire       sm0_we_irq, sm1_we_irq, sm2_we_irq, sm3_we_irq;
  wire       sm0_wdata_irq, sm1_wdata_irq, sm2_wdata_irq, sm3_wdata_irq;
  wire       sm0_rdata_irq, sm1_rdata_irq, sm2_rdata_irq, sm3_rdata_irq;
  wire [7:0] host_clear_irq;
  wire [7:0] host_flags_irq;

  // ---- Tester: FDEBUG events, timestamp, trigger pin ----
  wire        sm0_tx_stall, sm1_tx_stall, sm2_tx_stall, sm3_tx_stall;
  wire        sm0_rx_stall, sm1_rx_stall, sm2_rx_stall, sm3_rx_stall;
  wire [31:0] timestamp;
  wire        trigger_out;

  // ---- FIFO links: fifo_link sits between the host and the FIFOs ----
  wire [1:0]   link;
  wire [3:0]   src_linked, link_tx_push, link_rx_pop;
  wire [127:0] link_tx_din;

  // ---- Seeded random: one generator per SM ----
  wire [3:0]   rand_seed_wr;
  wire [31:0]  rand_seed;
  wire [31:0]  sm0_rand_state, sm1_rand_state, sm2_rand_state, sm3_rand_state;

  // ---- Host interface: host_spi -> host_regs ----
  wire        host_req, host_wr;
  wire [6:0]  host_addr;
  wire [31:0] host_data, host_rdata;
  wire        host_miso;

  // ---- Host interface: host_regs -> rest of the chip ----
  wire        sm0_mem_we, sm1_mem_we, sm23_mem_we;
  wire [4:0]  mem_waddr;
  wire [15:0] mem_wdata;
  wire        host_sm0_tx_push;
  wire [31:0] host_sm0_tx_din;
  wire        host_sm1_tx_push;
  wire [31:0] host_sm1_tx_din;
  wire        host_sm2_tx_push, host_sm3_tx_push;
  wire [31:0] host_sm2_tx_din, host_sm3_tx_din;
  wire        host_sm0_rx_pop, host_sm1_rx_pop, host_sm2_rx_pop, host_sm3_rx_pop;
  wire [3:0]  sm_enable;
  wire [31:0] sm0_clkdiv, sm0_execctrl, sm0_shiftctrl, sm0_pinctrl;
  wire [31:0] sm1_clkdiv, sm1_execctrl, sm1_shiftctrl, sm1_pinctrl;
  wire [4:0]  sm0_start_pc, sm1_start_pc;
  wire [7:0]  sm0_pins_init, sm1_pins_init;
  wire [7:0]  sm0_pindirs_init, sm1_pindirs_init;
  wire [15:0] sm0_instr_forced, sm1_instr_forced;
  wire        sm0_instr_exec, sm1_instr_exec;
  wire        sm0_can_sending, sm1_can_sending;
  wire [31:0] sm0_helper_ctrl, sm1_helper_ctrl, sm0_crc_poly, sm1_crc_poly;
  wire [5:0]  sm0_crc_width, sm1_crc_width;
  wire [31:0] sm2_clkdiv, sm2_execctrl, sm2_shiftctrl, sm2_pinctrl;
  wire [31:0] sm3_clkdiv, sm3_execctrl, sm3_shiftctrl, sm3_pinctrl;
  wire [4:0]  sm2_start_pc, sm3_start_pc;
  wire [7:0]  sm2_pins_init, sm3_pins_init, sm2_pindirs_init, sm3_pindirs_init;
  wire [15:0] sm2_instr_forced, sm3_instr_forced;
  wire        sm2_instr_exec, sm3_instr_exec;

  sync2 #(.WIDTH(8)) sync_pin_ins (
    .clk(clk),
    .rst_n(rst_n),
    .d(uio_in),
    .q(pins_in)
  );

  host_spi u_host_spi (
      .sck  (ui_in[7]),
      .cs_n (ui_in[6]),
      .mosi (ui_in[5]),
      .clk  (clk),
      .rst_n(rst_n),
      .req  (host_req),
      .wr   (host_wr),
      .addr (host_addr),
      .data (host_data),
      .rdata(host_rdata),
      .miso (host_miso)
  );

  host_regs u_host_regs (
      .clk        (clk),
      .rst_n      (rst_n),
      .req        (host_req),
      .we         (host_wr),
      .addr       (host_addr),
      .wdata      (host_data),
      .rdata      (host_rdata),
      .clear_irq  (host_clear_irq),
      .rdata_irq  (host_flags_irq),
      .tx_stall   ({sm3_tx_stall, sm2_tx_stall, sm1_tx_stall, sm0_tx_stall}),
      .rx_stall   ({sm3_rx_stall, sm2_rx_stall, sm1_rx_stall, sm0_rx_stall}),
      .timestamp  (timestamp),
      .trigger_out(trigger_out),
      .link       (link),
      .src_linked (src_linked),
      .rand_seed_wr(rand_seed_wr),
      .rand_seed  (rand_seed),
      .rand_state ({sm3_rand_state, sm2_rand_state, sm1_rand_state, sm0_rand_state}),
      .sm0_mem_we (sm0_mem_we),
      .sm1_mem_we (sm1_mem_we),
      .sm23_mem_we(sm23_mem_we),
      .mem_waddr  (mem_waddr),
      .mem_wdata  (mem_wdata),
      .sm0_tx_push(host_sm0_tx_push),
      .sm0_tx_din (host_sm0_tx_din),
      .sm1_tx_push(host_sm1_tx_push),
      .sm1_tx_din (host_sm1_tx_din),
      .sm0_rx_dout (sm0_rx_dout),
      .sm0_rx_empty(sm0_rx_empty),
      .sm0_rx_full (sm0_rx_full),
      .sm0_tx_empty(sm0_tx_empty),
      .sm0_tx_full (sm0_tx_full),
      .sm0_rx_pop  (host_sm0_rx_pop),
      .sm1_rx_dout (sm1_rx_dout),
      .sm1_rx_empty(sm1_rx_empty),
      .sm1_rx_full (sm1_rx_full),
      .sm1_tx_empty(sm1_tx_empty),
      .sm1_tx_full (sm1_tx_full),
      .sm1_rx_pop  (host_sm1_rx_pop),
      .sm_enable  (sm_enable),
      .oe_invert  (oe_invert),
      .sm0_clkdiv   (sm0_clkdiv),
      .sm0_execctrl (sm0_execctrl),
      .sm0_shiftctrl(sm0_shiftctrl),
      .sm0_pinctrl  (sm0_pinctrl),
      .sm0_start_pc (sm0_start_pc),
      .sm0_pins_init(sm0_pins_init),
      .sm0_pindirs_init(sm0_pindirs_init),
      .sm0_instr    (sm0_instr_forced),
      .sm0_instr_exec(sm0_instr_exec),
      .sm0_helper_ctrl(sm0_helper_ctrl),
      .sm0_crc_width(sm0_crc_width),
      .sm0_crc_poly (sm0_crc_poly),
      .sm1_clkdiv   (sm1_clkdiv),
      .sm1_execctrl (sm1_execctrl),
      .sm1_shiftctrl(sm1_shiftctrl),
      .sm1_pinctrl  (sm1_pinctrl),
      .sm1_start_pc (sm1_start_pc),
      .sm1_pins_init(sm1_pins_init),
      .sm1_pindirs_init(sm1_pindirs_init),
      .sm1_instr    (sm1_instr_forced),
      .sm1_instr_exec(sm1_instr_exec),
      .sm1_helper_ctrl(sm1_helper_ctrl),
      .sm1_crc_width(sm1_crc_width),
      .sm2_tx_push(host_sm2_tx_push),
      .sm2_tx_din (host_sm2_tx_din),
      .sm2_rx_dout (sm2_rx_dout),
      .sm2_rx_empty(sm2_rx_empty),
      .sm2_rx_full (sm2_rx_full),
      .sm2_tx_empty(sm2_tx_empty),
      .sm2_tx_full (sm2_tx_full),
      .sm2_rx_pop  (host_sm2_rx_pop),
      .sm2_clkdiv   (sm2_clkdiv),
      .sm2_execctrl (sm2_execctrl),
      .sm2_shiftctrl(sm2_shiftctrl),
      .sm2_pinctrl  (sm2_pinctrl),
      .sm2_start_pc (sm2_start_pc),
      .sm2_pins_init(sm2_pins_init),
      .sm2_pindirs_init(sm2_pindirs_init),
      .sm2_instr    (sm2_instr_forced),
      .sm2_instr_exec(sm2_instr_exec),
      .sm3_tx_push(host_sm3_tx_push),
      .sm3_tx_din (host_sm3_tx_din),
      .sm3_rx_dout (sm3_rx_dout),
      .sm3_rx_empty(sm3_rx_empty),
      .sm3_rx_full (sm3_rx_full),
      .sm3_tx_empty(sm3_tx_empty),
      .sm3_tx_full (sm3_tx_full),
      .sm3_rx_pop  (host_sm3_rx_pop),
      .sm3_clkdiv   (sm3_clkdiv),
      .sm3_execctrl (sm3_execctrl),
      .sm3_shiftctrl(sm3_shiftctrl),
      .sm3_pinctrl  (sm3_pinctrl),
      .sm3_start_pc (sm3_start_pc),
      .sm3_pins_init(sm3_pins_init),
      .sm3_pindirs_init(sm3_pindirs_init),
      .sm3_instr    (sm3_instr_forced),
      .sm3_instr_exec(sm3_instr_exec),
      .sm1_crc_poly (sm1_crc_poly)
  );

  instr_mem #(
      .INIT_FILE(PROGRAM_HEX)
  ) u_sm0_instr_mem (
      .clk  (clk),
      .we   (sm0_mem_we),
      .waddr(mem_waddr),
      .wdata(mem_wdata),
      .raddr(sm0_instr_addr),
      .rdata(sm0_instr_data)
  );

  instr_mem #(
      .INIT_FILE(PROGRAM_HEX)
  ) u_sm1_instr_mem (
      .clk  (clk),
      .we   (sm1_mem_we),
      .waddr(mem_waddr),
      .wdata(mem_wdata),
      .raddr(sm1_instr_addr),
      .rdata(sm1_instr_data)
  );

  // ---------------- SM0: UART TX ----------------
  fifo #(.WIDTH(32), .DEPTH(4)) u_sm0_tx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (link_tx_push[0]),
      .din  (link_tx_din[31:0]),
      .pop  (sm0_tx_pop),
      .dout (sm0_tx_dout),
      .empty(sm0_tx_empty),
      .full (sm0_tx_full),
      .level(sm0_tx_level)
  );

  fifo #(.WIDTH(32), .DEPTH(4)) u_sm0_rx_fifo (  // unused by uart_tx
      .clk(clk), .rst_n(rst_n),
      .push (sm0_rx_push),
      .din  (sm0_rx_din),
      .pop  (link_rx_pop[0]),
      .dout (sm0_rx_dout),
      .empty(sm0_rx_empty),
      .full (sm0_rx_full),
      .level(sm0_rx_level)
  );

  pio_sm u_sm0 (
      .clk       (clk),
      .rst_n     (rst_n),
      .enable    (sm_enable[0]),        // TODO: host-controlled enable (not decided)
      .sm_num    (2'd0),
      .clkdiv    (sm0_clkdiv),
      .execctrl  (sm0_execctrl),
      .shiftctrl (sm0_shiftctrl),
      .pinctrl   (sm0_pinctrl),
      .start_pc  (sm0_start_pc),
      .pins_init (sm0_pins_init),
      .pindirs_init(sm0_pindirs_init),
      .helper_ctrl(sm0_helper_ctrl),
      .crc_width (sm0_crc_width),
      .crc_poly  (sm0_crc_poly),
      .can_sending  (sm0_can_sending),
      .other_sending(sm1_can_sending),
      .instr_addr(sm0_instr_addr),
      .instr_mem (sm0_instr_data),
      .instr_forced(sm0_instr_forced),
      .instr_exec(sm0_instr_exec),
      .tx_pop        (sm0_tx_pop),
      .tx_dout       (sm0_tx_dout),
      .tx_empty      (sm0_tx_empty),
      .tx_fifo_level (sm0_tx_level),
      .rx_push       (sm0_rx_push),
      .rx_din        (sm0_rx_din),
      .rx_full       (sm0_rx_full),
      .rx_fifo_level (sm0_rx_level),
      .tx_stall      (sm0_tx_stall),
      .rx_stall      (sm0_rx_stall),
      .timestamp     (timestamp),
      .rand_seed_wr  (rand_seed_wr[0]),
      .rand_seed     (rand_seed),
      .rand_state    (sm0_rand_state),
      .pins_in   (pins_in),
      .pins_out  (sm0_pins_out),
      .pins_oe   (sm0_pins_oe),
      .addr_irq  (sm0_addr_irq),
      .we_irq    (sm0_we_irq),
      .wdata_irq (sm0_wdata_irq),
      .rdata_irq (sm0_rdata_irq)
  );

  // ---------------- SM1: UART RX ----------------
  fifo #(.WIDTH(32), .DEPTH(4)) u_sm1_tx_fifo (  // unused by uart_rx_mini
      .clk(clk), .rst_n(rst_n),
      .push (link_tx_push[1]),
      .din  (link_tx_din[63:32]),
      .pop  (sm1_tx_pop),
      .dout (sm1_tx_dout),
      .empty(sm1_tx_empty),
      .full (sm1_tx_full),
      .level(sm1_tx_level)
  );

  fifo #(.WIDTH(32), .DEPTH(4)) u_sm1_rx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (sm1_rx_push),
      .din  (sm1_rx_din),
      .pop  (link_rx_pop[1]),
      .dout (sm1_rx_dout),
      .empty(sm1_rx_empty),
      .full (sm1_rx_full),
      .level(sm1_rx_level)
  );

  pio_sm u_sm1 (
      .clk       (clk),
      .rst_n     (rst_n),
      .enable    (sm_enable[1]),        // TODO: host-controlled enable (not decided)
      .sm_num    (2'd1),
      .clkdiv    (sm1_clkdiv),
      .execctrl  (sm1_execctrl),
      .shiftctrl (sm1_shiftctrl),
      .pinctrl   (sm1_pinctrl),
      .start_pc  (sm1_start_pc),
      .pins_init (sm1_pins_init),
      .pindirs_init(sm1_pindirs_init),
      .helper_ctrl(sm1_helper_ctrl),
      .crc_width (sm1_crc_width),
      .crc_poly  (sm1_crc_poly),
      .can_sending  (sm1_can_sending),
      .other_sending(sm0_can_sending),
      .instr_addr(sm1_instr_addr),
      .instr_mem (sm1_instr_data),
      .instr_forced(sm1_instr_forced),
      .instr_exec(sm1_instr_exec),
      .tx_pop        (sm1_tx_pop),
      .tx_dout       (sm1_tx_dout),
      .tx_empty      (sm1_tx_empty),
      .tx_fifo_level (sm1_tx_level),
      .rx_push       (sm1_rx_push),
      .rx_din        (sm1_rx_din),
      .rx_full       (sm1_rx_full),
      .rx_fifo_level (sm1_rx_level),
      .tx_stall      (sm1_tx_stall),
      .rx_stall      (sm1_rx_stall),
      .timestamp     (timestamp),
      .rand_seed_wr  (rand_seed_wr[1]),
      .rand_seed     (rand_seed),
      .rand_state    (sm1_rand_state),
      .pins_in   (pins_in),
      .pins_out  (sm1_pins_out),
      .pins_oe   (sm1_pins_oe),
      .addr_irq  (sm1_addr_irq),
      .we_irq    (sm1_we_irq),
      .wdata_irq (sm1_wdata_irq),
      .rdata_irq (sm1_rdata_irq)
  );


  // ---------------- SM2: plain, no helpers ----------------
  // SM2 and SM3 share one memory with a read port each, like the RP2040 (3.2). Their
  // programs must fit in 32 words together; JMP targets are absolute, so either can
  // jump into the other's code.
  instr_mem #(
      .INIT_FILE (PROGRAM_HEX),
      .READ_PORTS(2)
  ) u_sm23_instr_mem (
      .clk  (clk),
      .we   (sm23_mem_we),
      .waddr(mem_waddr),
      .wdata(mem_wdata),
      .raddr({sm3_instr_addr, sm2_instr_addr}),
      .rdata({sm3_instr_data, sm2_instr_data})
  );

  // 2 deep, not 4 like SM0/SM1 (and the RP2040): saves ~2.6k GE over the four FIFOs
  fifo #(.WIDTH(32), .DEPTH(2)) u_sm2_tx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (link_tx_push[2]),
      .din  (link_tx_din[95:64]),
      .pop  (sm2_tx_pop),
      .dout (sm2_tx_dout),
      .empty(sm2_tx_empty),
      .full (sm2_tx_full),
      .level(sm2_tx_level)
  );

  fifo #(.WIDTH(32), .DEPTH(2)) u_sm2_rx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (sm2_rx_push),
      .din  (sm2_rx_din),
      .pop  (link_rx_pop[2]),
      .dout (sm2_rx_dout),
      .empty(sm2_rx_empty),
      .full (sm2_rx_full),
      .level(sm2_rx_level)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  pio_sm #(.HAS_HELPERS(0)) u_sm2 (
      .clk       (clk),
      .rst_n     (rst_n),
      .enable    (sm_enable[2]),
      .sm_num    (2'd2),
      .clkdiv    (sm2_clkdiv),
      .execctrl  (sm2_execctrl),
      .shiftctrl (sm2_shiftctrl),
      .pinctrl   (sm2_pinctrl),
      .start_pc  (sm2_start_pc),
      .pins_init (sm2_pins_init),
      .pindirs_init(sm2_pindirs_init),
      .helper_ctrl(32'd0),
      .crc_width (6'd0),
      .crc_poly  (32'd0),
      .can_sending  (),
      .other_sending(1'b0),
      .instr_addr(sm2_instr_addr),
      .instr_mem (sm2_instr_data),
      .instr_forced(sm2_instr_forced),
      .instr_exec(sm2_instr_exec),
      .tx_pop        (sm2_tx_pop),
      .tx_dout       (sm2_tx_dout),
      .tx_empty      (sm2_tx_empty),
      .tx_fifo_level ({1'b0, sm2_tx_level}),
      .rx_push       (sm2_rx_push),
      .rx_din        (sm2_rx_din),
      .rx_full       (sm2_rx_full),
      .rx_fifo_level ({1'b0, sm2_rx_level}),
      .tx_stall      (sm2_tx_stall),
      .rx_stall      (sm2_rx_stall),
      .timestamp     (timestamp),
      .rand_seed_wr  (rand_seed_wr[2]),
      .rand_seed     (rand_seed),
      .rand_state    (sm2_rand_state),
      .pins_in   (pins_in),
      .pins_out  (sm2_pins_out),
      .pins_oe   (sm2_pins_oe),
      .addr_irq  (sm2_addr_irq),
      .we_irq    (sm2_we_irq),
      .wdata_irq (sm2_wdata_irq),
      .rdata_irq (sm2_rdata_irq)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---------------- SM3: plain, no helpers (memory shared with SM2, above) ----------------
  fifo #(.WIDTH(32), .DEPTH(2)) u_sm3_tx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (link_tx_push[3]),
      .din  (link_tx_din[127:96]),
      .pop  (sm3_tx_pop),
      .dout (sm3_tx_dout),
      .empty(sm3_tx_empty),
      .full (sm3_tx_full),
      .level(sm3_tx_level)
  );

  fifo #(.WIDTH(32), .DEPTH(2)) u_sm3_rx_fifo (
      .clk(clk), .rst_n(rst_n),
      .push (sm3_rx_push),
      .din  (sm3_rx_din),
      .pop  (link_rx_pop[3]),
      .dout (sm3_rx_dout),
      .empty(sm3_rx_empty),
      .full (sm3_rx_full),
      .level(sm3_rx_level)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  pio_sm #(.HAS_HELPERS(0)) u_sm3 (
      .clk       (clk),
      .rst_n     (rst_n),
      .enable    (sm_enable[3]),
      .sm_num    (2'd3),
      .clkdiv    (sm3_clkdiv),
      .execctrl  (sm3_execctrl),
      .shiftctrl (sm3_shiftctrl),
      .pinctrl   (sm3_pinctrl),
      .start_pc  (sm3_start_pc),
      .pins_init (sm3_pins_init),
      .pindirs_init(sm3_pindirs_init),
      .helper_ctrl(32'd0),
      .crc_width (6'd0),
      .crc_poly  (32'd0),
      .can_sending  (),
      .other_sending(1'b0),
      .instr_addr(sm3_instr_addr),
      .instr_mem (sm3_instr_data),
      .instr_forced(sm3_instr_forced),
      .instr_exec(sm3_instr_exec),
      .tx_pop        (sm3_tx_pop),
      .tx_dout       (sm3_tx_dout),
      .tx_empty      (sm3_tx_empty),
      .tx_fifo_level ({1'b0, sm3_tx_level}),
      .rx_push       (sm3_rx_push),
      .rx_din        (sm3_rx_din),
      .rx_full       (sm3_rx_full),
      .rx_fifo_level ({1'b0, sm3_rx_level}),
      .tx_stall      (sm3_tx_stall),
      .rx_stall      (sm3_rx_stall),
      .timestamp     (timestamp),
      .rand_seed_wr  (rand_seed_wr[3]),
      .rand_seed     (rand_seed),
      .rand_state    (sm3_rand_state),
      .pins_in   (pins_in),
      .pins_out  (sm3_pins_out),
      .pins_oe   (sm3_pins_oe),
      .addr_irq  (sm3_addr_irq),
      .we_irq    (sm3_we_irq),
      .wdata_irq (sm3_wdata_irq),
      .rdata_irq (sm3_rdata_irq)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---------------- FIFO links ----------------
  fifo_link u_fifo_link (
      .link        (link),
      .rx_dout     ({sm3_rx_dout, sm2_rx_dout, sm1_rx_dout, sm0_rx_dout}),
      .rx_empty    ({sm3_rx_empty, sm2_rx_empty, sm1_rx_empty, sm0_rx_empty}),
      .host_rx_pop ({host_sm3_rx_pop, host_sm2_rx_pop, host_sm1_rx_pop, host_sm0_rx_pop}),
      .rx_pop      (link_rx_pop),
      .src_linked  (src_linked),
      .tx_full     ({sm3_tx_full, sm2_tx_full, sm1_tx_full, sm0_tx_full}),
      .host_tx_push({host_sm3_tx_push, host_sm2_tx_push, host_sm1_tx_push, host_sm0_tx_push}),
      .host_tx_din ({host_sm3_tx_din, host_sm2_tx_din, host_sm1_tx_din, host_sm0_tx_din}),
      .tx_push     (link_tx_push),
      .tx_din      (link_tx_din)
  );

  // ---------------- IRQ flags, shared by all SMs ----------------
  irq_flags #(.NUM_SMS(4)) u_irq_flags (
      .clk  (clk),
      .rst_n(rst_n),
      .addr ({sm3_addr_irq, sm2_addr_irq, sm1_addr_irq, sm0_addr_irq}),
      .we   ({sm3_we_irq, sm2_we_irq, sm1_we_irq, sm0_we_irq}),
      .wdata({sm3_wdata_irq, sm2_wdata_irq, sm1_wdata_irq, sm0_wdata_irq}),
      .host_clear(host_clear_irq),
      .flags_out (host_flags_irq),
      .rdata({sm3_rdata_irq, sm2_rdata_irq, sm1_rdata_irq, sm0_rdata_irq})
  );

  // The highest-numbered SM driving a pin wins
  pin_mux #(.NUM_SMS(4)) uio_mux (
    .sm_pins_out({sm3_pins_out, sm2_pins_out, sm1_pins_out, sm0_pins_out}),
    .sm_pins_oe({sm3_pins_oe, sm2_pins_oe, sm1_pins_oe, sm0_pins_oe}),
    .pins_out(uio_out),
    .pins_oe(pio_pins_oe)
  );

  // Open-drain buses (I2C) invert OE per pin, so pindir 1 = released and 0 = pulled low
  assign uio_oe = pio_pins_oe ^ oe_invert;

  // ---- Outputs ----
  assign uo_out  = {host_miso, 6'b000000, trigger_out};  // uo_out[7] = host MISO, uo_out[0] = trigger

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, ui_in[4:0],
                   sm0_tx_level, sm0_rx_level, sm1_tx_level, sm1_rx_level,
                   sm2_tx_level, sm2_rx_level, sm3_tx_level, sm3_rx_level, 1'b0};

endmodule
