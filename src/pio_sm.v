/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// One PIO state machine (RP2040 datasheet chapter 3: 3.4 Instruction Set,
// 3.5 Functional Details).
//
// EXECUTION RULE (every behaviour below hangs off this):
//   On each clock-divider tick:
//     - if delay_cnt > 0, decrement it and do nothing else;
//     - otherwise execute the instruction at pc.
//   A STALLED instruction (e.g. PULL on an empty TX FIFO, WAIT not yet
//   satisfied) changes NO state and does NOT start its delay; it simply
//   re-executes on the next tick.
//   A COMPLETED instruction loads delay_cnt from instruction bits [12:8]
//   (minus the bits used by side-set, see sideset_count) and updates pc,
//   wrapping wrap_top -> wrap_bottom unless a JMP was taken.
//
// Clocking: everything runs on clk. The divided rate is NOT a clock - it is a
// one-cycle enable pulse (clkdiv_tick) used as a clock enable.
module pio_sm #(
    parameter HAS_HELPERS = 1  // 0: no helper_chain, and pins 8-13 read as 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,       // state machine enabled (CTRL.SM_ENABLE)

    // Runtime configuration, same bit layout as the RP2040's SMx_* registers
    // (datasheet 3.7 List of Registers) so SDK-style config values copy straight over.
    // Change only while the SM is disabled.
    input  wire [31:0] clkdiv,       // SMx_CLKDIV
    input  wire [31:0] execctrl,     // SMx_EXECCTRL
    input  wire [31:0] shiftctrl,    // SMx_SHIFTCTRL
    input  wire [31:0] pinctrl,      // SMx_PINCTRL
    input  wire [1:0]  sm_num,
    // Not an RP2040 register: there the SDK forces a JMP to the program's offset
    // through SMx_INSTR. Here pc simply resets to this value.
    input  wire [4:0]  start_pc,
    // Pin levels while disabled, so a line idles correctly before the SM runs.
    // The RP2040 SDK does this with pio_sm_set_pins() before enabling.
    input  wire [7:0]  pins_init,
    input  wire [7:0]  pindirs_init,  // pin directions while disabled (1 = output)

    // Protocol helpers (helper_chain.v): HELPERCTRL and the CRC registers
    input  wire [31:0] helper_ctrl,
    input  wire [5:0]  crc_width,
    input  wire [31:0] crc_poly,
    // CAN: lets the receiving SM see that this chip is the sender
    output wire        can_sending,
    input  wire        other_sending,

    // Instruction fetch
    output wire [4:0]  instr_addr,   // = pc
    input  wire [15:0] instr_mem,
    // Forced instruction from the host (SMx_INSTR): instr_exec is a one-cycle strobe
    input  wire [15:0] instr_forced,
    input  wire        instr_exec,

    // TX FIFO read side (system -> state machine)
    output wire        tx_pop,
    input  wire [31:0] tx_dout,
    input  wire        tx_empty,
    input  wire [2:0]  tx_fifo_level,

    // RX FIFO write side (state machine -> system)
    output wire        rx_push,
    output wire [31:0] rx_din,
    input  wire        rx_full,
    input  wire [2:0]  rx_fifo_level,

    // FDEBUG events (RP2040 3.7): one-cycle pulses
    output wire        tx_stall,     // stalled on an empty TX FIFO
    output wire        rx_stall,     // stalled on a full RX FIFO, or a non-blocking PUSH dropped data

    // Shared free-running counter, read with IN source 100
    input  wire [31:0] timestamp,

    // Seeded random (xorshift32), read with IN source 101; RANDSEED sets the state
    input  wire        rand_seed_wr,
    input  wire [31:0] rand_seed,
    output reg  [31:0] rand_state,

    // Pins
    input  wire [7:0]  pins_in,
    output wire [7:0]  pins_out,
    output wire [7:0]  pins_oe,

    // Shared IRQ flags (irq_flags.v)
    output wire [2:0]  addr_irq,
    output wire        we_irq,
    output reg         wdata_irq,
    input  wire        rdata_irq
);

  // ------------------------------------------------------------------
  // Config fields (just renamed slices of the config words - use these names)
  // ------------------------------------------------------------------
  // SMx_CLKDIV (see 3.5.5 Clock Dividers)
  wire [15:0] clkdiv_int      = clkdiv[31:16];  // integer divider, 0 = 65536
  wire [7:0]  clkdiv_frac     = clkdiv[15:8];   // fractional part - not supported (ignored)

  // SMx_EXECCTRL (see 3.5.1 Side-set, 3.5.2 Program Wrapping)
  wire        side_en         = execctrl[30];     // side-set is `opt`: MSB of side-set field is an enable
  wire        side_pindir     = execctrl[29];     // side-set drives pindirs instead of pin values
  wire [4:0]  jmp_pin         = execctrl[28:24];  // pin tested by JMP PIN (see 3.4.2 JMP)
  wire [4:0]  wrap_top        = execctrl[16:12];
  wire [4:0]  wrap_bottom     = execctrl[11:7];
    // STATUS configuration (used by MOV STATUS)
  wire        status_sel        = execctrl[4];    // 0: TX FIFO, 1: RX FIFO
  wire [3:0]  status_n          = execctrl[3:0];  // FIFO level threshold
  wire [2:0]  status_fifo_level = status_sel ? rx_fifo_level : tx_fifo_level;
  wire        status_condition  = ({1'b0, status_fifo_level} < status_n);
  wire [31:0] status_value      = status_condition ? 32'hFFFF_FFFF : 32'h0000_0000;

  // HELPERCTRL (not an RP2040 register): the protocol helper chain
  wire        helper_en       = (HAS_HELPERS != 0) && helper_ctrl[0];
  wire        nrzi_en         = helper_ctrl[1];
  wire        helper_low_speed = helper_ctrl[2];
  wire [2:0]  stuff_count     = helper_ctrl[5:3];   // 0 = no stuffing
  wire        stuff_both      = helper_ctrl[6];
  wire        single_ended    = helper_ctrl[7];     // CAN: TX on D+, RX on D+ + 1
  wire [2:0]  dp_pin          = helper_ctrl[10:8];  // D+; D- is the next pin up
  wire        ack_en          = helper_ctrl[11];    // CAN: acknowledge good frames
  wire [3:0]  sample_point    = helper_ctrl[15:12]; // in 1/16ths of a bit, 0 = the middle
  wire [15:0] bit_period      = helper_ctrl[31:16];

  // Pins as the SM reads them: real pins 0-7, helper pins 8-13, the rest read 0
  wire [5:0]  helper_rd;
  wire [31:0] helper_crc;
  wire [31:0] all_pins = {18'd0, helper_en ? helper_rd : 6'd0, pins_in};


  // SMx_SHIFTCTRL (see 3.5.4 Autopush and Autopull, 3.4.4 IN, 3.4.5 OUT)
  wire [4:0]  pull_thresh     = shiftctrl[29:25]; // 0 means 32
  wire [4:0]  push_thresh     = shiftctrl[24:20]; // 0 means 32
  wire        out_shift_right = shiftctrl[19];
  wire        in_shift_right  = shiftctrl[18];
  wire        autopull        = shiftctrl[17];
  wire        autopush        = shiftctrl[16];

  // SMx_PINCTRL (see 3.5.6 GPIO Mapping)
  wire [2:0]  sideset_count   = pinctrl[31:29];   // includes the enable bit when side_en
  wire [2:0]  set_count       = pinctrl[28:26];   // at most 5
  wire [5:0]  out_count       = pinctrl[25:20];   // 0..32
  wire [4:0]  in_base         = pinctrl[19:15];
  wire [4:0]  sideset_base    = pinctrl[14:10];
  wire [4:0]  set_base        = pinctrl[9:5];
  wire [4:0]  out_base        = pinctrl[4:0];

  // ------------------------------------------------------------------
  // Fetch / sequencing / pin state (driven by the EXECUTION RULE block below)
  // ------------------------------------------------------------------
  reg [4:0]  pc;          // program counter, resets to start_pc (see 3.5.2)
  reg [4:0]  delay_cnt;   // delay cycles still to wait after the last completed instruction
  reg [7:0]  pin_out_reg; // pin output values (side-set, SET PINS; OUT/MOV PINS later)
  reg [7:0]  pin_oe_reg;  // pin directions    (side-set pindirs, SET PINDIRS; OUT later)
  reg [31:0] x;           // scratch X (SET now; MOV, JMP X-- later - see 3.4.10, 3.4.8, 3.4.2)
  reg [31:0] y;           // scratch Y
  reg [31:0] osr;              // output shift register (PULL loads, OUT shifts - see 3.4.7, 3.4.5)
  reg [5:0]  osr_shift_count;  // bits shifted out of osr, 0..32 (32 = empty)

  // ------------------------------------------------------------------
  // Architectural state: declared only, NOT yet driven. Each needs a reset
  // value and an update rule in a clkdiv_tick-gated always block.
  // ------------------------------------------------------------------
  /* verilator lint_off UNDRIVEN */
  reg [31:0] isr;
  reg [5:0]  isr_shift_count;
  /* verilator lint_on UNDRIVEN */

  // Clock divider: clkdiv_tick is a one-cycle ENABLE pulse every clkdiv_int clk cycles.
  // Gate all state updates with it; never use it as a clock.
  wire clkdiv_tick;

  clk_div u_clk_div (
      .clk   (clk),
      .rst_n (rst_n),
      .enable(enable),
      .div   (clkdiv_int),
      .tick  (clkdiv_tick)
  );

  // ------------------------------------------------------------------
  // EXECUTION RULE: pc, delay and wrap
  // ------------------------------------------------------------------

  // OUT exec handling
  reg [15:0] instr_cpy;
  wire [15:0] instr_data;
  reg out_exec;
  assign instr_data = out_exec ? instr_cpy : instr_mem;

  // Delay = the low (5 - sideset_count) bits of [12:8]; side-set owns the top bits
  // (see 3.5.1). A shift by a runtime value is fine - it is just a small mux.
  wire [4:0] delay_field = instr_data[12:8] & (5'b11111 >> sideset_count);

  // IRQ instruction work

  wire [1:0] addr_part = instr_data[4] ? instr_data[1:0] + sm_num : instr_data[1:0];
  assign addr_irq = {instr_data[2], addr_part};
  reg seen_irq, next_seen_irq, wait_irq, we_irq_cd;
  
  always @(*) begin
    we_irq_cd = 1'b0;
    wdata_irq = 1'b0;
    next_seen_irq = seen_irq;
    wait_irq = 1'b0;
    if (instr_data[15:13] == 3'b110) begin
      if (instr_data[6]) begin
        we_irq_cd = 1'b1;
        wdata_irq = 1'b0;
      end else if (!instr_data[6] && !instr_data[5]) begin
        we_irq_cd = 1'b1;
        wdata_irq = 1'b1;
      end else begin
        case ({seen_irq, rdata_irq})
          2'b00: begin
            we_irq_cd = 1'b1;
            wdata_irq = 1'b1;
            next_seen_irq = 1'b1;
            wait_irq = 1'b1;
          end
          2'b01: begin
            we_irq_cd = 1'b1;
            wdata_irq = 1'b1;
            next_seen_irq = 1'b1;
            wait_irq = 1'b1;
          end
          2'b11: begin
            we_irq_cd = 1'b0;
            next_seen_irq = 1'b1;
            wait_irq = 1'b1;
          end
          2'b10: begin
            we_irq_cd = 1'b0;
            next_seen_irq = 1'b0;
            wait_irq = 1'b0;
          end
        endcase
      end
    end
  end

  // WAIT instruction handling

  reg to_wait;
  reg [4:0] wait_sum;  // 5 bits: wraps at 32 like the RP2040
  reg we_irq_wait;
  always @(*) begin
    we_irq_wait = 1'b0;
    to_wait = 1'b0;
    wait_sum = in_base + instr_data[4:0];
    case (instr_data[6:5])
      // pins 8-13 are the helper pins; 14+ read as 0
      2'b00: to_wait = all_pins[instr_data[4:0]] != instr_data[7];
      2'b01: to_wait = all_pins[wait_sum]        != instr_data[7];
      2'b10: to_wait = rdata_irq != instr_data[7];
      default: ;
    endcase
    if ((instr_data[15:13] == 3'b001) && (instr_data[6:5] == 2'b10) && instr_data[7] && !to_wait) begin
      we_irq_wait = 1'b1;
    end
  end

  assign we_irq = (we_irq_cd || we_irq_wait) && clkdiv_tick && (delay_cnt == 0);

  // PULL instruction work
  wire is_pull = (instr_data[15:13] == 3'b100) && instr_data[7];
  wire osr_empty = osr_shift_count >= ((pull_thresh == 5'd0) ? 6'd32 : {1'b0, pull_thresh});
  wire pull_skip = is_pull && instr_data[6] && !osr_empty;

  // PUSH instruction work
  wire is_push = (instr_data[15:13] == 3'b100) && !instr_data[7];
  wire isr_empty = isr_shift_count >= ((push_thresh == 5'd0) ? 6'd32 : {1'b0, push_thresh});
  wire push_skip = is_push && instr_data[6] && !isr_empty;

  // AUTOPULL handling
  wire ap_needed = autopull&&(instr_data[15:13]==3'b011)&&osr_empty;
  wire ap_refill = ap_needed&&!tx_empty;
  wire [31:0] osr_now = ap_refill ? tx_dout : osr; // decides what to send to osr
  wire [5:0] cnt_now = ap_refill ? 6'd0 : osr_shift_count; // resets shift count if ap is to be refilled


  // Stall handling (the helper chain adds one more term further down)
  wire stall_base = (is_pull && instr_data[5] && tx_empty && !pull_skip)
    || (is_push && instr_data[5] && rx_full && !push_skip)
    || ((instr_data[15:13] == 3'b001) && to_wait)
    || (to_auto && (instr_data[15:13] == 3'b010) && rx_full)
    || (ap_needed && tx_empty)
    || ((instr_data[15:13] == 3'b110) && wait_irq);

  // JMP taken assignment
  
  reg jmp_taken;
  wire [4:0] jmp_target;
  assign jmp_target = instr_data[4:0];

  // Only a JMP (opcode 000) can be taken: other opcodes use bits [7:5] for other things
  wire is_jmp = (instr_data[15:13] == 3'b000);

  always @(*) begin
    jmp_taken = 1'b0;
    if (is_jmp) begin
      case (instr_data[7:5])
        3'b000: jmp_taken = 1'b1;
        3'b001: jmp_taken = x == 0;
        3'b010: jmp_taken = x != 0;
        3'b011: jmp_taken = y == 0;
        3'b100: jmp_taken = y != 0;
        3'b101: jmp_taken = x != y;
        3'b110: jmp_taken = all_pins[jmp_pin];
        3'b111: jmp_taken = !osr_empty;  // !OSRE
      endcase
    end
  end
  
  // OUT istruction handling

  // bit count 0 means 32
  wire [31:0] osr_data =
      (instr_data[4:0] == 5'd0) ? osr_now :
      out_shift_right ? (osr_now & ~(32'hFFFFFFFF << instr_data[4:0]))
                      : (osr_now >> (6'd32 - {1'b0, instr_data[4:0]}));

  // IN pins data handling (for MOV)

  reg [31:0] pins_view;
  reg [4:0]  view_pin;
  integer    vb;
  always @(*) begin
    pins_view = 32'd0;
    for (vb = 0; vb < 32; vb = vb + 1) begin
      view_pin = in_base + vb[4:0];
      pins_view[vb] = all_pins[view_pin];
    end
  end

  // MOV instruction handling

  wire is_mov = (instr_data[15:13] == 3'b101);
  reg [31:0] mov_src, mov_val;
  integer mb;
  always @(*) begin
    case (instr_data[2:0])
      3'b000: mov_src = pins_view;
      3'b001: mov_src = x;
      3'b010: mov_src = y;
      3'b110: mov_src = isr;
      3'b111: mov_src = osr;
      3'b101: mov_src = status_value;
      3'b100: mov_src = helper_crc;  // reserved on the RP2040: the helper CRC here
      default: mov_src = 32'd0;      // NULL
    endcase
    case (instr_data[4:3])
      2'b01: mov_val = ~mov_src;
      2'b10: begin
        for (mb = 0; mb < 32; mb = mb + 1) mov_val[mb] = mov_src[31 - mb];
      end
      default: mov_val = mov_src;
    endcase
  end
  
  // IN instruction handling

  reg [31:0] isr_data, in_src, in_data;
  reg [4:0]  in_pin;   // pin feeding bit b of the PINS source; wraps at 32
  reg [5:0] isr_shift_count_data;
  integer    b;
  always @(*) begin
    in_src = 32'd0;
    in_pin = 5'd0;
    case (instr_data[7:5])
      // bit b = pin in_base + b
      3'b000:
        for (b = 0; b < 32; b = b + 1) begin
          in_pin    = in_base + b[4:0];
          in_src[b] = all_pins[in_pin];
        end
      3'b001: in_src = x;
      3'b010: in_src = y;
      3'b011: in_src = 32'd0;
      3'b100: in_src = timestamp;  // reserved on the RP2040
      3'b101: in_src = rand_state;  // reserved on the RP2040
      3'b110: in_src = isr;
      3'b111: in_src = osr;
    endcase
    // bit count 0 means 32: the whole source replaces the ISR
    in_data = (instr_data[4:0] == 5'd0) ? in_src : in_src & ~(32'hFFFFFFFF << instr_data[4:0]);
    isr_data = (instr_data[4:0] == 5'd0) ? in_data :
      in_shift_right ? (isr >> instr_data[4:0]) | (in_data << (32-instr_data[4:0]))
      : (isr << instr_data[4:0]) | (in_data);
    isr_shift_count_data = (instr_data[4:0] == 5'd0) ||
                                 (isr_shift_count + {1'b0, instr_data[4:0]} > 6'd32) ? 6'd32 :
                                 isr_shift_count + {1'b0, instr_data[4:0]};
  end

  wire to_auto = (isr_shift_count_data >= ((push_thresh == 5'd0) ? 6'd32 : {1'b0, push_thresh})) && autopush;
  assign rx_push = clkdiv_tick && (delay_cnt == 0) && !rx_full &&
                   ((to_auto && (instr_data[15:13] == 3'b010)) || (is_push && !push_skip));
  // PUSH sends the current ISR; autopush sends the ISR after this IN's shift
  assign rx_din = is_push ? isr : isr_data;

  // Where pc goes when the current instruction completes. A taken JMP overrides
  // wrap, so a JMP placed at wrap_top still jumps (see 3.5.2).
  wire [4:0] next_pc = jmp_taken ? jmp_target  :
                       (instr_data[15:13] == 3'b011) && (instr_data[7:5] == 3'b101) ? osr_data[4:0] :
                        is_mov && (instr_data[7:5] == 3'b101) ? mov_val[4:0] :
                       out_exec ? pc :
                       (pc == wrap_top)   ? wrap_bottom :
                                            pc + 5'd1;

  integer p;  // pin loop index for side-set / SET (unrolled at synthesis, not a register)

  // Side-set numbers widened to 32 bits so they mix cleanly with the integer p
  wire [31:0] ss_base  = {27'd0, sideset_base};                        // first side-set pin
  wire [31:0] ss_npins = {29'd0, sideset_count} - {31'd0, side_en};    // pins driven (opt bit excluded)
  wire [31:0] ss_lsb   = 32'd13 - {29'd0, sideset_count};              // instr_data bit of value bit 0

  // SET pin numbers, widened the same way (value bit 0 is instr_data[0])
  wire [31:0] set_base32  = {27'd0, set_base};                         // first SET pin
  wire [31:0] set_count32 = {29'd0, set_count};                        // pins written (max 5)

  // OUT pin numbers, widened the same way
  wire [31:0] out_base32  = {27'd0, out_base};                         // first OUT pin
  wire [31:0] out_count32 = {26'd0, out_count};                        // pins written (0..32)

  // ------------------------------------------------------------------
  // Protocol helper chain, reached through helper pins 8-13
  //   write 8: send a bit (each attempt is one bit slot)  read 8: received bit
  //   write 9: 1 = send EOP                                read 9: bit ready or EOP seen
  //   write 10: CRC enable                                 read 10: EOP seen
  //   write 11: listen (receiver on)                       read 11: packet in progress
  //   write 12: 1 = stuffing off                           read 12: stuffing error
  //                                                        read 13: sent bit didn't match the bus
  // ------------------------------------------------------------------
  wire is_set_pins = (instr_data[15:13] == 3'b111) && (instr_data[7:5] == 3'b000);
  wire is_out_pins = (instr_data[15:13] == 3'b011) && (instr_data[7:5] == 3'b000);
  wire is_mov_pins = is_mov && (instr_data[7:5] == 3'b000);

  // Which of helper pins 8-12 this instruction writes, and the value for each
  reg [4:0] hw_mask, hw_val;
  integer hq;
  always @(*) begin
    hw_mask = 5'd0;
    hw_val = 5'd0;
    for (hq = 0; hq < 5; hq = hq + 1) begin
      if (is_set_pins && (hq + 8 >= set_base32) && (hq + 8 - set_base32 < set_count32)) begin
        hw_mask[hq] = 1'b1;
        hw_val[hq] = instr_data[hq + 8 - set_base32];
      end else if ((is_out_pins || is_mov_pins) && (hq + 8 >= out_base32) && (hq + 8 - out_base32 < out_count32)) begin
        hw_mask[hq] = 1'b1;
        hw_val[hq] = is_out_pins ? osr_data[hq + 8 - out_base32] : mov_val[hq + 8 - out_base32];
      end
    end
  end

  wire issue = clkdiv_tick && (delay_cnt == 5'd0);

  // FDEBUG: TXSTALL and RXSTALL (RP2040 3.7). A non-blocking PUSH to a full FIFO counts too.
  assign tx_stall = issue && tx_empty && ((is_pull && instr_data[5] && !pull_skip) || ap_needed);
  assign rx_stall = issue && rx_full && ((is_push && !push_skip) || (to_auto && (instr_data[15:13] == 3'b010)));
  wire helper_hold;
  // A bit slot is every attempt to write pin 8, even one the stuffer stalls
  wire tx_slot = helper_en && issue && hw_mask[0] && !stall_base;
  // An EOP write waits too while a stuffed bit is pending: it has to go out before the EOP
  wire eop_slot = helper_en && issue && hw_mask[1] && hw_val[1] && !stall_base;
  wire stall = stall_base || (helper_en && (hw_mask[0] || (hw_mask[1] && hw_val[1])) && helper_hold);
  wire completes = helper_en && issue && !stall;

  // xorshift32 (Marsaglia 2003): a whole new value per step, so every IN gets a fresh one.
  // It sticks at 0, so a 0 seed is swapped for a per-SM constant, which is also the reset seed.
  wire [31:0] rand_default = 32'h2545_F491 ^ {30'd0, sm_num};
  wire [31:0] xs1 = rand_state ^ (rand_state << 13);
  wire [31:0] xs2 = xs1 ^ (xs1 >> 17);
  wire [31:0] rand_next = xs2 ^ (xs2 << 5);
  wire rand_step = issue && !stall && (instr_data[15:13] == 3'b010) && (instr_data[7:5] == 3'b101);

  always @(posedge clk) begin
    if (!rst_n)
      rand_state <= rand_default;
    else if (rand_seed_wr)
      rand_state <= (rand_seed == 32'd0) ? rand_default : rand_seed;
    else if (rand_step)
      rand_state <= rand_next;
  end

  // An IN from pins whose window covers pin 8 takes the received bit
  wire [5:0] in_count = (instr_data[4:0] == 5'd0) ? 6'd32 : {1'b0, instr_data[4:0]};
  wire rx_consume = completes && (instr_data[15:13] == 3'b010) && (instr_data[7:5] == 3'b000) &&
                    (in_base <= 5'd8) && ({1'b0, 5'd8 - in_base} < in_count);

  wire helper_dp, helper_dm, helper_oe;

  generate if (HAS_HELPERS != 0) begin : g_helpers
  helper_chain u_helpers (
      .clk         (clk),
      .rst_n       (rst_n),
      .enable      (enable),
      .helper_en   (helper_en),
      .nrzi_en     (nrzi_en),
      .low_speed   (helper_low_speed),
      .single_ended(single_ended),
      .ack_en      (ack_en),
      .stuff_count (stuff_count),
      .both        (stuff_both),
      .dp_pin      (dp_pin),
      .bit_period  (bit_period),
      .sample_point(sample_point),
      .crc_width   (crc_width),
      .crc_poly    (crc_poly),
      .tx_slot     (tx_slot),
      .tx_bit      (hw_val[0]),
      .eop_slot    (eop_slot),
      .eop_req     (completes && hw_mask[1] && hw_val[1]),
      .crc_en_wr   (completes && hw_mask[2]),
      .crc_en_val  (hw_val[2]),
      .listen_wr   (completes && hw_mask[3]),
      .listen_val  (hw_val[3]),
      .stuff_off_wr(completes && hw_mask[4]),
      .stuff_off_val(hw_val[4]),
      .rx_consume  (rx_consume),
      .crc_load    (completes && is_mov && (instr_data[7:5] == 3'b011)),  // mov crc, <src>
      .crc_load_val(mov_val),
      .pins_in     (pins_in),
      .other_sending(other_sending),
      .tx_hold     (helper_hold),
      .rd_pins     (helper_rd),
      .crc         (helper_crc),
      .can_sending (can_sending),
      .drv_dp      (helper_dp),
      .drv_dm      (helper_dm),
      .drv_oe      (helper_oe)
  );
  end else begin : g_no_helpers
    assign helper_hold = 1'b0;
    assign helper_rd   = 6'd0;
    assign helper_crc  = 32'd0;
    assign can_sending = 1'b0;
    assign helper_dp   = 1'b0;
    assign helper_dm   = 1'b0;
    assign helper_oe   = 1'b0;
    wire _unused_helpers = &{helper_ctrl, crc_width, crc_poly, other_sending, nrzi_en,
                             helper_low_speed, stuff_count, stuff_both, single_ended,
                             ack_en, sample_point, bit_period, tx_slot, eop_slot,
                             rx_consume, mov_val, hw_val, hw_mask, 1'b0};
  end endgenerate

  // While the line driver is active it owns D+ and D-, like side-set beats OUT
  // (single-ended: only the TX pin, because the next one is RX)
  reg [7:0] pins_out_m, pins_oe_m;
  integer pm;
  always @(*) begin
    pins_out_m = pin_out_reg;
    pins_oe_m = pin_oe_reg;
    for (pm = 0; pm < 8; pm = pm + 1) begin
      if (helper_en && helper_oe && (pm == {29'd0, dp_pin})) begin
        pins_out_m[pm] = helper_dp;
        pins_oe_m[pm] = 1'b1;
      end
      if (helper_en && helper_oe && !single_ended && (pm == {29'd0, dp_pin} + 1)) begin
        pins_out_m[pm] = helper_dm;
        pins_oe_m[pm] = 1'b1;
      end
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      pc          <= start_pc;
      delay_cnt   <= 5'd0;
      pin_out_reg <= pins_init;
      pin_oe_reg  <= 8'h00;
      x           <= 32'd0;
      y           <= 32'd0;
      osr         <= 32'd0;
      osr_shift_count <= 6'd32;
      isr <= 32'd0;
      isr_shift_count <= 6'd0;
      seen_irq <= 1'b0;
      out_exec <= 1'b0;
    end else if (!enable) begin
      // start_pc is written after reset, so a disabled SM waits at it
      pc          <= start_pc;
      delay_cnt   <= 5'd0;
      pin_out_reg <= pins_init;
      pin_oe_reg  <= pindirs_init;
      seen_irq    <= 1'b0;  // a mid-wait disable must not skip the set on re-enable
      out_exec    <= 1'b0;
    end else if (clkdiv_tick) begin
      if (delay_cnt != 5'd0) begin
        // Still in the previous instruction's delay: just count down
        delay_cnt <= delay_cnt - 5'd1;
      end else begin
        if (!stall) begin
            // Instruction completes: advance and start its delay.
            // A stalled instruction changes nothing and does not start its delay.
            pc        <= next_pc;
            delay_cnt <= delay_field;
            out_exec  <= 1'b0;

            // SET INSTRUCTION DECODING
            if (instr_data[15:13] == 3'b111) begin
                case (instr_data[7:5])
                    // PINS: data bit i -> pin set_base + i, for set_count pins.
                    // Same pattern as side-set: walk all 8 pins, write those in the window.
                    3'b000:
                        for (p = 0; p < 8; p = p + 1)
                            if (p >= set_base32 && p - set_base32 < set_count32)
                                pin_out_reg[p] <= instr_data[p - set_base32];
                    3'b001: x <= {{27{1'b0}}, instr_data[4:0]};
                    3'b010: y <= {{27{1'b0}}, instr_data[4:0]};
                    // PINDIRS: same, into the direction register (1 = output)
                    3'b100:
                        for (p = 0; p < 8; p = p + 1)
                            if (p >= set_base32 && p - set_base32 < set_count32)
                                pin_oe_reg[p] <= instr_data[p - set_base32];
                    default: ;  // 011, 101, 110, 111 are reserved: no effect
                endcase
            end

            // JMP INSTRUCTION DECODING
            if (instr_data[15:13] == 3'b000) begin
              if (instr_data[7:5] == 3'b010) x <= x -1;
              if (instr_data[7:5] == 3'b100) y <= y -1;
            end

            // PULL INSTRUCTION DECODING
            if (is_pull && ~pull_skip) begin
              osr_shift_count <= 0;
              if (!tx_empty) begin
                osr <= tx_dout;
              end else begin
                osr <= x;
              end
            end

            // PUSH INSTRUCTION DECODING
            // cleared even on a noblock push to a full FIFO (that word is dropped)
            if (is_push && ~push_skip) begin
              isr <= 32'd0;
              isr_shift_count <= 0;
            end

            // OUT INSTRUCTION DECODING
            if (instr_data[15:13] == 3'b011) begin
              osr_shift_count <= (instr_data[4:0] == 5'd0) ||
                                 (cnt_now + {1'b0, instr_data[4:0]} > 6'd32) ? 6'd32 :
                                 cnt_now + {1'b0, instr_data[4:0]};
              osr <= instr_data[4:0] == 5'd0 ? 32'd0 :
                out_shift_right ? (osr_now >> instr_data[4:0])
                : (osr_now << instr_data[4:0]);
              case (instr_data[7:5])
                3'b000:
                  for (p = 0; p < 8; p = p + 1)
                    if (p >= out_base32 && p - out_base32 < out_count32)
                      pin_out_reg[p] <= osr_data[p - out_base32];
                3'b001: x <= osr_data;
                3'b010: y <= osr_data;
                3'b100:
                  for (p = 0; p < 8; p = p + 1)
                    if (p >= out_base32 && p - out_base32 < out_count32)
                      pin_oe_reg[p] <= osr_data[p - out_base32];
                3'b110: ; // TODO
                3'b111: begin
                  instr_cpy <= osr_data[15:0]; 
                  out_exec <= 1'b1;
                end
                default: ;
              endcase
            end

            // IN INSTRUCTION DECODING
            if (instr_data[15:13] == 3'b010) begin
              isr <= isr_data;
              isr_shift_count <= isr_shift_count_data;
              if (to_auto) begin
                isr <= 0;
                isr_shift_count <= 0;
              end
            end

            // MOV implementation
            if (is_mov) begin
              case (instr_data[7:5])
                3'b000:
                  for (p = 0; p < 8; p = p + 1)
                    if (p >= out_base32 && p - out_base32 < out_count32)
                      pin_out_reg[p] <= mov_val[p - out_base32];
                3'b001: x <= mov_val;
                3'b010: y <= mov_val;
                3'b100: begin
                  instr_cpy <= mov_val[15:0];
                  out_exec  <= 1'b1;
                end
                // 3'b101 (PC) is handled in next_pc
                3'b110: begin isr <= mov_val; isr_shift_count <= 6'd0; end
                3'b111: begin osr <= mov_val; osr_shift_count <= 6'd0; end
                default: ;
              endcase
            end  
        end     
        // SIDESET assignment happens after SET assignment
        // Side-set: applied on issue, stalled or not. Copy the value bits straight
        // out of the instruction onto pins sideset_base, sideset_base+1, ...
        //   value bit i = instr_data[13 - sideset_count + i]   (i = 0 .. sideset_count-side_en-1)
        //   uart_tx (count 2, opt): i = 0 only -> pin sideset_base <= instr_data[11]
        if ((sideset_count != 0) && (!side_en || instr_data[12])) begin
            // Base and width are runtime values, so walk all 8 pins one bit at a
            // time (a variable single-bit index is legal; a variable [hi:lo] is not)
            for (p = 0; p < 8; p = p + 1) begin
                if (p >= ss_base && p - ss_base < ss_npins) begin
                    if (side_pindir)
                        pin_oe_reg[p]  <= instr_data[ss_lsb + p - ss_base];
                    else
                        pin_out_reg[p] <= instr_data[ss_lsb + p - ss_base];
                end
            end
        end
        seen_irq <= next_seen_irq;
      end
    end

    if (enable && rst_n && instr_exec) begin
      out_exec <= 1'b1;
      instr_cpy <= instr_forced;
      seen_irq <= 1'b0;
    end
  end

  assign instr_addr = pc;       // fetch address is the pc (combinational instruction memory read)
  assign tx_pop     = clkdiv_tick && (delay_cnt == 0) && !stall && !tx_empty && ((is_pull&&!pull_skip)||ap_refill);
  assign pins_out   = pins_out_m;
  assign pins_oe    = pins_oe_m;

  // Unused inputs (remove entries as the real logic uses them)
  wire _unused = &{rx_full,
                   isr, isr_shift_count,
                   clkdiv_frac,
                   push_thresh, in_shift_right, autopush,
                   // reserved / unsupported register bits
                   clkdiv[7:0], execctrl[31], execctrl[23:17], execctrl[6:0], shiftctrl[31:30],
                   shiftctrl[15:0], 1'b0};

endmodule
