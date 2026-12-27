#!/usr/bin/env python3
"""Checks the test suite can fail: adds one known bug at a time and expects failures.

Each bug runs on a temporary copy of the repo, so src/ is never touched. Run it
with the venv active, from anywhere. Exits non-zero if any bug goes uncaught.
"""

import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
TIMEOUT_SECONDS = 300

# Skips the slow every-byte tests. No parentheses or pipes: this goes through a shell.
TEST_FILTER = "[xsivbg][.]test_[^e]"

# name, file, original text, buggy text
BUGS = [
    ("control: no bug", "pio_sm.v", "wire is_jmp", "wire is_jmp"),
    ("JMP X-- off by one", "pio_sm.v", "3'b010: jmp_taken = x != 0;", "3'b010: jmp_taken = x > 1;"),
    ("delay ignores side-set bits", "pio_sm.v", "instr_data[12:8] & (5'b11111 >> sideset_count)", "instr_data[12:8]"),
    ("side-set skipped during stall", "pio_sm.v", "if ((sideset_count != 0) && (!side_en", "if (!stall && (sideset_count != 0) && (!side_en"),
    ("OUT shift direction flipped", "pio_sm.v", "out_shift_right = shiftctrl[19];", "out_shift_right = !shiftctrl[19];"),
    ("IN shift direction flipped", "pio_sm.v", "in_shift_right  = shiftctrl[18];", "in_shift_right  = !shiftctrl[18];"),
    ("WAIT polarity flipped", "pio_sm.v", "pins_view[instr_data[4:0]] != instr_data[7]", "pins_view[instr_data[4:0]] == instr_data[7]"),
    ("autopush uses the old count", "pio_sm.v", "wire to_auto = (isr_shift_count_data >=", "wire to_auto = (isr_shift_count >="),
    ("no stall on a full RX FIFO", "pio_sm.v", "|| (to_auto && (instr_data[15:13] == 3'b010) && rx_full)", ""),
    ("SPI req stuck high", "host_spi.v", "        req_reg <= 1'b0;\n        // the cycle", "        // the cycle"),
    ("abort doesn't reset bit count", "host_spi.v", "            bit_count <= 6'd0;\n        end else if (sck_rising)", "        end else if (sck_rising)"),
    ("single read pops twice", "host_spi.v", "bit_count <= bit_count + 6'd1;\n                    miso_shift <= rdata;", "bit_count <= bit_count + 6'd1;\n                    req_reg <= 1'b1;\n                    miso_shift <= rdata;"),
    ("burst never loads the next word", "host_spi.v", "if (req_d && !wr) miso_shift <= rdata;", ""),
    ("MISO driven between frames", "host_spi.v", "assign miso = miso_shift[31] && !cs_n_sync;", "assign miso = miso_shift[31];"),
    ("instruction memory writes dead", "host_regs.v", "wire mem_write = write_req &&", "wire mem_write = 1'b0 && write_req &&"),
    ("RX pop dead", "host_regs.v", "assign sm1_rx_pop = read_req &&", "assign sm1_rx_pop = 1'b0 && read_req &&"),
    ("empty RXF read returns junk", "host_regs.v", "rdata = (sm1_rx_empty || src_linked[1]) ? 32'd0 : sm1_rx_dout;", "rdata = src_linked[1] ? 32'd0 : sm1_rx_dout;"),
    ("SM0 enable ignored", "project.v", ".enable    (sm_enable[0])", ".enable    (1'b1)"),
    ("TX line resets low", "host_regs.v", "sm0_pins_init <= 8'hFF;", "sm0_pins_init <= 8'h00;"),
    ("pin start value not applied", "pio_sm.v", "delay_cnt   <= 5'd0;\n      pin_out_reg <= pins_init;\n      pin_oe_reg  <= pindirs_init;", "delay_cnt   <= 5'd0;\n      pin_oe_reg  <= pindirs_init;"),
    ("FIFO accepts pushes when full", "fifo.v", "if (push && (!full || pop)) begin", "if (push) begin"),
    ("IRQ: clear beats set", "irq_flags.v", "(flags & ~(clear_mask | host_clear)) | set_mask", "(flags | set_mask) & ~(clear_mask | host_clear)"),
    ("IRQ: host clear ignored", "irq_flags.v", "~(clear_mask | host_clear)", "~clear_mask"),
    ("IRQ: only SM0's writes count", "irq_flags.v", "i < NUM_SMS", "i < 1"),
    ("IRQ: host clear stuck on", "host_regs.v", "(addr == 7'h22) && write_req ?", "(addr == 7'h22) ?"),
    ("IRQ: host read dead", "host_regs.v", "7'h22: rdata = {24'd0, rdata_irq};", "7'h22: rdata = 32'd0;"),
    ("IRQ: strobe ignores clkdiv", "pio_sm.v", "(we_irq_cd || we_irq_wait) && clkdiv_tick &&", "(we_irq_cd || we_irq_wait) &&"),
    ("IRQ: strobe fires during delay", "pio_sm.v", "(we_irq_cd || we_irq_wait) && clkdiv_tick && (delay_cnt == 0)", "(we_irq_cd || we_irq_wait) && clkdiv_tick"),
    ("IRQ: irq clear sets instead", "pio_sm.v", "wdata_irq = 1'b0;\n      end else if", "wdata_irq = 1'b1;\n      end else if"),
    ("IRQ: clear obeys the wait bit", "pio_sm.v", "if (instr_data[6]) begin", "if (instr_data[6] && !instr_data[5]) begin"),
    ("IRQ: irq wait rows swapped", "pio_sm.v", "case ({seen_irq, rdata_irq})", "case ({rdata_irq, seen_irq})"),
    ("IRQ: irq wait never stalls", "pio_sm.v", "\n    || ((instr_data[15:13] == 3'b110) && wait_irq)", ""),
    ("IRQ: irq wait re-sets while stalled", "pio_sm.v", "2'b11: begin\n            we_irq_cd = 1'b0;", "2'b11: begin\n            we_irq_cd = 1'b1;\n            wdata_irq = 1'b1;"),
    ("IRQ: seen flag survives disable", "pio_sm.v", "      seen_irq    <= 1'b0;  // a mid-wait disable must not skip the set on re-enable\n", ""),
    ("IRQ: wait 1 doesn't consume", "pio_sm.v", "we_irq_wait = 1'b1;", "we_irq_wait = 1'b0;"),
    ("IRQ: wait polarity flipped", "pio_sm.v", "to_wait = rdata_irq != instr_data[7];", "to_wait = rdata_irq == instr_data[7];"),
    ("IRQ: relative index ignored", "pio_sm.v", "instr_data[4] ? instr_data[1:0] + sm_num : instr_data[1:0]", "instr_data[1:0]"),
    ("IRQ: relative carries into bit 2", "pio_sm.v", "assign addr_irq = {instr_data[2], addr_part};", "assign addr_irq = instr_data[2:0] + (instr_data[4] ? {1'b0, sm_num} : 3'd0);"),
    ("IRQ: SM1 thinks it is SM0", "project.v", ".sm_num    (2'd1)", ".sm_num    (2'd0)"),
    ("pins: inputs read the wrong port", "project.v", ".d(uio_in),", ".d(ui_in),"),
    ("pins: PINDIRS_INIT not applied", "pio_sm.v", "      pin_oe_reg  <= pindirs_init;\n", ""),
    ("pins: PINDIRS_INIT never written", "host_regs.v", "(addr == 7'h39)", "(addr == 7'h3A)"),
    ("pins: uio_oe never set", "pin_mux.v", "pins_oe[p] = 1'b1;", "pins_oe[p] = 1'b0;"),
    ("pins: lower SM wins a shared pin", "pin_mux.v", "for (s = 0; s < NUM_SMS; s = s + 1) begin", "for (s = NUM_SMS - 1; s >= 0; s = s - 1) begin"),
    ("pins: undriven pins pass their value", "pin_mux.v", "if (sm_pins_oe[8*s + p]) begin", "if (1'b1) begin"),
    ("pins: OE_INVERT ignored", "project.v", "assign uio_oe = pio_pins_oe ^ oe_invert;", "assign uio_oe = pio_pins_oe;"),
    ("pins: OE_INVERT never written", "host_regs.v", "(addr == 7'h23) ?", "(addr == 7'h24) ?"),
    ("autopull never refills", "pio_sm.v", "wire ap_refill = ap_needed&&!tx_empty;", "wire ap_refill = 1'b0;"),
    ("autopull doesn't pop the FIFO", "pio_sm.v", "((is_pull&&!pull_skip)||ap_refill)", "(is_pull&&!pull_skip)"),
    ("autopull doesn't stall when empty", "pio_sm.v", "\n    || (ap_needed && tx_empty)", ""),
    ("autopull keeps the old count", "pio_sm.v", "wire [5:0] cnt_now = ap_refill ? 6'd0 : osr_shift_count;", "wire [5:0] cnt_now = osr_shift_count;"),
    ("autopull ignores the threshold", "pio_sm.v", "(instr_data[15:13]==3'b011)&&osr_empty;", "(instr_data[15:13]==3'b011)&&(osr_shift_count >= 6'd32);"),
    ("MOV: invert ignored", "pio_sm.v", "2'b01: mov_val = ~mov_src;", "2'b01: mov_val = mov_src;"),
    ("MOV: bit-reverse doesn't reverse", "pio_sm.v", "mov_val[mb] = mov_src[31 - mb];", "mov_val[mb] = mov_src[mb];"),
    ("MOV: ISR count not reset", "pio_sm.v", "isr <= mov_val; isr_shift_count <= 6'd0;", "isr <= mov_val;"),
    ("MOV: OSR count not reset", "pio_sm.v", "osr <= mov_val; osr_shift_count <= 6'd0;", "osr <= mov_val;"),
    ("MOV: PC destination ignored", "pio_sm.v", "is_mov && (instr_data[7:5] == 3'b101) ? mov_val[4:0] :", "1'b0 ? mov_val[4:0] :"),
    ("MOV: STATUS comparison off by one", "pio_sm.v", "({1'b0, status_fifo_level} < status_n)", "({1'b0, status_fifo_level} <= status_n)"),
    ("MOV: STATUS always uses TX", "pio_sm.v", "status_sel ? rx_fifo_level : tx_fifo_level", "tx_fifo_level"),
    ("pins view ignores in_base", "pio_sm.v", "{all_pins, all_pins} >> in_base;", "{all_pins, all_pins};"),
    ("OUT left data not reversed", "pio_sm.v", "(osr_now & low_mask) : rev32(sh[31:0]);", "(osr_now & low_mask) : sh[31:0];"),
    ("IN right drops the source", "pio_sm.v", "is_in ? (in_shift_right ? in_src : 32'd0)", "is_in ? 32'd0"),
    ("OUT window ignores the pin count", "pio_sm.v", "wire [12:0] out_wmask = out_therm << out_base;", "wire [12:0] out_wmask = 13'h1FFF << out_base;"),
    ("side-set opt bit drives a pin", "pio_sm.v", "ss_npins  = sideset_count - {2'd0, side_en};", "ss_npins  = sideset_count;"),
    ("MOV: EXEC never runs", "pio_sm.v", "out_exec  <= 1'b1;", "out_exec  <= 1'b0;"),
    ("helpers: receiver never re-centres", "line_receiver.v", "if (start || ((state == ACTIVE) && jk_edge))", "if (start)"),
    ("helpers: stuffed bits kept on receive", "helper_chain.v", "wire rx_valid = stuff_en ? us_valid : rcv_sample;", "wire rx_valid = rcv_sample;"),
    ("helpers: CRC read is a constant", "pio_sm.v", "3'b100: mov_src = helper_crc;", "3'b100: mov_src = 32'h800D;"),
    ("helpers: stuffed bit lasts one clock", "helper_chain.v", "wire tx_pulse = (tx_slot || (eop_slot && in_stuff)) && (stuff_timer == 16'd0);", "wire tx_pulse = tx_slot || (eop_slot && in_stuff);"),
    ("helpers: received bits never reach the SM", "helper_chain.v", "if (rx_valid) begin", "if (1'b0) begin"),
    # USB host tests are slow, so these run only the test that should catch them
    ("USB: no keep-alive EOP from idle", "line_driver.v", "IDLE: next_state = sending ? DATA : (send_eop ? eop_start : IDLE);",
     "IDLE: next_state = sending ? DATA : IDLE;", "host[.]test_keep"),
    ("USB: JMP !OSRE inverted (CRC append)", "pio_sm.v", "3'b111: jmp_taken = !osr_empty;",
     "3'b111: jmp_taken = osr_empty;", "host[.]test_out"),
    ("USB: EOP drops a pending stuffed bit", "helper_chain.v", "(tx_slot || (eop_slot && in_stuff))",
     "tx_slot", "host[.]test_stuffed"),
    ("USB: receive state survives a cut-off packet", "helper_chain.v", "wire rx_reset = rcv_end || !(helper_en && listen);",
     "wire rx_reset = rcv_end;", "host[.]test_cut"),
    ("CAN: RX level inverted", "helper_chain.v", "assign dp = single_ended ? pins_in[dm_pin]",
     "assign dp = single_ended ? !pins_in[dm_pin]", "can[.]test_ext"),
    ("CAN: RX read from the TX pin", "helper_chain.v", "assign dp = single_ended ? pins_in[dm_pin]",
     "assign dp = single_ended ? pins_in[dp_pin]", "can[.]test_ext"),
    ("CAN: resync on dominant -> recessive edges too", "line_receiver.v", "(is_j && !prev_j && !k_edges_only)",
     "(is_j && !prev_j)", "can[.]test_slow"),
    ("CAN: bus idle one bit late", "helper_chain.v", "idle_limit = 20'd9 *", "idle_limit = 20'd10 *", "can[.]test_earliest"),
    ("CAN: bus idle after 4 bits", "helper_chain.v", "idle_limit = 20'd9 *", "idle_limit = 20'd4 *", "can[.]test_joining"),
    ("CAN: dominant bits don't restart the idle count", "helper_chain.v", "if (!rst_n || !dp)", "if (!rst_n)",
     "can[.]test_joining"),
    ("CAN: sent bit not held", "helper_chain.v", "enc_line : nrz_line", "enc_line : tx_line_bit", "send[.]test_heavy"),
    ("CAN: frame ends with SE0", "line_driver.v", "eop_start = single_ended ? EOP_J : SE0_1", "eop_start = SE0_1",
     "send[.]test_heavy"),
    ("CAN: RX pin driven", "pio_sm.v", "helper_oe && !single_ended &&", "helper_oe &&", "send[.]test_standard"),
    ("CAN: keeps driving after losing", "helper_chain.v", "drv_level || tx_mismatch", "drv_level", "send[.]test_losing"),
    ("CAN: a later match clears the loss", "bit_monitor.v", "(counter == 16'd0) && !mismatch_hold", "(counter == 16'd0)",
     "send[.]test_losing"),
    ("CAN: a loss is never cleared", "bit_monitor.v", "if (start) mismatch_hold <= 1'b0;", "", "send[.]test_losing"),
    ("CAN: compares in the ACK slot too", "bit_monitor.v", "            counting <= 1'b0;\n        end else if (counting)",
     "        end else if (counting)", "send[.]test_missing"),
    ("CAN: FIFO word popped during a stuffing stall", "pio_sm.v", "(delay_cnt == 0) && !stall && !tx_empty",
     "(delay_cnt == 0) && !tx_empty", "send[.]test_stuffed"),
    ("CAN: compares as soon as the bit is sent", "bit_monitor.v", "counter <= compare_at", "counter <= 16'd1",
     "send[.]test_heavy"),
    ("ACK: stuffed bit after the CRC ignored", "ack_driver.v", "next_state == WAIT && stuff_next", "1'b0", "node[.]test_ack_after"),
    ("ACK: sent in listen-only mode", "helper_chain.v", "single_ended && ack_en", "single_ended", "can[.]test_ext"),
    ("ACK: sent for a bad CRC", "helper_chain.v", "(crc == 32'd0) && !rx_error", "!rx_error", "node[.]test_bad"),
    ("ACK: the chip ACKs its own frame", "helper_chain.v", "!rx_error && !other_sending", "!rx_error", "node[.]test_node_does"),
    ("ACK: no ACK after losing arbitration", "helper_chain.v", "single_ended && line_oe && !tx_mismatch", "single_ended && line_oe",
     "node[.]test_node_rec"),
    ("sample point: receiver ignores it", "helper_chain.v", ".sample_at (sample_at),\n    .enable", ".sample_at (bit_period >> 1),\n    .enable",
     "can[.]test_sampling"),
    ("sample point: bit monitor ignores it", "helper_chain.v", "(bit_period >> 3) : sample_at", "(bit_period >> 3) : (bit_period >> 1) + (bit_period >> 3)",
     "send[.]test_long"),
    ("sample point: ACK timer ignores it", "ack_driver.v", "{2'd0, sample_at}", "(bit_len >> 1)", "node[.]test_ack_starts"),
    ("SM1's memory takes SM0's writes", "host_regs.v", "sm1_mem_we = mem_write && (all_mems || mem_sel[1]);", "sm1_mem_we = mem_write;", "node[.]test_node_does"),
    ("SM0's memory takes SM1's writes", "host_regs.v", "sm0_mem_we = mem_write && (all_mems || mem_sel[0]);", "sm0_mem_we = mem_write;", "node[.]test_node_rec"),
    # four state machines
    ("shared memory ignores SM3's select bit", "host_regs.v", "(all_mems || mem_sel[2] || mem_sel[3]);", "(all_mems || mem_sel[2]);", "four_sms"),
    ("a write with no select misses the shared memory", "host_regs.v", "(all_mems || mem_sel[2] || mem_sel[3]);", "(mem_sel[2] || mem_sel[3]);", "four_sms"),
    ("SM3 fetches at SM2's pc", "project.v", ".raddr({sm3_instr_addr, sm2_instr_addr}),", ".raddr({sm2_instr_addr, sm2_instr_addr}),", "four_sms"),
    ("SM3 TX FIFO 4 deep", "project.v", "fifo #(.WIDTH(32), .DEPTH(2)) u_sm3_tx_fifo", "fifo #(.WIDTH(32), .DEPTH(4)) u_sm3_tx_fifo", "four_sms"),
    ("shared memory has one read port", "instr_mem.v", "assign rdata[16*r +: 16] = mem[raddr[5*r +: 5]];", "assign rdata[16*r +: 16] = mem[raddr[4:0]];", "four_sms"),
    ("SM3 enabled by SM2's bit", "project.v", ".enable    (sm_enable[3])", ".enable    (sm_enable[2])", "four_sms"),
    ("CTRL keeps only 2 enable bits", "host_regs.v", "? wdata[3:0] : sm_enable;", "? {2'b00, wdata[1:0]} : sm_enable;", "four_sms"),
    ("FSTAT: SM2 and SM3 RX empty swapped", "host_regs.v", "4'd0, sm3_rx_empty, sm2_rx_empty,", "4'd0, sm2_rx_empty, sm3_rx_empty,", "four_sms"),
    ("IRQ: SM3 thinks it is SM2", "project.v", ".sm_num    (2'd3)", ".sm_num    (2'd2)", "four_sms"),
    ("IRQ flags only hear 2 SMs", "project.v", "irq_flags #(.NUM_SMS(4))", "irq_flags #(.NUM_SMS(2))", "four_sms"),
    ("pin_mux only sees 2 SMs", "project.v", "pin_mux #(.NUM_SMS(4))", "pin_mux #(.NUM_SMS(2))", "four_sms"),
    ("SM2 CLKDIV decoded at SM3's address", "host_regs.v", "(addr == 7'h52) ? wdata : sm2_clkdiv", "(addr == 7'h62) ? wdata : sm2_clkdiv", "four_sms"),
    ("SM3 TXF push dead", "host_regs.v", "assign sm3_tx_push = write_req && (addr == 7'h60);", "assign sm3_tx_push = 1'b0;", "four_sms"),
    ("SM2 forced instruction dead", "host_regs.v", "assign sm2_instr_exec = write_req && (addr == 7'h5A);", "assign sm2_instr_exec = 1'b0;", "four_sms"),
    # tester: timestamp, FDEBUG, trigger
    ("TIME: IN source 100 reads 0", "pio_sm.v", "3'b100: in_src = timestamp;", "3'b100: ;", "judge"),
    ("TIME: a write doesn't zero it", "host_regs.v", "? 32'd0 : timestamp + 32'd1;", "? timestamp + 32'd1 : timestamp + 32'd1;", "judge"),
    ("FDEBUG: non-blocking PULL sets TXSTALL", "pio_sm.v", "(is_pull && instr_data[5] && !pull_skip) || ap_needed)", "(is_pull && !pull_skip) || ap_needed)", "judge"),
    ("FDEBUG: autopull stall not flagged", "pio_sm.v", "(is_pull && instr_data[5] && !pull_skip) || ap_needed)", "(is_pull && instr_data[5] && !pull_skip))", "judge"),
    ("FDEBUG: dropped non-blocking PUSH not flagged", "pio_sm.v", "rx_full && ((is_push && !push_skip) ||", "rx_full && ((is_push && instr_data[5] && !push_skip) ||", "judge"),
    ("FDEBUG: autopush stall not flagged", "pio_sm.v", "|| (to_auto && (instr_data[15:13] == 3'b010)));", ");", "judge"),
    ("FDEBUG: flags not sticky", "host_regs.v", "fd_txstall <= (fd_txstall & ~(fdebug_wr ? wdata[27:24] : 4'd0)) | tx_stall;", "fd_txstall <= tx_stall;", "judge"),
    ("FDEBUG: any write clears TXOVER", "host_regs.v", "fdebug_wr ? wdata[19:16] : 4'd0", "fdebug_wr ? 4'hF : 4'd0", "judge"),
    ("FDEBUG: TXOVER on every TXF write", "host_regs.v", "({sm3_tx_full, sm2_tx_full, sm1_tx_full, sm0_tx_full} | dst_linked)", "4'hF", "judge"),
    ("FDEBUG: RXUNDER on every RXF read", "host_regs.v", "({sm3_rx_empty, sm2_rx_empty, sm1_rx_empty, sm0_rx_empty} | src_linked)", "4'hF", "judge"),
    ("trigger ignores TRIGGER", "host_regs.v", "|(rdata_irq & trigger_mask)", "|rdata_irq", "judge"),
    ("trigger pin not driven", "project.v", "6'b000000, trigger_out}", "6'b000000, 1'b0}", "judge"),
    # FIFO links
    ("links: a full destination doesn't stop a move", "fifo_link.v", "link[0] && !rx_empty[1] && !tx_full[2];", "link[0] && !rx_empty[1];", "links"),
    ("links: moves from an empty source", "fifo_link.v", "link[1] && !rx_empty[3] && !tx_full[0];", "link[1] && !tx_full[0];", "links"),
    ("links: host still pushes to a linked TX FIFO", "fifo_link.v", "link[0] ? move_1to2 : host_tx_push[2],", "link[0] ? (move_1to2 || host_tx_push[2]) : host_tx_push[2],", "links"),
    ("links: host still pops a linked RX FIFO", "fifo_link.v", "link[1] ? move_3to0 : host_rx_pop[3],", "link[1] ? (move_3to0 || host_rx_pop[3]) : host_rx_pop[3],", "links"),
    ("links: wrong source data", "fifo_link.v", "link[0] ? rx_dout[63:32] : host_tx_din[95:64],", "link[0] ? rx_dout[31:0] : host_tx_din[95:64],", "links"),
    ("links: second pair data not switched", "fifo_link.v", "link[1] ? rx_dout[127:96] : host_tx_din[31:0]};", "host_tx_din[31:0]};", "links"),
    ("links: source flags on the wrong FIFOs", "fifo_link.v", "assign src_linked = {link[1], 1'b0, link[0], 1'b0};", "assign src_linked = {link[0], 1'b0, link[1], 1'b0};", "links"),
    ("links: destination flags on the wrong FIFOs", "host_regs.v", "wire [3:0] dst_linked = {1'b0, link[0], 1'b0, link[1]};", "wire [3:0] dst_linked = {link[1], 1'b0, link[0], 1'b0};", "links"),
    ("links: blocked host write not flagged", "host_regs.v", "({sm3_tx_full, sm2_tx_full, sm1_tx_full, sm0_tx_full} | dst_linked)", "{sm3_tx_full, sm2_tx_full, sm1_tx_full, sm0_tx_full}", "links"),
    ("links: blocked RXF read returns data", "host_regs.v", "(sm3_rx_empty || src_linked[3]) ? 32'd0", "sm3_rx_empty ? 32'd0", "links"),
    # seeded random
    ("random: IN source 101 reads 0", "pio_sm.v", "3'b101: in_src = rand_state;", "3'b101: ;", "random"),
    ("random: a stalled IN steps it", "pio_sm.v", "wire rand_step = issue && !stall &&", "wire rand_step = issue &&", "random"),
    ("random: any IN steps it", "pio_sm.v", "(instr_data[15:13] == 3'b010) && (instr_data[7:5] == 3'b101);", "(instr_data[15:13] == 3'b010);", "random"),
    ("random: first shift is 12", "pio_sm.v", "rand_state ^ (rand_state << 13)", "rand_state ^ (rand_state << 12)", "random"),
    ("random: a 0 seed is kept", "pio_sm.v", "(rand_seed == 32'd0) ? rand_default : rand_seed", "rand_seed", "random"),
    ("random: every SM resets to one seed", "pio_sm.v", "32'h2545_F491 ^ {30'd0, sm_num}", "32'h2545_F491", "random"),
    ("random: SM2 and SM3 seeds swapped", "host_regs.v", "{write_req && (addr == 7'h67), write_req && (addr == 7'h57),", "{write_req && (addr == 7'h57), write_req && (addr == 7'h67),", "random"),
    # stuffing off (helper pin 12)
    ("stuffing off ignored", "bit_stuffer.v", ".restart    ((state == STUFF) || inhibit),", ".restart    (state == STUFF),", "bad_stuffing"),
    ("pin 12 write not decoded", "pio_sm.v", "is_set_pins ? set_wmask[12:8] :\n                       (is_out_pins || is_mov_pins) ? out_wmask[12:8] : 5'd0;", "is_set_pins ? {1'b0, set_wmask[11:8]} :\n                       (is_out_pins || is_mov_pins) ? {1'b0, out_wmask[11:8]} : 5'd0;", "bad_stuffing"),
    ("stuffing off lags its write by a bit", "helper_chain.v", ".inhibit    (stuff_off_wr ? stuff_off_val : stuff_off),", ".inhibit    (stuff_off),", "bad_stuffing"),
    ("stuffing off survives a disable", "helper_chain.v", "        stuff_off <= 1'b0;", "        stuff_off <= stuff_off & rst_n;", "bad_stuffing"),
]


def run_bug(bug):
    name, filename, original, buggy, *own_filter = bug  # an optional 5th item replaces TEST_FILTER
    test_filter = own_filter[0] if own_filter else TEST_FILTER
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        ignore = shutil.ignore_patterns("sim_build", "__pycache__", "*.fst", "results.xml")
        for folder in ("src", "test", "programs", "scripts"):
            shutil.copytree(REPO / folder, root / folder, ignore=ignore)

        source = root / "src" / filename
        text = source.read_text()
        if original not in text:
            return name, "NO MATCH", []
        source.write_text(text.replace(original, buggy, 1))

        test_dir = root / "test"
        env = dict(os.environ, PWD=str(test_dir), PYTHONPATH="")
        command = ["make", "-B", f"COCOTB_TEST_FILTER={test_filter}"]
        try:
            result = subprocess.run(command, cwd=test_dir, env=env, capture_output=True, text=True, timeout=TIMEOUT_SECONDS)
        except subprocess.TimeoutExpired:
            return name, "TIMEOUT", []

        failed = [line.split()[1] for line in result.stdout.splitlines() if "** test" in line and " FAIL " in line]
        summary = [line for line in result.stdout.splitlines() if "TESTS=" in line]
        return name, ("ran" if summary else "NO RESULT"), failed


def main():
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(run_bug, BUGS))

    problems = 0
    for name, status, failed in results:
        is_control = name.startswith("control")
        if status != "ran":
            problems += 1
            print(f"PROBLEM  {name}: {status}")
        elif is_control and failed:
            problems += 1
            print(f"PROBLEM  {name}: {len(failed)} tests failed with no bug added")
        elif is_control:
            print(f"ok       {name}: all tests pass")
        elif failed:
            print(f"caught   {name}: {len(failed)} tests failed")
        else:
            problems += 1
            print(f"MISSED   {name}: every test still passed")
    print(f"\n{problems} problem(s) out of {len(results)} runs")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
