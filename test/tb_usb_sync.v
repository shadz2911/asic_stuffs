`timescale 1ns/1ns
`default_nettype none

// Checks that helper_chain swallows USB SYNC and delivers only what follows.
module tb_usb_sync;
    reg clk = 0, rst_n = 0, low_speed = 0, listen_wr = 0, rx_consume = 0;
    reg dp = 1, dm = 0, level = 1;
    reg [15:0] bit_period = 4;
    reg [2:0]  stuff_count = 0;
    wire tx_hold, can_sending, drv_dp, drv_dm, drv_oe;
    wire [5:0]  rd_pins;
    wire [31:0] crc;

    always #5 clk = ~clk;

    helper_chain dut (
        .clk(clk), .rst_n(rst_n), .enable(1'b1), .helper_en(1'b1), .nrzi_en(1'b1),
        .low_speed(low_speed), .single_ended(1'b0), .ack_en(1'b0),
        .stuff_count(stuff_count), .both(1'b0), .dp_pin(3'd0),
        .bit_period(bit_period), .sample_point(4'd0),
        .crc_width(6'd16), .crc_poly(32'h8005),
        .tx_slot(1'b0), .tx_bit(1'b0), .eop_slot(1'b0), .eop_req(1'b0),
        .crc_en_wr(1'b0), .crc_en_val(1'b0),
        .listen_wr(listen_wr), .listen_val(1'b1), .rx_consume(rx_consume),
        .crc_load(1'b0), .crc_load_val(32'd0),
        .pins_in({6'd0, dm, dp}), .other_sending(1'b0),
        .tx_hold(tx_hold), .rd_pins(rd_pins), .crc(crc), .can_sending(can_sending),
        .drv_dp(drv_dp), .drv_dm(drv_dm), .drv_oe(drv_oe)
    );

    // Acts like the SM: reads each bit as soon as it is ready
    reg [31:0] got;
    integer count = 0, fails = 0, early_crc = 0, i, speed, stuff;
    always @(negedge clk) begin
        if (rx_consume)
            rx_consume <= 0;
        else if (rd_pins[1] && !rd_pins[2]) begin
            got <= {rd_pins[0], got[31:1]};
            count <= count + 1;
            rx_consume <= 1;
        end
    end

    // The CRC must not be fed SYNC bits either
    always @(posedge clk)
        if (dut.u_crc.w_pulse && !dut.sync_seen) early_crc = early_crc + 1;

    task drive(input j, input se0);
        begin
            @(negedge clk);
            dp = se0 ? 1'b0 : (j ^ low_speed);
            dm = se0 ? 1'b0 : (~j ^ low_speed);
            repeat (bit_period - 1) @(negedge clk);
        end
    endtask

    task send(input b);  // NRZI: a 0 toggles the line, a 1 holds it
        begin
            if (!b) level = ~level;
            drive(level, 0);
        end
    endtask

    // skip = SYNC bits lost from the front; glitch = a one-bit K before the packet
    task packet(input integer skip, input glitch);
        begin
            repeat (4) drive(1, 0);
            @(negedge clk) listen_wr = 1;
            @(negedge clk) listen_wr = 0;
            count = 0;
            if (glitch) begin drive(0, 0); repeat (12) drive(1, 0); end
            level = (skip % 2 == 0);  // line level just before the first bit sent
            for (i = skip; i < 8; i = i + 1) send(i == 7);
            for (i = 0; i < 16; i = i + 1) send(16'h5AC3 >> i);  // PID C3, data 5A
            drive(0, 1); drive(0, 1);
            repeat (8) drive(1, 0);
            if (count != 16 || got[31:16] !== 16'h5AC3) begin
                fails = fails + 1;
                $display("FAIL speed=%0d stuff=%0d skip=%0d glitch=%0d: %0d bits, %h",
                         low_speed, stuff_count, skip, glitch, count, got[31:16]);
            end
        end
    endtask

    initial begin
        for (speed = 0; speed < 2; speed = speed + 1)
            for (stuff = 0; stuff < 2; stuff = stuff + 1) begin
                rst_n = 0;
                low_speed = speed;
                bit_period = speed ? 32 : 4;
                stuff_count = stuff ? 6 : 0;
                dp = ~low_speed; dm = low_speed;
                repeat (4) @(negedge clk);
                rst_n = 1;
                packet(0, 0);
                packet(2, 0);
                packet(4, 0);
                if (!stuff) packet(0, 1);
            end
        if (early_crc != 0) begin
            fails = fails + 1;
            $display("FAIL: CRC fed %0d bits before SYNC ended", early_crc);
        end
        if (fails == 0) $display("PASS");
        else $display("%0d check(s) failed", fails);
        $finish;
    end
endmodule
