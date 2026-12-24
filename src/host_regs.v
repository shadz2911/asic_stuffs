`default_nettype none

module host_regs (
    input wire clk,
    input wire rst_n,

    // Request bus driven by host_spi
    input wire req,
    input wire we,
    input wire [6:0] addr,
    input wire [31:0] wdata,
    output reg [31:0] rdata,

    // Imem write port
    output wire sm0_mem_we,
    output wire sm1_mem_we,
    output wire sm2_mem_we,
    output wire sm3_mem_we,
    output wire [4:0] mem_waddr,
    output wire [15:0] mem_wdata,

    // Interrrupt flags
    input wire [7:0] rdata_irq,
    output wire [7:0] clear_irq,

    // SM0 TX/RX FIFOs
    input wire [31:0] sm0_rx_dout,
    input wire sm0_rx_empty,
    input wire sm0_rx_full,
    input wire sm0_tx_empty,
    input wire sm0_tx_full,
    output wire sm0_tx_push,
    output wire [31:0] sm0_tx_din,
    output wire sm0_rx_pop,
    output reg [7:0] sm0_pindirs_init,

    // SM1 TX/RX FIFO
    input wire [31:0] sm1_rx_dout,
    input wire sm1_rx_empty,
    input wire sm1_rx_full,
    input wire sm1_tx_empty,
    input wire sm1_tx_full,
    output wire sm1_tx_push,
    output wire [31:0] sm1_tx_din,
    output wire sm1_rx_pop,
    output reg [7:0] sm1_pindirs_init,

    // SM2/SM3 TX/RX FIFOs
    input wire [31:0] sm2_rx_dout,
    input wire sm2_rx_empty,
    input wire sm2_rx_full,
    input wire sm2_tx_empty,
    input wire sm2_tx_full,
    output wire sm2_tx_push,
    output wire [31:0] sm2_tx_din,
    output wire sm2_rx_pop,
    output reg [7:0] sm2_pindirs_init,
    input wire [31:0] sm3_rx_dout,
    input wire sm3_rx_empty,
    input wire sm3_rx_full,
    input wire sm3_tx_empty,
    input wire sm3_tx_full,
    output wire sm3_tx_push,
    output wire [31:0] sm3_tx_din,
    output wire sm3_rx_pop,
    output reg [7:0] sm3_pindirs_init,

    // State machine enables
    output reg [3:0] sm_enable,

    // Per-pin output-enable inversion, like the RP2040's GPIO OEOVER = INVERT
    output reg [7:0] oe_invert,

    // SM0 config
    output reg [31:0] sm0_clkdiv,
    output reg [31:0] sm0_execctrl,
    output reg [31:0] sm0_shiftctrl,
    output reg [31:0] sm0_pinctrl,
    output reg [4:0] sm0_start_pc,
    output reg [7:0] sm0_pins_init,
    output wire [15:0] sm0_instr,
    output wire sm0_instr_exec,
    output reg [31:0] sm0_helper_ctrl,
    output reg [5:0] sm0_crc_width,
    output reg [31:0] sm0_crc_poly,

    // SM1 config
    output reg [31:0] sm1_clkdiv,
    output reg [31:0] sm1_execctrl,
    output reg [31:0] sm1_shiftctrl,
    output reg [31:0] sm1_pinctrl,
    output reg [4:0] sm1_start_pc,
    output reg [7:0] sm1_pins_init,
    output wire [15:0] sm1_instr,
    output wire sm1_instr_exec,
    output reg [31:0] sm1_helper_ctrl,
    output reg [5:0] sm1_crc_width,
    output reg [31:0] sm1_crc_poly,

    // SM2/SM3 config: plain SMs, so no HELPERCTRL or CRC registers
    output reg [31:0] sm2_clkdiv,
    output reg [31:0] sm2_execctrl,
    output reg [31:0] sm2_shiftctrl,
    output reg [31:0] sm2_pinctrl,
    output reg [4:0] sm2_start_pc,
    output reg [7:0] sm2_pins_init,
    output wire [15:0] sm2_instr,
    output wire sm2_instr_exec,
    output reg [31:0] sm3_clkdiv,
    output reg [31:0] sm3_execctrl,
    output reg [31:0] sm3_shiftctrl,
    output reg [31:0] sm3_pinctrl,
    output reg [4:0] sm3_start_pc,
    output reg [7:0] sm3_pins_init,
    output wire [15:0] sm3_instr,
    output wire sm3_instr_exec
);

// Instruction memory and write control
// assuming all requests to write instruction have 0x00XXXXX
// assuming all request to push data into TX FIFO have 'addr' == 0x30

wire write_req, read_req;
assign write_req = req && we;
assign read_req = req && !we;

wire mem_write = write_req && (addr[6:5] == 2'b00);
// wdata[19:16] picks the memories, one bit per SM; 0 writes all four
wire [3:0] mem_sel = wdata[19:16];
wire all_mems = mem_sel == 4'd0;
assign sm0_mem_we = mem_write && (all_mems || mem_sel[0]);
assign sm1_mem_we = mem_write && (all_mems || mem_sel[1]);
assign sm2_mem_we = mem_write && (all_mems || mem_sel[2]);
assign sm3_mem_we = mem_write && (all_mems || mem_sel[3]);
assign mem_waddr = addr[4:0];
assign mem_wdata = wdata[15:0];

assign sm0_tx_push = write_req && (addr == 7'h30);
assign sm0_tx_din = wdata;

assign sm1_tx_push = write_req && (addr == 7'h40);
assign sm1_tx_din = wdata;

assign sm0_rx_pop = read_req && (addr == 7'h31);

assign sm1_rx_pop = read_req && (addr == 7'h41);

assign sm0_instr_exec = write_req && (addr == 7'h3A);
assign sm0_instr = wdata[15:0];

assign sm1_instr_exec = write_req  && (addr == 7'h4A);
assign sm1_instr = wdata[15:0];

assign sm2_tx_push = write_req && (addr == 7'h50);
assign sm2_tx_din = wdata;
assign sm2_rx_pop = read_req && (addr == 7'h51);
assign sm2_instr_exec = write_req && (addr == 7'h5A);
assign sm2_instr = wdata[15:0];

assign sm3_tx_push = write_req && (addr == 7'h60);
assign sm3_tx_din = wdata;
assign sm3_rx_pop = read_req && (addr == 7'h61);
assign sm3_instr_exec = write_req && (addr == 7'h6A);
assign sm3_instr = wdata[15:0];

// rdata assignment

always @(*) begin
    case (addr)
        7'h20: rdata = {28'd0, sm_enable};
        // RP2040 FSTAT layout
        7'h21: rdata = {4'd0, sm3_tx_empty, sm2_tx_empty, sm1_tx_empty, sm0_tx_empty,
                4'd0, sm3_tx_full,  sm2_tx_full,  sm1_tx_full,  sm0_tx_full,
                4'd0, sm3_rx_empty, sm2_rx_empty, sm1_rx_empty, sm0_rx_empty,
                4'd0, sm3_rx_full,  sm2_rx_full,  sm1_rx_full,  sm0_rx_full};
        7'h22: rdata = {24'd0, rdata_irq};
        7'h23: rdata = {24'd0, oe_invert};
        7'h31: rdata = sm0_rx_empty ? 32'd0 : sm0_rx_dout;
        7'h32: rdata = sm0_clkdiv;
        7'h33: rdata = sm0_execctrl;
        7'h34: rdata = sm0_shiftctrl;
        7'h35: rdata = sm0_pinctrl;
        7'h36: rdata = {27'd0, sm0_start_pc};
        7'h38: rdata = {24'd0, sm0_pins_init};
        7'h39: rdata = {24'd0, sm0_pindirs_init};
        7'h3B: rdata = sm0_helper_ctrl;
        7'h3C: rdata = {26'd0, sm0_crc_width};
        7'h3D: rdata = sm0_crc_poly;
        7'h41: rdata = sm1_rx_empty ? 32'd0 : sm1_rx_dout;
        7'h42: rdata = sm1_clkdiv;
        7'h43: rdata = sm1_execctrl;
        7'h44: rdata = sm1_shiftctrl;
        7'h45: rdata = sm1_pinctrl;
        7'h46: rdata = {27'd0, sm1_start_pc};
        7'h48: rdata = {24'd0, sm1_pins_init};
        7'h49: rdata = {24'd0, sm1_pindirs_init};
        7'h4B: rdata = sm1_helper_ctrl;
        7'h4C: rdata = {26'd0, sm1_crc_width};
        7'h4D: rdata = sm1_crc_poly;
        7'h51: rdata = sm2_rx_empty ? 32'd0 : sm2_rx_dout;
        7'h52: rdata = sm2_clkdiv;
        7'h53: rdata = sm2_execctrl;
        7'h54: rdata = sm2_shiftctrl;
        7'h55: rdata = sm2_pinctrl;
        7'h56: rdata = {27'd0, sm2_start_pc};
        7'h58: rdata = {24'd0, sm2_pins_init};
        7'h59: rdata = {24'd0, sm2_pindirs_init};
        7'h61: rdata = sm3_rx_empty ? 32'd0 : sm3_rx_dout;
        7'h62: rdata = sm3_clkdiv;
        7'h63: rdata = sm3_execctrl;
        7'h64: rdata = sm3_shiftctrl;
        7'h65: rdata = sm3_pinctrl;
        7'h66: rdata = {27'd0, sm3_start_pc};
        7'h68: rdata = {24'd0, sm3_pins_init};
        7'h69: rdata = {24'd0, sm3_pindirs_init};
        default: rdata = 32'd0;
    endcase
end

// Interrupt clear control

assign clear_irq = (addr == 7'h22) && write_req ? wdata[7:0] : 8'd0;

// SM enable control, assume 0x20 means we are writing to enable state machines

always @(posedge clk) begin
    if (!rst_n) begin
        sm_enable <= 4'b0000;
        oe_invert <= 8'd0;  // no inversion, so every pin starts released
    end else begin
        sm_enable <= write_req && (addr == 7'h20) ? wdata[3:0] : sm_enable;
        oe_invert <= write_req && (addr == 7'h23) ? wdata[7:0] : oe_invert;
    end
end

// SM config, reset to the RP2040 defaults

always @(posedge clk) begin
    if (!rst_n) begin
        sm0_clkdiv <= 32'h0001_0000;
        sm0_execctrl <= 32'h0001_F000;
        sm0_shiftctrl <= 32'h000C_0000;
        sm0_pinctrl <= 32'h1400_0000;
        sm0_start_pc <= 5'd0;
        sm0_pins_init <= 8'hFF; // lines idle high until the host says otherwise
        sm0_pindirs_init <= 8'd0;
        sm1_clkdiv <= 32'h0001_0000;
        sm1_execctrl <= 32'h0001_F000;
        sm1_shiftctrl <= 32'h000C_0000;
        sm1_pinctrl <= 32'h1400_0000;
        sm1_start_pc <= 5'd0;
        sm1_pins_init <= 8'hFF;
        sm1_pindirs_init <= 8'd0;
        sm0_helper_ctrl <= 32'd0;  // helpers off
        sm0_crc_width <= 6'd0;
        sm0_crc_poly <= 32'd0;
        sm1_helper_ctrl <= 32'd0;
        sm1_crc_width <= 6'd0;
        sm1_crc_poly <= 32'd0;
        sm2_clkdiv <= 32'h0001_0000;
        sm2_execctrl <= 32'h0001_F000;
        sm2_shiftctrl <= 32'h000C_0000;
        sm2_pinctrl <= 32'h1400_0000;
        sm2_start_pc <= 5'd0;
        sm2_pins_init <= 8'hFF;
        sm2_pindirs_init <= 8'd0;
        sm3_clkdiv <= 32'h0001_0000;
        sm3_execctrl <= 32'h0001_F000;
        sm3_shiftctrl <= 32'h000C_0000;
        sm3_pinctrl <= 32'h1400_0000;
        sm3_start_pc <= 5'd0;
        sm3_pins_init <= 8'hFF;
        sm3_pindirs_init <= 8'd0;
    end else begin
        sm0_clkdiv <= write_req && (addr == 7'h32) ? wdata : sm0_clkdiv;
        sm0_execctrl <= write_req && (addr == 7'h33) ? wdata : sm0_execctrl;
        sm0_shiftctrl <= write_req && (addr == 7'h34) ? wdata : sm0_shiftctrl;
        sm0_pinctrl <= write_req && (addr == 7'h35) ? wdata : sm0_pinctrl;
        sm0_start_pc <= write_req && (addr == 7'h36) ? wdata[4:0] : sm0_start_pc;
        sm0_pins_init <= write_req && (addr == 7'h38) ? wdata[7:0] : sm0_pins_init;
        sm0_pindirs_init <= write_req && (addr == 7'h39) ? wdata[7:0] : sm0_pindirs_init;
        sm1_clkdiv <= write_req && (addr == 7'h42) ? wdata : sm1_clkdiv;
        sm1_execctrl <= write_req && (addr == 7'h43) ? wdata : sm1_execctrl;
        sm1_shiftctrl <= write_req && (addr == 7'h44) ? wdata : sm1_shiftctrl;
        sm1_pinctrl <= write_req && (addr == 7'h45) ? wdata : sm1_pinctrl;
        sm1_start_pc <= write_req && (addr == 7'h46) ? wdata[4:0] : sm1_start_pc;
        sm1_pins_init <= write_req && (addr == 7'h48) ? wdata[7:0] : sm1_pins_init;
        sm1_pindirs_init <= write_req && (addr == 7'h49) ? wdata[7:0] : sm1_pindirs_init;
        sm0_helper_ctrl <= write_req && (addr == 7'h3B) ? wdata : sm0_helper_ctrl;
        sm0_crc_width <= write_req && (addr == 7'h3C) ? wdata[5:0] : sm0_crc_width;
        sm0_crc_poly <= write_req && (addr == 7'h3D) ? wdata : sm0_crc_poly;
        sm1_helper_ctrl <= write_req && (addr == 7'h4B) ? wdata : sm1_helper_ctrl;
        sm1_crc_width <= write_req && (addr == 7'h4C) ? wdata[5:0] : sm1_crc_width;
        sm1_crc_poly <= write_req && (addr == 7'h4D) ? wdata : sm1_crc_poly;
        sm2_clkdiv <= write_req && (addr == 7'h52) ? wdata : sm2_clkdiv;
        sm2_execctrl <= write_req && (addr == 7'h53) ? wdata : sm2_execctrl;
        sm2_shiftctrl <= write_req && (addr == 7'h54) ? wdata : sm2_shiftctrl;
        sm2_pinctrl <= write_req && (addr == 7'h55) ? wdata : sm2_pinctrl;
        sm2_start_pc <= write_req && (addr == 7'h56) ? wdata[4:0] : sm2_start_pc;
        sm2_pins_init <= write_req && (addr == 7'h58) ? wdata[7:0] : sm2_pins_init;
        sm2_pindirs_init <= write_req && (addr == 7'h59) ? wdata[7:0] : sm2_pindirs_init;
        sm3_clkdiv <= write_req && (addr == 7'h62) ? wdata : sm3_clkdiv;
        sm3_execctrl <= write_req && (addr == 7'h63) ? wdata : sm3_execctrl;
        sm3_shiftctrl <= write_req && (addr == 7'h64) ? wdata : sm3_shiftctrl;
        sm3_pinctrl <= write_req && (addr == 7'h65) ? wdata : sm3_pinctrl;
        sm3_start_pc <= write_req && (addr == 7'h66) ? wdata[4:0] : sm3_start_pc;
        sm3_pins_init <= write_req && (addr == 7'h68) ? wdata[7:0] : sm3_pins_init;
        sm3_pindirs_init <= write_req && (addr == 7'h69) ? wdata[7:0] : sm3_pindirs_init;
    end
end

endmodule
