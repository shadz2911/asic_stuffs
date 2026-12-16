`default_nettype none

// Bit-serial CRC with a configurable width (1-32), polynomial and initial value.
// Per bit: feedback = top bit XOR data; shift left; XOR in poly if feedback.
// Output inversion and bit order are left to whoever reads the result.
module crc_engine (
    input wire clk,
    input wire rst_n,

    input wire [5:0]  width,  // config: CRC width in bits, 1-32
    input wire [31:0] poly,   // config: feedback taps, without the top x^width term (CRC16-USB = 0x8005)
    input wire [31:0] init,   // config: value loaded by clear

    input wire clear,         // load init: start of a new CRC (wins over w_pulse)
    input wire data,          // the bit
    input wire w_pulse,       // one pulse per bit slot
    input wire enable,        // include this bit in the CRC

    output wire [31:0] crc    // current value, bits at width and above are 0
);

reg [31:0] crc_reg;
wire [31:0] mask = (width >= 6'd32) ? 32'hFFFFFFFF : ((32'h1 << width) - 32'd1);
wire feedback;
assign feedback = crc_reg[width-1] ^ data;

always @(posedge clk) begin
    if (!rst_n) begin
        crc_reg <= 32'd0;
    end else if (clear) begin
        crc_reg <= init & mask;
    end else begin
        if (enable && w_pulse) begin
            crc_reg <= ((crc_reg << 1) ^ (feedback ? poly : 32'd0)) & mask;
        end
    end
end

assign crc = crc_reg;

endmodule
