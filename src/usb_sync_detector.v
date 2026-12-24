`default_nettype none
 
// USB SYNC detector: at least three decoded 0s followed by a 1.
// (A full SYNC is 00000001; the slack covers lost leading bits.)
module usb_sync_detect (
    input  wire clk,
    input  wire rst_n,
    input  wire clear,     // not listening, or end of packet
    input  wire sample,    // one pulse per received bit
    input  wire bit_in,    // NRZI-decoded bit
    output reg  sync_seen  // high from the clock after SYNC until clear
);
    reg [1:0] zeros;       // consecutive 0s, stops at 3
 
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            zeros     <= 2'd0;
            sync_seen <= 1'b0;
        end else if (sample && !sync_seen) begin
            if (bit_in)
                if (zeros == 2'd3) sync_seen <= 1'b1;
                else zeros <= 2'd0;
            else if (zeros != 2'd3)
                zeros <= zeros + 2'd1;
        end
    end
endmodule