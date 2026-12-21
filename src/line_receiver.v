`default_nettype none

// Receives a differential pair (USB D+/D-): classifies J/K/SE0, recovers the bit
// clock (a sample pulse mid-bit, re-centred on every J<->K edge), and detects EOP.
module line_receiver (
    input wire clk,
    input wire rst_n,

    input wire low_speed,         // config: 1 = low-speed (J = D- high), 0 = full-speed (J = D+ high)
    input wire [15:0] bit_period, // config: clocks per bit, shared with line_driver
    input wire [15:0] sample_at,  // config: clocks from a bit's start to its sample

    input wire dp,                // D+ after sync2
    input wire dm,                // D- after sync2
    input wire enable,            // listen only while a reply is expected
    input wire k_edges_only,      // re-centre on J->K edges only (CAN: recessive->dominant)

    output wire line,             // to the NRZI decoder: J = 1, K = 0
    output wire sample,           // one pulse mid-bit: w_pulse for the decoder and un-stuffer
    output wire end_packet,       // pulse on EOP: resets the decoder and un-stuffer
    output wire active            // a packet is in progress
);

localparam IDLE = 1'b0, ACTIVE = 1'b1;
reg state;
reg prev_j;          // last J/K level seen (1 = J); SE0 doesn't change it
reg [15:0] count;    // clocks until the next mid-bit sample

// classify the wires (both high is invalid: neither J, K nor SE0)
wire is_se0 = !dp && !dm;
wire is_j = low_speed ? (dm && !dp) : (dp && !dm);
wire is_k = low_speed ? (dp && !dm) : (dm && !dp);

// a data edge is J<->K only; going into or out of SE0 isn't one
wire jk_edge = (is_j && !prev_j && !k_edges_only) || (is_k && prev_j);

// the first K after idle J is the start of SYNC
wire start = (state == IDLE) && is_k;

// a sample is due when the countdown reaches 0 (an edge this clock wins)
wire due = (state == ACTIVE) && !jk_edge && (count == 16'd0);

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        state <= IDLE;
        prev_j <= 1'b1;  // the bus idles at J
        count <= 16'd0;
    end else begin
        if (is_j || is_k)
            prev_j <= is_j;

        // re-centre on every edge (half a bit to the middle), then a whole bit per sample
        if (start || ((state == ACTIVE) && jk_edge))
            count <= sample_at - 16'd1;
        else if (due)
            count <= bit_period - 16'd1;
        else if (count != 16'd0)
            count <= count - 16'd1;

        // idle -> active on SYNC's first K; back to idle when a sample sees SE0 (EOP)
        if (start)
            state <= ACTIVE;
        else if (due && is_se0)
            state <= IDLE;
    end
end

assign line = is_j;
assign sample = due && !is_se0;
assign end_packet = due && is_se0;
assign active = (state == ACTIVE);

endmodule
