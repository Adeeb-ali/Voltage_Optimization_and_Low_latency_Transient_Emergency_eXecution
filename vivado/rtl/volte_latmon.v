// VOLTE latency monitor (hand-written Verilog).
// Sits on the direct-wire fast path between the virtual motor and the engine as two
// AXI-Stream pass-throughs, and measures, in clock cycles, the time from the engine
// accepting a state packet to the engine presenting its decision.
//   lat_out   = {max_latency[15:0], last_latency[15:0]}
//   count_out = number of decisions measured since the last clear
// A '1' on clear resets max and count (driven from an AXI GPIO output).
`timescale 1ns / 1ps
module volte_latmon (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axis_st:m_axis_st:s_axis_dec:m_axis_dec, ASSOCIATED_RESET aresetn, FREQ_HZ 100000000" *)
    input  wire         aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         aresetn,
    // state packets: virtual motor -> engine
    input  wire [159:0] s_axis_st_tdata,
    input  wire         s_axis_st_tvalid,
    output wire         s_axis_st_tready,
    output wire [159:0] m_axis_st_tdata,
    output wire         m_axis_st_tvalid,
    input  wire         m_axis_st_tready,
    // decision packets: engine -> virtual motor
    input  wire [31:0]  s_axis_dec_tdata,
    input  wire         s_axis_dec_tvalid,
    output wire         s_axis_dec_tready,
    output wire [31:0]  m_axis_dec_tdata,
    output wire         m_axis_dec_tvalid,
    input  wire         m_axis_dec_tready,
    // measurement
    input  wire         clear,
    output wire [31:0]  lat_out,
    output wire [31:0]  count_out
);
    // pure pass-through (no added latency on the fast path)
    assign m_axis_st_tdata   = s_axis_st_tdata;
    assign m_axis_st_tvalid  = s_axis_st_tvalid;
    assign s_axis_st_tready  = m_axis_st_tready;
    assign m_axis_dec_tdata  = s_axis_dec_tdata;
    assign m_axis_dec_tvalid = s_axis_dec_tvalid;
    assign s_axis_dec_tready = m_axis_dec_tready;

    wire st_fire  = s_axis_st_tvalid & m_axis_st_tready;     // engine accepted a state
    wire dec_seen = s_axis_dec_tvalid;                        // engine presents its decision

    reg        busy;
    reg [15:0] cnt, last_lat, max_lat;
    reg [31:0] count;

    always @(posedge aclk) begin
        if (!aresetn) begin
            busy <= 1'b0; cnt <= 16'd0; last_lat <= 16'd0; max_lat <= 16'd0; count <= 32'd0;
        end else begin
            if (clear) begin
                max_lat <= 16'd0; count <= 32'd0;
            end
            if (st_fire && !busy) begin
                busy <= 1'b1;
                cnt  <= 16'd1;
            end else if (busy && dec_seen) begin
                busy     <= 1'b0;
                last_lat <= cnt;
                if (!clear && cnt > max_lat) max_lat <= cnt;
                if (!clear) count <= count + 32'd1;
            end else if (busy && cnt != 16'hFFFF) begin
                cnt <= cnt + 16'd1;
            end
        end
    end

    assign lat_out   = {max_lat, last_lat};
    assign count_out = count;
endmodule
