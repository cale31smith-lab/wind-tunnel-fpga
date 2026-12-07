`timescale 1ns/1ps
// ============================================================================
// vga_text.v - on-screen text for the VGA UI  (GENERATED - do not edit)
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
// Made by python/gen_vga_text.py. Change the layout there and re-run.
//
// Draws: top panel (big live RPM / setpoint / duty, mode, gains, status or
// step-test results, legend), RPM labels on the left axis, time labels on
// the bottom axis. Font: GNU Unifont 8x16 (GPLv2+ w/ font exception, OFL 1.1).
//
// Live numbers: on each 'latch' pulse (4 Hz) the 10 values are copied and
// converted to decimal one at a time by a shift-and-add-3 (double dabble)
// FSM, 16 clocks per value. Leading zeros become blanks.
//
// Pipeline (advances on pix_en), lined up with stripchart.v:
//   S0 x,y in -> S1 which text line / column / glyph row
//   -> S2 character code (template + live digits) -> S3 font pixel
// Outputs are stage-3 registers: text_on, text_rgb, panel (= top panel area).
// ============================================================================
module vga_text (
	input             clk,
	input             rst,          // active-low
	input             pix_en,
	input      [9:0]  x,            // stage 0, from vga_timing
	input      [9:0]  y,
	input             latch,        // 1-clk pulse: grab new values (4 Hz)
	input      [15:0] v_rpm,
	input      [15:0] v_set,
	input      [15:0] v_duty,
	input      [15:0] v_kp,
	input      [15:0] v_ki,
	input      [15:0] v_kd,
	input      [15:0] v_rise,
	input      [15:0] v_os,
	input      [15:0] v_settle,
	input      [15:0] v_err,
	input      [1:0]  mode,         // 0 MANUAL, 1 CLOSED LOOP, 2 STEP TEST, 3 AUTOTUNE
	input             step_done,
	input             tune_ok,
	output reg        text_on,      // stage 3: 1 = draw a text pixel here
	output reg [23:0] text_rgb,
	output reg        panel         // stage 3: 1 = inside the top panel
);

parameter Y_ZERO = 465;           // graph 0 RPM row (axis labels line up with it)
parameter PANEL_H = 82;           // top panel height in rows

/* ---------------- 1. latch values + binary -> decimal ---------------- */
localparam NF = 10;
reg [15:0] val [0:NF-1];
reg [7:0]  chr [0:NF*5-1];        // ASCII digit or blank, 5 per field
reg [3:0]  fidx;
reg [4:0]  step;
reg [35:0] dd;                    // {bcd[19:0], bin[15:0]}
reg        busy;
wire [19:0] bcd_now = dd[35:16];

/* add 3 to any BCD digit >= 5, then shift left */
function [35:0] dd_step(input [35:0] d);
	reg [35:0] t;
	integer i;
	begin
		t = d;
		for (i = 0; i < 5; i = i + 1)
			if (t[16+4*i +: 4] >= 4'd5)
				t[16+4*i +: 4] = t[16+4*i +: 4] + 4'd3;
		dd_step = t << 1;
	end
endfunction

wire is_gain = (fidx == 4'd3) || (fidx == 4'd4) || (fidx == 4'd5);

integer n;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		busy <= 1'b0; fidx <= 4'd0; step <= 5'd0; dd <= 36'd0;
		for (n = 0; n < NF; n = n + 1) val[n] <= 16'd0;
		for (n = 0; n < NF*5; n = n + 1) chr[n] <= 8'h20;
	end
	else if (latch == 1'b1 && busy == 1'b0)
	begin
		val[0] <= v_rpm;
		val[1] <= v_set;
		val[2] <= v_duty;
		val[3] <= v_kp;
		val[4] <= v_ki;
		val[5] <= v_kd;
		val[6] <= v_rise;
		val[7] <= v_os;
		val[8] <= v_settle;
		val[9] <= v_err;
		fidx <= 4'd0; step <= 5'd0; busy <= 1'b1;
		dd <= {20'd0, v_rpm};
	end
	else if (busy == 1'b1)
	begin
		if (step != 5'd16)
		begin
			dd   <= dd_step(dd);
			step <= step + 5'd1;
		end
		else
		begin
			/* store 5 characters; blank leading zeros (gains: keep d2.d1d0) */
			chr[fidx*5+0] <= (bcd_now[19:16] == 4'd0)                         ? 8'h20 : {4'h3, bcd_now[19:16]};
			chr[fidx*5+1] <= (bcd_now[19:12] == 8'd0)                         ? 8'h20 : {4'h3, bcd_now[15:12]};
			chr[fidx*5+2] <= (bcd_now[19:8]  == 12'd0 && !is_gain)            ? 8'h20 : {4'h3, bcd_now[11:8]};
			chr[fidx*5+3] <= (bcd_now[19:4]  == 16'd0 && !is_gain)            ? 8'h20 : {4'h3, bcd_now[7:4]};
			chr[fidx*5+4] <= {4'h3, bcd_now[3:0]};
			if (fidx == NF - 1)
				busy <= 1'b0;
			else
			begin
				fidx <= fidx + 4'd1;
				step <= 5'd0;
				dd   <= {20'd0, val[fidx + 4'd1]};
			end
		end
	end
end

/* ---------------- 2. stage 0 -> 1: which line / column / glyph row ---------------- */
localparam [4:0] L_LABELS = 5'd0,
                 L_BIG = 5'd1,
                 L_BIG_MANUAL = 5'd2,
                 L_MODE0 = 5'd3,
                 L_MODE1 = 5'd4,
                 L_MODE2 = 5'd5,
                 L_MODE3 = 5'd6,
                 L_ST_MANUAL = 5'd7,
                 L_ST_DEFAULT = 5'd8,
                 L_ST_TUNED = 5'd9,
                 L_ST_STEPRUN = 5'd10,
                 L_ST_STEPDONE = 5'd11,
                 L_ST_TUNE = 5'd12,
                 L_BOTTOM = 5'd13,
                 L_AXIS0 = 5'd14,
                 L_AXIS1 = 5'd15,
                 L_AXIS2 = 5'd16,
                 L_AXIS3 = 5'd17,
                 L_AXIS4 = 5'd18,
                 L_AXIS5 = 5'd19,
                 L_AXIS6 = 5'd20,
                 L_AXIS7 = 5'd21,
                 L_AXIS8 = 5'd22,
                 L_AXIS9 = 5'd23;
localparam [4:0] L_NONE = 5'd31;

reg [4:0] line_s0;
reg [6:0] col_s0;
reg [3:0] grow_s0;
reg [2:0] gcol_s0;
always @(*)
begin
	line_s0 = L_NONE;
	col_s0  = x[9:3];
	grow_s0 = y[3:0];
	gcol_s0 = x[2:0];
	if (y < 10'd16)
		line_s0 = L_LABELS;
	else if (y < 10'd48)
	begin                                        // 2x text: 16 x 32 cells
		line_s0 = (mode == 2'd0) ? L_BIG_MANUAL : L_BIG;
		col_s0  = {1'b0, x[9:4]};
		grow_s0 = y[4:1] - 4'd8;                    // (y - 16) / 2
		gcol_s0 = x[3:1];
	end
	else if (y < 10'd64)
		line_s0 = (mode == 2'd0) ? L_MODE0 : (mode == 2'd1) ? L_MODE1 : (mode == 2'd2) ? L_MODE2 : L_MODE3;
	else if (y < 10'd80)
		line_s0 = (mode == 2'd0) ? L_ST_MANUAL :
		          (mode == 2'd1) ? (tune_ok ? L_ST_TUNED : L_ST_DEFAULT) :
		          (mode == 2'd2) ? (step_done ? L_ST_STEPDONE : L_ST_STEPRUN) : L_ST_TUNE;
	else if (x < 10'd40)
	begin                                        // left axis: label k centered on row Y_ZERO - 40k
		if (y >= 10'd96 && y < 10'd112) begin line_s0 = L_AXIS9; grow_s0 = y - 10'd96; end
		else if (y >= 10'd136 && y < 10'd152) begin line_s0 = L_AXIS8; grow_s0 = y - 10'd136; end
		else if (y >= 10'd176 && y < 10'd192) begin line_s0 = L_AXIS7; grow_s0 = y - 10'd176; end
		else if (y >= 10'd216 && y < 10'd232) begin line_s0 = L_AXIS6; grow_s0 = y - 10'd216; end
		else if (y >= 10'd256 && y < 10'd272) begin line_s0 = L_AXIS5; grow_s0 = y - 10'd256; end
		else if (y >= 10'd296 && y < 10'd312) begin line_s0 = L_AXIS4; grow_s0 = y - 10'd296; end
		else if (y >= 10'd336 && y < 10'd352) begin line_s0 = L_AXIS3; grow_s0 = y - 10'd336; end
		else if (y >= 10'd376 && y < 10'd392) begin line_s0 = L_AXIS2; grow_s0 = y - 10'd376; end
		else if (y >= 10'd416 && y < 10'd432) begin line_s0 = L_AXIS1; grow_s0 = y - 10'd416; end
		else if (y >= 10'd456 && y < 10'd472) begin line_s0 = L_AXIS0; grow_s0 = y - 10'd456; end
	end
	else if (y >= 10'd464)
	begin
		line_s0 = L_BOTTOM;
		grow_s0 = y - 10'd464;
	end
end

reg [4:0] line_s1;  reg [6:0] col_s1;  reg [3:0] grow_s1;  reg [2:0] gcol_s1;  reg panel_s1;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		line_s1 <= L_NONE; col_s1 <= 7'd0; grow_s1 <= 4'd0; gcol_s1 <= 3'd0; panel_s1 <= 1'b0;
	end
	else if (pix_en == 1'b1)
	begin
		line_s1 <= line_s0; col_s1 <= col_s0; grow_s1 <= grow_s0; gcol_s1 <= gcol_s0;
		panel_s1 <= (y < PANEL_H);
	end
end

/* ---------------- 3. stage 1 -> 2: character code + color ---------------- */
reg [10:0] tc;      // {color[2:0], code[7:0]}
always @(*)
begin
	case ({line_s1, col_s1})
		{5'd0, 7'd2}: tc = {3'd7, 8'h4D};
		{5'd0, 7'd3}: tc = {3'd7, 8'h65};
		{5'd0, 7'd4}: tc = {3'd7, 8'h61};
		{5'd0, 7'd5}: tc = {3'd7, 8'h73};
		{5'd0, 7'd6}: tc = {3'd7, 8'h75};
		{5'd0, 7'd7}: tc = {3'd7, 8'h72};
		{5'd0, 7'd8}: tc = {3'd7, 8'h65};
		{5'd0, 7'd9}: tc = {3'd7, 8'h64};
		{5'd0, 7'd11}: tc = {3'd7, 8'h73};
		{5'd0, 7'd12}: tc = {3'd7, 8'h70};
		{5'd0, 7'd13}: tc = {3'd7, 8'h65};
		{5'd0, 7'd14}: tc = {3'd7, 8'h65};
		{5'd0, 7'd15}: tc = {3'd7, 8'h64};
		{5'd0, 7'd17}: tc = {3'd7, 8'h28};
		{5'd0, 7'd18}: tc = {3'd7, 8'h52};
		{5'd0, 7'd19}: tc = {3'd7, 8'h50};
		{5'd0, 7'd20}: tc = {3'd7, 8'h4D};
		{5'd0, 7'd21}: tc = {3'd7, 8'h29};
		{5'd0, 7'd28}: tc = {3'd7, 8'h53};
		{5'd0, 7'd29}: tc = {3'd7, 8'h65};
		{5'd0, 7'd30}: tc = {3'd7, 8'h74};
		{5'd0, 7'd31}: tc = {3'd7, 8'h70};
		{5'd0, 7'd32}: tc = {3'd7, 8'h6F};
		{5'd0, 7'd33}: tc = {3'd7, 8'h69};
		{5'd0, 7'd34}: tc = {3'd7, 8'h6E};
		{5'd0, 7'd35}: tc = {3'd7, 8'h74};
		{5'd0, 7'd37}: tc = {3'd7, 8'h28};
		{5'd0, 7'd38}: tc = {3'd7, 8'h52};
		{5'd0, 7'd39}: tc = {3'd7, 8'h50};
		{5'd0, 7'd40}: tc = {3'd7, 8'h4D};
		{5'd0, 7'd41}: tc = {3'd7, 8'h29};
		{5'd0, 7'd56}: tc = {3'd7, 8'h46};
		{5'd0, 7'd57}: tc = {3'd7, 8'h61};
		{5'd0, 7'd58}: tc = {3'd7, 8'h6E};
		{5'd0, 7'd60}: tc = {3'd7, 8'h64};
		{5'd0, 7'd61}: tc = {3'd7, 8'h75};
		{5'd0, 7'd62}: tc = {3'd7, 8'h74};
		{5'd0, 7'd63}: tc = {3'd7, 8'h79};
		{5'd1, 7'd1}: tc = {3'd1, 8'h81};
		{5'd1, 7'd2}: tc = {3'd1, 8'h82};
		{5'd1, 7'd3}: tc = {3'd1, 8'h83};
		{5'd1, 7'd4}: tc = {3'd1, 8'h84};
		{5'd1, 7'd14}: tc = {3'd2, 8'h89};
		{5'd1, 7'd15}: tc = {3'd2, 8'h8A};
		{5'd1, 7'd16}: tc = {3'd2, 8'h8B};
		{5'd1, 7'd17}: tc = {3'd2, 8'h8C};
		{5'd1, 7'd28}: tc = {3'd3, 8'h92};
		{5'd1, 7'd29}: tc = {3'd3, 8'h93};
		{5'd1, 7'd30}: tc = {3'd3, 8'h94};
		{5'd1, 7'd31}: tc = {3'd3, 8'h25};
		{5'd2, 7'd1}: tc = {3'd1, 8'h81};
		{5'd2, 7'd2}: tc = {3'd1, 8'h82};
		{5'd2, 7'd3}: tc = {3'd1, 8'h83};
		{5'd2, 7'd4}: tc = {3'd1, 8'h84};
		{5'd2, 7'd15}: tc = {3'd4, 8'h6F};
		{5'd2, 7'd16}: tc = {3'd4, 8'h66};
		{5'd2, 7'd17}: tc = {3'd4, 8'h66};
		{5'd2, 7'd28}: tc = {3'd3, 8'h92};
		{5'd2, 7'd29}: tc = {3'd3, 8'h93};
		{5'd2, 7'd30}: tc = {3'd3, 8'h94};
		{5'd2, 7'd31}: tc = {3'd3, 8'h25};
		{5'd3, 7'd2}: tc = {3'd4, 8'h4D};
		{5'd3, 7'd3}: tc = {3'd4, 8'h6F};
		{5'd3, 7'd4}: tc = {3'd4, 8'h64};
		{5'd3, 7'd5}: tc = {3'd4, 8'h65};
		{5'd3, 7'd6}: tc = {3'd4, 8'h3A};
		{5'd3, 7'd8}: tc = {3'd0, 8'h4D};
		{5'd3, 7'd9}: tc = {3'd0, 8'h41};
		{5'd3, 7'd10}: tc = {3'd0, 8'h4E};
		{5'd3, 7'd11}: tc = {3'd0, 8'h55};
		{5'd3, 7'd12}: tc = {3'd0, 8'h41};
		{5'd3, 7'd13}: tc = {3'd0, 8'h4C};
		{5'd3, 7'd48}: tc = {3'd4, 8'h4B};
		{5'd3, 7'd49}: tc = {3'd4, 8'h70};
		{5'd3, 7'd51}: tc = {3'd0, 8'h98};
		{5'd3, 7'd52}: tc = {3'd0, 8'h99};
		{5'd3, 7'd53}: tc = {3'd0, 8'h9A};
		{5'd3, 7'd54}: tc = {3'd0, 8'h2E};
		{5'd3, 7'd55}: tc = {3'd0, 8'h9B};
		{5'd3, 7'd56}: tc = {3'd0, 8'h9C};
		{5'd3, 7'd59}: tc = {3'd4, 8'h4B};
		{5'd3, 7'd60}: tc = {3'd4, 8'h69};
		{5'd3, 7'd62}: tc = {3'd0, 8'hA0};
		{5'd3, 7'd63}: tc = {3'd0, 8'hA1};
		{5'd3, 7'd64}: tc = {3'd0, 8'hA2};
		{5'd3, 7'd65}: tc = {3'd0, 8'h2E};
		{5'd3, 7'd66}: tc = {3'd0, 8'hA3};
		{5'd3, 7'd67}: tc = {3'd0, 8'hA4};
		{5'd3, 7'd70}: tc = {3'd4, 8'h4B};
		{5'd3, 7'd71}: tc = {3'd4, 8'h64};
		{5'd3, 7'd73}: tc = {3'd0, 8'hA8};
		{5'd3, 7'd74}: tc = {3'd0, 8'hA9};
		{5'd3, 7'd75}: tc = {3'd0, 8'hAA};
		{5'd3, 7'd76}: tc = {3'd0, 8'h2E};
		{5'd3, 7'd77}: tc = {3'd0, 8'hAB};
		{5'd3, 7'd78}: tc = {3'd0, 8'hAC};
		{5'd4, 7'd2}: tc = {3'd4, 8'h4D};
		{5'd4, 7'd3}: tc = {3'd4, 8'h6F};
		{5'd4, 7'd4}: tc = {3'd4, 8'h64};
		{5'd4, 7'd5}: tc = {3'd4, 8'h65};
		{5'd4, 7'd6}: tc = {3'd4, 8'h3A};
		{5'd4, 7'd8}: tc = {3'd5, 8'h43};
		{5'd4, 7'd9}: tc = {3'd5, 8'h4C};
		{5'd4, 7'd10}: tc = {3'd5, 8'h4F};
		{5'd4, 7'd11}: tc = {3'd5, 8'h53};
		{5'd4, 7'd12}: tc = {3'd5, 8'h45};
		{5'd4, 7'd13}: tc = {3'd5, 8'h44};
		{5'd4, 7'd15}: tc = {3'd5, 8'h4C};
		{5'd4, 7'd16}: tc = {3'd5, 8'h4F};
		{5'd4, 7'd17}: tc = {3'd5, 8'h4F};
		{5'd4, 7'd18}: tc = {3'd5, 8'h50};
		{5'd4, 7'd20}: tc = {3'd5, 8'h28};
		{5'd4, 7'd21}: tc = {3'd5, 8'h50};
		{5'd4, 7'd22}: tc = {3'd5, 8'h49};
		{5'd4, 7'd23}: tc = {3'd5, 8'h44};
		{5'd4, 7'd24}: tc = {3'd5, 8'h29};
		{5'd4, 7'd48}: tc = {3'd4, 8'h4B};
		{5'd4, 7'd49}: tc = {3'd4, 8'h70};
		{5'd4, 7'd51}: tc = {3'd0, 8'h98};
		{5'd4, 7'd52}: tc = {3'd0, 8'h99};
		{5'd4, 7'd53}: tc = {3'd0, 8'h9A};
		{5'd4, 7'd54}: tc = {3'd0, 8'h2E};
		{5'd4, 7'd55}: tc = {3'd0, 8'h9B};
		{5'd4, 7'd56}: tc = {3'd0, 8'h9C};
		{5'd4, 7'd59}: tc = {3'd4, 8'h4B};
		{5'd4, 7'd60}: tc = {3'd4, 8'h69};
		{5'd4, 7'd62}: tc = {3'd0, 8'hA0};
		{5'd4, 7'd63}: tc = {3'd0, 8'hA1};
		{5'd4, 7'd64}: tc = {3'd0, 8'hA2};
		{5'd4, 7'd65}: tc = {3'd0, 8'h2E};
		{5'd4, 7'd66}: tc = {3'd0, 8'hA3};
		{5'd4, 7'd67}: tc = {3'd0, 8'hA4};
		{5'd4, 7'd70}: tc = {3'd4, 8'h4B};
		{5'd4, 7'd71}: tc = {3'd4, 8'h64};
		{5'd4, 7'd73}: tc = {3'd0, 8'hA8};
		{5'd4, 7'd74}: tc = {3'd0, 8'hA9};
		{5'd4, 7'd75}: tc = {3'd0, 8'hAA};
		{5'd4, 7'd76}: tc = {3'd0, 8'h2E};
		{5'd4, 7'd77}: tc = {3'd0, 8'hAB};
		{5'd4, 7'd78}: tc = {3'd0, 8'hAC};
		{5'd5, 7'd2}: tc = {3'd4, 8'h4D};
		{5'd5, 7'd3}: tc = {3'd4, 8'h6F};
		{5'd5, 7'd4}: tc = {3'd4, 8'h64};
		{5'd5, 7'd5}: tc = {3'd4, 8'h65};
		{5'd5, 7'd6}: tc = {3'd4, 8'h3A};
		{5'd5, 7'd8}: tc = {3'd3, 8'h53};
		{5'd5, 7'd9}: tc = {3'd3, 8'h54};
		{5'd5, 7'd10}: tc = {3'd3, 8'h45};
		{5'd5, 7'd11}: tc = {3'd3, 8'h50};
		{5'd5, 7'd13}: tc = {3'd3, 8'h54};
		{5'd5, 7'd14}: tc = {3'd3, 8'h45};
		{5'd5, 7'd15}: tc = {3'd3, 8'h53};
		{5'd5, 7'd16}: tc = {3'd3, 8'h54};
		{5'd5, 7'd48}: tc = {3'd4, 8'h4B};
		{5'd5, 7'd49}: tc = {3'd4, 8'h70};
		{5'd5, 7'd51}: tc = {3'd0, 8'h98};
		{5'd5, 7'd52}: tc = {3'd0, 8'h99};
		{5'd5, 7'd53}: tc = {3'd0, 8'h9A};
		{5'd5, 7'd54}: tc = {3'd0, 8'h2E};
		{5'd5, 7'd55}: tc = {3'd0, 8'h9B};
		{5'd5, 7'd56}: tc = {3'd0, 8'h9C};
		{5'd5, 7'd59}: tc = {3'd4, 8'h4B};
		{5'd5, 7'd60}: tc = {3'd4, 8'h69};
		{5'd5, 7'd62}: tc = {3'd0, 8'hA0};
		{5'd5, 7'd63}: tc = {3'd0, 8'hA1};
		{5'd5, 7'd64}: tc = {3'd0, 8'hA2};
		{5'd5, 7'd65}: tc = {3'd0, 8'h2E};
		{5'd5, 7'd66}: tc = {3'd0, 8'hA3};
		{5'd5, 7'd67}: tc = {3'd0, 8'hA4};
		{5'd5, 7'd70}: tc = {3'd4, 8'h4B};
		{5'd5, 7'd71}: tc = {3'd4, 8'h64};
		{5'd5, 7'd73}: tc = {3'd0, 8'hA8};
		{5'd5, 7'd74}: tc = {3'd0, 8'hA9};
		{5'd5, 7'd75}: tc = {3'd0, 8'hAA};
		{5'd5, 7'd76}: tc = {3'd0, 8'h2E};
		{5'd5, 7'd77}: tc = {3'd0, 8'hAB};
		{5'd5, 7'd78}: tc = {3'd0, 8'hAC};
		{5'd6, 7'd2}: tc = {3'd4, 8'h4D};
		{5'd6, 7'd3}: tc = {3'd4, 8'h6F};
		{5'd6, 7'd4}: tc = {3'd4, 8'h64};
		{5'd6, 7'd5}: tc = {3'd4, 8'h65};
		{5'd6, 7'd6}: tc = {3'd4, 8'h3A};
		{5'd6, 7'd8}: tc = {3'd6, 8'h41};
		{5'd6, 7'd9}: tc = {3'd6, 8'h55};
		{5'd6, 7'd10}: tc = {3'd6, 8'h54};
		{5'd6, 7'd11}: tc = {3'd6, 8'h4F};
		{5'd6, 7'd12}: tc = {3'd6, 8'h54};
		{5'd6, 7'd13}: tc = {3'd6, 8'h55};
		{5'd6, 7'd14}: tc = {3'd6, 8'h4E};
		{5'd6, 7'd15}: tc = {3'd6, 8'h45};
		{5'd6, 7'd48}: tc = {3'd4, 8'h4B};
		{5'd6, 7'd49}: tc = {3'd4, 8'h70};
		{5'd6, 7'd51}: tc = {3'd0, 8'h98};
		{5'd6, 7'd52}: tc = {3'd0, 8'h99};
		{5'd6, 7'd53}: tc = {3'd0, 8'h9A};
		{5'd6, 7'd54}: tc = {3'd0, 8'h2E};
		{5'd6, 7'd55}: tc = {3'd0, 8'h9B};
		{5'd6, 7'd56}: tc = {3'd0, 8'h9C};
		{5'd6, 7'd59}: tc = {3'd4, 8'h4B};
		{5'd6, 7'd60}: tc = {3'd4, 8'h69};
		{5'd6, 7'd62}: tc = {3'd0, 8'hA0};
		{5'd6, 7'd63}: tc = {3'd0, 8'hA1};
		{5'd6, 7'd64}: tc = {3'd0, 8'hA2};
		{5'd6, 7'd65}: tc = {3'd0, 8'h2E};
		{5'd6, 7'd66}: tc = {3'd0, 8'hA3};
		{5'd6, 7'd67}: tc = {3'd0, 8'hA4};
		{5'd6, 7'd70}: tc = {3'd4, 8'h4B};
		{5'd6, 7'd71}: tc = {3'd4, 8'h64};
		{5'd6, 7'd73}: tc = {3'd0, 8'hA8};
		{5'd6, 7'd74}: tc = {3'd0, 8'hA9};
		{5'd6, 7'd75}: tc = {3'd0, 8'hAA};
		{5'd6, 7'd76}: tc = {3'd0, 8'h2E};
		{5'd6, 7'd77}: tc = {3'd0, 8'hAB};
		{5'd6, 7'd78}: tc = {3'd0, 8'hAC};
		{5'd7, 7'd2}: tc = {3'd4, 8'h53};
		{5'd7, 7'd3}: tc = {3'd4, 8'h57};
		{5'd7, 7'd4}: tc = {3'd4, 8'h5B};
		{5'd7, 7'd5}: tc = {3'd4, 8'h36};
		{5'd7, 7'd6}: tc = {3'd4, 8'h3A};
		{5'd7, 7'd7}: tc = {3'd4, 8'h30};
		{5'd7, 7'd8}: tc = {3'd4, 8'h5D};
		{5'd7, 7'd10}: tc = {3'd4, 8'h3D};
		{5'd7, 7'd12}: tc = {3'd4, 8'h64};
		{5'd7, 7'd13}: tc = {3'd4, 8'h75};
		{5'd7, 7'd14}: tc = {3'd4, 8'h74};
		{5'd7, 7'd15}: tc = {3'd4, 8'h79};
		{5'd7, 7'd17}: tc = {3'd4, 8'h25};
		{5'd7, 7'd22}: tc = {3'd4, 8'h4B};
		{5'd7, 7'd23}: tc = {3'd4, 8'h45};
		{5'd7, 7'd24}: tc = {3'd4, 8'h59};
		{5'd7, 7'd25}: tc = {3'd4, 8'h31};
		{5'd7, 7'd27}: tc = {3'd4, 8'h3D};
		{5'd7, 7'd29}: tc = {3'd4, 8'h6E};
		{5'd7, 7'd30}: tc = {3'd4, 8'h65};
		{5'd7, 7'd31}: tc = {3'd4, 8'h78};
		{5'd7, 7'd32}: tc = {3'd4, 8'h74};
		{5'd7, 7'd34}: tc = {3'd4, 8'h6D};
		{5'd7, 7'd35}: tc = {3'd4, 8'h6F};
		{5'd7, 7'd36}: tc = {3'd4, 8'h64};
		{5'd7, 7'd37}: tc = {3'd4, 8'h65};
		{5'd7, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd7, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd7, 7'd61}: tc = {3'd4, 8'h52};
		{5'd7, 7'd62}: tc = {3'd4, 8'h50};
		{5'd7, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd7, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd7, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd7, 7'd70}: tc = {3'd4, 8'h73};
		{5'd7, 7'd71}: tc = {3'd4, 8'h65};
		{5'd7, 7'd72}: tc = {3'd4, 8'h74};
		{5'd7, 7'd73}: tc = {3'd4, 8'h70};
		{5'd7, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd7, 7'd75}: tc = {3'd4, 8'h69};
		{5'd7, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd7, 7'd77}: tc = {3'd4, 8'h74};
		{5'd8, 7'd2}: tc = {3'd4, 8'h53};
		{5'd8, 7'd3}: tc = {3'd4, 8'h65};
		{5'd8, 7'd4}: tc = {3'd4, 8'h74};
		{5'd8, 7'd5}: tc = {3'd4, 8'h70};
		{5'd8, 7'd6}: tc = {3'd4, 8'h6F};
		{5'd8, 7'd7}: tc = {3'd4, 8'h69};
		{5'd8, 7'd8}: tc = {3'd4, 8'h6E};
		{5'd8, 7'd9}: tc = {3'd4, 8'h74};
		{5'd8, 7'd11}: tc = {3'd4, 8'h3D};
		{5'd8, 7'd13}: tc = {3'd4, 8'h53};
		{5'd8, 7'd14}: tc = {3'd4, 8'h57};
		{5'd8, 7'd16}: tc = {3'd4, 8'h78};
		{5'd8, 7'd18}: tc = {3'd4, 8'h32};
		{5'd8, 7'd19}: tc = {3'd4, 8'h30};
		{5'd8, 7'd23}: tc = {3'd4, 8'h67};
		{5'd8, 7'd24}: tc = {3'd4, 8'h61};
		{5'd8, 7'd25}: tc = {3'd4, 8'h69};
		{5'd8, 7'd26}: tc = {3'd4, 8'h6E};
		{5'd8, 7'd27}: tc = {3'd4, 8'h73};
		{5'd8, 7'd28}: tc = {3'd4, 8'h3A};
		{5'd8, 7'd30}: tc = {3'd0, 8'h64};
		{5'd8, 7'd31}: tc = {3'd0, 8'h65};
		{5'd8, 7'd32}: tc = {3'd0, 8'h66};
		{5'd8, 7'd33}: tc = {3'd0, 8'h61};
		{5'd8, 7'd34}: tc = {3'd0, 8'h75};
		{5'd8, 7'd35}: tc = {3'd0, 8'h6C};
		{5'd8, 7'd36}: tc = {3'd0, 8'h74};
		{5'd8, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd8, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd8, 7'd61}: tc = {3'd4, 8'h52};
		{5'd8, 7'd62}: tc = {3'd4, 8'h50};
		{5'd8, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd8, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd8, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd8, 7'd70}: tc = {3'd4, 8'h73};
		{5'd8, 7'd71}: tc = {3'd4, 8'h65};
		{5'd8, 7'd72}: tc = {3'd4, 8'h74};
		{5'd8, 7'd73}: tc = {3'd4, 8'h70};
		{5'd8, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd8, 7'd75}: tc = {3'd4, 8'h69};
		{5'd8, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd8, 7'd77}: tc = {3'd4, 8'h74};
		{5'd9, 7'd2}: tc = {3'd4, 8'h53};
		{5'd9, 7'd3}: tc = {3'd4, 8'h65};
		{5'd9, 7'd4}: tc = {3'd4, 8'h74};
		{5'd9, 7'd5}: tc = {3'd4, 8'h70};
		{5'd9, 7'd6}: tc = {3'd4, 8'h6F};
		{5'd9, 7'd7}: tc = {3'd4, 8'h69};
		{5'd9, 7'd8}: tc = {3'd4, 8'h6E};
		{5'd9, 7'd9}: tc = {3'd4, 8'h74};
		{5'd9, 7'd11}: tc = {3'd4, 8'h3D};
		{5'd9, 7'd13}: tc = {3'd4, 8'h53};
		{5'd9, 7'd14}: tc = {3'd4, 8'h57};
		{5'd9, 7'd16}: tc = {3'd4, 8'h78};
		{5'd9, 7'd18}: tc = {3'd4, 8'h32};
		{5'd9, 7'd19}: tc = {3'd4, 8'h30};
		{5'd9, 7'd23}: tc = {3'd4, 8'h67};
		{5'd9, 7'd24}: tc = {3'd4, 8'h61};
		{5'd9, 7'd25}: tc = {3'd4, 8'h69};
		{5'd9, 7'd26}: tc = {3'd4, 8'h6E};
		{5'd9, 7'd27}: tc = {3'd4, 8'h73};
		{5'd9, 7'd28}: tc = {3'd4, 8'h3A};
		{5'd9, 7'd30}: tc = {3'd5, 8'h61};
		{5'd9, 7'd31}: tc = {3'd5, 8'h75};
		{5'd9, 7'd32}: tc = {3'd5, 8'h74};
		{5'd9, 7'd33}: tc = {3'd5, 8'h6F};
		{5'd9, 7'd34}: tc = {3'd5, 8'h2D};
		{5'd9, 7'd35}: tc = {3'd5, 8'h74};
		{5'd9, 7'd36}: tc = {3'd5, 8'h75};
		{5'd9, 7'd37}: tc = {3'd5, 8'h6E};
		{5'd9, 7'd38}: tc = {3'd5, 8'h65};
		{5'd9, 7'd39}: tc = {3'd5, 8'h64};
		{5'd9, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd9, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd9, 7'd61}: tc = {3'd4, 8'h52};
		{5'd9, 7'd62}: tc = {3'd4, 8'h50};
		{5'd9, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd9, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd9, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd9, 7'd70}: tc = {3'd4, 8'h73};
		{5'd9, 7'd71}: tc = {3'd4, 8'h65};
		{5'd9, 7'd72}: tc = {3'd4, 8'h74};
		{5'd9, 7'd73}: tc = {3'd4, 8'h70};
		{5'd9, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd9, 7'd75}: tc = {3'd4, 8'h69};
		{5'd9, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd9, 7'd77}: tc = {3'd4, 8'h74};
		{5'd10, 7'd2}: tc = {3'd3, 8'h53};
		{5'd10, 7'd3}: tc = {3'd3, 8'h74};
		{5'd10, 7'd4}: tc = {3'd3, 8'h65};
		{5'd10, 7'd5}: tc = {3'd3, 8'h70};
		{5'd10, 7'd7}: tc = {3'd3, 8'h74};
		{5'd10, 7'd8}: tc = {3'd3, 8'h65};
		{5'd10, 7'd9}: tc = {3'd3, 8'h73};
		{5'd10, 7'd10}: tc = {3'd3, 8'h74};
		{5'd10, 7'd11}: tc = {3'd3, 8'h3A};
		{5'd10, 7'd13}: tc = {3'd3, 8'h38};
		{5'd10, 7'd14}: tc = {3'd3, 8'h30};
		{5'd10, 7'd15}: tc = {3'd3, 8'h30};
		{5'd10, 7'd17}: tc = {3'd3, 8'h2D};
		{5'd10, 7'd18}: tc = {3'd3, 8'h3E};
		{5'd10, 7'd20}: tc = {3'd3, 8'h31};
		{5'd10, 7'd21}: tc = {3'd3, 8'h34};
		{5'd10, 7'd22}: tc = {3'd3, 8'h30};
		{5'd10, 7'd23}: tc = {3'd3, 8'h30};
		{5'd10, 7'd25}: tc = {3'd3, 8'h52};
		{5'd10, 7'd26}: tc = {3'd3, 8'h50};
		{5'd10, 7'd27}: tc = {3'd3, 8'h4D};
		{5'd10, 7'd28}: tc = {3'd3, 8'h2C};
		{5'd10, 7'd30}: tc = {3'd3, 8'h6D};
		{5'd10, 7'd31}: tc = {3'd3, 8'h65};
		{5'd10, 7'd32}: tc = {3'd3, 8'h61};
		{5'd10, 7'd33}: tc = {3'd3, 8'h73};
		{5'd10, 7'd34}: tc = {3'd3, 8'h75};
		{5'd10, 7'd35}: tc = {3'd3, 8'h72};
		{5'd10, 7'd36}: tc = {3'd3, 8'h69};
		{5'd10, 7'd37}: tc = {3'd3, 8'h6E};
		{5'd10, 7'd38}: tc = {3'd3, 8'h67};
		{5'd10, 7'd39}: tc = {3'd3, 8'h2E};
		{5'd10, 7'd40}: tc = {3'd3, 8'h2E};
		{5'd10, 7'd41}: tc = {3'd3, 8'h2E};
		{5'd10, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd10, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd10, 7'd61}: tc = {3'd4, 8'h52};
		{5'd10, 7'd62}: tc = {3'd4, 8'h50};
		{5'd10, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd10, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd10, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd10, 7'd70}: tc = {3'd4, 8'h73};
		{5'd10, 7'd71}: tc = {3'd4, 8'h65};
		{5'd10, 7'd72}: tc = {3'd4, 8'h74};
		{5'd10, 7'd73}: tc = {3'd4, 8'h70};
		{5'd10, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd10, 7'd75}: tc = {3'd4, 8'h69};
		{5'd10, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd10, 7'd77}: tc = {3'd4, 8'h74};
		{5'd11, 7'd2}: tc = {3'd4, 8'h52};
		{5'd11, 7'd3}: tc = {3'd4, 8'h69};
		{5'd11, 7'd4}: tc = {3'd4, 8'h73};
		{5'd11, 7'd5}: tc = {3'd4, 8'h65};
		{5'd11, 7'd7}: tc = {3'd0, 8'hB1};
		{5'd11, 7'd8}: tc = {3'd0, 8'hB2};
		{5'd11, 7'd9}: tc = {3'd0, 8'hB3};
		{5'd11, 7'd10}: tc = {3'd0, 8'hB4};
		{5'd11, 7'd12}: tc = {3'd4, 8'h6D};
		{5'd11, 7'd13}: tc = {3'd4, 8'h73};
		{5'd11, 7'd16}: tc = {3'd4, 8'h4F};
		{5'd11, 7'd17}: tc = {3'd4, 8'h76};
		{5'd11, 7'd18}: tc = {3'd4, 8'h65};
		{5'd11, 7'd19}: tc = {3'd4, 8'h72};
		{5'd11, 7'd20}: tc = {3'd4, 8'h73};
		{5'd11, 7'd21}: tc = {3'd4, 8'h68};
		{5'd11, 7'd22}: tc = {3'd4, 8'h6F};
		{5'd11, 7'd23}: tc = {3'd4, 8'h6F};
		{5'd11, 7'd24}: tc = {3'd4, 8'h74};
		{5'd11, 7'd26}: tc = {3'd0, 8'hBA};
		{5'd11, 7'd27}: tc = {3'd0, 8'hBB};
		{5'd11, 7'd28}: tc = {3'd0, 8'hBC};
		{5'd11, 7'd29}: tc = {3'd4, 8'h25};
		{5'd11, 7'd32}: tc = {3'd4, 8'h53};
		{5'd11, 7'd33}: tc = {3'd4, 8'h65};
		{5'd11, 7'd34}: tc = {3'd4, 8'h74};
		{5'd11, 7'd35}: tc = {3'd4, 8'h74};
		{5'd11, 7'd36}: tc = {3'd4, 8'h6C};
		{5'd11, 7'd37}: tc = {3'd4, 8'h65};
		{5'd11, 7'd39}: tc = {3'd0, 8'hC1};
		{5'd11, 7'd40}: tc = {3'd0, 8'hC2};
		{5'd11, 7'd41}: tc = {3'd0, 8'hC3};
		{5'd11, 7'd42}: tc = {3'd0, 8'hC4};
		{5'd11, 7'd44}: tc = {3'd4, 8'h6D};
		{5'd11, 7'd45}: tc = {3'd4, 8'h73};
		{5'd11, 7'd48}: tc = {3'd4, 8'h45};
		{5'd11, 7'd49}: tc = {3'd4, 8'h72};
		{5'd11, 7'd50}: tc = {3'd4, 8'h72};
		{5'd11, 7'd52}: tc = {3'd0, 8'hCA};
		{5'd11, 7'd53}: tc = {3'd0, 8'hCB};
		{5'd11, 7'd54}: tc = {3'd0, 8'hCC};
		{5'd11, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd11, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd11, 7'd61}: tc = {3'd4, 8'h52};
		{5'd11, 7'd62}: tc = {3'd4, 8'h50};
		{5'd11, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd11, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd11, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd11, 7'd70}: tc = {3'd4, 8'h73};
		{5'd11, 7'd71}: tc = {3'd4, 8'h65};
		{5'd11, 7'd72}: tc = {3'd4, 8'h74};
		{5'd11, 7'd73}: tc = {3'd4, 8'h70};
		{5'd11, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd11, 7'd75}: tc = {3'd4, 8'h69};
		{5'd11, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd11, 7'd77}: tc = {3'd4, 8'h74};
		{5'd12, 7'd2}: tc = {3'd6, 8'h41};
		{5'd12, 7'd3}: tc = {3'd6, 8'h75};
		{5'd12, 7'd4}: tc = {3'd6, 8'h74};
		{5'd12, 7'd5}: tc = {3'd6, 8'h6F};
		{5'd12, 7'd6}: tc = {3'd6, 8'h74};
		{5'd12, 7'd7}: tc = {3'd6, 8'h75};
		{5'd12, 7'd8}: tc = {3'd6, 8'h6E};
		{5'd12, 7'd9}: tc = {3'd6, 8'h65};
		{5'd12, 7'd10}: tc = {3'd6, 8'h3A};
		{5'd12, 7'd12}: tc = {3'd6, 8'h72};
		{5'd12, 7'd13}: tc = {3'd6, 8'h65};
		{5'd12, 7'd14}: tc = {3'd6, 8'h6C};
		{5'd12, 7'd15}: tc = {3'd6, 8'h61};
		{5'd12, 7'd16}: tc = {3'd6, 8'h79};
		{5'd12, 7'd18}: tc = {3'd6, 8'h74};
		{5'd12, 7'd19}: tc = {3'd6, 8'h65};
		{5'd12, 7'd20}: tc = {3'd6, 8'h73};
		{5'd12, 7'd21}: tc = {3'd6, 8'h74};
		{5'd12, 7'd23}: tc = {3'd6, 8'h61};
		{5'd12, 7'd24}: tc = {3'd6, 8'h72};
		{5'd12, 7'd25}: tc = {3'd6, 8'h6F};
		{5'd12, 7'd26}: tc = {3'd6, 8'h75};
		{5'd12, 7'd27}: tc = {3'd6, 8'h6E};
		{5'd12, 7'd28}: tc = {3'd6, 8'h64};
		{5'd12, 7'd30}: tc = {3'd6, 8'h31};
		{5'd12, 7'd31}: tc = {3'd6, 8'h30};
		{5'd12, 7'd32}: tc = {3'd6, 8'h30};
		{5'd12, 7'd33}: tc = {3'd6, 8'h30};
		{5'd12, 7'd35}: tc = {3'd6, 8'h52};
		{5'd12, 7'd36}: tc = {3'd6, 8'h50};
		{5'd12, 7'd37}: tc = {3'd6, 8'h4D};
		{5'd12, 7'd38}: tc = {3'd6, 8'h2E};
		{5'd12, 7'd39}: tc = {3'd6, 8'h2E};
		{5'd12, 7'd40}: tc = {3'd6, 8'h2E};
		{5'd12, 7'd58}: tc = {3'd1, 8'h7F};
		{5'd12, 7'd59}: tc = {3'd1, 8'h7F};
		{5'd12, 7'd61}: tc = {3'd4, 8'h52};
		{5'd12, 7'd62}: tc = {3'd4, 8'h50};
		{5'd12, 7'd63}: tc = {3'd4, 8'h4D};
		{5'd12, 7'd67}: tc = {3'd2, 8'h7F};
		{5'd12, 7'd68}: tc = {3'd2, 8'h7F};
		{5'd12, 7'd70}: tc = {3'd4, 8'h73};
		{5'd12, 7'd71}: tc = {3'd4, 8'h65};
		{5'd12, 7'd72}: tc = {3'd4, 8'h74};
		{5'd12, 7'd73}: tc = {3'd4, 8'h70};
		{5'd12, 7'd74}: tc = {3'd4, 8'h6F};
		{5'd12, 7'd75}: tc = {3'd4, 8'h69};
		{5'd12, 7'd76}: tc = {3'd4, 8'h6E};
		{5'd12, 7'd77}: tc = {3'd4, 8'h74};
		{5'd13, 7'd15}: tc = {3'd7, 8'h2D};
		{5'd13, 7'd16}: tc = {3'd7, 8'h32};
		{5'd13, 7'd17}: tc = {3'd7, 8'h35};
		{5'd13, 7'd18}: tc = {3'd7, 8'h73};
		{5'd13, 7'd27}: tc = {3'd7, 8'h2D};
		{5'd13, 7'd28}: tc = {3'd7, 8'h32};
		{5'd13, 7'd29}: tc = {3'd7, 8'h30};
		{5'd13, 7'd30}: tc = {3'd7, 8'h73};
		{5'd13, 7'd40}: tc = {3'd7, 8'h2D};
		{5'd13, 7'd41}: tc = {3'd7, 8'h31};
		{5'd13, 7'd42}: tc = {3'd7, 8'h35};
		{5'd13, 7'd43}: tc = {3'd7, 8'h73};
		{5'd13, 7'd52}: tc = {3'd7, 8'h2D};
		{5'd13, 7'd53}: tc = {3'd7, 8'h31};
		{5'd13, 7'd54}: tc = {3'd7, 8'h30};
		{5'd13, 7'd55}: tc = {3'd7, 8'h73};
		{5'd13, 7'd65}: tc = {3'd7, 8'h2D};
		{5'd13, 7'd66}: tc = {3'd7, 8'h35};
		{5'd13, 7'd67}: tc = {3'd7, 8'h73};
		{5'd13, 7'd76}: tc = {3'd7, 8'h6E};
		{5'd13, 7'd77}: tc = {3'd7, 8'h6F};
		{5'd13, 7'd78}: tc = {3'd7, 8'h77};
		{5'd14, 7'd3}: tc = {3'd7, 8'h30};
		{5'd15, 7'd1}: tc = {3'd7, 8'h32};
		{5'd15, 7'd2}: tc = {3'd7, 8'h30};
		{5'd15, 7'd3}: tc = {3'd7, 8'h30};
		{5'd16, 7'd1}: tc = {3'd7, 8'h34};
		{5'd16, 7'd2}: tc = {3'd7, 8'h30};
		{5'd16, 7'd3}: tc = {3'd7, 8'h30};
		{5'd17, 7'd1}: tc = {3'd7, 8'h36};
		{5'd17, 7'd2}: tc = {3'd7, 8'h30};
		{5'd17, 7'd3}: tc = {3'd7, 8'h30};
		{5'd18, 7'd1}: tc = {3'd7, 8'h38};
		{5'd18, 7'd2}: tc = {3'd7, 8'h30};
		{5'd18, 7'd3}: tc = {3'd7, 8'h30};
		{5'd19, 7'd0}: tc = {3'd7, 8'h31};
		{5'd19, 7'd1}: tc = {3'd7, 8'h30};
		{5'd19, 7'd2}: tc = {3'd7, 8'h30};
		{5'd19, 7'd3}: tc = {3'd7, 8'h30};
		{5'd20, 7'd0}: tc = {3'd7, 8'h31};
		{5'd20, 7'd1}: tc = {3'd7, 8'h32};
		{5'd20, 7'd2}: tc = {3'd7, 8'h30};
		{5'd20, 7'd3}: tc = {3'd7, 8'h30};
		{5'd21, 7'd0}: tc = {3'd7, 8'h31};
		{5'd21, 7'd1}: tc = {3'd7, 8'h34};
		{5'd21, 7'd2}: tc = {3'd7, 8'h30};
		{5'd21, 7'd3}: tc = {3'd7, 8'h30};
		{5'd22, 7'd0}: tc = {3'd7, 8'h31};
		{5'd22, 7'd1}: tc = {3'd7, 8'h36};
		{5'd22, 7'd2}: tc = {3'd7, 8'h30};
		{5'd22, 7'd3}: tc = {3'd7, 8'h30};
		{5'd23, 7'd0}: tc = {3'd7, 8'h31};
		{5'd23, 7'd1}: tc = {3'd7, 8'h38};
		{5'd23, 7'd2}: tc = {3'd7, 8'h30};
		{5'd23, 7'd3}: tc = {3'd7, 8'h30};
		default: tc = {3'd0, 8'h20};
	endcase
end
// (551 non-blank characters)

/* live digit: code = 1 fffff ppp -> chr[field*5 + pos] */
wire [6:0] digit_idx = tc[6:3] * 3'd5 + tc[2:0];
wire [7:0] code_s1   = tc[7] ? chr[digit_idx] : tc[7:0];

reg [7:0] code_s2;  reg [2:0] color_s2;  reg [3:0] grow_s2;  reg [2:0] gcol_s2;  reg panel_s2;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		code_s2 <= 8'h20; color_s2 <= 3'd0; grow_s2 <= 4'd0; gcol_s2 <= 3'd0; panel_s2 <= 1'b0;
	end
	else if (pix_en == 1'b1)
	begin
		code_s2  <= code_s1;  color_s2 <= tc[10:8];
		grow_s2  <= grow_s1;  gcol_s2  <= gcol_s1;  panel_s2 <= panel_s1;
	end
end

/* ---------------- 4. stage 2 -> 3: font lookup ---------------- */
reg [7:0] font_row;
always @(*)
begin
	case ({code_s2[6:0], grow_s2})
		{7'h21, 4'd4}: font_row = 8'h08;
		{7'h21, 4'd5}: font_row = 8'h08;
		{7'h21, 4'd6}: font_row = 8'h08;
		{7'h21, 4'd7}: font_row = 8'h08;
		{7'h21, 4'd8}: font_row = 8'h08;
		{7'h21, 4'd9}: font_row = 8'h08;
		{7'h21, 4'd10}: font_row = 8'h08;
		{7'h21, 4'd12}: font_row = 8'h08;
		{7'h21, 4'd13}: font_row = 8'h08;
		{7'h22, 4'd2}: font_row = 8'h22;
		{7'h22, 4'd3}: font_row = 8'h22;
		{7'h22, 4'd4}: font_row = 8'h22;
		{7'h22, 4'd5}: font_row = 8'h22;
		{7'h23, 4'd4}: font_row = 8'h12;
		{7'h23, 4'd5}: font_row = 8'h12;
		{7'h23, 4'd6}: font_row = 8'h12;
		{7'h23, 4'd7}: font_row = 8'h7E;
		{7'h23, 4'd8}: font_row = 8'h24;
		{7'h23, 4'd9}: font_row = 8'h24;
		{7'h23, 4'd10}: font_row = 8'h7E;
		{7'h23, 4'd11}: font_row = 8'h48;
		{7'h23, 4'd12}: font_row = 8'h48;
		{7'h23, 4'd13}: font_row = 8'h48;
		{7'h24, 4'd4}: font_row = 8'h08;
		{7'h24, 4'd5}: font_row = 8'h3E;
		{7'h24, 4'd6}: font_row = 8'h49;
		{7'h24, 4'd7}: font_row = 8'h48;
		{7'h24, 4'd8}: font_row = 8'h38;
		{7'h24, 4'd9}: font_row = 8'h0E;
		{7'h24, 4'd10}: font_row = 8'h09;
		{7'h24, 4'd11}: font_row = 8'h49;
		{7'h24, 4'd12}: font_row = 8'h3E;
		{7'h24, 4'd13}: font_row = 8'h08;
		{7'h25, 4'd4}: font_row = 8'h31;
		{7'h25, 4'd5}: font_row = 8'h4A;
		{7'h25, 4'd6}: font_row = 8'h4A;
		{7'h25, 4'd7}: font_row = 8'h34;
		{7'h25, 4'd8}: font_row = 8'h08;
		{7'h25, 4'd9}: font_row = 8'h08;
		{7'h25, 4'd10}: font_row = 8'h16;
		{7'h25, 4'd11}: font_row = 8'h29;
		{7'h25, 4'd12}: font_row = 8'h29;
		{7'h25, 4'd13}: font_row = 8'h46;
		{7'h26, 4'd4}: font_row = 8'h1C;
		{7'h26, 4'd5}: font_row = 8'h22;
		{7'h26, 4'd6}: font_row = 8'h22;
		{7'h26, 4'd7}: font_row = 8'h14;
		{7'h26, 4'd8}: font_row = 8'h18;
		{7'h26, 4'd9}: font_row = 8'h29;
		{7'h26, 4'd10}: font_row = 8'h45;
		{7'h26, 4'd11}: font_row = 8'h42;
		{7'h26, 4'd12}: font_row = 8'h46;
		{7'h26, 4'd13}: font_row = 8'h39;
		{7'h27, 4'd2}: font_row = 8'h08;
		{7'h27, 4'd3}: font_row = 8'h08;
		{7'h27, 4'd4}: font_row = 8'h08;
		{7'h27, 4'd5}: font_row = 8'h08;
		{7'h28, 4'd3}: font_row = 8'h04;
		{7'h28, 4'd4}: font_row = 8'h08;
		{7'h28, 4'd5}: font_row = 8'h08;
		{7'h28, 4'd6}: font_row = 8'h10;
		{7'h28, 4'd7}: font_row = 8'h10;
		{7'h28, 4'd8}: font_row = 8'h10;
		{7'h28, 4'd9}: font_row = 8'h10;
		{7'h28, 4'd10}: font_row = 8'h10;
		{7'h28, 4'd11}: font_row = 8'h10;
		{7'h28, 4'd12}: font_row = 8'h08;
		{7'h28, 4'd13}: font_row = 8'h08;
		{7'h28, 4'd14}: font_row = 8'h04;
		{7'h29, 4'd3}: font_row = 8'h20;
		{7'h29, 4'd4}: font_row = 8'h10;
		{7'h29, 4'd5}: font_row = 8'h10;
		{7'h29, 4'd6}: font_row = 8'h08;
		{7'h29, 4'd7}: font_row = 8'h08;
		{7'h29, 4'd8}: font_row = 8'h08;
		{7'h29, 4'd9}: font_row = 8'h08;
		{7'h29, 4'd10}: font_row = 8'h08;
		{7'h29, 4'd11}: font_row = 8'h08;
		{7'h29, 4'd12}: font_row = 8'h10;
		{7'h29, 4'd13}: font_row = 8'h10;
		{7'h29, 4'd14}: font_row = 8'h20;
		{7'h2A, 4'd6}: font_row = 8'h08;
		{7'h2A, 4'd7}: font_row = 8'h49;
		{7'h2A, 4'd8}: font_row = 8'h2A;
		{7'h2A, 4'd9}: font_row = 8'h1C;
		{7'h2A, 4'd10}: font_row = 8'h2A;
		{7'h2A, 4'd11}: font_row = 8'h49;
		{7'h2A, 4'd12}: font_row = 8'h08;
		{7'h2B, 4'd6}: font_row = 8'h08;
		{7'h2B, 4'd7}: font_row = 8'h08;
		{7'h2B, 4'd8}: font_row = 8'h08;
		{7'h2B, 4'd9}: font_row = 8'h7F;
		{7'h2B, 4'd10}: font_row = 8'h08;
		{7'h2B, 4'd11}: font_row = 8'h08;
		{7'h2B, 4'd12}: font_row = 8'h08;
		{7'h2C, 4'd12}: font_row = 8'h18;
		{7'h2C, 4'd13}: font_row = 8'h08;
		{7'h2C, 4'd14}: font_row = 8'h08;
		{7'h2C, 4'd15}: font_row = 8'h10;
		{7'h2D, 4'd9}: font_row = 8'h3C;
		{7'h2E, 4'd12}: font_row = 8'h18;
		{7'h2E, 4'd13}: font_row = 8'h18;
		{7'h2F, 4'd4}: font_row = 8'h02;
		{7'h2F, 4'd5}: font_row = 8'h02;
		{7'h2F, 4'd6}: font_row = 8'h04;
		{7'h2F, 4'd7}: font_row = 8'h08;
		{7'h2F, 4'd8}: font_row = 8'h08;
		{7'h2F, 4'd9}: font_row = 8'h10;
		{7'h2F, 4'd10}: font_row = 8'h10;
		{7'h2F, 4'd11}: font_row = 8'h20;
		{7'h2F, 4'd12}: font_row = 8'h40;
		{7'h2F, 4'd13}: font_row = 8'h40;
		{7'h30, 4'd4}: font_row = 8'h18;
		{7'h30, 4'd5}: font_row = 8'h24;
		{7'h30, 4'd6}: font_row = 8'h42;
		{7'h30, 4'd7}: font_row = 8'h46;
		{7'h30, 4'd8}: font_row = 8'h4A;
		{7'h30, 4'd9}: font_row = 8'h52;
		{7'h30, 4'd10}: font_row = 8'h62;
		{7'h30, 4'd11}: font_row = 8'h42;
		{7'h30, 4'd12}: font_row = 8'h24;
		{7'h30, 4'd13}: font_row = 8'h18;
		{7'h31, 4'd4}: font_row = 8'h08;
		{7'h31, 4'd5}: font_row = 8'h18;
		{7'h31, 4'd6}: font_row = 8'h28;
		{7'h31, 4'd7}: font_row = 8'h08;
		{7'h31, 4'd8}: font_row = 8'h08;
		{7'h31, 4'd9}: font_row = 8'h08;
		{7'h31, 4'd10}: font_row = 8'h08;
		{7'h31, 4'd11}: font_row = 8'h08;
		{7'h31, 4'd12}: font_row = 8'h08;
		{7'h31, 4'd13}: font_row = 8'h3E;
		{7'h32, 4'd4}: font_row = 8'h3C;
		{7'h32, 4'd5}: font_row = 8'h42;
		{7'h32, 4'd6}: font_row = 8'h42;
		{7'h32, 4'd7}: font_row = 8'h02;
		{7'h32, 4'd8}: font_row = 8'h0C;
		{7'h32, 4'd9}: font_row = 8'h10;
		{7'h32, 4'd10}: font_row = 8'h20;
		{7'h32, 4'd11}: font_row = 8'h40;
		{7'h32, 4'd12}: font_row = 8'h40;
		{7'h32, 4'd13}: font_row = 8'h7E;
		{7'h33, 4'd4}: font_row = 8'h3C;
		{7'h33, 4'd5}: font_row = 8'h42;
		{7'h33, 4'd6}: font_row = 8'h42;
		{7'h33, 4'd7}: font_row = 8'h02;
		{7'h33, 4'd8}: font_row = 8'h1C;
		{7'h33, 4'd9}: font_row = 8'h02;
		{7'h33, 4'd10}: font_row = 8'h02;
		{7'h33, 4'd11}: font_row = 8'h42;
		{7'h33, 4'd12}: font_row = 8'h42;
		{7'h33, 4'd13}: font_row = 8'h3C;
		{7'h34, 4'd4}: font_row = 8'h04;
		{7'h34, 4'd5}: font_row = 8'h0C;
		{7'h34, 4'd6}: font_row = 8'h14;
		{7'h34, 4'd7}: font_row = 8'h24;
		{7'h34, 4'd8}: font_row = 8'h44;
		{7'h34, 4'd9}: font_row = 8'h44;
		{7'h34, 4'd10}: font_row = 8'h7E;
		{7'h34, 4'd11}: font_row = 8'h04;
		{7'h34, 4'd12}: font_row = 8'h04;
		{7'h34, 4'd13}: font_row = 8'h04;
		{7'h35, 4'd4}: font_row = 8'h7E;
		{7'h35, 4'd5}: font_row = 8'h40;
		{7'h35, 4'd6}: font_row = 8'h40;
		{7'h35, 4'd7}: font_row = 8'h40;
		{7'h35, 4'd8}: font_row = 8'h7C;
		{7'h35, 4'd9}: font_row = 8'h02;
		{7'h35, 4'd10}: font_row = 8'h02;
		{7'h35, 4'd11}: font_row = 8'h02;
		{7'h35, 4'd12}: font_row = 8'h42;
		{7'h35, 4'd13}: font_row = 8'h3C;
		{7'h36, 4'd4}: font_row = 8'h1C;
		{7'h36, 4'd5}: font_row = 8'h20;
		{7'h36, 4'd6}: font_row = 8'h40;
		{7'h36, 4'd7}: font_row = 8'h40;
		{7'h36, 4'd8}: font_row = 8'h7C;
		{7'h36, 4'd9}: font_row = 8'h42;
		{7'h36, 4'd10}: font_row = 8'h42;
		{7'h36, 4'd11}: font_row = 8'h42;
		{7'h36, 4'd12}: font_row = 8'h42;
		{7'h36, 4'd13}: font_row = 8'h3C;
		{7'h37, 4'd4}: font_row = 8'h7E;
		{7'h37, 4'd5}: font_row = 8'h02;
		{7'h37, 4'd6}: font_row = 8'h02;
		{7'h37, 4'd7}: font_row = 8'h04;
		{7'h37, 4'd8}: font_row = 8'h04;
		{7'h37, 4'd9}: font_row = 8'h04;
		{7'h37, 4'd10}: font_row = 8'h08;
		{7'h37, 4'd11}: font_row = 8'h08;
		{7'h37, 4'd12}: font_row = 8'h08;
		{7'h37, 4'd13}: font_row = 8'h08;
		{7'h38, 4'd4}: font_row = 8'h3C;
		{7'h38, 4'd5}: font_row = 8'h42;
		{7'h38, 4'd6}: font_row = 8'h42;
		{7'h38, 4'd7}: font_row = 8'h42;
		{7'h38, 4'd8}: font_row = 8'h3C;
		{7'h38, 4'd9}: font_row = 8'h42;
		{7'h38, 4'd10}: font_row = 8'h42;
		{7'h38, 4'd11}: font_row = 8'h42;
		{7'h38, 4'd12}: font_row = 8'h42;
		{7'h38, 4'd13}: font_row = 8'h3C;
		{7'h39, 4'd4}: font_row = 8'h3C;
		{7'h39, 4'd5}: font_row = 8'h42;
		{7'h39, 4'd6}: font_row = 8'h42;
		{7'h39, 4'd7}: font_row = 8'h42;
		{7'h39, 4'd8}: font_row = 8'h3E;
		{7'h39, 4'd9}: font_row = 8'h02;
		{7'h39, 4'd10}: font_row = 8'h02;
		{7'h39, 4'd11}: font_row = 8'h02;
		{7'h39, 4'd12}: font_row = 8'h04;
		{7'h39, 4'd13}: font_row = 8'h38;
		{7'h3A, 4'd6}: font_row = 8'h18;
		{7'h3A, 4'd7}: font_row = 8'h18;
		{7'h3A, 4'd11}: font_row = 8'h18;
		{7'h3A, 4'd12}: font_row = 8'h18;
		{7'h3B, 4'd6}: font_row = 8'h18;
		{7'h3B, 4'd7}: font_row = 8'h18;
		{7'h3B, 4'd11}: font_row = 8'h18;
		{7'h3B, 4'd12}: font_row = 8'h08;
		{7'h3B, 4'd13}: font_row = 8'h08;
		{7'h3B, 4'd14}: font_row = 8'h10;
		{7'h3C, 4'd5}: font_row = 8'h02;
		{7'h3C, 4'd6}: font_row = 8'h04;
		{7'h3C, 4'd7}: font_row = 8'h08;
		{7'h3C, 4'd8}: font_row = 8'h10;
		{7'h3C, 4'd9}: font_row = 8'h20;
		{7'h3C, 4'd10}: font_row = 8'h10;
		{7'h3C, 4'd11}: font_row = 8'h08;
		{7'h3C, 4'd12}: font_row = 8'h04;
		{7'h3C, 4'd13}: font_row = 8'h02;
		{7'h3D, 4'd7}: font_row = 8'h7E;
		{7'h3D, 4'd11}: font_row = 8'h7E;
		{7'h3E, 4'd5}: font_row = 8'h40;
		{7'h3E, 4'd6}: font_row = 8'h20;
		{7'h3E, 4'd7}: font_row = 8'h10;
		{7'h3E, 4'd8}: font_row = 8'h08;
		{7'h3E, 4'd9}: font_row = 8'h04;
		{7'h3E, 4'd10}: font_row = 8'h08;
		{7'h3E, 4'd11}: font_row = 8'h10;
		{7'h3E, 4'd12}: font_row = 8'h20;
		{7'h3E, 4'd13}: font_row = 8'h40;
		{7'h3F, 4'd4}: font_row = 8'h3C;
		{7'h3F, 4'd5}: font_row = 8'h42;
		{7'h3F, 4'd6}: font_row = 8'h42;
		{7'h3F, 4'd7}: font_row = 8'h02;
		{7'h3F, 4'd8}: font_row = 8'h04;
		{7'h3F, 4'd9}: font_row = 8'h08;
		{7'h3F, 4'd10}: font_row = 8'h08;
		{7'h3F, 4'd12}: font_row = 8'h08;
		{7'h3F, 4'd13}: font_row = 8'h08;
		{7'h40, 4'd4}: font_row = 8'h1C;
		{7'h40, 4'd5}: font_row = 8'h22;
		{7'h40, 4'd6}: font_row = 8'h4A;
		{7'h40, 4'd7}: font_row = 8'h56;
		{7'h40, 4'd8}: font_row = 8'h52;
		{7'h40, 4'd9}: font_row = 8'h52;
		{7'h40, 4'd10}: font_row = 8'h52;
		{7'h40, 4'd11}: font_row = 8'h4E;
		{7'h40, 4'd12}: font_row = 8'h20;
		{7'h40, 4'd13}: font_row = 8'h1E;
		{7'h41, 4'd4}: font_row = 8'h18;
		{7'h41, 4'd5}: font_row = 8'h24;
		{7'h41, 4'd6}: font_row = 8'h24;
		{7'h41, 4'd7}: font_row = 8'h42;
		{7'h41, 4'd8}: font_row = 8'h42;
		{7'h41, 4'd9}: font_row = 8'h7E;
		{7'h41, 4'd10}: font_row = 8'h42;
		{7'h41, 4'd11}: font_row = 8'h42;
		{7'h41, 4'd12}: font_row = 8'h42;
		{7'h41, 4'd13}: font_row = 8'h42;
		{7'h42, 4'd4}: font_row = 8'h7C;
		{7'h42, 4'd5}: font_row = 8'h42;
		{7'h42, 4'd6}: font_row = 8'h42;
		{7'h42, 4'd7}: font_row = 8'h42;
		{7'h42, 4'd8}: font_row = 8'h7C;
		{7'h42, 4'd9}: font_row = 8'h42;
		{7'h42, 4'd10}: font_row = 8'h42;
		{7'h42, 4'd11}: font_row = 8'h42;
		{7'h42, 4'd12}: font_row = 8'h42;
		{7'h42, 4'd13}: font_row = 8'h7C;
		{7'h43, 4'd4}: font_row = 8'h3C;
		{7'h43, 4'd5}: font_row = 8'h42;
		{7'h43, 4'd6}: font_row = 8'h42;
		{7'h43, 4'd7}: font_row = 8'h40;
		{7'h43, 4'd8}: font_row = 8'h40;
		{7'h43, 4'd9}: font_row = 8'h40;
		{7'h43, 4'd10}: font_row = 8'h40;
		{7'h43, 4'd11}: font_row = 8'h42;
		{7'h43, 4'd12}: font_row = 8'h42;
		{7'h43, 4'd13}: font_row = 8'h3C;
		{7'h44, 4'd4}: font_row = 8'h78;
		{7'h44, 4'd5}: font_row = 8'h44;
		{7'h44, 4'd6}: font_row = 8'h42;
		{7'h44, 4'd7}: font_row = 8'h42;
		{7'h44, 4'd8}: font_row = 8'h42;
		{7'h44, 4'd9}: font_row = 8'h42;
		{7'h44, 4'd10}: font_row = 8'h42;
		{7'h44, 4'd11}: font_row = 8'h42;
		{7'h44, 4'd12}: font_row = 8'h44;
		{7'h44, 4'd13}: font_row = 8'h78;
		{7'h45, 4'd4}: font_row = 8'h7E;
		{7'h45, 4'd5}: font_row = 8'h40;
		{7'h45, 4'd6}: font_row = 8'h40;
		{7'h45, 4'd7}: font_row = 8'h40;
		{7'h45, 4'd8}: font_row = 8'h7C;
		{7'h45, 4'd9}: font_row = 8'h40;
		{7'h45, 4'd10}: font_row = 8'h40;
		{7'h45, 4'd11}: font_row = 8'h40;
		{7'h45, 4'd12}: font_row = 8'h40;
		{7'h45, 4'd13}: font_row = 8'h7E;
		{7'h46, 4'd4}: font_row = 8'h7E;
		{7'h46, 4'd5}: font_row = 8'h40;
		{7'h46, 4'd6}: font_row = 8'h40;
		{7'h46, 4'd7}: font_row = 8'h40;
		{7'h46, 4'd8}: font_row = 8'h7C;
		{7'h46, 4'd9}: font_row = 8'h40;
		{7'h46, 4'd10}: font_row = 8'h40;
		{7'h46, 4'd11}: font_row = 8'h40;
		{7'h46, 4'd12}: font_row = 8'h40;
		{7'h46, 4'd13}: font_row = 8'h40;
		{7'h47, 4'd4}: font_row = 8'h3C;
		{7'h47, 4'd5}: font_row = 8'h42;
		{7'h47, 4'd6}: font_row = 8'h42;
		{7'h47, 4'd7}: font_row = 8'h40;
		{7'h47, 4'd8}: font_row = 8'h40;
		{7'h47, 4'd9}: font_row = 8'h4E;
		{7'h47, 4'd10}: font_row = 8'h42;
		{7'h47, 4'd11}: font_row = 8'h42;
		{7'h47, 4'd12}: font_row = 8'h46;
		{7'h47, 4'd13}: font_row = 8'h3A;
		{7'h48, 4'd4}: font_row = 8'h42;
		{7'h48, 4'd5}: font_row = 8'h42;
		{7'h48, 4'd6}: font_row = 8'h42;
		{7'h48, 4'd7}: font_row = 8'h42;
		{7'h48, 4'd8}: font_row = 8'h7E;
		{7'h48, 4'd9}: font_row = 8'h42;
		{7'h48, 4'd10}: font_row = 8'h42;
		{7'h48, 4'd11}: font_row = 8'h42;
		{7'h48, 4'd12}: font_row = 8'h42;
		{7'h48, 4'd13}: font_row = 8'h42;
		{7'h49, 4'd4}: font_row = 8'h3E;
		{7'h49, 4'd5}: font_row = 8'h08;
		{7'h49, 4'd6}: font_row = 8'h08;
		{7'h49, 4'd7}: font_row = 8'h08;
		{7'h49, 4'd8}: font_row = 8'h08;
		{7'h49, 4'd9}: font_row = 8'h08;
		{7'h49, 4'd10}: font_row = 8'h08;
		{7'h49, 4'd11}: font_row = 8'h08;
		{7'h49, 4'd12}: font_row = 8'h08;
		{7'h49, 4'd13}: font_row = 8'h3E;
		{7'h4A, 4'd4}: font_row = 8'h1F;
		{7'h4A, 4'd5}: font_row = 8'h04;
		{7'h4A, 4'd6}: font_row = 8'h04;
		{7'h4A, 4'd7}: font_row = 8'h04;
		{7'h4A, 4'd8}: font_row = 8'h04;
		{7'h4A, 4'd9}: font_row = 8'h04;
		{7'h4A, 4'd10}: font_row = 8'h04;
		{7'h4A, 4'd11}: font_row = 8'h44;
		{7'h4A, 4'd12}: font_row = 8'h44;
		{7'h4A, 4'd13}: font_row = 8'h38;
		{7'h4B, 4'd4}: font_row = 8'h42;
		{7'h4B, 4'd5}: font_row = 8'h44;
		{7'h4B, 4'd6}: font_row = 8'h48;
		{7'h4B, 4'd7}: font_row = 8'h50;
		{7'h4B, 4'd8}: font_row = 8'h60;
		{7'h4B, 4'd9}: font_row = 8'h60;
		{7'h4B, 4'd10}: font_row = 8'h50;
		{7'h4B, 4'd11}: font_row = 8'h48;
		{7'h4B, 4'd12}: font_row = 8'h44;
		{7'h4B, 4'd13}: font_row = 8'h42;
		{7'h4C, 4'd4}: font_row = 8'h40;
		{7'h4C, 4'd5}: font_row = 8'h40;
		{7'h4C, 4'd6}: font_row = 8'h40;
		{7'h4C, 4'd7}: font_row = 8'h40;
		{7'h4C, 4'd8}: font_row = 8'h40;
		{7'h4C, 4'd9}: font_row = 8'h40;
		{7'h4C, 4'd10}: font_row = 8'h40;
		{7'h4C, 4'd11}: font_row = 8'h40;
		{7'h4C, 4'd12}: font_row = 8'h40;
		{7'h4C, 4'd13}: font_row = 8'h7E;
		{7'h4D, 4'd4}: font_row = 8'h42;
		{7'h4D, 4'd5}: font_row = 8'h42;
		{7'h4D, 4'd6}: font_row = 8'h66;
		{7'h4D, 4'd7}: font_row = 8'h66;
		{7'h4D, 4'd8}: font_row = 8'h5A;
		{7'h4D, 4'd9}: font_row = 8'h5A;
		{7'h4D, 4'd10}: font_row = 8'h42;
		{7'h4D, 4'd11}: font_row = 8'h42;
		{7'h4D, 4'd12}: font_row = 8'h42;
		{7'h4D, 4'd13}: font_row = 8'h42;
		{7'h4E, 4'd4}: font_row = 8'h42;
		{7'h4E, 4'd5}: font_row = 8'h62;
		{7'h4E, 4'd6}: font_row = 8'h62;
		{7'h4E, 4'd7}: font_row = 8'h52;
		{7'h4E, 4'd8}: font_row = 8'h52;
		{7'h4E, 4'd9}: font_row = 8'h4A;
		{7'h4E, 4'd10}: font_row = 8'h4A;
		{7'h4E, 4'd11}: font_row = 8'h46;
		{7'h4E, 4'd12}: font_row = 8'h46;
		{7'h4E, 4'd13}: font_row = 8'h42;
		{7'h4F, 4'd4}: font_row = 8'h3C;
		{7'h4F, 4'd5}: font_row = 8'h42;
		{7'h4F, 4'd6}: font_row = 8'h42;
		{7'h4F, 4'd7}: font_row = 8'h42;
		{7'h4F, 4'd8}: font_row = 8'h42;
		{7'h4F, 4'd9}: font_row = 8'h42;
		{7'h4F, 4'd10}: font_row = 8'h42;
		{7'h4F, 4'd11}: font_row = 8'h42;
		{7'h4F, 4'd12}: font_row = 8'h42;
		{7'h4F, 4'd13}: font_row = 8'h3C;
		{7'h50, 4'd4}: font_row = 8'h7C;
		{7'h50, 4'd5}: font_row = 8'h42;
		{7'h50, 4'd6}: font_row = 8'h42;
		{7'h50, 4'd7}: font_row = 8'h42;
		{7'h50, 4'd8}: font_row = 8'h7C;
		{7'h50, 4'd9}: font_row = 8'h40;
		{7'h50, 4'd10}: font_row = 8'h40;
		{7'h50, 4'd11}: font_row = 8'h40;
		{7'h50, 4'd12}: font_row = 8'h40;
		{7'h50, 4'd13}: font_row = 8'h40;
		{7'h51, 4'd4}: font_row = 8'h3C;
		{7'h51, 4'd5}: font_row = 8'h42;
		{7'h51, 4'd6}: font_row = 8'h42;
		{7'h51, 4'd7}: font_row = 8'h42;
		{7'h51, 4'd8}: font_row = 8'h42;
		{7'h51, 4'd9}: font_row = 8'h42;
		{7'h51, 4'd10}: font_row = 8'h42;
		{7'h51, 4'd11}: font_row = 8'h5A;
		{7'h51, 4'd12}: font_row = 8'h66;
		{7'h51, 4'd13}: font_row = 8'h3C;
		{7'h51, 4'd14}: font_row = 8'h03;
		{7'h52, 4'd4}: font_row = 8'h7C;
		{7'h52, 4'd5}: font_row = 8'h42;
		{7'h52, 4'd6}: font_row = 8'h42;
		{7'h52, 4'd7}: font_row = 8'h42;
		{7'h52, 4'd8}: font_row = 8'h7C;
		{7'h52, 4'd9}: font_row = 8'h48;
		{7'h52, 4'd10}: font_row = 8'h44;
		{7'h52, 4'd11}: font_row = 8'h44;
		{7'h52, 4'd12}: font_row = 8'h42;
		{7'h52, 4'd13}: font_row = 8'h42;
		{7'h53, 4'd4}: font_row = 8'h3C;
		{7'h53, 4'd5}: font_row = 8'h42;
		{7'h53, 4'd6}: font_row = 8'h42;
		{7'h53, 4'd7}: font_row = 8'h40;
		{7'h53, 4'd8}: font_row = 8'h30;
		{7'h53, 4'd9}: font_row = 8'h0C;
		{7'h53, 4'd10}: font_row = 8'h02;
		{7'h53, 4'd11}: font_row = 8'h42;
		{7'h53, 4'd12}: font_row = 8'h42;
		{7'h53, 4'd13}: font_row = 8'h3C;
		{7'h54, 4'd4}: font_row = 8'h7F;
		{7'h54, 4'd5}: font_row = 8'h08;
		{7'h54, 4'd6}: font_row = 8'h08;
		{7'h54, 4'd7}: font_row = 8'h08;
		{7'h54, 4'd8}: font_row = 8'h08;
		{7'h54, 4'd9}: font_row = 8'h08;
		{7'h54, 4'd10}: font_row = 8'h08;
		{7'h54, 4'd11}: font_row = 8'h08;
		{7'h54, 4'd12}: font_row = 8'h08;
		{7'h54, 4'd13}: font_row = 8'h08;
		{7'h55, 4'd4}: font_row = 8'h42;
		{7'h55, 4'd5}: font_row = 8'h42;
		{7'h55, 4'd6}: font_row = 8'h42;
		{7'h55, 4'd7}: font_row = 8'h42;
		{7'h55, 4'd8}: font_row = 8'h42;
		{7'h55, 4'd9}: font_row = 8'h42;
		{7'h55, 4'd10}: font_row = 8'h42;
		{7'h55, 4'd11}: font_row = 8'h42;
		{7'h55, 4'd12}: font_row = 8'h42;
		{7'h55, 4'd13}: font_row = 8'h3C;
		{7'h56, 4'd4}: font_row = 8'h41;
		{7'h56, 4'd5}: font_row = 8'h41;
		{7'h56, 4'd6}: font_row = 8'h41;
		{7'h56, 4'd7}: font_row = 8'h22;
		{7'h56, 4'd8}: font_row = 8'h22;
		{7'h56, 4'd9}: font_row = 8'h22;
		{7'h56, 4'd10}: font_row = 8'h14;
		{7'h56, 4'd11}: font_row = 8'h14;
		{7'h56, 4'd12}: font_row = 8'h08;
		{7'h56, 4'd13}: font_row = 8'h08;
		{7'h57, 4'd4}: font_row = 8'h42;
		{7'h57, 4'd5}: font_row = 8'h42;
		{7'h57, 4'd6}: font_row = 8'h42;
		{7'h57, 4'd7}: font_row = 8'h42;
		{7'h57, 4'd8}: font_row = 8'h5A;
		{7'h57, 4'd9}: font_row = 8'h5A;
		{7'h57, 4'd10}: font_row = 8'h66;
		{7'h57, 4'd11}: font_row = 8'h66;
		{7'h57, 4'd12}: font_row = 8'h42;
		{7'h57, 4'd13}: font_row = 8'h42;
		{7'h58, 4'd4}: font_row = 8'h42;
		{7'h58, 4'd5}: font_row = 8'h42;
		{7'h58, 4'd6}: font_row = 8'h24;
		{7'h58, 4'd7}: font_row = 8'h24;
		{7'h58, 4'd8}: font_row = 8'h18;
		{7'h58, 4'd9}: font_row = 8'h18;
		{7'h58, 4'd10}: font_row = 8'h24;
		{7'h58, 4'd11}: font_row = 8'h24;
		{7'h58, 4'd12}: font_row = 8'h42;
		{7'h58, 4'd13}: font_row = 8'h42;
		{7'h59, 4'd4}: font_row = 8'h41;
		{7'h59, 4'd5}: font_row = 8'h41;
		{7'h59, 4'd6}: font_row = 8'h22;
		{7'h59, 4'd7}: font_row = 8'h22;
		{7'h59, 4'd8}: font_row = 8'h14;
		{7'h59, 4'd9}: font_row = 8'h08;
		{7'h59, 4'd10}: font_row = 8'h08;
		{7'h59, 4'd11}: font_row = 8'h08;
		{7'h59, 4'd12}: font_row = 8'h08;
		{7'h59, 4'd13}: font_row = 8'h08;
		{7'h5A, 4'd4}: font_row = 8'h7E;
		{7'h5A, 4'd5}: font_row = 8'h02;
		{7'h5A, 4'd6}: font_row = 8'h02;
		{7'h5A, 4'd7}: font_row = 8'h04;
		{7'h5A, 4'd8}: font_row = 8'h08;
		{7'h5A, 4'd9}: font_row = 8'h10;
		{7'h5A, 4'd10}: font_row = 8'h20;
		{7'h5A, 4'd11}: font_row = 8'h40;
		{7'h5A, 4'd12}: font_row = 8'h40;
		{7'h5A, 4'd13}: font_row = 8'h7E;
		{7'h5B, 4'd3}: font_row = 8'h0E;
		{7'h5B, 4'd4}: font_row = 8'h08;
		{7'h5B, 4'd5}: font_row = 8'h08;
		{7'h5B, 4'd6}: font_row = 8'h08;
		{7'h5B, 4'd7}: font_row = 8'h08;
		{7'h5B, 4'd8}: font_row = 8'h08;
		{7'h5B, 4'd9}: font_row = 8'h08;
		{7'h5B, 4'd10}: font_row = 8'h08;
		{7'h5B, 4'd11}: font_row = 8'h08;
		{7'h5B, 4'd12}: font_row = 8'h08;
		{7'h5B, 4'd13}: font_row = 8'h08;
		{7'h5B, 4'd14}: font_row = 8'h0E;
		{7'h5C, 4'd4}: font_row = 8'h40;
		{7'h5C, 4'd5}: font_row = 8'h40;
		{7'h5C, 4'd6}: font_row = 8'h20;
		{7'h5C, 4'd7}: font_row = 8'h10;
		{7'h5C, 4'd8}: font_row = 8'h10;
		{7'h5C, 4'd9}: font_row = 8'h08;
		{7'h5C, 4'd10}: font_row = 8'h08;
		{7'h5C, 4'd11}: font_row = 8'h04;
		{7'h5C, 4'd12}: font_row = 8'h02;
		{7'h5C, 4'd13}: font_row = 8'h02;
		{7'h5D, 4'd3}: font_row = 8'h70;
		{7'h5D, 4'd4}: font_row = 8'h10;
		{7'h5D, 4'd5}: font_row = 8'h10;
		{7'h5D, 4'd6}: font_row = 8'h10;
		{7'h5D, 4'd7}: font_row = 8'h10;
		{7'h5D, 4'd8}: font_row = 8'h10;
		{7'h5D, 4'd9}: font_row = 8'h10;
		{7'h5D, 4'd10}: font_row = 8'h10;
		{7'h5D, 4'd11}: font_row = 8'h10;
		{7'h5D, 4'd12}: font_row = 8'h10;
		{7'h5D, 4'd13}: font_row = 8'h10;
		{7'h5D, 4'd14}: font_row = 8'h70;
		{7'h5E, 4'd2}: font_row = 8'h18;
		{7'h5E, 4'd3}: font_row = 8'h24;
		{7'h5E, 4'd4}: font_row = 8'h42;
		{7'h5F, 4'd14}: font_row = 8'h7F;
		{7'h60, 4'd1}: font_row = 8'h20;
		{7'h60, 4'd2}: font_row = 8'h10;
		{7'h60, 4'd3}: font_row = 8'h08;
		{7'h61, 4'd6}: font_row = 8'h3C;
		{7'h61, 4'd7}: font_row = 8'h42;
		{7'h61, 4'd8}: font_row = 8'h02;
		{7'h61, 4'd9}: font_row = 8'h3E;
		{7'h61, 4'd10}: font_row = 8'h42;
		{7'h61, 4'd11}: font_row = 8'h42;
		{7'h61, 4'd12}: font_row = 8'h46;
		{7'h61, 4'd13}: font_row = 8'h3A;
		{7'h62, 4'd3}: font_row = 8'h40;
		{7'h62, 4'd4}: font_row = 8'h40;
		{7'h62, 4'd5}: font_row = 8'h40;
		{7'h62, 4'd6}: font_row = 8'h5C;
		{7'h62, 4'd7}: font_row = 8'h62;
		{7'h62, 4'd8}: font_row = 8'h42;
		{7'h62, 4'd9}: font_row = 8'h42;
		{7'h62, 4'd10}: font_row = 8'h42;
		{7'h62, 4'd11}: font_row = 8'h42;
		{7'h62, 4'd12}: font_row = 8'h62;
		{7'h62, 4'd13}: font_row = 8'h5C;
		{7'h63, 4'd6}: font_row = 8'h3C;
		{7'h63, 4'd7}: font_row = 8'h42;
		{7'h63, 4'd8}: font_row = 8'h40;
		{7'h63, 4'd9}: font_row = 8'h40;
		{7'h63, 4'd10}: font_row = 8'h40;
		{7'h63, 4'd11}: font_row = 8'h40;
		{7'h63, 4'd12}: font_row = 8'h42;
		{7'h63, 4'd13}: font_row = 8'h3C;
		{7'h64, 4'd3}: font_row = 8'h02;
		{7'h64, 4'd4}: font_row = 8'h02;
		{7'h64, 4'd5}: font_row = 8'h02;
		{7'h64, 4'd6}: font_row = 8'h3A;
		{7'h64, 4'd7}: font_row = 8'h46;
		{7'h64, 4'd8}: font_row = 8'h42;
		{7'h64, 4'd9}: font_row = 8'h42;
		{7'h64, 4'd10}: font_row = 8'h42;
		{7'h64, 4'd11}: font_row = 8'h42;
		{7'h64, 4'd12}: font_row = 8'h46;
		{7'h64, 4'd13}: font_row = 8'h3A;
		{7'h65, 4'd6}: font_row = 8'h3C;
		{7'h65, 4'd7}: font_row = 8'h42;
		{7'h65, 4'd8}: font_row = 8'h42;
		{7'h65, 4'd9}: font_row = 8'h7E;
		{7'h65, 4'd10}: font_row = 8'h40;
		{7'h65, 4'd11}: font_row = 8'h40;
		{7'h65, 4'd12}: font_row = 8'h42;
		{7'h65, 4'd13}: font_row = 8'h3C;
		{7'h66, 4'd3}: font_row = 8'h0C;
		{7'h66, 4'd4}: font_row = 8'h10;
		{7'h66, 4'd5}: font_row = 8'h10;
		{7'h66, 4'd6}: font_row = 8'h10;
		{7'h66, 4'd7}: font_row = 8'h7C;
		{7'h66, 4'd8}: font_row = 8'h10;
		{7'h66, 4'd9}: font_row = 8'h10;
		{7'h66, 4'd10}: font_row = 8'h10;
		{7'h66, 4'd11}: font_row = 8'h10;
		{7'h66, 4'd12}: font_row = 8'h10;
		{7'h66, 4'd13}: font_row = 8'h10;
		{7'h67, 4'd5}: font_row = 8'h02;
		{7'h67, 4'd6}: font_row = 8'h3A;
		{7'h67, 4'd7}: font_row = 8'h44;
		{7'h67, 4'd8}: font_row = 8'h44;
		{7'h67, 4'd9}: font_row = 8'h44;
		{7'h67, 4'd10}: font_row = 8'h38;
		{7'h67, 4'd11}: font_row = 8'h20;
		{7'h67, 4'd12}: font_row = 8'h3C;
		{7'h67, 4'd13}: font_row = 8'h42;
		{7'h67, 4'd14}: font_row = 8'h42;
		{7'h67, 4'd15}: font_row = 8'h3C;
		{7'h68, 4'd3}: font_row = 8'h40;
		{7'h68, 4'd4}: font_row = 8'h40;
		{7'h68, 4'd5}: font_row = 8'h40;
		{7'h68, 4'd6}: font_row = 8'h5C;
		{7'h68, 4'd7}: font_row = 8'h62;
		{7'h68, 4'd8}: font_row = 8'h42;
		{7'h68, 4'd9}: font_row = 8'h42;
		{7'h68, 4'd10}: font_row = 8'h42;
		{7'h68, 4'd11}: font_row = 8'h42;
		{7'h68, 4'd12}: font_row = 8'h42;
		{7'h68, 4'd13}: font_row = 8'h42;
		{7'h69, 4'd3}: font_row = 8'h08;
		{7'h69, 4'd4}: font_row = 8'h08;
		{7'h69, 4'd6}: font_row = 8'h18;
		{7'h69, 4'd7}: font_row = 8'h08;
		{7'h69, 4'd8}: font_row = 8'h08;
		{7'h69, 4'd9}: font_row = 8'h08;
		{7'h69, 4'd10}: font_row = 8'h08;
		{7'h69, 4'd11}: font_row = 8'h08;
		{7'h69, 4'd12}: font_row = 8'h08;
		{7'h69, 4'd13}: font_row = 8'h3E;
		{7'h6A, 4'd3}: font_row = 8'h04;
		{7'h6A, 4'd4}: font_row = 8'h04;
		{7'h6A, 4'd6}: font_row = 8'h0C;
		{7'h6A, 4'd7}: font_row = 8'h04;
		{7'h6A, 4'd8}: font_row = 8'h04;
		{7'h6A, 4'd9}: font_row = 8'h04;
		{7'h6A, 4'd10}: font_row = 8'h04;
		{7'h6A, 4'd11}: font_row = 8'h04;
		{7'h6A, 4'd12}: font_row = 8'h04;
		{7'h6A, 4'd13}: font_row = 8'h04;
		{7'h6A, 4'd14}: font_row = 8'h48;
		{7'h6A, 4'd15}: font_row = 8'h30;
		{7'h6B, 4'd3}: font_row = 8'h40;
		{7'h6B, 4'd4}: font_row = 8'h40;
		{7'h6B, 4'd5}: font_row = 8'h40;
		{7'h6B, 4'd6}: font_row = 8'h44;
		{7'h6B, 4'd7}: font_row = 8'h48;
		{7'h6B, 4'd8}: font_row = 8'h50;
		{7'h6B, 4'd9}: font_row = 8'h60;
		{7'h6B, 4'd10}: font_row = 8'h50;
		{7'h6B, 4'd11}: font_row = 8'h48;
		{7'h6B, 4'd12}: font_row = 8'h44;
		{7'h6B, 4'd13}: font_row = 8'h42;
		{7'h6C, 4'd3}: font_row = 8'h18;
		{7'h6C, 4'd4}: font_row = 8'h08;
		{7'h6C, 4'd5}: font_row = 8'h08;
		{7'h6C, 4'd6}: font_row = 8'h08;
		{7'h6C, 4'd7}: font_row = 8'h08;
		{7'h6C, 4'd8}: font_row = 8'h08;
		{7'h6C, 4'd9}: font_row = 8'h08;
		{7'h6C, 4'd10}: font_row = 8'h08;
		{7'h6C, 4'd11}: font_row = 8'h08;
		{7'h6C, 4'd12}: font_row = 8'h08;
		{7'h6C, 4'd13}: font_row = 8'h3E;
		{7'h6D, 4'd6}: font_row = 8'h76;
		{7'h6D, 4'd7}: font_row = 8'h49;
		{7'h6D, 4'd8}: font_row = 8'h49;
		{7'h6D, 4'd9}: font_row = 8'h49;
		{7'h6D, 4'd10}: font_row = 8'h49;
		{7'h6D, 4'd11}: font_row = 8'h49;
		{7'h6D, 4'd12}: font_row = 8'h49;
		{7'h6D, 4'd13}: font_row = 8'h49;
		{7'h6E, 4'd6}: font_row = 8'h5C;
		{7'h6E, 4'd7}: font_row = 8'h62;
		{7'h6E, 4'd8}: font_row = 8'h42;
		{7'h6E, 4'd9}: font_row = 8'h42;
		{7'h6E, 4'd10}: font_row = 8'h42;
		{7'h6E, 4'd11}: font_row = 8'h42;
		{7'h6E, 4'd12}: font_row = 8'h42;
		{7'h6E, 4'd13}: font_row = 8'h42;
		{7'h6F, 4'd6}: font_row = 8'h3C;
		{7'h6F, 4'd7}: font_row = 8'h42;
		{7'h6F, 4'd8}: font_row = 8'h42;
		{7'h6F, 4'd9}: font_row = 8'h42;
		{7'h6F, 4'd10}: font_row = 8'h42;
		{7'h6F, 4'd11}: font_row = 8'h42;
		{7'h6F, 4'd12}: font_row = 8'h42;
		{7'h6F, 4'd13}: font_row = 8'h3C;
		{7'h70, 4'd6}: font_row = 8'h5C;
		{7'h70, 4'd7}: font_row = 8'h62;
		{7'h70, 4'd8}: font_row = 8'h42;
		{7'h70, 4'd9}: font_row = 8'h42;
		{7'h70, 4'd10}: font_row = 8'h42;
		{7'h70, 4'd11}: font_row = 8'h42;
		{7'h70, 4'd12}: font_row = 8'h62;
		{7'h70, 4'd13}: font_row = 8'h5C;
		{7'h70, 4'd14}: font_row = 8'h40;
		{7'h70, 4'd15}: font_row = 8'h40;
		{7'h71, 4'd6}: font_row = 8'h3A;
		{7'h71, 4'd7}: font_row = 8'h46;
		{7'h71, 4'd8}: font_row = 8'h42;
		{7'h71, 4'd9}: font_row = 8'h42;
		{7'h71, 4'd10}: font_row = 8'h42;
		{7'h71, 4'd11}: font_row = 8'h42;
		{7'h71, 4'd12}: font_row = 8'h46;
		{7'h71, 4'd13}: font_row = 8'h3A;
		{7'h71, 4'd14}: font_row = 8'h02;
		{7'h71, 4'd15}: font_row = 8'h02;
		{7'h72, 4'd6}: font_row = 8'h5C;
		{7'h72, 4'd7}: font_row = 8'h62;
		{7'h72, 4'd8}: font_row = 8'h42;
		{7'h72, 4'd9}: font_row = 8'h40;
		{7'h72, 4'd10}: font_row = 8'h40;
		{7'h72, 4'd11}: font_row = 8'h40;
		{7'h72, 4'd12}: font_row = 8'h40;
		{7'h72, 4'd13}: font_row = 8'h40;
		{7'h73, 4'd6}: font_row = 8'h3C;
		{7'h73, 4'd7}: font_row = 8'h42;
		{7'h73, 4'd8}: font_row = 8'h40;
		{7'h73, 4'd9}: font_row = 8'h30;
		{7'h73, 4'd10}: font_row = 8'h0C;
		{7'h73, 4'd11}: font_row = 8'h02;
		{7'h73, 4'd12}: font_row = 8'h42;
		{7'h73, 4'd13}: font_row = 8'h3C;
		{7'h74, 4'd4}: font_row = 8'h10;
		{7'h74, 4'd5}: font_row = 8'h10;
		{7'h74, 4'd6}: font_row = 8'h10;
		{7'h74, 4'd7}: font_row = 8'h7C;
		{7'h74, 4'd8}: font_row = 8'h10;
		{7'h74, 4'd9}: font_row = 8'h10;
		{7'h74, 4'd10}: font_row = 8'h10;
		{7'h74, 4'd11}: font_row = 8'h10;
		{7'h74, 4'd12}: font_row = 8'h10;
		{7'h74, 4'd13}: font_row = 8'h0C;
		{7'h75, 4'd6}: font_row = 8'h42;
		{7'h75, 4'd7}: font_row = 8'h42;
		{7'h75, 4'd8}: font_row = 8'h42;
		{7'h75, 4'd9}: font_row = 8'h42;
		{7'h75, 4'd10}: font_row = 8'h42;
		{7'h75, 4'd11}: font_row = 8'h42;
		{7'h75, 4'd12}: font_row = 8'h46;
		{7'h75, 4'd13}: font_row = 8'h3A;
		{7'h76, 4'd6}: font_row = 8'h42;
		{7'h76, 4'd7}: font_row = 8'h42;
		{7'h76, 4'd8}: font_row = 8'h42;
		{7'h76, 4'd9}: font_row = 8'h24;
		{7'h76, 4'd10}: font_row = 8'h24;
		{7'h76, 4'd11}: font_row = 8'h24;
		{7'h76, 4'd12}: font_row = 8'h18;
		{7'h76, 4'd13}: font_row = 8'h18;
		{7'h77, 4'd6}: font_row = 8'h41;
		{7'h77, 4'd7}: font_row = 8'h49;
		{7'h77, 4'd8}: font_row = 8'h49;
		{7'h77, 4'd9}: font_row = 8'h49;
		{7'h77, 4'd10}: font_row = 8'h49;
		{7'h77, 4'd11}: font_row = 8'h49;
		{7'h77, 4'd12}: font_row = 8'h49;
		{7'h77, 4'd13}: font_row = 8'h36;
		{7'h78, 4'd6}: font_row = 8'h42;
		{7'h78, 4'd7}: font_row = 8'h42;
		{7'h78, 4'd8}: font_row = 8'h24;
		{7'h78, 4'd9}: font_row = 8'h18;
		{7'h78, 4'd10}: font_row = 8'h18;
		{7'h78, 4'd11}: font_row = 8'h24;
		{7'h78, 4'd12}: font_row = 8'h42;
		{7'h78, 4'd13}: font_row = 8'h42;
		{7'h79, 4'd6}: font_row = 8'h42;
		{7'h79, 4'd7}: font_row = 8'h42;
		{7'h79, 4'd8}: font_row = 8'h42;
		{7'h79, 4'd9}: font_row = 8'h42;
		{7'h79, 4'd10}: font_row = 8'h42;
		{7'h79, 4'd11}: font_row = 8'h26;
		{7'h79, 4'd12}: font_row = 8'h1A;
		{7'h79, 4'd13}: font_row = 8'h02;
		{7'h79, 4'd14}: font_row = 8'h02;
		{7'h79, 4'd15}: font_row = 8'h3C;
		{7'h7A, 4'd6}: font_row = 8'h7E;
		{7'h7A, 4'd7}: font_row = 8'h02;
		{7'h7A, 4'd8}: font_row = 8'h04;
		{7'h7A, 4'd9}: font_row = 8'h08;
		{7'h7A, 4'd10}: font_row = 8'h10;
		{7'h7A, 4'd11}: font_row = 8'h20;
		{7'h7A, 4'd12}: font_row = 8'h40;
		{7'h7A, 4'd13}: font_row = 8'h7E;
		{7'h7B, 4'd3}: font_row = 8'h0C;
		{7'h7B, 4'd4}: font_row = 8'h10;
		{7'h7B, 4'd5}: font_row = 8'h10;
		{7'h7B, 4'd6}: font_row = 8'h08;
		{7'h7B, 4'd7}: font_row = 8'h08;
		{7'h7B, 4'd8}: font_row = 8'h10;
		{7'h7B, 4'd9}: font_row = 8'h20;
		{7'h7B, 4'd10}: font_row = 8'h10;
		{7'h7B, 4'd11}: font_row = 8'h08;
		{7'h7B, 4'd12}: font_row = 8'h08;
		{7'h7B, 4'd13}: font_row = 8'h10;
		{7'h7B, 4'd14}: font_row = 8'h10;
		{7'h7B, 4'd15}: font_row = 8'h0C;
		{7'h7C, 4'd2}: font_row = 8'h08;
		{7'h7C, 4'd3}: font_row = 8'h08;
		{7'h7C, 4'd4}: font_row = 8'h08;
		{7'h7C, 4'd5}: font_row = 8'h08;
		{7'h7C, 4'd6}: font_row = 8'h08;
		{7'h7C, 4'd7}: font_row = 8'h08;
		{7'h7C, 4'd8}: font_row = 8'h08;
		{7'h7C, 4'd9}: font_row = 8'h08;
		{7'h7C, 4'd10}: font_row = 8'h08;
		{7'h7C, 4'd11}: font_row = 8'h08;
		{7'h7C, 4'd12}: font_row = 8'h08;
		{7'h7C, 4'd13}: font_row = 8'h08;
		{7'h7C, 4'd14}: font_row = 8'h08;
		{7'h7C, 4'd15}: font_row = 8'h08;
		{7'h7D, 4'd3}: font_row = 8'h30;
		{7'h7D, 4'd4}: font_row = 8'h08;
		{7'h7D, 4'd5}: font_row = 8'h08;
		{7'h7D, 4'd6}: font_row = 8'h10;
		{7'h7D, 4'd7}: font_row = 8'h10;
		{7'h7D, 4'd8}: font_row = 8'h08;
		{7'h7D, 4'd9}: font_row = 8'h04;
		{7'h7D, 4'd10}: font_row = 8'h08;
		{7'h7D, 4'd11}: font_row = 8'h10;
		{7'h7D, 4'd12}: font_row = 8'h10;
		{7'h7D, 4'd13}: font_row = 8'h08;
		{7'h7D, 4'd14}: font_row = 8'h08;
		{7'h7D, 4'd15}: font_row = 8'h30;
		{7'h7E, 4'd3}: font_row = 8'h31;
		{7'h7E, 4'd4}: font_row = 8'h49;
		{7'h7E, 4'd5}: font_row = 8'h46;
		{7'h7F, 4'd6}: font_row = 8'hFF;
		{7'h7F, 4'd7}: font_row = 8'hFF;
		{7'h7F, 4'd8}: font_row = 8'hFF;
		{7'h7F, 4'd9}: font_row = 8'hFF;
		default: font_row = 8'h00;
	endcase
end

reg [23:0] pal;
always @(*)
begin
	case (color_s2)
		3'd0: pal = 24'hE8ECF4;   // white
		3'd1: pal = 24'h20FF60;   // green
		3'd2: pal = 24'hFFC000;   // amber
		3'd3: pal = 24'h40D8FF;   // cyan
		3'd4: pal = 24'h7C8AA4;   // dim
		3'd5: pal = 24'hA0FF80;   // lime
		3'd6: pal = 24'hFF7090;   // pink
		3'd7: pal = 24'h5A78B4;   // label
	endcase
end

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		text_on <= 1'b0; text_rgb <= 24'd0; panel <= 1'b0;
	end
	else if (pix_en == 1'b1)
	begin
		text_on  <= font_row[3'd7 - gcol_s2];
		text_rgb <= pal;
		panel    <= panel_s2;
	end
end

endmodule
