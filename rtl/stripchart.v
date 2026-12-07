`timescale 1ns/1ps
// ============================================================================
// stripchart.v - scrolling RPM graph on VGA                          [M2]
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// What it draws (640 x 480):
//   - Top panel (rows 0-81): live numbers from vga_text.v
//   - Measured RPM trace (green, area under it shaded) and setpoint (amber)
//   - Horizontal grid every 200 RPM (labels on the left from vga_text.v),
//     vertical grid every 100 px = 5 s (time labels along the bottom)
//   - 1 pixel = 5 RPM: 0 RPM at row 465, 1800 RPM at row 105
//   - Newest sample on the RIGHT, graph scrolls LEFT; plot starts at x = 40
//     (columns 0-39 hold the axis labels)
//   - 640 samples at 20 Hz = 32 seconds of history (the last 30 s visible)
//
// Memory: one 640 x 18-bit ring buffer in on-chip RAM (M10K block).
//   Each entry = {setpoint height[8:0], measured height[8:0]}, where
//   height = rpm / 5 (done as rpm * 13108 >> 16, no divider), clamped to 360.
//   'head' points at the OLDEST sample (= the next one to overwrite).
//   While drawing column x we read entry (head + x) mod 640, so column 0 is
//   the oldest sample and column 639 the newest -> the graph scrolls.
//
// Pipeline (each stage advances on pix_en):
//   stage 0: x, y, active, syncs come in from vga_timing
//   stage 1: RAM read of column x  (RAM output is registered = 1 pixel late)
//   stage 2: pick the graph color from the RAM data
//   stage 3: wait one pixel for vga_text.v (its text pixel is ready here)
//   stage 4: text on top of the graph -> VGA pins
// The syncs and 'active' are delayed through the SAME four stages, so the
// picture lines up with the sync pulses. (Skipping this delay is the classic
// VGA bug: the image shifts right by a couple of pixels.)
//
// Lines, not dots: each column is drawn from the previous column's height to
// this column's height, so steps in RPM show as solid vertical edges.
//
// Test pattern (test_pattern = 1): 8 color bars, 80 px wide, plus a 1-pixel
// white border. If the left or right border is missing on the monitor, the
// pipeline alignment is off.
// ============================================================================
module stripchart #(
	parameter SAMPLES = 640,
	parameter Y_ZERO  = 465,           // screen row for 0 RPM
	parameter H_MAX   = 360,           // tallest trace height (1800 RPM)
	parameter X_LEFT  = 40,            // first plotted column (left = axis labels)
	parameter PANEL_H = 82             // top panel rows (drawn by vga_text)
)(
	input             clk,
	input             rst,             // active-low
	input             pix_en,
	// from vga_timing (stage 0)
	input             active,
	input             hsync_in,
	input             vsync_in,
	input      [9:0]  x,
	input      [9:0]  y,
	// data in
	input             sample_tick,     // 1-clk pulse: store a new sample
	input             pause,           // 1 = freeze the graph
	input             test_pattern,    // 1 = color bars (bring-up test)
	input             show_set,        // 1 = draw the setpoint trace
	input      [15:0] meas_rpm,
	input      [15:0] set_rpm,
	// text overlay from vga_text.v (stage 3)
	input             text_on,
	input      [23:0] text_rgb,
	input             panel,
	// to the VGA pins (stage 4, aligned)
	output reg [7:0]  r_out,
	output reg [7:0]  g_out,
	output reg [7:0]  b_out,
	output reg        hsync_out,
	output reg        vsync_out,
	output reg        blank_n          // 1 = visible pixel
);

/* ---------------- RPM -> trace height (1 px = 5 RPM) ----------------
   rpm / 5 = rpm * 13108 / 65536 (exact to the pixel for 0..65535) */
function [8:0] rpm_to_h;
	input [15:0] rpm;
	reg   [31:0] p;
	begin
		p = rpm * 32'd13108;
		if (p[31:16] > H_MAX)
			rpm_to_h = H_MAX;
		else
			rpm_to_h = p[24:16];
	end
endfunction

/* ---------------- writer: ring buffer head ---------------- */
reg  [9:0] head;                       // oldest sample = next write slot
wire       we = sample_tick & ~pause;

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
		head <= 10'd0;
	else if (we == 1'b1)
	begin
		if (head == SAMPLES - 1)
			head <= 10'd0;
		else
			head <= head + 10'd1;
	end
end

/* ---------------- read address: (head + x) mod 640 ---------------- */
wire [9:0]  x_vis = (x < SAMPLES) ? x : 10'd0;   // stay in range during blanking
wire [10:0] sum   = {1'b0, head} + {1'b0, x_vis};
wire [9:0]  raddr = (sum >= SAMPLES) ? (sum - SAMPLES) : sum[9:0];

/* ---------------- ring buffer RAM ----------------
   Written as the Quartus simple-dual-port template so it maps to an M10K
   block. No reset here on purpose: RAM contents can't be reset in hardware. */
reg [17:0] mem [0:SAMPLES-1];
reg [17:0] rdata;                      // stage 1: {set_h, meas_h} for column x1

integer k;
initial begin
	for (k = 0; k < SAMPLES; k = k + 1)
		mem[k] = 18'd0;
	rdata = 18'd0;
end

always @(posedge clk)
begin
	if (we == 1'b1)
		mem[head] <= {rpm_to_h(set_rpm), rpm_to_h(meas_rpm)};
	if (pix_en == 1'b1)
		rdata <= mem[raddr];
end

/* ---------------- stage 1: delay position and syncs to match the RAM ---------------- */
reg [9:0] x1, y1;
reg       act1, hs1, vs1;

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		x1 <= 10'd0;  y1 <= 10'd0;
		act1 <= 1'b0; hs1 <= 1'b1; vs1 <= 1'b1;
	end
	else if (pix_en == 1'b1)
	begin
		x1 <= x;      y1 <= y;
		act1 <= active; hs1 <= hsync_in; vs1 <= vsync_in;
	end
end

/* ---------------- stage 2 helpers (combinational) ---------------- */
reg [17:0] rprev;                      // previous column's RAM data

wire [8:0] meas_h      = rdata[8:0];
wire [8:0] set_h       = rdata[17:9];
wire [8:0] meas_h_prev = (x1 == 10'd0) ? meas_h : rprev[8:0];
wire [8:0] set_h_prev  = (x1 == 10'd0) ? set_h  : rprev[17:9];

// 1 if row yy lies on the line from the previous column to this column
// (2 px thick so flat lines are easy to see)
function on_trace;
	input [9:0] yy;
	input [8:0] h_cur;
	input [8:0] h_prev;
	reg   [9:0] y_cur, y_prev, lo, hi;
	begin
		y_cur  = Y_ZERO - h_cur;
		y_prev = Y_ZERO - h_prev;
		lo = (y_cur < y_prev) ? y_cur : y_prev;
		hi = (y_cur < y_prev) ? y_prev : y_cur;
		on_trace = (yy >= lo) && (yy <= hi + 10'd1);
	end
endfunction

wire in_plot = (x1 >= X_LEFT) && (y1 >= 10'd105) && (y1 <= Y_ZERO);

// horizontal grid: every 40 rows = every 200 RPM (200 ... 1800 RPM)
wire grid_h = in_plot && ((y1 == 10'd425) || (y1 == 10'd385) || (y1 == 10'd345) ||
                          (y1 == 10'd305) || (y1 == 10'd265) || (y1 == 10'd225) ||
                          (y1 == 10'd185) || (y1 == 10'd145) || (y1 == 10'd105));
// vertical grid: every 100 px = 5 s, counted back from the newest column (639)
wire grid_v = in_plot && ((x1 == 10'd539) || (x1 == 10'd439) || (x1 == 10'd339) ||
                          (x1 == 10'd239) || (x1 == 10'd139));
wire axis_x = (x1 >= X_LEFT) && ((y1 == Y_ZERO) || (y1 == Y_ZERO + 1));    // 0 RPM line
wire axis_y = (x1 == X_LEFT) && (y1 >= 10'd105) && (y1 <= Y_ZERO);        // left edge
wire mark_1000 = in_plot && (y1 == 10'd265);    // 1000 RPM line a bit brighter

wire hit_meas = in_plot && on_trace(y1, meas_h, meas_h_prev);
wire hit_set  = in_plot && show_set && on_trace(y1, set_h, set_h_prev);
wire fill     = in_plot && (y1 > Y_ZERO - meas_h);      // shade under the RPM curve

/* test pattern: 8 bars of 80 px + 1 px white border */
reg  [2:0] bar;
always @(*)
begin
	if      (x1 < 10'd80)  bar = 3'd0;
	else if (x1 < 10'd160) bar = 3'd1;
	else if (x1 < 10'd240) bar = 3'd2;
	else if (x1 < 10'd320) bar = 3'd3;
	else if (x1 < 10'd400) bar = 3'd4;
	else if (x1 < 10'd480) bar = 3'd5;
	else if (x1 < 10'd560) bar = 3'd6;
	else                   bar = 3'd7;
end
wire border = (x1 == 10'd0) || (x1 == 10'd639) || (y1 == 10'd0) || (y1 == 10'd479);

reg [7:0] r, g, b;                    // stage-2 graph color
reg       hs2, vs2, act2;

/* ---------------- stage 2: choose the color (registered) ---------------- */
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		r <= 8'd0; g <= 8'd0; b <= 8'd0;
		hs2 <= 1'b1; vs2 <= 1'b1; act2 <= 1'b0;
		rprev <= 18'd0;
	end
	else if (pix_en == 1'b1)
	begin
		hs2   <= hs1;
		vs2   <= vs1;
		act2  <= act1;
		rprev <= rdata;

		if (act1 == 1'b0)
			{r, g, b} <= 24'h000000;              // must be black in blanking
		else if (test_pattern == 1'b1)
		begin
			if (border == 1'b1)
				{r, g, b} <= 24'hFFFFFF;
			else case (bar)
				3'd0: {r, g, b} <= 24'hFFFFFF;    // white
				3'd1: {r, g, b} <= 24'hFFFF00;    // yellow
				3'd2: {r, g, b} <= 24'h00FFFF;    // cyan
				3'd3: {r, g, b} <= 24'h00FF00;    // green
				3'd4: {r, g, b} <= 24'hFF00FF;    // magenta
				3'd5: {r, g, b} <= 24'hFF0000;    // red
				3'd6: {r, g, b} <= 24'h0000FF;    // blue
				default: {r, g, b} <= 24'h000000; // black
			endcase
		end
		else if (hit_meas == 1'b1)
			{r, g, b} <= 24'h20FF60;              // measured RPM: green
		else if (hit_set == 1'b1)
			{r, g, b} <= 24'hFFC000;              // setpoint: amber
		else if (axis_x == 1'b1 || axis_y == 1'b1)
			{r, g, b} <= 24'h6A7890;              // axes
		else if (mark_1000 == 1'b1)
			{r, g, b} <= fill ? 24'h2A5A3E : 24'h303A4E;   // 1000 RPM reference
		else if (grid_h == 1'b1 || grid_v == 1'b1)
			{r, g, b} <= fill ? 24'h1C4A2C : 24'h1A2232;   // grid
		else if (fill == 1'b1)
			{r, g, b} <= 24'h0C2E18;              // shaded area under the curve
		else
			{r, g, b} <= 24'h070A12;              // background (very dark blue)
	end
end


/* ---------------- stage 3: delay one pixel to meet vga_text ---------------- */
reg [23:0] rgb3;
reg        hs3, vs3, act3, tp3;
reg [9:0]  y2, y3;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		rgb3 <= 24'd0; hs3 <= 1'b1; vs3 <= 1'b1; act3 <= 1'b0; tp3 <= 1'b0;
		y2 <= 10'd0; y3 <= 10'd0;
	end
	else if (pix_en == 1'b1)
	begin
		rgb3 <= {r, g, b};
		hs3  <= hs2;  vs3 <= vs2;  act3 <= act2;  tp3 <= test_pattern;
		y2   <= y1;   y3  <= y2;
	end
end

/* ---------------- stage 4: text over the graph -> VGA pins ---------------- */
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		{r_out, g_out, b_out} <= 24'd0;
		hsync_out <= 1'b1; vsync_out <= 1'b1; blank_n <= 1'b0;
	end
	else if (pix_en == 1'b1)
	begin
		hsync_out <= hs3;
		vsync_out <= vs3;
		blank_n   <= act3;
		if (act3 == 1'b0)
			{r_out, g_out, b_out} <= 24'h000000;
		else if (tp3 == 1'b1)
			{r_out, g_out, b_out} <= rgb3;                     // test pattern: no text
		else if (text_on == 1'b1)
			{r_out, g_out, b_out} <= text_rgb;
		else if (panel == 1'b1)
			{r_out, g_out, b_out} <= (y3 >= PANEL_H - 2) ? 24'h2B4A80   // panel border
			                                             : 24'h0E1626;  // panel background
		else
			{r_out, g_out, b_out} <= rgb3;
	end
end

endmodule
