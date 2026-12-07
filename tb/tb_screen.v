// ============================================================================
// tb_screen.v - renders one VGA frame from the real Verilog to a PPM image
// vga_timing + vga_text + stripchart, fed with a made-up RPM history.
// Captures pixels exactly as they leave stripchart (r/g/b with blank_n), so
// the picture also proves the 4-stage pipeline lines up with the syncs.
//   +mode=0..3  +done=0/1  +tuned=0/1  +out=file.ppm
// Run: iverilog -g2005 -o s.vvp tb/tb_screen.v rtl/vga_timing.v rtl/vga_text.v rtl/stripchart.v
//      vvp s.vvp +mode=1 +tuned=1 +out=screen.ppm
// ============================================================================
`timescale 1ns/1ps
module tb_screen;

reg clk = 1'b0, rst = 1'b0;
always #10 clk = ~clk;

wire       pix_en, hs, vs, act;
wire [9:0] x, y;
vga_timing u_vga (.clk(clk), .rst(rst), .pix_en(pix_en), .hsync(hs), .vsync(vs), .active(act), .x(x), .y(y));

reg        latch = 1'b0, tick = 1'b0;
reg [15:0] meas = 0, setp = 0;
reg [1:0]  mode = 2'd1;
reg        done = 1'b0, tuned = 1'b1;
wire       t_on, t_panel;
wire [23:0] t_rgb;

vga_text u_text (.clk(clk), .rst(rst), .pix_en(pix_en), .x(x), .y(y), .latch(latch),
	.v_rpm(16'd1198), .v_set(16'd1200), .v_duty(mode == 0 ? 16'd60 : 16'd71),
	.v_kp(16'd1271), .v_ki(16'd63), .v_kd(16'd0),
	.v_rise(16'd420), .v_os(16'd2), .v_settle(16'd910), .v_err(16'd3),
	.mode(mode), .step_done(done), .tune_ok(tuned),
	.text_on(t_on), .text_rgb(t_rgb), .panel(t_panel));

wire [7:0] r, g, b;  wire hso, vso, bn;
stripchart u_chart (.clk(clk), .rst(rst), .pix_en(pix_en), .active(act), .hsync_in(hs), .vsync_in(vs),
	.x(x), .y(y), .sample_tick(tick), .pause(1'b0), .test_pattern(1'b0), .show_set(mode != 0),
	.meas_rpm(meas), .set_rpm(setp), .text_on(t_on), .text_rgb(t_rgb), .panel(t_panel),
	.r_out(r), .g_out(g), .b_out(b), .hsync_out(hso), .vsync_out(vso), .blank_n(bn));

integer fd, k, n, mval, greens, labels, errors;
reg [23:0] px;
real    rpm_f, sp, noise;
reg [8*64-1:0] fname;

initial begin
	if (!$value$plusargs("mode=%d", mval)) mval = 1;
	mode = mval;
	if (!$value$plusargs("done=%d", mval)) mval = 0;  done = mval;
	if (!$value$plusargs("tuned=%d", mval)) mval = 1; tuned = mval;
	if (!$value$plusargs("out=%s", fname)) fname = "screen.ppm";
	#100 rst = 1'b1;

	/* 640 samples of history: setpoint steps, first-order fan response */
	rpm_f = 800.0;
	for (k = 0; k < 640; k = k + 1) begin
		if (mode == 2)      sp = (k < 300) ? 800.0 : 1400.0;
		else if (mode == 0) sp = (k < 200) ? 760.0 : (k < 420 ? 1240.0 : 1090.0);
		else                sp = (k < 120) ? 800.0 : (k < 330 ? 1400.0 : (k < 520 ? 1000.0 : 1200.0));
		rpm_f = rpm_f + (sp - rpm_f) * 0.085 + ((k % 7) - 3) * 0.8;
		meas = rpm_f; setp = sp;
		@(negedge clk) tick = 1'b1; @(negedge clk) tick = 1'b0;
	end
	@(negedge clk) latch = 1'b1; @(negedge clk) latch = 1'b0;
	repeat (400) @(posedge clk);

	/* wait for the start of a frame (vsync falls at the pins), then grab 640x480 */
	@(negedge vso); @(posedge vso);
	fd = $fopen(fname, "w");
	$fwrite(fd, "P3\n640 480\n255\n");
	n = 0; greens = 0; labels = 0; errors = 0;
	while (n < 640*480) begin
		@(posedge clk);
		if (pix_en && bn) begin
			$fwrite(fd, "%0d %0d %0d\n", r, g, b);
			px = {r, g, b};
			/* big RPM digits: x 16..79, y 16..47 must contain green text */
			if (n % 640 >= 16 && n % 640 < 80 && n / 640 >= 16 && n / 640 < 48 && px == 24'h20FF60) greens = greens + 1;
			/* left axis labels: x < 40 below the panel */
			if (n % 640 < 40 && n / 640 > 90 && px == 24'h5A78B4) labels = labels + 1;
			if (n == 30*640 + 630 && px != 24'h0E1626) begin errors = errors + 1; $display("FAIL panel background"); end
			if (n == 81*640 + 300 && px != 24'h2B4A80) begin errors = errors + 1; $display("FAIL panel border"); end
			n = n + 1;
		end
	end
	$fclose(fd);
	if (greens < 100) begin errors = errors + 1; $display("FAIL big RPM digits missing (%0d px)", greens); end
	if (labels < 100) begin errors = errors + 1; $display("FAIL axis labels missing (%0d px)", labels); end
	$display("wrote %0s: %0s (digits %0d px, axis labels %0d px)", fname, errors ? "FAIL" : "PASS", greens, labels);
	$finish;
end

endmodule
