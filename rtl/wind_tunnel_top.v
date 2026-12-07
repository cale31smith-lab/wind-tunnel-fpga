`timescale 1ns/1ps
// ============================================================================
// wind_tunnel_top.v - top level for the DE1-SoC
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
// Team: James Wood, Cale Smith
// Board: DE1-SoC, Cyclone V 5CSEMA5F31C6, CLOCK_50 = 50 MHz
// Fan:   Noctua NF-P12 redux-1700 PWM (1700 RPM max, ~550 RPM at 20% PWM,
//        2 tach pulses per revolution, open-collector tach)
//
// ---------------------------------------------------------------------------
// THIS VERSION: M1-M5 (manual, PID closed loop, step test, auto-tune) + VGA
//   KEY[0]   = reset (active-low, course convention)
//   KEY[1]   = MODE: MANUAL -> CLOSED LOOP -> STEP TEST -> AUTOTUNE -> MANUAL
//              (AUTOTUNE returns to CLOSED LOOP by itself with the new gains)
//   KEY[2]   = VIEW: steps through what HEX shows (see below)
//   SW[6:0]  = MANUAL: duty % (0..99)   CLOSED LOOP: setpoint = SW x 20 RPM
//              (clamped to 600..1600 RPM, e.g. SW = 60 -> 1200 RPM)
//   SW[7]    = VGA test pattern (color bars)      SW[8] = pause the VGA graph
//   SW[9]    = MANUAL only: force 100%
//   LEDR[3..6] = mode: 3 MANUAL, 4 CLOSED LOOP, 5 STEP TEST, 6 AUTOTUNE
//   LEDR[0]  = filtered tach   LEDR[1] = stalled   LEDR[2] = new RPM reading
//   LEDR[7]  = last auto-tune worked   LEDR[8] = step-test results ready
//   LEDR[9]  = PWM output
//
//   HEX (MANUAL): HEX3..0 = RPM, HEX5..4 = duty % ("FF" = SW[9] full speed)
//   HEX (CLOSED LOOP / AUTOTUNE / STEP TEST while running), KEY[2] cycles:
//     view 0: HEX3..0 = RPM,        HEX5..4 = duty %  ("tu" while tuning)
//     view 1: HEX3..0 = setpoint,   HEX5..4 = "SP"
//     view 2: HEX3..0 = Kp x 100,   HEX5..4 = "P"   (e.g. 1271 = 12.71)
//     view 3: HEX3..0 = Ki x 100,   HEX5..4 = "I"
//     view 4: HEX3..0 = Kd x 100,   HEX5..4 = "d"
//   HEX (STEP TEST finished), KEY[2] cycles:
//     "r" rise time ms | "o" overshoot % | "S" settling time ms | "E" steady error RPM
//   VGA: top panel with live RPM / setpoint / duty, mode, gains, status or
//        step-test results; graph of RPM (shaded) + setpoint with labeled
//        RPM and time axes (vga_text.v draws the text)
//
// Modules: pwm_gen, rpm_meter (tach_period + seq_divider), rpm_guard, mode_fsm (key_press),
//          pid_controller, step_test, autotune, vga_timing, stripchart, vga_text
// ============================================================================
module wind_tunnel_top #(
	// 0 = FPGA pin drives the fan's PWM wire directly (push-pull, Noctua's
	//     recommended drive). ONLY if the fan's PWM pin measures <= 3.3 V
	//     with the fan powered and the wire unconnected (see README).
	// 1 = external NPN/N-MOSFET stage between the FPGA and the fan (needed if
	//     the fan pulls PWM up to 5 V). The transistor inverts, so we invert.
	parameter PWM_INVERT    = 1'b0,
	parameter DISPLAY_TICKS = 12500000,  // 4 Hz display refresh at 50 MHz
	parameter SAMPLE_TICKS  = 2500000,   // 20 Hz graph samples (640 = 32 s)
	parameter TICK_CYCLES   = 500000,    // 100 Hz control loop
	parameter KEY_LOCKOUT   = 1000000,   // 20 ms button debounce
	parameter [15:0] TUNE_SP = 16'd1000  // RPM the auto-tune oscillates around
)(
	//////////// CLOCK //////////
	input         CLOCK_50,

	//////////// KEY / SW / LED //////////
	input  [3:0]  KEY,
	input  [9:0]  SW,
	output [9:0]  LEDR,

	//////////// SEG7 //////////
	output [6:0]  HEX0,
	output [6:0]  HEX1,
	output [6:0]  HEX2,
	output [6:0]  HEX3,
	output [6:0]  HEX4,
	output [6:0]  HEX5,

	//////////// FAN (GPIO_0 header) //////////
	output        FAN_PWM,     // GPIO_0[0]
	input         FAN_TACH,    // GPIO_0[1]

	//////////// VGA (used from M2 on) //////////
	output [7:0]  VGA_R,
	output [7:0]  VGA_G,
	output [7:0]  VGA_B,
	output        VGA_CLK,
	output        VGA_HS,
	output        VGA_VS,
	output        VGA_BLANK_N,
	output        VGA_SYNC_N
);

/* ---------------- board signal names ---------------- */
wire clk = CLOCK_50;
wire rst = KEY[0];          // active-low reset

/* ---------------- RPM measurement ---------------- */
wire [15:0] rpm_raw;        // straight from the tach meter
wire        rpm_raw_valid;
wire [15:0] rpm;            // guarded: what everything else uses
wire        rpm_valid;
wire        stalled;
wire        tach_clean;

rpm_meter u_rpm (
	.clk        (clk),
	.rst        (rst),
	.tach_in    (FAN_TACH),
	.rpm        (rpm_raw),
	.rpm_valid  (rpm_raw_valid),
	.stalled    (stalled),
	.tach_clean (tach_clean)
);

/* safeguard: median of 3 readings + hold short dropouts (see rpm_guard.v) */
rpm_guard u_guard (
	.clk       (clk),
	.rst       (rst),
	.rpm_in    (rpm_raw),
	.rpm_valid (rpm_raw_valid),
	.stalled   (stalled),
	.rpm_out   (rpm),
	.out_valid (rpm_valid)
);

/* ---------------- control tick (100 Hz) ---------------- */
reg [18:0] tick_cnt;
reg        tick;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		tick_cnt <= 19'd0;
		tick     <= 1'b0;
	end
	else if (tick_cnt == TICK_CYCLES - 1)
	begin
		tick_cnt <= 19'd0;
		tick     <= 1'b1;
	end
	else
	begin
		tick_cnt <= tick_cnt + 19'd1;
		tick     <= 1'b0;
	end
end

/* ---------------- mode FSM (KEY[1]) ---------------- */
parameter MANUAL      = 2'd0,
          CLOSED_LOOP = 2'd1,
          STEP_TEST   = 2'd2,
          AUTOTUNE    = 2'd3;

wire [1:0] mode;
wire       start_step, start_tune;
wire       step_done, tune_done, tune_ok;

mode_fsm #(.LOCKOUT(KEY_LOCKOUT)) u_mode (
	.clk        (clk),
	.rst        (rst),
	.key_mode_n (KEY[1]),
	.step_done  (step_done),
	.tune_done  (tune_done),
	.mode       (mode),
	.start_step (start_step),
	.start_tune (start_tune)
);

/* ---------------- manual duty from the switches (M1) ---------------- */
reg  [6:0]  duty_pct_sw;    // 0..100
reg  [10:0] duty_sw;        // 0..2000 PWM counts (20 counts per percent)

always @(*)
begin
	if (SW[9] == 1'b1)
		duty_pct_sw = 7'd100;
	else if (SW[6:0] > 7'd99)
		duty_pct_sw = 7'd99;
	else
		duty_pct_sw = SW[6:0];

	duty_sw = duty_pct_sw * 11'd20;
end

/* ---------------- setpoint from the switches: SW x 20 RPM, 600..1600 ---------------- */
wire [15:0] sp_raw = SW[6:0] * 16'd20;
wire [15:0] sp_sw  = (sp_raw < 16'd600)  ? 16'd600  :
                     (sp_raw > 16'd1600) ? 16'd1600 : sp_raw;

/* ---------------- M4: step test (drives the setpoint during the test) ---------------- */
wire [15:0] st_setpoint, rise_ticks, settle_ticks, steady_err;
wire [7:0]  overshoot_pct;

step_test u_step (
	.clk           (clk),
	.rst           (rst),
	.start         (start_step),
	.abort         (mode != STEP_TEST),
	.tick          (tick),
	.measured      (rpm),
	.setpoint      (st_setpoint),
	.rise_ticks    (rise_ticks),
	.settle_ticks  (settle_ticks),
	.overshoot_pct (overshoot_pct),
	.steady_err    (steady_err),
	.done          (step_done)
);

/* ---------------- active setpoint ---------------- */
reg [15:0] setpoint;
always @(*)
begin
	case (mode)
		STEP_TEST: setpoint = st_setpoint;
		AUTOTUNE:  setpoint = TUNE_SP;
		default:   setpoint = sp_sw;
	endcase
end

/* ---------------- M5: relay auto-tune (owns the PID gains) ---------------- */
wire [10:0] duty_tune;
wire [15:0] kp, ki, kd;

autotune u_tune (
	.clk      (clk),
	.rst      (rst),
	.start    (start_tune),
	.abort    (mode != AUTOTUNE),
	.tick     (tick),
	.setpoint (TUNE_SP),
	.measured (rpm),
	.duty     (duty_tune),
	.kp       (kp),
	.ki       (ki),
	.kd       (kd),
	.tune_ok  (tune_ok),
	.done     (tune_done)
);

/* ---------------- M3: PID controller ---------------- */
wire [10:0] duty_pid;
wire        pid_done;

/* closed-loop duty never below 30%: keeps the fan well above its weakest
   tach-signal speeds (the PID can still go down to ~575 RPM) */
pid_controller #(.DUTY_MIN(11'd600)) u_pid (
	.clk      (clk),
	.rst      (rst),
	.enable   (mode == CLOSED_LOOP || mode == STEP_TEST),
	.tick     (tick),
	.setpoint (setpoint),
	.measured (rpm),
	.kp       (kp),
	.ki       (ki),
	.kd       (kd),
	.duty     (duty_pid),
	.done     (pid_done)
);

/* ---------------- what drives the fan ---------------- */
reg [10:0] duty;
always @(*)
begin
	case (mode)
		MANUAL:   duty = duty_sw;
		AUTOTUNE: duty = duty_tune;
		default:  duty = duty_pid;           // CLOSED_LOOP, STEP_TEST
	endcase
end

/* ---------------- PWM generator ---------------- */
wire pwm;
wire pwm_period_start;

pwm_gen #(.PERIOD(2000)) u_pwm (
	.clk          (clk),
	.rst          (rst),
	.duty         (duty),
	.pwm          (pwm),
	.period_start (pwm_period_start)
);

assign FAN_PWM = (PWM_INVERT == 1'b1) ? ~pwm : pwm;

/* ---------------- display refresh (4 Hz so digits are readable) ---------------- */
reg [23:0] disp_cnt;
reg [15:0] rpm_disp;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		disp_cnt <= 24'd0;
		rpm_disp <= 16'd0;
	end
	else if (disp_cnt == DISPLAY_TICKS - 1)
	begin
		disp_cnt <= 24'd0;
		rpm_disp <= rpm;
	end
	else
		disp_cnt <= disp_cnt + 24'd1;
end

wire disp_tick = (disp_cnt == DISPLAY_TICKS - 1);   // also refreshes the VGA numbers

/* toggle an LED on every new measurement */
reg meas_led;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
		meas_led <= 1'b0;
	else if (rpm_valid == 1'b1)
		meas_led <= ~meas_led;
end

/* ---------------- VIEW button (KEY[2]) ---------------- */
wire view_press;
key_press #(.LOCKOUT(KEY_LOCKOUT)) u_view_key (
	.clk   (clk),
	.rst   (rst),
	.key_n (KEY[2]),
	.press (view_press),
	.held  ()
);

reg [2:0] view;
reg [1:0] mode_d;
reg       step_done_d;
wire [2:0] view_last = (mode == STEP_TEST && step_done) ? 3'd3 : 3'd4;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		view        <= 3'd0;
		mode_d      <= MANUAL;
		step_done_d <= 1'b0;
	end
	else
	begin
		mode_d      <= mode;
		step_done_d <= step_done;
		if (mode != mode_d || step_done != step_done_d)
			view <= 3'd0;                          // new mode/results: start at view 0
		else if (view_press == 1'b1)
			view <= (view >= view_last) ? 3'd0 : view + 3'd1;
	end
end

/* gains x 100 for display: Q8.8 * 100 / 256 (12.71 shows as 1271) */
wire [23:0] kp_x100 = kp * 8'd100;
wire [23:0] ki_x100 = ki * 8'd100;
wire [23:0] kd_x100 = kd * 8'd100;

/* step-test times: ticks are 10 ms */
wire [19:0] rise_ms   = rise_ticks   * 4'd10;
wire [19:0] settle_ms = settle_ticks * 4'd10;
function [15:0] cap9999(input [23:0] x);
	cap9999 = (x > 24'd9999) ? 16'd9999 : x[15:0];
endfunction

/* letters for HEX5/HEX4 (active-low, bit 0 = segment a) */
parameter [6:0] SEG_BLANK = 7'b1111111,
                SEG_F = 7'b0001110, SEG_S = 7'b0010010, SEG_P = 7'b0001100,
                SEG_I = 7'b1111001, SEG_D = 7'b0100001, SEG_T = 7'b0000111,
                SEG_U = 7'b1100011, SEG_R = 7'b0101111, SEG_O = 7'b0100011,
                SEG_E = 7'b0000110;

/* duty % actually sent to the fan (0..99 on two digits) */
wire [10:0] duty_pct_full = duty / 11'd20;
wire [6:0]  duty_pct_show = (mode == MANUAL) ? ((duty_pct_sw > 7'd99) ? 7'd99 : duty_pct_sw)
                          : ((duty_pct_full > 11'd99) ? 7'd99 : duty_pct_full[6:0]);

reg  [15:0] hex_val;
reg  [6:0]  hex5_lbl, hex4_lbl;
reg         use_lbl;
always @(*)
begin
	hex_val  = rpm_disp;
	use_lbl  = 1'b0;
	hex5_lbl = SEG_BLANK;
	hex4_lbl = SEG_BLANK;
	if (mode == MANUAL)
	begin
		if (SW[9] == 1'b1) begin use_lbl = 1'b1; hex5_lbl = SEG_F; hex4_lbl = SEG_F; end
	end
	else if (mode == STEP_TEST && step_done == 1'b1)
	begin
		use_lbl = 1'b1;
		case (view)
			3'd0:    begin hex_val = cap9999({4'd0, rise_ms});     hex5_lbl = SEG_R; end
			3'd1:    begin hex_val = {8'd0, overshoot_pct};        hex5_lbl = SEG_O; end
			3'd2:    begin hex_val = cap9999({4'd0, settle_ms});   hex5_lbl = SEG_S; end
			default: begin hex_val = steady_err;                   hex5_lbl = SEG_E; end
		endcase
	end
	else
	begin
		case (view)
			3'd0: if (mode == AUTOTUNE) begin use_lbl = 1'b1; hex5_lbl = SEG_T; hex4_lbl = SEG_U; end
			3'd1: begin hex_val = setpoint;                use_lbl = 1'b1; hex5_lbl = SEG_S; hex4_lbl = SEG_P; end
			3'd2: begin hex_val = cap9999(kp_x100[23:8]); use_lbl = 1'b1; hex5_lbl = SEG_P; end
			3'd3: begin hex_val = cap9999(ki_x100[23:8]); use_lbl = 1'b1; hex5_lbl = SEG_I; end
			default: begin hex_val = cap9999(kd_x100[23:8]); use_lbl = 1'b1; hex5_lbl = SEG_D; end
		endcase
	end
end

/* ---------------- seven-segment displays ---------------- */
four_decimal_vals u_rpm_disp (
	.val       (hex_val),
	.seg7_dig0 (HEX0),
	.seg7_dig1 (HEX1),
	.seg7_dig2 (HEX2),
	.seg7_dig3 (HEX3)
);

wire [6:0] pct_dig0, pct_dig1;
two_decimal_vals u_pct_disp (
	.val       (duty_pct_show),
	.seg7_dig0 (pct_dig0),
	.seg7_dig1 (pct_dig1)
);

assign HEX4 = use_lbl ? hex4_lbl : pct_dig0;
assign HEX5 = use_lbl ? hex5_lbl : pct_dig1;

/* ---------------- LEDs ---------------- */
assign LEDR[0] = tach_clean;
assign LEDR[1] = stalled;
assign LEDR[2] = meas_led;
assign LEDR[3] = (mode == MANUAL);
assign LEDR[4] = (mode == CLOSED_LOOP);
assign LEDR[5] = (mode == STEP_TEST);
assign LEDR[6] = (mode == AUTOTUNE);
assign LEDR[7] = tune_ok;
assign LEDR[8] = step_done;
assign LEDR[9] = pwm;

/* ---------------- M2: VGA live graph ---------------- */
/* graph sample rate: one sample every SAMPLE_TICKS clocks (20 Hz) */
reg [21:0] sample_cnt;
reg        sample_tick;
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		sample_cnt  <= 22'd0;
		sample_tick <= 1'b0;
	end
	else if (sample_cnt == SAMPLE_TICKS - 1)
	begin
		sample_cnt  <= 22'd0;
		sample_tick <= 1'b1;
	end
	else
	begin
		sample_cnt  <= sample_cnt + 22'd1;
		sample_tick <= 1'b0;
	end
end

wire       pix_en, vga_hs_raw, vga_vs_raw, vga_active;
wire [9:0] vga_x, vga_y;

vga_timing u_vga (
	.clk    (clk),
	.rst    (rst),
	.pix_en (pix_en),
	.hsync  (vga_hs_raw),
	.vsync  (vga_vs_raw),
	.active (vga_active),
	.x      (vga_x),
	.y      (vga_y)
);

/* on-screen numbers and labels (python/gen_vga_text.py -> rtl/vga_text.v) */
wire [10:0] duty_pct_vga = (mode == MANUAL) ? {4'd0, duty_pct_sw} : duty_pct_full;
wire        txt_on, txt_panel;
wire [23:0] txt_rgb;

vga_text u_text (
	.clk       (clk),
	.rst       (rst),
	.pix_en    (pix_en),
	.x         (vga_x),
	.y         (vga_y),
	.latch     (disp_tick),
	.v_rpm     (rpm),
	.v_set     (setpoint),
	.v_duty    ({5'd0, duty_pct_vga}),
	.v_kp      (kp_x100[23:8]),
	.v_ki      (ki_x100[23:8]),
	.v_kd      (kd_x100[23:8]),
	.v_rise    (cap9999({4'd0, rise_ms})),
	.v_os      ({8'd0, overshoot_pct}),
	.v_settle  (cap9999({4'd0, settle_ms})),
	.v_err     (steady_err),
	.mode      (mode),
	.step_done (step_done),
	.tune_ok   (tune_ok),
	.text_on   (txt_on),
	.text_rgb  (txt_rgb),
	.panel     (txt_panel)
);

stripchart u_chart (
	.clk          (clk),
	.rst          (rst),
	.pix_en       (pix_en),
	.active       (vga_active),
	.hsync_in     (vga_hs_raw),
	.vsync_in     (vga_vs_raw),
	.x            (vga_x),
	.y            (vga_y),
	.sample_tick  (sample_tick),
	.pause        (SW[8]),
	.test_pattern (SW[7]),
	.show_set     (mode != MANUAL),
	.meas_rpm     (rpm),
	.set_rpm      (setpoint),
	.text_on      (txt_on),
	.text_rgb     (txt_rgb),
	.panel        (txt_panel),
	.r_out        (VGA_R),
	.g_out        (VGA_G),
	.b_out        (VGA_B),
	.hsync_out    (VGA_HS),
	.vsync_out    (VGA_VS),
	.blank_n      (VGA_BLANK_N)
);

assign VGA_CLK    = pix_en;      // rising edge lands mid-pixel (see vga_timing.v)
assign VGA_SYNC_N = 1'b0;        // no sync-on-green

endmodule
