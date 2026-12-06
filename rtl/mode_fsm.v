`timescale 1ns/1ps
// ============================================================================
// mode_fsm.v - selects what drives the fan                           [M3]
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// KEY[1] press cycles the mode:
//   MANUAL -> CLOSED_LOOP -> STEP_TEST -> AUTOTUNE -> MANUAL ...
//   MANUAL      : duty from switches (M1 behavior)
//   CLOSED_LOOP : PID holds the RPM setpoint from the switches
//   STEP_TEST   : step_test.v runs an 800 -> 1400 RPM step, measures it,
//                 then STAYS here showing the results (KEY[2] cycles them)
//   AUTOTUNE    : autotune.v finds new gains, then goes to CLOSED_LOOP by
//                 itself (tune_done)
//
// start_step / start_tune: 1-clk pulse on entering STEP_TEST / AUTOTUNE.
// Leaving either mode early (KEY[1]) aborts it - those modules watch 'mode'.
//
// FSM style: state register + next-state logic + output logic.
// ============================================================================
module mode_fsm #(
	parameter LOCKOUT = 1000000          // debounce, 20 ms at 50 MHz
)(
	input            clk,
	input            rst,           // active-low
	input            key_mode_n,    // KEY[1], active-low, asynchronous
	input            step_done,     // from step_test (results ready)
	input            tune_done,     // from autotune
	output reg [1:0] mode,
	output reg       start_step,    // 1-clk pulse
	output reg       start_tune     // 1-clk pulse
);

parameter MANUAL      = 2'd0,
          CLOSED_LOOP = 2'd1,
          STEP_TEST   = 2'd2,
          AUTOTUNE    = 2'd3;

/* synchronizer + debounce + one pulse per press */
wire press;
key_press #(.LOCKOUT(LOCKOUT)) u_key (
	.clk   (clk),
	.rst   (rst),
	.key_n (key_mode_n),
	.press (press),
	.held  ()
);

/* next-state logic */
reg [1:0] NS;
always @(*)
begin
	NS = mode;
	case (mode)
		MANUAL:      if (press) NS = CLOSED_LOOP;
		CLOSED_LOOP: if (press) NS = STEP_TEST;
		STEP_TEST:   if (press) NS = AUTOTUNE;        // step_done: stay, show results
		AUTOTUNE:    if (press)          NS = MANUAL;       // abort
		             else if (tune_done) NS = CLOSED_LOOP;  // new gains -> use them
		default:     NS = MANUAL;
	endcase
end

/* state register + start pulses */
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		mode       <= MANUAL;
		start_step <= 1'b0;
		start_tune <= 1'b0;
	end
	else
	begin
		mode       <= NS;
		start_step <= (NS == STEP_TEST) && (mode != STEP_TEST);
		start_tune <= (NS == AUTOTUNE)  && (mode != AUTOTUNE);
	end
end

endmodule
