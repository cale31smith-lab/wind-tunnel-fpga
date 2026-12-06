`timescale 1ns/1ps
// ============================================================================
// step_test.v - hardware step-response measurement                   [M4]
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// The board tests itself: the PID holds RPM_LOW, the setpoint steps to
// RPM_HIGH, and this module measures the response (all times in 10 ms ticks):
//   rise time      : ticks from 10% to 90% of the step
//   overshoot      : (peak - RPM_HIGH) * 100 / (RPM_HIGH - RPM_LOW)  [%]
//   settling time  : ticks after the step until RPM stays within +/-5% of
//                    the step size for the rest of the watch window
//   steady error   : |RPM_HIGH - average of the last 64 samples|
//
// FSM:
//   IDLE       : wait for start
//   SETTLE_LOW : setpoint = RPM_LOW for SETTLE_TICKS (3 s)
//   STEP       : setpoint = RPM_HIGH, clear the trackers
//   WATCH      : WATCH_TICKS (5 s): track 10%/90% crossings, peak, last time
//                outside the band, and sum the last 64 samples
//   COMPUTE    : overshoot % with seq_divider (shared-hardware division)
//   SHOW       : results held, done = 1, setpoint stays at RPM_HIGH
// 'abort' (mode changed away) returns to IDLE at any time.
// ============================================================================
module step_test #(
	parameter [15:0] RPM_LOW      = 16'd800,
	parameter [15:0] RPM_HIGH     = 16'd1400,
	parameter [15:0] SETTLE_TICKS = 16'd300,     // 3 s at 100 Hz
	parameter [15:0] WATCH_TICKS  = 16'd500      // 5 s
)(
	input             clk,
	input             rst,           // active-low
	input             start,         // 1-clk pulse from mode_fsm
	input             abort,         // 1 = left STEP_TEST mode
	input             tick,          // 100 Hz
	input      [15:0] measured,      // RPM
	output reg [15:0] setpoint,      // drives the PID during the test
	output reg [15:0] rise_ticks,    // 16'hFFFF = never reached 90%
	output reg [15:0] settle_ticks,
	output reg [7:0]  overshoot_pct,
	output reg [15:0] steady_err,
	output reg        done           // 1 while results are valid (SHOW)
);

reg [2:0] S;
parameter IDLE       = 3'd0,
          SETTLE_LOW = 3'd1,
          STEP       = 3'd2,
          WATCH      = 3'd3,
          COMPUTE    = 3'd4,
          WAIT_DIV   = 3'd5,
          SHOW       = 3'd6;

/* thresholds (constants, worked out at compile time) */
localparam [15:0] SPAN = RPM_HIGH - RPM_LOW;
localparam [15:0] L10  = RPM_LOW + SPAN / 16'd10;
localparam [15:0] L90  = RPM_LOW + (SPAN * 16'd9) / 16'd10;
localparam [15:0] BAND = SPAN / 16'd20;                 // 5% of the step

/* trackers */
reg [15:0] t;              // ticks since the step
reg [15:0] t10, t90;
reg        seen10, seen90;
reg [15:0] peak;
reg [15:0] last_out;       // last tick outside the band (+1)
reg [21:0] sum;            // sum of the last 64 samples

wire [15:0] dev = (measured > RPM_HIGH) ? (measured - RPM_HIGH) : (RPM_HIGH - measured);
wire [15:0] avg = sum[21:6];                            // sum / 64

/* divider for the overshoot percentage */
reg         div_start;
reg  [31:0] div_dividend;
wire [31:0] div_q, div_r;
wire        div_busy, div_done;
seq_divider #(.WIDTH(32)) u_div (
	.clk       (clk),
	.rst       (rst),
	.start     (div_start),
	.dividend  (div_dividend),
	.divisor   ({16'd0, SPAN}),
	.quotient  (div_q),
	.remainder (div_r),
	.busy      (div_busy),
	.done      (div_done)
);

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		S             <= IDLE;
		setpoint      <= RPM_LOW;
		rise_ticks    <= 16'd0;
		settle_ticks  <= 16'd0;
		overshoot_pct <= 8'd0;
		steady_err    <= 16'd0;
		done          <= 1'b0;
		t <= 16'd0; t10 <= 16'd0; t90 <= 16'd0;
		seen10 <= 1'b0; seen90 <= 1'b0;
		peak <= 16'd0; last_out <= 16'd0; sum <= 22'd0;
		div_start <= 1'b0; div_dividend <= 32'd0;
	end
	else if (abort == 1'b1)
	begin
		S         <= IDLE;
		done      <= 1'b0;
		div_start <= 1'b0;
	end
	else
	begin
		div_start <= 1'b0;
		case (S)
			IDLE:
				if (start == 1'b1)
				begin
					setpoint <= RPM_LOW;
					done     <= 1'b0;
					t        <= 16'd0;
					S        <= SETTLE_LOW;
				end
			SETTLE_LOW:
				if (tick == 1'b1)
				begin
					if (t == SETTLE_TICKS - 16'd1)
						S <= STEP;
					else
						t <= t + 16'd1;
				end
			STEP:
			begin
				setpoint <= RPM_HIGH;
				t <= 16'd0; t10 <= 16'd0; t90 <= 16'd0;
				seen10 <= 1'b0; seen90 <= 1'b0;
				peak <= 16'd0; last_out <= 16'd0; sum <= 22'd0;
				S <= WATCH;
			end
			WATCH:
				if (tick == 1'b1)
				begin
					if (!seen10 && measured >= L10) begin seen10 <= 1'b1; t10 <= t; end
					if (!seen90 && measured >= L90) begin seen90 <= 1'b1; t90 <= t; end
					if (measured > peak)  peak     <= measured;
					if (dev > BAND)       last_out <= t + 16'd1;
					if (t >= WATCH_TICKS - 16'd64) sum <= sum + {6'd0, measured};
					if (t == WATCH_TICKS - 16'd1)
						S <= COMPUTE;
					else
						t <= t + 16'd1;
				end
			COMPUTE:
			begin
				rise_ticks   <= seen90 ? (t90 - t10) : 16'hFFFF;
				settle_ticks <= last_out;
				steady_err   <= (avg > RPM_HIGH) ? (avg - RPM_HIGH) : (RPM_HIGH - avg);
				div_dividend <= (peak > RPM_HIGH) ? ({16'd0, peak - RPM_HIGH} * 32'd100) : 32'd0;
				div_start    <= 1'b1;
				S <= WAIT_DIV;
			end
			WAIT_DIV:
				if (div_done == 1'b1)
				begin
					overshoot_pct <= (div_q > 32'd255) ? 8'd255 : div_q[7:0];
					done <= 1'b1;
					S    <= SHOW;
				end
			SHOW:
				if (start == 1'b1)            // run again
				begin
					setpoint <= RPM_LOW;
					done     <= 1'b0;
					t        <= 16'd0;
					S        <= SETTLE_LOW;
				end
			default:
				S <= IDLE;
		endcase
	end
end

endmodule
