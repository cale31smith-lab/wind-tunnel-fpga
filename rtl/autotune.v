`timescale 1ns/1ps
// ============================================================================
// autotune.v - relay (Astrom-Hagglund) PID auto-tuner                [M5]
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// Idea: replace the PID with a simple relay around the setpoint:
//   if RPM < setpoint - HYST: duty = DUTY_HI
//   if RPM > setpoint + HYST: duty = DUTY_LO
// The fan then oscillates around the setpoint by itself. Measure:
//   Tu = oscillation period (ticks between upward relay switches,
//        averaged over MEAS_CYCLES = 4 cycles -> divide by 4 is a shift)
//   2a = peak-to-peak RPM over those cycles
//   d  = relay amplitude in PWM counts ((DUTY_HI - DUTY_LO) / 2)
// Ultimate gain: Ku = 4*d / (pi*a)   (4/pi * 256 = 326 for Q8.8)
//   -> Ku (Q8.8) = 326 * d * 2 / (2a)
//
// Tuning rule: Ziegler-Nichols PI   Kp = 0.45*Ku,  Ki = 0.54*Ku/Tu,  Kd = 0
//   (Ki per 10 ms tick, everything Q8.8 for pid_controller.)
// Why PI and not the ZN PID rule: rpm_meter gives a new RPM only once per
// revolution, so the measurement moves in steps. The derivative of a step is
// a spike, and in python/autotune_model.py the ZN PID gains made the duty
// jump by 350-800 counts (18-40%) at steady state. ZN PI holds to within
// ~0.2 RPM with ~0.2% overshoot on the 800 -> 1400 step. The PID datapath
// still supports Kd; set KD_FRAC_Q8 to try it.
//
// FSM:
//   IDLE       : wait for start
//   RELAY      : relay control; ignore SETTLE_CYCLES cycles, then measure
//                MEAS_CYCLES cycles (Tu sum, max, min). Timeout -> FINISH (fail)
//   CALC_KU    : start divider  Ku = 326*d*2 / (2a)
//   WAIT_KU    : wait for it, then Kp = Ku*0.45; start divider Ki = (Ku*0.54)/Tu
//   WAIT_KI    : wait for it, Ki ready; Kd = Ku*KD_FRAC*Tu
//   FINISH     : load the new gains (only if the tune worked), done pulse
// 'abort' (mode changed away) returns to IDLE and keeps the old gains.
//
// Must match python/autotune_model.py (checked by tb/tb_autotune.v).
// ============================================================================
module autotune #(
	parameter [10:0] DUTY_HI       = 11'd1400,    // 70%
	parameter [10:0] DUTY_LO       = 11'd800,     // 40%
	parameter [15:0] HYST          = 16'd5,       // RPM
	parameter [3:0]  SETTLE_CYCLES = 4'd2,
	parameter [15:0] TIMEOUT_TICKS = 16'd2000,    // 20 s
	parameter [15:0] KP_FRAC_Q8    = 16'd115,     // 0.45
	parameter [15:0] KI_FRAC_Q8    = 16'd138,     // 0.54
	parameter [15:0] KD_FRAC_Q8    = 16'd0,       // 0 = PI (see above)
	parameter [15:0] KP_DEFAULT    = 16'd384,     // 1.5  (gains used before
	parameter [15:0] KI_DEFAULT    = 16'd8,       // 0.03  the first tune)
	parameter [15:0] KD_DEFAULT    = 16'd0
)(
	input             clk,
	input             rst,         // active-low
	input             start,       // 1-clk pulse from mode_fsm
	input             abort,       // 1 = left AUTOTUNE mode
	input             tick,        // 100 Hz
	input      [15:0] setpoint,    // RPM to oscillate around
	input      [15:0] measured,    // RPM
	output reg [10:0] duty,        // relay output while tuning
	output reg [15:0] kp,          // Q8.8 gains for pid_controller
	output reg [15:0] ki,
	output reg [15:0] kd,
	output reg        tune_ok,     // 1 = last tune worked, 0 = failed/never run
	output reg        done         // 1-clk pulse when finished (ok or not)
);

reg [2:0] S;
parameter IDLE    = 3'd0,
          RELAY   = 3'd1,
          CALC_KU = 3'd2,
          WAIT_KU = 3'd3,
          WAIT_KI = 3'd4,
          FINISH  = 3'd5;

localparam [3:0]  MEAS_CYCLES = 4'd4;                     // divide by 4 = >> 2
localparam [31:0] D_COUNTS    = (DUTY_HI - DUTY_LO) / 2;  // relay amplitude d
localparam [31:0] KU_NUM      = 32'd326 * D_COUNTS * 32'd2;

/* relay + measurement registers */
reg        high;           // relay state: 1 = DUTY_HI
reg [3:0]  cycles;         // upward switches seen
reg [15:0] t;              // tick counter
reg [15:0] last_cross;
reg [17:0] tu_sum;
reg [15:0] rmax, rmin;
reg        ok;

/* results */
reg [31:0] ku;             // Q8.8
reg [15:0] tu;             // ticks
reg [15:0] new_kp, new_ki, new_kd;

/* shared sequential divider (same module rpm_meter uses) */
reg         div_start;
reg  [31:0] div_dividend, div_divisor;
wire [31:0] div_q, div_r;
wire        div_busy, div_done;
seq_divider #(.WIDTH(32)) u_div (
	.clk       (clk),
	.rst       (rst),
	.start     (div_start),
	.dividend  (div_dividend),
	.divisor   (div_divisor),
	.quotient  (div_q),
	.remainder (div_r),
	.busy      (div_busy),
	.done      (div_done)
);

/* gain products (multiply, then shift by 8 for Q8.8) */
wire [47:0] kp_prod = ku * KP_FRAC_Q8;
wire [47:0] ki_prod = ku * KI_FRAC_Q8;
wire [47:0] kd_prod = ku * KD_FRAC_Q8 * tu;
wire [39:0] kp_val  = kp_prod[47:8];
wire [39:0] kd_val  = kd_prod[47:8];

/* relay decisions for this tick */
wire go_low  =  high && (measured > setpoint + HYST);
wire go_high = !high && (measured < setpoint - HYST);

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		S <= IDLE;
		duty <= DUTY_LO;
		kp <= KP_DEFAULT; ki <= KI_DEFAULT; kd <= KD_DEFAULT;
		tune_ok <= 1'b0;
		done <= 1'b0;
		high <= 1'b1; cycles <= 4'd0; t <= 16'd0; last_cross <= 16'd0;
		tu_sum <= 18'd0; rmax <= 16'd0; rmin <= 16'hFFFF; ok <= 1'b0;
		ku <= 32'd0; tu <= 16'd0;
		new_kp <= 16'd0; new_ki <= 16'd0; new_kd <= 16'd0;
		div_start <= 1'b0; div_dividend <= 32'd0; div_divisor <= 32'd1;
	end
	else if (abort == 1'b1)
	begin
		S         <= IDLE;
		done      <= 1'b0;
		div_start <= 1'b0;
	end
	else
	begin
		done      <= 1'b0;
		div_start <= 1'b0;
		case (S)
			IDLE:
				if (start == 1'b1)
				begin
					high   <= 1'b1;
					duty   <= DUTY_HI;
					cycles <= 4'd0;
					t      <= 16'd0;
					tu_sum <= 18'd0;
					rmax   <= 16'd0;
					rmin   <= 16'hFFFF;
					S      <= RELAY;
				end

			RELAY:
				if (tick == 1'b1)
				begin
					t <= t + 16'd1;
					if (go_low)
					begin
						high <= 1'b0;
						duty <= DUTY_LO;
					end
					else if (go_high)
					begin
						high <= 1'b1;
						duty <= DUTY_HI;
						last_cross <= t;
						cycles <= cycles + 4'd1;
						if (cycles == SETTLE_CYCLES)              // start measuring
						begin
							tu_sum <= 18'd0;
							rmax   <= measured;
							rmin   <= measured;
						end
						else if (cycles > SETTLE_CYCLES)
							tu_sum <= tu_sum + {2'd0, t - last_cross};
						if (cycles == SETTLE_CYCLES + MEAS_CYCLES)  // last one
						begin
							ok <= 1'b1;
							S  <= CALC_KU;
						end
					end

					/* peak tracking while measuring (not on the final switch) */
					if (cycles > SETTLE_CYCLES &&
					    !(go_high && cycles == SETTLE_CYCLES + MEAS_CYCLES))
					begin
						if (measured > rmax) rmax <= measured;
						if (measured < rmin) rmin <= measured;
					end

					if (t == TIMEOUT_TICKS - 16'd1 &&
					    !(go_high && cycles == SETTLE_CYCLES + MEAS_CYCLES))
					begin
						ok <= 1'b0;                          // never oscillated
						S  <= FINISH;
					end
				end

			CALC_KU:
			begin
				tu <= tu_sum[17:2];                  // average of 4 periods
				if (rmax == rmin)                            // no swing: can't tune
				begin
					ok <= 1'b0;
					S  <= FINISH;
				end
				else
				begin
					div_dividend <= KU_NUM;
					div_divisor  <= {16'd0, rmax - rmin};
					div_start    <= 1'b1;
					S <= WAIT_KU;
				end
			end

			WAIT_KU:
				if (div_done == 1'b1)
				begin
					ku           <= div_q;
					div_dividend <= ki_frac(div_q);              // (Ku*0.54) as Q8.8
					div_divisor  <= {16'd0, tu};
					div_start    <= 1'b1;
					S <= WAIT_KI;
				end

			WAIT_KI:
				if (div_done == 1'b1)
				begin
					new_kp <= (kp_val > 40'hFFFF) ? 16'hFFFF : kp_val[15:0];
					new_ki <= (div_q  > 32'hFFFF) ? 16'hFFFF : div_q[15:0];
					new_kd <= (kd_val > 40'hFFFF) ? 16'hFFFF : kd_val[15:0];
					S <= FINISH;
				end

			FINISH:
			begin
				if (ok == 1'b1)
				begin
					kp <= new_kp;
					ki <= new_ki;
					kd <= new_kd;
				end
				tune_ok <= ok;
				done    <= 1'b1;
				ok      <= 1'b0;
				S       <= IDLE;
			end

			default:
				S <= IDLE;
		endcase
	end
end

/* (Ku * KI_FRAC_Q8) >> 8, as a function so WAIT_KU can use the fresh quotient */
function [31:0] ki_frac(input [31:0] k);
	reg [47:0] p;
	begin
		p = k * KI_FRAC_Q8;
		ki_frac = p[39:8];
	end
endfunction

endmodule
