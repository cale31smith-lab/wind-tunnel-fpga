`timescale 1ns/1ps
// ============================================================================
// pid_controller.v - fixed-point PID datapath + control FSM          [M3]
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// Lab 9 style: registers + ONE shared multiplier + an FSM that sequences
// the math, one operation per state. Runs once per 'tick' (100 Hz), so
// there are 500,000 clocks available per update - no timing pressure.
//
// Number formats (match python/pid_model.py bit-for-bit, checked by
// tb/tb_pid_controller.v against vectors from that script):
//   setpoint, measured : unsigned 16-bit RPM
//   e = setpoint - measured           : signed 17-bit
//   kp, ki, kd                         : unsigned Q8.8 (256 = 1.0)
//   integ  (sum of e)                  : signed 32-bit, clamped to +/-INTEG_MAX
//   u = (kp*e + ki*integ + kd*(e - e_prev)) >>> 8   : signed, in PWM counts
//   duty = DUTY_BIAS + u, clamped to [DUTY_MIN, DUTY_MAX]
//
// Anti-windup (conditional integration): skip integ += e when the output is
// already saturated AND e would push it further into saturation.
//
// FSM (one step per state, 8 clocks per update):
//   IDLE  : wait for tick (while enable = 1)
//   ERR   : e = sp - meas,  de = e - e_prev
//   MUL_P : product = kp * e;   integ += e (unless anti-windup blocks it)
//   MUL_I : acc = product;      product = ki * integ
//   MUL_D : acc += product;     product = kd * de
//   SUM   : acc += product
//   CLAMP : duty = clamp(DUTY_BIAS + acc >>> 8);  e_prev = e
//   DONE  : done pulse -> IDLE
// enable = 0 (not in closed loop): integ, e_prev cleared, duty = DUTY_BIAS.
// ============================================================================
module pid_controller #(
	parameter [10:0] DUTY_MIN  = 11'd400,     // 20% - Noctua's specified minimum
	parameter [10:0] DUTY_MAX  = 11'd2000,    // 100%
	parameter [10:0] DUTY_BIAS = 11'd1000,    // starting point (50%)
	parameter [31:0] INTEG_MAX = 32'd200000
)(
	input             clk,
	input             rst,         // active-low
	input             enable,      // 0 = hold integrator at 0 (manual mode)
	input             tick,        // 1-clk pulse at the control rate (100 Hz)
	input      [15:0] setpoint,    // RPM
	input      [15:0] measured,    // RPM
	input      [15:0] kp,          // Q8.8
	input      [15:0] ki,          // Q8.8
	input      [15:0] kd,          // Q8.8
	output reg [10:0] duty,        // to pwm_gen
	output reg        done         // 1-clk pulse when duty updates
);

reg [2:0] S;
parameter IDLE  = 3'd0,
          ERR   = 3'd1,
          MUL_P = 3'd2,
          MUL_I = 3'd3,
          MUL_D = 3'd4,
          SUM   = 3'd5,
          CLAMP = 3'd6,
          DONE  = 3'd7;

/* ---------------- datapath registers (all signed) ---------------- */
reg signed [16:0] e;           // setpoint - measured
reg signed [16:0] e_prev;
reg signed [17:0] de;          // e - e_prev (one extra bit: no overflow)
reg signed [31:0] integ;
reg signed [47:0] product;
reg signed [47:0] acc;

/* ---------------- the ONE shared multiplier ----------------
   Gains are unsigned, so they get a 0 sign bit ({1'b0, kp}) before they
   meet a signed operand. Without it the whole multiply would be unsigned
   and a negative error would turn into a huge positive number. */
reg signed [16:0] mul_a;       // gain as a positive signed number
reg signed [31:0] mul_b;       // e, integ or de, sign-extended to 32 bits
always @(*)
begin
	case (S)
		MUL_P:   begin mul_a = $signed({1'b0, kp}); mul_b = {{15{e[16]}}, e};  end
		MUL_I:   begin mul_a = $signed({1'b0, ki}); mul_b = integ;              end
		default: begin mul_a = $signed({1'b0, kd}); mul_b = {{14{de[17]}}, de}; end
	endcase
end
wire signed [47:0] mul_out = mul_a * mul_b;

/* ---------------- integrator update with clamp + anti-windup ---------------- */
wire sat_hi = (duty >= DUTY_MAX) && (e > 17'sd0);
wire sat_lo = (duty <= DUTY_MIN) && (e < 17'sd0);
wire signed [32:0] integ_sum = {integ[31], integ} + {{16{e[16]}}, e};
reg  signed [31:0] integ_next;
always @(*)
begin
	if (integ_sum > $signed({1'b0, INTEG_MAX}))
		integ_next = INTEG_MAX;
	else if (integ_sum < -$signed({1'b0, INTEG_MAX}))
		integ_next = -INTEG_MAX;
	else
		integ_next = integ_sum[31:0];
end

/* ---------------- output clamp ---------------- */
wire signed [47:0] u        = acc >>> 8;                    // arithmetic shift
wire signed [47:0] duty_raw = u + $signed({37'd0, DUTY_BIAS});
reg  [10:0] duty_next;
always @(*)
begin
	if (duty_raw > $signed({37'd0, DUTY_MAX}))
		duty_next = DUTY_MAX;
	else if (duty_raw < $signed({37'd0, DUTY_MIN}))
		duty_next = DUTY_MIN;
	else
		duty_next = duty_raw[10:0];
end

/* ---------------- FSM + datapath ---------------- */
always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		S       <= IDLE;
		duty    <= DUTY_BIAS;
		done    <= 1'b0;
		e       <= 17'sd0;
		e_prev  <= 17'sd0;
		de      <= 18'sd0;
		integ   <= 32'sd0;
		product <= 48'sd0;
		acc     <= 48'sd0;
	end
	else if (enable == 1'b0)
	begin
		S      <= IDLE;
		duty   <= DUTY_BIAS;
		done   <= 1'b0;
		e_prev <= 17'sd0;
		integ  <= 32'sd0;
	end
	else
	begin
		done <= 1'b0;
		case (S)
			IDLE:
				if (tick == 1'b1)
					S <= ERR;
			ERR:
			begin
				e  <= $signed({1'b0, setpoint}) - $signed({1'b0, measured});
				de <= ($signed({1'b0, setpoint}) - $signed({1'b0, measured}))
				      - $signed({e_prev[16], e_prev});        // keep it signed
				S  <= MUL_P;
			end
			MUL_P:
			begin
				product <= mul_out;                       // kp * e
				if (!(sat_hi || sat_lo))
					integ <= integ_next;
				S <= MUL_I;
			end
			MUL_I:
			begin
				acc     <= product;
				product <= mul_out;                       // ki * integ
				S <= MUL_D;
			end
			MUL_D:
			begin
				acc     <= acc + product;
				product <= mul_out;                       // kd * de
				S <= SUM;
			end
			SUM:
			begin
				acc <= acc + product;
				S   <= CLAMP;
			end
			CLAMP:
			begin
				duty   <= duty_next;
				e_prev <= e;
				S      <= DONE;
			end
			DONE:
			begin
				done <= 1'b1;
				S    <= IDLE;
			end
		endcase
	end
end

endmodule
