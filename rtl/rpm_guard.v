`timescale 1ns/1ps
// ============================================================================
// rpm_guard.v - cleans up the RPM reading before the controller uses it
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
// Two safeguards between rpm_meter and the PID / step test / auto-tune /
// displays. A single bad reading (loose breadboard wire, PWM noise) should
// never make the fan lurch.
//
// 1. Median of the last 3 readings. One wild value (a spike up or a drop)
//    is never the middle of three, so it is thrown out. Costs one reading of
//    delay (~40-150 ms). Readings of 16'hFFFF (impossibly fast) are ignored.
//
// 2. Short dropouts are held. rpm_meter says "stalled" after 0.5 s with no
//    tach pulse. A spinning 120 mm fan can't stop that fast, so we keep the
//    last good value for another HOLD_CYCLES (0.5 s, so 1 s total). Only if
//    the tach is still silent after that do we report 0 RPM (fan really
//    stopped or unplugged), and the median restarts from scratch.
//
// 'stalled' (raw) still drives LEDR[1], so wiring problems stay visible.
// ============================================================================
module rpm_guard #(
	parameter HOLD_CYCLES = 25000000           // 0.5 s at 50 MHz
)(
	input             clk,
	input             rst,          // active-low
	input      [15:0] rpm_in,       // from rpm_meter
	input             rpm_valid,    // 1-clk pulse: rpm_in just updated
	input             stalled,      // from rpm_meter
	output reg [15:0] rpm_out,
	output reg        out_valid     // 1-clk pulse when rpm_out updates
);

reg [15:0] a, b;           // the two previous readings
reg [1:0]  count;          // readings collected since start / stop (max 2)
reg [24:0] hold_cnt;

/* median of three */
function [15:0] med3(input [15:0] x, input [15:0] y, input [15:0] z);
	begin
		if ((x >= y && x <= z) || (x <= y && x >= z))      med3 = x;
		else if ((y >= x && y <= z) || (y <= x && y >= z)) med3 = y;
		else                                               med3 = z;
	end
endfunction

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		a <= 16'd0; b <= 16'd0; count <= 2'd0;
		hold_cnt  <= 25'd0;
		rpm_out   <= 16'd0;
		out_valid <= 1'b0;
	end
	else
	begin
		out_valid <= 1'b0;

		if (stalled == 1'b1)
		begin
			if (hold_cnt == HOLD_CYCLES - 1)
			begin
				if (rpm_out != 16'd0) out_valid <= 1'b1;
				rpm_out <= 16'd0;                 // really stopped
				count   <= 2'd0;                  // restart the median
			end
			else
				hold_cnt <= hold_cnt + 25'd1;     // keep the last good value
		end
		else
		begin
			hold_cnt <= 25'd0;
			if (rpm_valid == 1'b1 && rpm_in != 16'hFFFF)
			begin
				a <= b;
				b <= rpm_in;
				if (count == 2'd2)
					rpm_out <= med3(a, b, rpm_in);
				else
				begin
					rpm_out <= rpm_in;            // first readings: nothing to compare yet
					count   <= count + 2'd1;
				end
				out_valid <= 1'b1;
			end
		end
	end
end

endmodule
