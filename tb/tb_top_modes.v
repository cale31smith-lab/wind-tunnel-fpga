// ============================================================================
// tb_top_modes.v - M3-M5 integration test: whole board + simulated fan
// Real 100 Hz control tick and real tach/RPM path, WITH PWM crosstalk spikes
// on the tach wire (1 us at every PWM edge); faster fan (tau 0.15 s)
// and a short button debounce so the run stays a few seconds long.
//   1. MANUAL 50%                      -> fan spins, LEDR[3] on
//   2. KEY[1] -> CLOSED LOOP, SW = 60  -> PID holds 1200 RPM (within 2%)
//      KEY[2] -> view 1 shows the setpoint (1200) with "SP"
//   3. KEY[1] -> STEP TEST             -> setpoint drops to 800 RPM
//   4. KEY[1] -> AUTOTUNE              -> relay, then back to CLOSED LOOP
//      by itself with tune_ok = 1 and new gains; still holds 1200 RPM
// Run (slow, ~35 min): iverilog -g2005 -o m.vvp tb/tb_top_modes.v tb/fan_model.v rtl/*.v && vvp m.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_top_modes;

reg        CLOCK_50 = 1'b0;
reg  [3:0] KEY = 4'b1110;
reg  [9:0] SW  = 10'd50;
wire [9:0] LEDR;
wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5;
wire       FAN_PWM, FAN_TACH;
wire [7:0] VGA_R, VGA_G, VGA_B;
wire       VGA_CLK, VGA_HS, VGA_VS, VGA_BLANK_N, VGA_SYNC_N;

always #10 CLOCK_50 = ~CLOCK_50;

wind_tunnel_top #(.DISPLAY_TICKS(500000), .KEY_LOCKOUT(1000)) dut (
	.CLOCK_50(CLOCK_50), .KEY(KEY), .SW(SW), .LEDR(LEDR),
	.HEX0(HEX0), .HEX1(HEX1), .HEX2(HEX2), .HEX3(HEX3), .HEX4(HEX4), .HEX5(HEX5),
	.FAN_PWM(FAN_PWM), .FAN_TACH(FAN_TACH),
	.VGA_R(VGA_R), .VGA_G(VGA_G), .VGA_B(VGA_B), .VGA_CLK(VGA_CLK),
	.VGA_HS(VGA_HS), .VGA_VS(VGA_VS), .VGA_BLANK_N(VGA_BLANK_N), .VGA_SYNC_N(VGA_SYNC_N)
);

fan_model #(.TAU_S(0.15), .ASYMMETRY(0.03), .NOISE_NS(1000.0)) fan (
	.clk(CLOCK_50), .pwm(FAN_PWM), .tach(FAN_TACH)
);

integer errors = 0;

task press(input integer k);
	begin
		KEY[k] = 1'b0; #200_000; KEY[k] = 1'b1; #200_000;
	end
endtask

task check(input cond, input [8*48-1:0] msg);
	begin
		if (cond) $display("ok   %0s", msg);
		else begin $display("FAIL %0s  (t=%0.2f s, rpm %0d, mode %0d)", msg, $realtime/1e9, dut.rpm, dut.mode); errors = errors + 1; end
	end
endtask

/* progress log every 0.1 s */
always begin
	#100_000_000;
	$display("  t=%0.1f s mode %0d sp %4d rpm %4d duty %4d kp %0d ki %0d",
	         $realtime/1e9, dut.mode, dut.setpoint, dut.rpm, dut.duty, dut.kp, dut.ki);
end

initial begin
	#100 KEY = 4'b1111;

	/* 1. manual (the fan model's first tach pulse at spin-up is ~0.5 s long,
	      so wait for real RPM readings before checking) */
	#800_000_000;
	repeat (2) @(posedge dut.rpm_valid);
	check(LEDR[3] == 1'b1 && dut.duty == 11'd1000, "MANUAL: SW=50 -> duty 1000, LEDR[3]");
	check(dut.rpm > 900 && dut.rpm < 1100, "MANUAL: fan near 1000 RPM");

	/* 2. closed loop at 1200 RPM */
	SW = 10'd60;
	press(1);
	check(dut.mode == 2'd1 && LEDR[4] == 1'b1, "KEY1 -> CLOSED LOOP");
	#1_500_000_000;
	check(dut.setpoint == 16'd1200, "setpoint = SW x 20 = 1200");
	check(dut.rpm > 1176 && dut.rpm < 1224, "PID holds 1200 RPM within 2%");
	press(2);
	check(dut.view == 3'd1 && dut.hex_val == 16'd1200 && HEX5 == 7'b0010010 && HEX4 == 7'b0001100,
	      "KEY2 -> view 1 shows SP 1200");

	/* 3. step test starts: setpoint drops to 800 */
	press(1);
	check(dut.mode == 2'd2 && dut.setpoint == 16'd800, "KEY1 -> STEP TEST, setpoint 800");
	check(dut.view == 3'd0, "view resets on mode change");
	#400_000_000;
	check(dut.rpm < 1000, "fan slowing toward 800 RPM");

	/* 4. autotune: relay, then back to closed loop by itself */
	press(1);
	check(dut.mode == 2'd3 && HEX5 == 7'b0000111 && HEX4 == 7'b1100011, "KEY1 -> AUTOTUNE, HEX shows tu");
	wait (dut.mode == 2'd1 || $realtime > 8.0e9);
	check(dut.mode == 2'd1 && LEDR[7] == 1'b1, "autotune finished -> CLOSED LOOP, tune_ok");
	$display("     tuned gains: Kp=%0d Ki=%0d Kd=%0d (Q8.8)", dut.kp, dut.ki, dut.kd);
	check(dut.kp != 16'd384, "gains changed from the defaults");
	#800_000_000;
	check(dut.rpm > 1176 && dut.rpm < 1224, "tuned PID holds 1200 RPM within 2%");

	if (errors == 0) $display("PASS tb_top_modes");
	else             $display("FAIL tb_top_modes (%0d errors)", errors);
	$finish;
end

endmodule
