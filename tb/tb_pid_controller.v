// ============================================================================
// tb_pid_controller.v - bit-exact check of pid_controller.v against
// python/pid_model.py (FixedPID). Vectors: tb/pid_vectors.txt
//   each line: kp ki kd setpoint measured integ_expected duty_expected
// A change of gains starts a new run (enable pulsed low = fresh controller).
// Covers: normal step response, negative errors, saturation at both ends,
// anti-windup, integrator clamp, Kd path, and maximum gains (65535).
// Run: iverilog -g2005 -o t.vvp tb/tb_pid_controller.v rtl/pid_controller.v && vvp t.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_pid_controller;

reg         clk = 1'b0, rst = 1'b0, enable = 1'b0, tick = 1'b0;
reg  [15:0] setpoint, measured, kp, ki, kd;
wire [10:0] duty;
wire        done;

always #10 clk = ~clk;

pid_controller dut (
	.clk(clk), .rst(rst), .enable(enable), .tick(tick),
	.setpoint(setpoint), .measured(measured), .kp(kp), .ki(ki), .kd(kd),
	.duty(duty), .done(done)
);

integer fd, n, lines, errors;
integer v_kp, v_ki, v_kd, v_sp, v_meas, v_integ, v_duty;
integer last_kp, last_ki, last_kd;

initial begin
	errors = 0; lines = 0;
	last_kp = -1; last_ki = -1; last_kd = -1;
	fd = $fopen("tb/pid_vectors.txt", "r");
	if (fd == 0) begin $display("cannot open tb/pid_vectors.txt"); $finish; end
	repeat (3) @(posedge clk);
	rst = 1'b1;
	while (!$feof(fd)) begin
		n = $fscanf(fd, "%d %d %d %d %d %d %d\n", v_kp, v_ki, v_kd, v_sp, v_meas, v_integ, v_duty);
		if (n == 7) begin
			if (v_kp != last_kp || v_ki != last_ki || v_kd != last_kd) begin
				enable = 1'b0;                     // fresh controller
				repeat (2) @(posedge clk);
				enable = 1'b1;
				last_kp = v_kp; last_ki = v_ki; last_kd = v_kd;
			end
			kp = v_kp; ki = v_ki; kd = v_kd;
			setpoint = v_sp; measured = v_meas;
			@(negedge clk) tick = 1'b1;
			@(negedge clk) tick = 1'b0;
			@(posedge done); @(negedge clk);
			lines = lines + 1;
			if (duty !== v_duty[10:0] || dut.integ !== v_integ) begin
				errors = errors + 1;
				if (errors <= 10)
					$display("MISMATCH line %0d: kp=%0d ki=%0d kd=%0d sp=%0d meas=%0d | duty %0d (exp %0d)  integ %0d (exp %0d)",
					         lines, v_kp, v_ki, v_kd, v_sp, v_meas, duty, v_duty, dut.integ, v_integ);
			end
		end
	end
	$fclose(fd);
	if (errors == 0) $display("PASS: %0d PID updates match python/pid_model.py bit-for-bit", lines);
	else             $display("FAIL: %0d of %0d updates differ", errors, lines);
	$finish;
end

endmodule
