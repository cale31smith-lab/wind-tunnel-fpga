// ============================================================================
// tb_step_test.v - replays closed-loop step responses recorded from the
// python model (python/autotune_model.py plant + pid_model.FixedPID) and checks
// step_test.v's setpoint timing and its four metrics against an integer
// reference. Runs: good PI gains, tuned gains, P-only (never reaches 90%,
// big steady error), and an aggressive PI (overshoot). Also checks abort.
// Trace: tb/step_trace.txt  header: n rise settle overshoot err, then n RPMs
// Run: iverilog -g2005 -o t.vvp tb/tb_step_test.v rtl/step_test.v rtl/seq_divider.v && vvp t.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_step_test;

reg         clk = 1'b0, rst = 1'b0, start = 1'b0, abort = 1'b0, tick = 1'b0;
reg  [15:0] measured = 16'd800;
wire [15:0] setpoint, rise_ticks, settle_ticks, steady_err;
wire [7:0]  overshoot_pct;
wire        done;

always #10 clk = ~clk;

step_test dut (
	.clk(clk), .rst(rst), .start(start), .abort(abort), .tick(tick), .measured(measured),
	.setpoint(setpoint), .rise_ticks(rise_ticks), .settle_ticks(settle_ticks),
	.overshoot_pct(overshoot_pct), .steady_err(steady_err), .done(done)
);

integer fd, n, k, runs, errors, len, e_rise, e_settle, e_os, e_err, v;

task do_tick;
	begin
		@(negedge clk) tick = 1'b1;
		@(negedge clk) tick = 1'b0;
		repeat (3) @(negedge clk);
	end
endtask

initial begin
	errors = 0; runs = 0;
	repeat (3) @(posedge clk); rst = 1'b1;
	fd = $fopen("tb/step_trace.txt", "r");
	while (!$feof(fd)) begin
		n = $fscanf(fd, "%d %d %d %d %d\n", len, e_rise, e_settle, e_os, e_err);
		if (n == 5) begin
			runs = runs + 1;
			@(negedge clk) start = 1'b1; @(negedge clk) start = 1'b0;
			for (k = 0; k < len; k = k + 1) begin
				n = $fscanf(fd, "%d", v);
				measured = v;
				if ((k < 300 && setpoint !== 16'd800) || (k >= 300 && setpoint !== 16'd1400)) begin
					errors = errors + 1;
					if (errors < 10) $display("FAIL run %0d tick %0d: setpoint %0d", runs, k, setpoint);
				end
				if (done) begin errors = errors + 1; $display("FAIL: done too early"); end
				do_tick;
			end
			repeat (100) @(posedge clk);
			if (!done || rise_ticks !== e_rise || settle_ticks !== e_settle ||
			    overshoot_pct !== e_os || steady_err !== e_err) begin
				errors = errors + 1;
				$display("FAIL run %0d: rise %0d settle %0d os %0d err %0d done %b (exp %0d %0d %0d %0d)",
				         runs, rise_ticks, settle_ticks, overshoot_pct, steady_err, done, e_rise, e_settle, e_os, e_err);
			end else
				$display("ok   run %0d: rise %0d ticks, settle %0d ticks, overshoot %0d%%, steady err %0d RPM",
				         runs, rise_ticks, settle_ticks, overshoot_pct, steady_err);
		end
	end
	$fclose(fd);

	/* results stay up, then abort clears done */
	repeat (20) do_tick;
	if (!done) begin $display("FAIL: results should stay valid"); errors = errors + 1; end
	abort = 1'b1; @(posedge clk); @(negedge clk); abort = 1'b0;
	if (done || dut.S !== 3'd0) begin $display("FAIL: abort"); errors = errors + 1; end
	else $display("ok   abort clears the results and returns to IDLE");

	if (errors == 0) $display("PASS: step_test matches the reference on %0d runs + abort", runs);
	else             $display("FAIL: %0d errors", errors);
	$finish;
end

endmodule
