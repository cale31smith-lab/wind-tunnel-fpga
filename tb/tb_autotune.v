// ============================================================================
// tb_autotune.v - replays relay-tune runs recorded from python/autotune_model.py
// (fan tau = 0.4, 0.6, 1.0 s, once-per-revolution RPM) and checks that
// autotune.v makes the same relay decision on every tick and ends with the
// same Kp/Ki/Kd. Also checks abort and the timeout (fan never oscillates).
// Trace: tb/autotune_trace.txt   header: kp ki kd n   then n lines: meas next_duty
// Run: iverilog -g2005 -o t.vvp tb/tb_autotune.v rtl/autotune.v rtl/seq_divider.v && vvp t.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_autotune;

reg         clk = 1'b0, rst = 1'b0, start = 1'b0, abort = 1'b0, tick = 1'b0;
reg  [15:0] measured = 16'd1000;
wire [10:0] duty;
wire [15:0] kp, ki, kd;
wire        tune_ok, done;

always #10 clk = ~clk;

autotune dut (
	.clk(clk), .rst(rst), .start(start), .abort(abort), .tick(tick),
	.setpoint(16'd1000), .measured(measured),
	.duty(duty), .kp(kp), .ki(ki), .kd(kd), .tune_ok(tune_ok), .done(done)
);

integer fd, n, k, runs, errors, e_kp, e_ki, e_kd, len, m, nd;
reg     got_done;

always @(posedge clk) if (done) got_done <= 1'b1;

task do_tick;
	begin
		@(negedge clk) tick = 1'b1;
		@(negedge clk) tick = 1'b0;
		repeat (3) @(negedge clk);
	end
endtask

initial begin
	errors = 0; runs = 0; got_done = 0;
	repeat (3) @(posedge clk); rst = 1'b1;
	if (kp !== 16'd384 || ki !== 16'd8 || kd !== 16'd0 || tune_ok !== 1'b0) begin
		$display("FAIL: wrong default gains"); errors = errors + 1;
	end

	fd = $fopen("tb/autotune_trace.txt", "r");
	while (!$feof(fd)) begin
		n = $fscanf(fd, "%d %d %d %d\n", e_kp, e_ki, e_kd, len);
		if (n == 4) begin
			runs = runs + 1; got_done = 0;
			@(negedge clk) start = 1'b1; @(negedge clk) start = 1'b0;
			if (duty !== 11'd1400) begin $display("FAIL run %0d: relay should start high", runs); errors = errors + 1; end
			for (k = 0; k < len; k = k + 1) begin
				n = $fscanf(fd, "%d %d\n", m, nd);
				measured = m;
				do_tick;
				if (nd >= 0 && duty !== nd[10:0]) begin
					errors = errors + 1;
					if (errors < 10) $display("FAIL run %0d tick %0d: meas %0d duty %0d expected %0d", runs, k, m, duty, nd);
				end
			end
			repeat (200) @(posedge clk);                 // dividers finish
			if (!got_done || kp !== e_kp || ki !== e_ki || kd !== e_kd || tune_ok !== 1'b1) begin
				errors = errors + 1;
				$display("FAIL run %0d: kp %0d ki %0d kd %0d ok %b (expected %0d %0d %0d)", runs, kp, ki, kd, tune_ok, e_kp, e_ki, e_kd);
			end else
				$display("ok   run %0d: %0d ticks, Kp=%0d Ki=%0d Kd=%0d (Q8.8) match python", runs, len, kp, ki, kd);
		end
	end
	$fclose(fd);

	/* abort halfway: gains must not change */
	@(negedge clk) start = 1'b1; @(negedge clk) start = 1'b0;
	for (k = 0; k < 50; k = k + 1) begin measured = (k % 10 < 5) ? 900 : 1100; do_tick; end
	abort = 1'b1; repeat (5) @(posedge clk); abort = 1'b0;
	repeat (50) do_tick;
	if (kp !== e_kp || dut.S !== 3'd0) begin $display("FAIL: abort changed gains or left FSM running"); errors = errors + 1; end
	else $display("ok   abort: back to IDLE, gains kept");

	/* timeout: fan stuck at 0 RPM never crosses back -> fail, keep gains */
	got_done = 0; measured = 0;
	@(negedge clk) start = 1'b1; @(negedge clk) start = 1'b0;
	for (k = 0; k < 2000; k = k + 1) do_tick;
	repeat (5) @(posedge clk);
	if (!got_done || tune_ok !== 1'b0 || kp !== e_kp) begin $display("FAIL: timeout handling"); errors = errors + 1; end
	else $display("ok   timeout after 20 s: tune_ok = 0, old gains kept");

	if (errors == 0) $display("PASS: autotune matches python/autotune_model.py (%0d runs) + abort + timeout", runs);
	else             $display("FAIL: %0d errors", errors);
	$finish;
end

endmodule
