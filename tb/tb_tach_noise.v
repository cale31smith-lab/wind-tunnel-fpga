// ============================================================================
// tb_tach_noise.v - tach filter vs. PWM crosstalk (the "below 60%" problem)
// The tach square wave (2 pulses/rev) gets a 1 us spike at EVERY PWM edge
// (25 kHz, both edges), flipping the line - worse than the real board.
// Checks tach_period reports the right RPM with no stalls at several fan
// speeds / duties. With -DWITH_OLD it also runs the previous filter
// (/tmp/old/tach_period_old.v) side by side to show it fails.
// Run: iverilog -g2005 -o t.vvp tb/tb_tach_noise.v rtl/tach_period.v && vvp t.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_tach_noise;

reg clk = 1'b0, rst = 1'b0;
always #10 clk = ~clk;

reg  tach = 1'b1, spike = 1'b0;
wire line = tach ^ spike;             // what the FPGA pin sees

real rpm = 1000.0, duty = 0.5;
integer good, bad, stall_clks, errors;

wire [31:0] per;  wire val, stl, cln;
tach_period dut (.clk(clk), .rst(rst), .tach_in(line), .rev_period(per), .valid(val), .stalled(stl), .tach_clean(cln));

`ifdef WITH_OLD
wire [31:0] per_o;  wire val_o, stl_o, cln_o;
tach_period_old old (.clk(clk), .rst(rst), .tach_in(line), .rev_period(per_o), .valid(val_o), .stalled(stl_o), .tach_clean(cln_o));
integer good_o, stall_o;
always @(posedge clk) begin
	if (val_o && (3.0e9/per_o) > rpm*0.97 && (3.0e9/per_o) < rpm*1.03) good_o = good_o + 1;
	if (stl_o && rst) stall_o = stall_o + 1;
end
`endif

always #(60.0e9 / rpm / 4.0) tach = ~tach;          // 2 pulses per revolution
always begin                                        // 25 kHz PWM edges -> spikes
	spike = 1'b1; #1000 spike = 1'b0; #(40000.0*duty - 1000);
	spike = 1'b1; #1000 spike = 1'b0; #(40000.0*(1.0-duty) - 1000);
end

always @(posedge clk) begin
	if (val) begin
		if ((3.0e9/per) > rpm*0.97 && (3.0e9/per) < rpm*1.03) good = good + 1;
		else bad = bad + 1;
	end
	if (stl && rst) stall_clks = stall_clks + 1;
end

task run(input real r, input real d);
	begin
		rpm = r; duty = d;
		rst = 1'b0; #1000; rst = 1'b1;
		#300_000_000;                                   // 0.3 s to lock on
		good = 0; bad = 0; stall_clks = 0;
`ifdef WITH_OLD
		good_o = 0; stall_o = 0;
`endif
		#700_000_000;                                   // judge 0.7 s
		if (good < 3 || bad != 0 || stall_clks != 0) begin
			errors = errors + 1;
			$display("FAIL %4.0f RPM @ %2.0f%% duty: good %0d bad %0d stalled %0d clks", r, d*100, good, bad, stall_clks);
		end else
			$display("ok   %4.0f RPM @ %2.0f%% duty: %0d readings, all within 3%%, never stalled", r, d*100, good);
`ifdef WITH_OLD
		$display("     old filter: %0d good readings, stalled %0.0f%% of the time", good_o, 100.0*stall_o/35000000.0);
`endif
	end
endtask

initial begin
	errors = 0;
	run(380, 0.20); run(580, 0.30); run(930, 0.50); run(1240, 0.70); run(1500, 0.90);
	if (errors == 0) $display("PASS: tach filter ignores PWM crosstalk spikes");
	else             $display("FAIL: %0d cases", errors);
	$finish;
end

endmodule
