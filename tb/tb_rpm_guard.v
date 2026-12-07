// ============================================================================
// tb_rpm_guard.v - checks the RPM safeguards (median of 3 + dropout hold)
// Run: iverilog -g2005 -o t.vvp tb/tb_rpm_guard.v rtl/rpm_guard.v && vvp t.vvp
// ============================================================================
`timescale 1ns/1ps
module tb_rpm_guard;

reg clk = 1'b0, rst = 1'b0, valid = 1'b0, stalled = 1'b0;
reg [15:0] rpm_in = 16'd0;
wire [15:0] rpm_out; wire ov;
always #10 clk = ~clk;

rpm_guard #(.HOLD_CYCLES(1000)) dut (.clk(clk), .rst(rst), .rpm_in(rpm_in), .rpm_valid(valid),
	.stalled(stalled), .rpm_out(rpm_out), .out_valid(ov));

integer errors = 0;
task rd(input [15:0] v);
	begin
		@(negedge clk) rpm_in = v; valid = 1'b1;
		@(negedge clk) valid = 1'b0;
		repeat (5) @(negedge clk);
	end
endtask
task expect(input [15:0] v, input [8*40-1:0] what);
	begin
		if (rpm_out !== v) begin errors = errors + 1; $display("FAIL %0s: out %0d, expected %0d", what, rpm_out, v); end
		else $display("ok   %0s: %0d", what, rpm_out);
	end
endtask

initial begin
	#50 rst = 1'b1;
	rd(1000);                    expect(1000, "first reading passes straight");
	rd(1010); rd(1005);          expect(1005, "median of 1000/1010/1005");
	rd(1800);                    expect(1010, "single spike up rejected");
	rd(1000);                    expect(1005, "back to normal");
	rd(1003); rd(200);           expect(1000, "single drop rejected (med 1000/1003/200)");
	rd(1001);                    expect(1001, "normal again");
	rd(16'hFFFF);                expect(1001, "0xFFFF ignored");
	rd(1400); rd(1400);          expect(1400, "real step passes after 2 readings");
	/* short stall: hold the last value */
	stalled = 1'b1; repeat (800) @(negedge clk);
	expect(1400, "short dropout held");
	stalled = 1'b0; rd(1395);    expect(1400, "resumes (median 1400/1400/1395)");
	/* long stall: report 0, then restart */
	stalled = 1'b1; repeat (1100) @(negedge clk);
	expect(0, "real stop -> 0 after hold time");
	stalled = 1'b0; rd(380);     expect(380, "restart: first reading straight through");
	if (errors == 0) $display("PASS tb_rpm_guard");
	else             $display("FAIL tb_rpm_guard (%0d errors)", errors);
	$finish;
end

endmodule
