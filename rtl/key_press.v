`timescale 1ns/1ps
// ============================================================================
// key_press.v - push-button cleanup: synchronize, debounce, one pulse/press
// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller
//
//   KEY pin (active-low, asynchronous)
//     -> 2-flip-flop synchronizer (avoids metastability)
//     -> falling edge of the synchronized signal = a press
//     -> lockout: ignore anything for LOCKOUT clocks after an accepted press
//        (switch bounce lasts a few ms; 20 ms = 1,000,000 clocks at 50 MHz)
//   press = 1-clock pulse per real button press
//   held  = 1 while the button is held down (synchronized)
// ============================================================================
module key_press #(
	parameter LOCKOUT = 1000000          // 20 ms at 50 MHz
)(
	input      clk,
	input      rst,          // active-low
	input      key_n,        // raw KEY pin, active-low
	output reg press,        // 1-clk pulse
	output     held
);

reg        sync1, sync2, sync2_d;
reg [19:0] lock_cnt;

assign held = ~sync2;

always @(posedge clk or negedge rst)
begin
	if (rst == 1'b0)
	begin
		sync1    <= 1'b1;
		sync2    <= 1'b1;
		sync2_d  <= 1'b1;
		lock_cnt <= 20'd0;
		press    <= 1'b0;
	end
	else
	begin
		sync1   <= key_n;
		sync2   <= sync1;
		sync2_d <= sync2;
		press   <= 1'b0;

		if (lock_cnt != 20'd0)
			lock_cnt <= lock_cnt - 20'd1;
		else if (sync2_d == 1'b1 && sync2 == 1'b0)     // 1 -> 0 = pressed
		begin
			press    <= 1'b1;
			lock_cnt <= LOCKOUT[19:0];
		end
	end
end

endmodule
