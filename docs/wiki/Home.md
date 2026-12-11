# Self-Tuning FPGA Wind Tunnel Controller

**James Wood, Cale Smith** · ECE 287 Digital Systems Design, Miami University · Fall 2026 · [Source code](https://github.com/cale31smith-lab/wind-tunnel-fpga)

![The finished wind tunnel](https://raw.githubusercontent.com/cale31smith-lab/wind-tunnel-fpga/main/docs/wiki/photo_tunnel_side.jpg)

*Our 3D-printed suction wind tunnel. The fan on the left pulls air in through the honeycomb inlet on the right and past a small SD7037 wing in the windowed test section.*

**Demo videos:** [Manual](https://www.youtube.com/shorts/JXOK_CtXOQc) · [Closed loop](https://www.youtube.com/shorts/O5e51BgRbWY) · [Step test](https://www.youtube.com/shorts/P06mb7UJ5q4) · [Auto-tune](https://www.youtube.com/shorts/p44YIxM49MY) (one per mode, see [Pictures and Video](6.-Pictures-and-Video))

For this project we built a closed-loop fan speed controller for a small 3D-printed wind tunnel, done completely in digital hardware on a DE1-SoC FPGA with no processor. The FPGA drives a 120 mm PC fan with a 25 kHz PWM signal, measures the fan's real speed from its tachometer, and holds a target speed with a fixed-point PID controller. It can also test itself (a hardware step test that measures rise time, overshoot, settling time and error) and tune itself (a relay auto-tune that finds the PID gains with one experiment), and it shows everything live on a VGA monitor with a scrolling graph and on-screen numbers.

## Report

1. [Problem](1.-Problem): why a wind tunnel fan needs closed-loop control
2. [Background](2.-Background): PWM fans, PID control, relay auto-tuning, VGA, small wind tunnels
3. [Design](3.-Design): how the whole system is built, module by module, and how to rebuild or extend it
4. [Results](4.-Results): measured fan curve, controller results, the tach noise problem we found and fixed, test results
5. [Conclusion](5.-Conclusion)
6. [Pictures and Video](6.-Pictures-and-Video)
7. [Citations](7.-Citations): references and every design element we borrowed

## Quick facts

| | |
|---|---|
| Board | Terasic DE1-SoC (Cyclone V 5CSEMA5F31C6), Quartus Prime Lite 23.1std |
| Fan | Noctua NF-P12 redux-1700 PWM (120 mm, 1700 RPM max) |
| Control | Fixed-point (Q8.8) PID at 100 Hz, one shared multiplier, 8-state FSM |
| Self-test | Hardware step test 800 -> 1400 RPM with 4 measured metrics |
| Self-tune | Relay (Åström-Hägglund) test -> Ziegler-Nichols PI gains |
| Display | VGA 640×480: live graph, big live numbers, labeled axes, plus the 7-segment displays |
| Tunnel | 130 mm inlet, 4.7:1 contraction, 60 × 60 mm windowed test section, about 0.88 kg of PLA |
| Verification | 14 self-checking testbenches, PID and auto-tune checked bit-for-bit against Python models |
