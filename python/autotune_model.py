"""
autotune_model.py - bit-accurate model of rtl/autotune.v + closed-loop check.

ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller

What it does
  1. Simulates the relay auto-tune exactly the way autotune.v does it
     (same integer math, same Q8.8 constants, same 100 Hz tick).
  2. Feeds the resulting gains to the bit-accurate PID (pid_model.FixedPID)
     and runs the 800 -> 1400 RPM step test on the fan model.

Fan / sensor model (more realistic than pid_model.py):
  - first-order fan using our measured duty -> RPM curve (tau = 0.6 s)
  - the FPGA only gets a new RPM number once per revolution (rpm_meter.v
    times a full revolution), and that number is the AVERAGE speed over the
    revolution that just finished. Between updates the old value is held.
    This delay is what makes the relay oscillate, so it has to be modeled.

Usage
  python autotune_model.py
"""
from pid_model import FixedPID, NoctuaFan, metrics, TICK_S

SUB = 100                      # fan model sub-steps per 10 ms tick (100 us)

# ---- autotune.v parameters (keep in sync) ----
DUTY_HI, DUTY_LO = 1400, 800   # relay levels, PWM counts (70% / 40%)
TUNE_SP = 1000                 # RPM the relay oscillates around
HYST = 5                       # RPM hysteresis on the relay
SETTLE_CYCLES = 2              # ignore the first oscillation cycles
MEAS_CYCLES = 4                # average Tu over this many cycles (power of 2)
TIMEOUT_TICKS = 2000           # 20 s: give up, keep the old gains
FOUR_OVER_PI_Q8 = 326          # 4/pi * 256
KP_FRAC_Q8 = 115               # Kp = 0.45 * Ku  (ZN "PI" rule)  0.45*256
KI_FRAC_Q8 = 138               # Ki = 0.54 * Ku / Tu             0.54*256
KD_FRAC_Q8 = 0                 # Kd: see note in autotune.v


class Plant:
    """Fan + once-per-revolution RPM measurement (what the PID actually sees)."""

    def __init__(self, rpm):
        self.fan = NoctuaFan(rpm=rpm)
        self.meas = int(rpm)
        self.rev_pos = 0.0          # fraction of the current revolution done
        self.rev_time = 0.0         # seconds spent on the current revolution

    def run_tick(self, duty):
        dt = TICK_S / SUB
        for _ in range(SUB):
            rpm = self.fan.step(duty, dt)
            self.rev_pos += rpm / 60.0 * dt
            self.rev_time += dt
            if self.rev_pos >= 1.0:                     # a revolution finished
                self.meas = int(60.0 / self.rev_time)   # rpm_meter: 60 / T_rev
                self.rev_pos -= 1.0
                self.rev_time = 0.0
        return self.meas


def autotune(plant, log=False):
    """Integer model of autotune.v. Returns (kp, ki, kd, ok, info)."""
    d = (DUTY_HI - DUTY_LO) // 2
    duty = DUTY_HI
    high = True
    cycles = 0
    last_cross = None
    tu_sum = 0
    rmax, rmin = 0, 0xFFFF
    for tick in range(TIMEOUT_TICKS):
        meas = plant.run_tick(duty)
        # relay with hysteresis
        if high and meas > TUNE_SP + HYST:
            high, duty = False, DUTY_LO
        elif not high and meas < TUNE_SP - HYST:
            high, duty = True, DUTY_HI
            # upward switch = start of a new cycle
            if cycles >= SETTLE_CYCLES:
                tu_sum += tick - last_cross
            last_cross = tick
            cycles += 1
            if cycles == SETTLE_CYCLES + 1:             # start measuring now
                tu_sum, rmax, rmin = 0, 0, 0xFFFF
            if cycles == SETTLE_CYCLES + 1 + MEAS_CYCLES:
                break
        if cycles > SETTLE_CYCLES:
            rmax, rmin = max(rmax, meas), min(rmin, meas)
    else:
        return None, None, None, False, "timeout"

    tu = tu_sum // MEAS_CYCLES                          # ticks
    amp2 = rmax - rmin                                  # 2a, RPM
    if amp2 == 0:
        return None, None, None, False, "no swing"
    # Ku (Q8.8) = 4*d / (pi*a) * 256 = 326*d*2 / (2a)
    ku = (FOUR_OVER_PI_Q8 * d * 2) // amp2
    kp = min(0xFFFF, (ku * KP_FRAC_Q8) >> 8)
    ki = min(0xFFFF, ((ku * KI_FRAC_Q8) >> 8) // tu) if tu else 0
    kd = min(0xFFFF, (ku * KD_FRAC_Q8 * tu) >> 8)
    return kp, ki, kd, True, dict(tu=tu, amp2=amp2, ku=ku)


def step_test(kp, ki, kd, low=800, high=1400, seconds=8.0):
    plant = Plant(rpm=low)
    pid = FixedPID(kp, ki, kd)
    rows = []
    n = int(seconds / TICK_S)
    meas = plant.meas
    for k in range(n):
        sp = low if k < n // 4 else high
        duty, e, integ = pid.step(sp, meas)
        meas = plant.run_tick(duty)
        rows.append((k, sp, meas, e, integ, duty))
    return rows


def main():
    for tau in (0.4, 0.6, 1.0):
        NoctuaFan.__init__.__defaults__ = (tau, 0.0)
        plant = Plant(rpm=TUNE_SP)
        kp, ki, kd, ok, info = autotune(plant)
        if not ok:
            print(f"tau {tau}: autotune {info}")
            continue
        rows = step_test(kp, ki, kd)
        rise, os_, settle, sse = metrics(rows, 800, 1400)
        print(f"tau {tau:.1f} s | Tu {info['tu']:3d} ticks  2a {info['amp2']:3d} RPM  "
              f"Ku {info['ku']/256:6.2f} | kp {kp:5d} ki {ki:4d} kd {kd:4d} (Q8.8) | "
              f"rise {rise or 0:.2f} s  overshoot {os_:4.1f}%  settle {settle:.2f} s  "
              f"err {sse:.1f} RPM")
    NoctuaFan.__init__.__defaults__ = (0.6, 0.0)
    rows = step_test(384, 8, 0)
    rise, os_, settle, sse = metrics(rows, 800, 1400)
    print(f"default gains kp 384 ki 8 kd 0 (same sensor model): rise {rise:.2f} s  "
          f"overshoot {os_:.1f}%  settle {settle:.2f} s  err {sse:.1f} RPM")


if __name__ == "__main__":
    main()
