"""PID control of a simulated heater. Needs matplotlib, no hardware.

    python examples/heater_simulation.py [picture.png]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import matplotlib.pyplot as plt

from PID import PID

ROOM = 20.0         # C
GAIN = 1.0          # C above room temperature per % of power
TIME_CONSTANT = 60  # s
DT = 0.5            # s


def simulate(duration=300):
    pid = PID(8, 0.2, 0, current_time=0)
    pid.SetPoint = 60
    pid.setWindup(500)              # up to Ki * 500 = 100 % from the integral
    pid.setOutputLimits(0, 100)     # heater power, %

    temperature = ROOM
    rows = []
    for step in range(1, int(duration / DT) + 1):
        now = step * DT
        if now == 150:
            pid.SetPoint = 80
        pid.update(temperature, current_time=now)
        rows.append((now, temperature, pid.SetPoint, pid.output))
        temperature += (ROOM + GAIN * pid.output - temperature) * DT / TIME_CONSTANT
    return rows


def main():
    now, temperature, setpoint, power = zip(*simulate())

    fig, (top, bottom) = plt.subplots(2, sharex=True, figsize=(8, 5),
                                      height_ratios=(2, 1), layout="constrained")
    top.plot(now, setpoint, "--", color="gray", label="SetPoint")
    top.plot(now, temperature, color="tab:red", label="Temperature")
    top.set_ylabel("°C")
    top.legend(loc="lower right")
    bottom.plot(now, power, color="tab:blue")
    bottom.set_ylabel("Power (%)")
    bottom.set_xlabel("Time (s)")
    for ax in (top, bottom):
        ax.grid(alpha=0.3)

    if len(sys.argv) > 1:
        fig.savefig(sys.argv[1], dpi=120)
    else:
        plt.show()


if __name__ == "__main__":
    main()
