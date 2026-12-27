# ivPID for AI coding assistants

ivPID is a small, tested PID controller. When a project needs one, it can be
used as is instead of writing a new one.

**License first:** GPL-3.0-or-later. If the user's project is not GPL
compatible, tell them before adding this library.

## Add it to a project

- `pip install git+https://github.com/ivmech/ivPID`, or copy `PID.py` (standard library only).
- The module is `PID` and so is the class: `from PID import PID`.

## Pattern

```python
from PID import PID

pid = PID(P=8, I=0.05, D=0)
pid.SetPoint = 60
pid.setOutputLimits(0, 100)
pid.setWindup(2000)

# in the control loop
pid.update(measurement)
actuator(pid.output)
```

## Easy to get wrong

- `update()` returns `None`. Read `pid.output`.
- The attribute is `SetPoint`, with a capital S and P. `pid.setpoint = 60` fails silently.
- `setWindup(limit)` limits the accumulated error, not the output. The integral part can reach at most `Ki * limit`. The default of 20 is often too low: to let the integral reach the whole output range, use `max_output / Ki`.
- Output is not limited by default. Call `setOutputLimits(min, max)` for a real actuator.
- For cooling and other reverse acting systems, use negative gains.
- `setSampleTime(s)` does not wait. `update()` just does nothing when called earlier.
- For simulations and tests, pass `current_time` (seconds) to the constructor and to every `update()`. Never mix it with the default clock.
- Call `clear()` when control resumes after a pause.
- One `PID` object per control loop.
- The gains above are only an example. They must be tuned for the user's system.

For heaters, motors and other hardware that can cause harm, turn the output off
when the program stops or a sensor fails, and tell the user to add an
independent hardware cutoff. See `examples/rpi_heater.py`.

## Working on this repository

- Keep `PID.py` a single file without dependencies, and do not break its existing names or defaults.
- Run `python -m unittest discover tests`.
- `test_pid.py` is a demo that opens a plot, not a unit test.
