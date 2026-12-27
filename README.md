# ivPID

**English** | [Türkçe](README.tr.md)

A simple PID controller for Python: one file, no dependencies.

![PID controller diagram](docs/images/pid_control.png)

## Install

```bash
pip install git+https://github.com/ivmech/ivPID
```

Or just copy [`PID.py`](PID.py) into your project.

## Use

```python
import time
from PID import PID

pid = PID(P=8, I=0.05, D=0)
pid.SetPoint = 60              # target
pid.setOutputLimits(0, 100)    # for example a PWM duty cycle in %
pid.setWindup(2000)            # limit of the accumulated error

while True:
    pid.update(read_temperature())   # your sensor
    set_heater_power(pid.output)     # your actuator
    time.sleep(1)
```

| | |
|---|---|
| `PID(P, I, D)` | Creates the controller with its gains |
| `SetPoint` | Target value |
| `update(feedback_value)` | Takes a new measurement and calculates `output` |
| `output` | Result |
| `setKp`, `setKi`, `setKd` | Change the gains while running |
| `setSampleTime(seconds)` | Shortest time between two calculations |
| `setWindup(limit)` | Limits the accumulated error (default 20); the integral part of the output stays within `Ki * limit` |
| `setOutputLimits(min, max)` | Limits the output (off by default) |
| `setDerivativeOnMeasurement()` | No output jump when `SetPoint` changes (off by default) |
| `clear()` | Resets the calculation, keeps the gains, `SetPoint` and settings |

For simulations, pass your own clock in seconds: `PID(..., current_time=0)` and `update(value, current_time=t)`.

## Examples

- [`examples/heater_simulation.py`](examples/heater_simulation.py): a simulated heater, no hardware needed
- [`examples/rpi_heater.py`](examples/rpi_heater.py): Raspberry Pi with a DS18B20 sensor and a solid state relay (not yet tried on real hardware)
- [`test_pid.py`](test_pid.py) and the [notebook](Implementing%20PID%20in%20Python.ipynb): step response with a plot

![Simulated heater following its target temperature](docs/images/heater.png)

## Tests

```bash
python -m unittest discover tests
```

## More

- Notes for AI coding assistants: [AGENTS.md](AGENTS.md)
- Documentation: https://ivmech.github.io/ivPID
- About PID controllers: https://en.wikipedia.org/wiki/PID_controller

## License

GPL-3.0-or-later, see [LICENSE](LICENSE).
