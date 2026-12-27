"""Heater control on a Raspberry Pi: DS18B20 sensor + solid state relay.

Wiring: DS18B20 data on GPIO4 (enable 1-Wire in raspi-config), SSR input on
GPIO17. Needs gpiozero.

WARNING: a heater can start a fire. Software can crash and an SSR can fail
closed, so always add an independent thermal fuse or thermostat in series with
the heater, and do not leave it unattended. Leave mains wiring to someone
qualified.
"""
import signal
import sys
import time
from pathlib import Path

from gpiozero import DigitalOutputDevice

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from PID import PID

SETPOINT = 60.0         # C
MAX_TEMPERATURE = 80.0  # C, stop above this
WINDOW = 5.0            # s, the heater is on for output % of each window
SSR_PIN = 17
SENSORS = Path("/sys/bus/w1/devices")


def find_sensor():
    sensors = sorted(SENSORS.glob("28-*/w1_slave"))
    if not sensors:
        raise RuntimeError("No DS18B20 found, is 1-Wire enabled?")
    return sensors[0]


def read_temperature(sensor):
    lines = sensor.read_text().splitlines()
    if len(lines) < 2 or not lines[0].endswith("YES"):
        raise RuntimeError("Bad reading from the temperature sensor")
    return int(lines[1].split("t=")[1]) / 1000


def main():
    # Stop through the finally block below on "kill" or a service stop too
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    sensor = find_sensor()
    heater = DigitalOutputDevice(SSR_PIN, initial_value=False)

    pid = PID(8, 0.05, 0)           # starting point, tune for your heater
    pid.SetPoint = SETPOINT
    pid.setWindup(2000)             # up to Ki * 2000 = 100 % from the integral
    pid.setOutputLimits(0, 100)

    try:
        while True:
            temperature = read_temperature(sensor)
            if temperature > MAX_TEMPERATURE:
                raise RuntimeError("Too hot: %.1f C" % temperature)

            pid.update(temperature)
            print("%.1f C  %.0f %%" % (temperature, pid.output))

            on_time = WINDOW * pid.output / 100
            if on_time > 0:
                heater.on()
                time.sleep(on_time)
            if on_time < WINDOW:
                heater.off()
                time.sleep(WINDOW - on_time)
    except KeyboardInterrupt:
        pass
    finally:
        heater.off()
        heater.close()


if __name__ == "__main__":
    main()
