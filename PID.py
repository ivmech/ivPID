#!/usr/bin/python
#
# This file is part of IvPID.
# Copyright (C) 2015 Ivmech Mechatronics Ltd. <bilgi@ivmech.com>
#
# IvPID is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# IvPID is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

# title           :PID.py
# description     :python pid controller
# author          :Caner Durmusoglu
# date            :20151218
# version         :1.0.0
# notes           :
# python_version  :3
# ==============================================================================

"""Ivmech PID Controller is simple implementation of a Proportional-Integral-Derivative (PID) Controller in the Python Programming Language.
More information about PID Controller: http://en.wikipedia.org/wiki/PID_controller
"""
import time

__version__ = "1.0.0"


class PID:
    """PID Controller

    Set the target with the ``SetPoint`` attribute, call :meth:`update` with
    each new measurement and read the result from the ``output`` attribute.

    ``current_time`` is in seconds and defaults to ``time.time()``. Pass it to
    the constructor and to every :meth:`update` to run on simulated time.
    """

    def __init__(self, P=0.2, I=0.0, D=0.0, current_time=None):

        self.Kp = P
        self.Ki = I
        self.Kd = D

        self.SetPoint = 0.0
        self.sample_time = 0.00
        self.windup_guard = 20.0
        self.output_min = None
        self.output_max = None
        self.derivative_on_measurement = False

        self.clear()

        self.current_time = current_time if current_time is not None else time.time()
        self.last_time = self.current_time

    def clear(self):
        """Clears the terms, the output and the time of the last update.

        Gains, SetPoint and settings are kept. The first :meth:`update` after
        this restarts the clock, so the time in between is not integrated.
        """
        self.PTerm = 0.0
        self.ITerm = 0.0
        self.DTerm = 0.0
        self.last_error = 0.0
        self.last_feedback = None
        self.last_time = None

        self.output = 0.0

    def update(self, feedback_value, current_time=None):
        r"""Calculates PID value for given reference feedback

        .. math::
            u(t) = K_p e(t) + K_i \int_{0}^{t} e(t)dt + K_d {de}/{dt}

        The result is stored in ``output``. Nothing changes if less than
        ``sample_time`` seconds have passed since the last calculation.

        .. figure:: images/pid_1.png
           :align:   center

           Test PID with Kp=1.2, Ki=1, Kd=0.001 (test_pid.py)

        """
        error = self.SetPoint - feedback_value

        self.current_time = current_time if current_time is not None else time.time()
        restarted = self.last_time is None
        delta_time = 0.0 if restarted else self.current_time - self.last_time

        if restarted or delta_time >= self.sample_time:
            self.PTerm = self.Kp * error

            last_iterm = self.ITerm
            self.ITerm += error * delta_time

            if (self.ITerm < -self.windup_guard):
                self.ITerm = -self.windup_guard
            elif (self.ITerm > self.windup_guard):
                self.ITerm = self.windup_guard

            self.DTerm = 0.0
            if delta_time > 0:
                if not self.derivative_on_measurement:
                    self.DTerm = (error - self.last_error) / delta_time
                elif self.last_feedback is not None:
                    self.DTerm = (self.last_feedback - feedback_value) / delta_time

            # Remember last time and last values for next calculation
            self.last_time = self.current_time
            self.last_error = error
            self.last_feedback = feedback_value

            output = self.PTerm + (self.Ki * self.ITerm) + (self.Kd * self.DTerm)

            # At a limit, do not let the integral push further past it
            integral_change = self.Ki * (self.ITerm - last_iterm)
            if self.output_max is not None and output > self.output_max:
                output = self.output_max
                if integral_change > 0:
                    self.ITerm = last_iterm
            elif self.output_min is not None and output < self.output_min:
                output = self.output_min
                if integral_change < 0:
                    self.ITerm = last_iterm

            self.output = output

    def setKp(self, proportional_gain):
        """Determines how aggressively the PID reacts to the current error with setting Proportional Gain"""
        self.Kp = proportional_gain

    def setKi(self, integral_gain):
        """Determines how aggressively the PID reacts to the current error with setting Integral Gain"""
        self.Ki = integral_gain

    def setKd(self, derivative_gain):
        """Determines how aggressively the PID reacts to the current error with setting Derivative Gain"""
        self.Kd = derivative_gain

    def setWindup(self, windup):
        """Integral windup, also known as integrator windup or reset windup,
        refers to the situation in a PID feedback controller where
        a large change in setpoint occurs (say a positive change)
        and the integral terms accumulates a significant error
        during the rise (windup), thus overshooting and continuing
        to increase as this accumulated error is unwound
        (offset by errors in the other direction).
        The specific problem is the excess overshooting.

        The limit applies to the accumulated error, before it is multiplied by
        Ki: the integral part of the output stays within Ki * windup.
        """
        self.windup_guard = windup

    def setSampleTime(self, sample_time):
        """PID that should be updated at a regular interval.
        Based on a pre-determined sample time, the PID decides if it should compute or return immediately.
        """
        self.sample_time = sample_time

    def setOutputLimits(self, minimum=None, maximum=None):
        """Keeps the output between minimum and maximum, for example 0 and 100
        for a PWM duty cycle. None means no limit on that side.

        While the output is at a limit, the integral does not grow further
        towards it. New limits apply from the next calculation.
        """
        if minimum is not None and maximum is not None and minimum >= maximum:
            raise ValueError("minimum must be less than maximum")
        self.output_min = minimum
        self.output_max = maximum

    def setDerivativeOnMeasurement(self, enabled=True):
        """Calculates the derivative from the measurement instead of the error,
        so that changing the SetPoint does not make the output jump (derivative
        kick). Off by default.
        """
        self.derivative_on_measurement = enabled
