#include "MyController.h"

Controller::Controller(double *input, double *output, double *ref)
    : _PID(input, output, ref, _kp, _ki, _kd, DIRECT) // Initialize the PID object with input, output, and reference
{
    _input = input;
    _output = output;
    _ref = ref;
}

void Controller::begin()
{
    _PID.SetOutputLimits(-4095, 4095); // Signed 12-bit PWM duty range
    _PID.SetSampleTime(10);          // Set the sample time for the PID controller
}
void Controller::compute()
{
    if (*_ref == 0.0)
    {
        _PID.SetMode(MANUAL);
        *_output = 0.0;
        return;
    }

    _PID.SetTunings(_kp, _ki, _kd); // Set the PID tuning parameters
    _PID.SetMode(AUTOMATIC);
    _PID.Compute();
}
