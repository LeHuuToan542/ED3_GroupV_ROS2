#include "MyMotor.h"

Motor::Motor(byte MOTA, byte MOTB, int PWMA, int PWMB)

{
    _MOTA = MOTA;
    _MOTB = MOTB;
    _PWMA = PWMA;
    _PWMB = PWMB;
}

bool Motor::begin()
{
    // Configure the motor pins as output
    pinMode(_MOTA, OUTPUT);
    pinMode(_MOTB, OUTPUT);
    const bool attachedA = ledcAttachChannel(_MOTA, _PWM_FREQ, _PWM_RES, _PWMA);
    const bool attachedB = ledcAttachChannel(_MOTB, _PWM_FREQ, _PWM_RES, _PWMB);
    return attachedA && attachedB;
}

void Motor::send_pwm(double motor_cmd)
{
    if (motor_cmd < 0)
    {
        ledcWriteChannel(_PWMA, 0);
        ledcWriteChannel(_PWMB, -motor_cmd);
    }
    else
    {
        ledcWriteChannel(_PWMB, 0);
        ledcWriteChannel(_PWMA, motor_cmd);
    }
}
