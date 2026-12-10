#pragma once

// ==============================================
// Pin definitions for the encoders
// ==============================================
// Wheel order for commands and telemetry: FL, FR, BL, BR.
#define ENC1_A 14
#define ENC1_B  4
#define ENC2_A 32
#define ENC2_B 33
#define ENC3_A 36
#define ENC3_B 39
#define ENC4_A 34
#define ENC4_B 35

// ==============================================
// Pin definitions for the motors
// ==============================================
#define MOT1_A 23
#define MOT1_B 27
#define MOT2_A 25
#define MOT2_B 26
#define MOT3_A 19
#define MOT3_B 18
#define MOT4_A 17
#define MOT4_B 16
constexpr int MOTOR_EN = 13; // Active-high enable shared by all four drivers.

// ==============================================
// PWM Channel definitions for the motors
// ==============================================
#define PWM1_A 0 // PWM Channel attached to MOT1_A
#define PWM1_B 1 // PWM Channel attached to MOT1_B
#define PWM2_A 2 // PWM Channel attached to MOT2_A
#define PWM2_B 3 // PWM Channel attached to MOT2_B
#define PWM3_A 4 // PWM Channel attached to MOT3_A
#define PWM3_B 5 // PWM Channel attached to MOT3_B
#define PWM4_A 6 // PWM Channel attached to MOT4_A
#define PWM4_B 7 // PWM Channel attached to MOT4_B

// ==============================================
// IMU Pin definitions
// ==============================================
constexpr int IMU_SDA = 21;
constexpr int IMU_SCL = 22;

// ==============================================
// Variables
// ==============================================
unsigned long Serial_time = 0; // Serial time in us
double w1, w1_ref, MOT1_cmd;   // Speed, reference ,and command for the motor 1
double w2, w2_ref, MOT2_cmd;   // Speed, reference ,and command for the motor 2
double w3, w3_ref, MOT3_cmd;   // Speed, reference ,and command for the motor 3
double w4, w4_ref, MOT4_cmd;   // Speed, reference ,and command for the motor 4
volatile long EncoderTick1;    // Encoder tick count for encoder 1
volatile long EncoderTick2;    // Encoder tick count for encoder 2
volatile long EncoderTick3;    // Encoder tick count for encoder 3
volatile long EncoderTick4;    // Encoder tick count for encoder 4
