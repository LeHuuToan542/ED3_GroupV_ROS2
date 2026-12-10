#include <Arduino.h> // Arduino library for basic functions

#include "MySetup.h"      // Pin and variable definitions
#include "MyEncoder.h"    // Library for the encoder
#include "MyMotor.h"      // Library for the motor
#include "MyController.h" // Library for the controller
#include "MyIMU.h"        // Library for the IMU
#include "MySerial.h"     // Library for the controller

Encoder encoder1(ENC1_A, ENC1_B);                // Create an instance of the Encoder class
Encoder encoder2(ENC2_A, ENC2_B);                // Create an instance of the Encoder class
Encoder encoder3(ENC3_A, ENC3_B);                // Create an instance of the Encoder class
Encoder encoder4(ENC4_A, ENC4_B);                // Create an instance of the Encoder class
Motor motor1(MOT1_A, MOT1_B, PWM1_A, PWM1_B);    // Create an instance of the Motor class
Motor motor2(MOT2_A, MOT2_B, PWM2_A, PWM2_B);    // Create an instance of the Motor class
Motor motor3(MOT3_A, MOT3_B, PWM3_A, PWM3_B);    // Create an instance of the Motor class
Motor motor4(MOT4_A, MOT4_B, PWM4_A, PWM4_B);    // Create an instance of the Motor class
Controller controller1(&w1, &MOT1_cmd, &w1_ref); // Create an instance of the Controller class
Controller controller2(&w2, &MOT2_cmd, &w2_ref); // Create an instance of the Controller class
Controller controller3(&w3, &MOT3_cmd, &w3_ref); // Create an instance of the Controller class
Controller controller4(&w4, &MOT4_cmd, &w4_ref); // Create an instance of the Controller class
// Apply the same polarity to motor output and encoder feedback.
constexpr int FRONT_LEFT_POLARITY = -1;
constexpr int BACK_LEFT_POLARITY = -1;
static bool motorsReady = false;

//==============================================
// Arduino Setup
//==============================================
void setup()
{
  pinMode(MOTOR_EN, OUTPUT);
  digitalWrite(MOTOR_EN, LOW);
  SerialBegin();
  // The reference board provides pull-downs for the input-only rear encoder pins.
  ESP32Encoder::useInternalWeakPullResistors = puType::none;
  encoder1.begin();    // Initialize the encoder
  encoder2.begin();    // Initialize the encoder
  encoder3.begin();    // Initialize the encoder
  encoder4.begin();    // Initialize the encoder
  const bool motor1Ready = motor1.begin();
  const bool motor2Ready = motor2.begin();
  const bool motor3Ready = motor3.begin();
  const bool motor4Ready = motor4.begin();
  motorsReady = motor1Ready && motor2Ready && motor3Ready && motor4Ready;
  if (!motorsReady)
    Serial.println("Motor PWM setup failed. Drivers disabled.");
  controller1.begin(); // Initialize the controller
  controller2.begin(); // Initialize the controller
  controller3.begin(); // Initialize the controller
  controller4.begin(); // Initialize the controller
  IMUBegin(IMU_SDA, IMU_SCL);
}

void loop()
{
  SerialDataRead();
  w1 = FRONT_LEFT_POLARITY * encoder1.getVelocity();
  w2 = encoder2.getVelocity(); // Get the velocity from the encoder
  w3 = BACK_LEFT_POLARITY * encoder3.getVelocity();
  w4 = encoder4.getVelocity(); // Get the velocity from the encoder
  if (motorsReady)
  {
    const bool driveRequested = w1_ref != 0.0 || w2_ref != 0.0 || w3_ref != 0.0 || w4_ref != 0.0;
    if (!driveRequested)
      digitalWrite(MOTOR_EN, LOW);

    controller1.compute();
    controller2.compute();
    controller3.compute();
    controller4.compute();
    motor1.send_pwm(FRONT_LEFT_POLARITY * MOT1_cmd);
    motor2.send_pwm(MOT2_cmd);
    motor3.send_pwm(BACK_LEFT_POLARITY * MOT3_cmd);
    motor4.send_pwm(MOT4_cmd);

    if (driveRequested)
      digitalWrite(MOTOR_EN, HIGH);
  }
  IMUGetData();                // Get the data from the IMU
  SerialDataPrint();           // Print the data to the Serial Monitor
}
