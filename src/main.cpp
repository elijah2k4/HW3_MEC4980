/////////////////////////////////////
// Does not fully work with no errors 
//////////////////////////////////////

#include <Arduino.h>
#include <stdint.h>
#include "SCMD.h"
#include "SCMD_config.h" //Contains #defines for common SCMD register names and values
#include <Wire.h>
#include <PID_v1.h>

#define LEDPIN 13


// Pin definitions
int ledPin1 = 5; 
int pinButtonUp = 6;
int pinButtonDown = 9;
int encoderPin = A0; 

// random vars
int LightValue = 0;

// Encoder variables
int threshold = 1800;       
int prevState = 0;
volatile unsigned long pulseCount = 0;
unsigned long lastTime = 0;
unsigned long lastCount = 0;
double rpm = 0;

// PID variables
double targetRPM = 30;     // Setpoint
double motorPWM = 0;        // Output
double Kp = 1.0, 
Ki = 0.8, 
Kd = 0.05;

// Button debounce
unsigned long lastButtonTime = 0;

PID myPID(&rpm, &motorPWM, &targetRPM, Kp, Ki, Kd, DIRECT);

SCMD myMotorDriver; //This creates the main object of one motor driver and connected slaves.

void encoderCheck() {
  int val = analogRead(encoderPin);
  int currentState; 
  if (val > threshold) {
    currentState = 1;
  } else {
    currentState = 0;
  }
  if (currentState != prevState) {
    pulseCount++;   // count both edges for more reliable reading
    prevState = currentState;
  }
}

void computeSpeed() {
  unsigned long currentTime = millis();
  unsigned long intervalMs = currentTime - lastTime;
  if (intervalMs >= 600) {
    unsigned long diff = pulseCount - lastCount;
    lastCount = pulseCount;
    lastTime = currentTime;

    double intervalSec = intervalMs / 1000.0;
    rpm = (diff / 8.0) / intervalSec * 60.0;
  }
}

void checkButtons() {
  if (millis() - lastButtonTime < 150) return; // debounce
  if (digitalRead(pinButtonUp) == LOW) {
    targetRPM += 5;
    lastButtonTime = millis();
  }
  if (digitalRead(pinButtonDown) == LOW) {
    targetRPM -= 5;
    lastButtonTime = millis();
  }
  targetRPM = constrain(targetRPM, 15, 60);
}

void setup(){
  delay(2000);
  Serial.begin(115200);
  delay(1000);
  Wire.begin();

  pinMode(ledPin1, OUTPUT);
  pinMode(pinButtonUp, INPUT_PULLUP);
  pinMode(pinButtonDown, INPUT_PULLUP);


  myMotorDriver.settings.commInterface = I2C_MODE;
  myMotorDriver.settings.I2CAddress = 0x5D; //config pattern "0101" on board for address 0x5A
  myMotorDriver.settings.chipSelectPin = 10;

  while ( myMotorDriver.begin() != 0xA9 ) //Wait until a valid ID word is returned
  {
    Serial.println( "ID mismatch, trying again" );
    delay(500);
  }
  Serial.println( "ID matches 0xA9" );

  while ( myMotorDriver.ready() == false );
  while ( myMotorDriver.busy() );
  myMotorDriver.enable();
  Serial.println("Motor Drier Enabled");

  // PID setup
  myPID.SetMode(AUTOMATIC);
  myPID.SetSampleTime(200);    
  myPID.SetOutputLimits(0, 60); // PWM range for motor

}

void loop() {
  digitalWrite(ledPin1, HIGH);
  encoderCheck();
  computeSpeed();
  checkButtons();

  // Run PID controller
  myPID.Compute();

  // Apply output to motor
  myMotorDriver.setDrive(0, 1, motorPWM); 


  Serial.print("Target: "); 
  Serial.print(targetRPM);
  Serial.print("  RPM: "); 
  Serial.print(rpm);
  Serial.print("  PWM: "); 
  Serial.print(motorPWM);
  Serial.print("  Pulse Count: "); 
  Serial.println(pulseCount);

  delay(100);
}
