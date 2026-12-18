#ifndef VELOX_IZTECH_FIRMWARE_HARNESS_H
#define VELOX_IZTECH_FIRMWARE_HARNESS_H

#include "stubs/Arduino.h"

void UIInit();
bool readButton_1();
bool readButton_2();
bool readReady();
bool readGo();
bool readStartIdle();
bool startSignalLow();
void setLED_0(bool _state);
void setLED_1(bool _state);
void setLED_2(bool _state);
void setLEDS(bool _state);
void displayNumber(uint8_t number);
void toggleLED_2();
void confirmAnimation(int _time, byte _cycles);
void bootAnimation();

void motorsInit();
void enableMotorDrivers();
void disableMotorDrivers();
void engageShortBrake();
void setPWM_Impeller(int val);
void setPWM_MotorL(int val);
void setPWM_MotorR(int val);
void mixDifferentialMotorsAdaptive(int basePWM, int steerPWM, int &outL, int &outR, int transferPct);
void mixDifferentialMotors(int basePWM, int steerPWM, int &outL, int &outR);

void sensorsInit();
void setADCChannel(byte channel);
byte readADC();
void readRawSensors();
byte computeMedianContrast();
void resetAmbientLightTracker();
void resetCalibrationValues();
void computeSensorCalibrationTables();
bool calibrationValid();
void calibrateSensors();
void processCalibratedSensors();
void readCalibratedSensors();
unsigned int getLinePosition();
void readOtherADCs();

void waitForValidCalibration();
void writeControlOutputs();
void runInit();
void updateVelocityLaunchRamp();
int currentBrakeImpellerPWM();
void triggerBrakeImpellerSpoolUp();
void requestStop(bool immediate);
void enterAutonomousFinishBrake();
void updateFinishBrakeSequence();
void updateRemoteStopOutputs();
void updatePeriod();
void serviceRunControl();
void run();
void disableRobot();
void flushRunFlightLogToEEPROM();

#include "../iztech-dinamik.ino"
#include "../Motors.ino"
#include "../RunControl.ino"
#include "../Sensors.ino"
#include "../UI.ino"

#endif
