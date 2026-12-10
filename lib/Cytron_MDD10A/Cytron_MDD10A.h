#ifndef CYTRON_MDD10A_H
#define CYTRON_MDD10A_H

#include <Arduino.h>
#include <stdint.h>

template <typename T>
class Cytron_MDD10A
{
public:
  Cytron_MDD10A();

  ~Cytron_MDD10A();

  void config(T voltInDriver, uint16_t pwmMax);

  void configMotor1(uint8_t pinPWM_1, uint8_t pinDIR_1, bool reverse);

  void configMotor2(uint8_t pinPWM_2, uint8_t pinDIR_2, bool reverse);

  void init();

  void initMotor1();

  void initMotor2();

  void disableMotor1();

  void disableMotor2();

  void enableMotor1();

  void enableMotor2();

  void commandMotor1(T voltInMotor1);

  void commandMotor2(T voltInMotor2);

  void eStopDrive();

  void enableDrive();

private:
  uint8_t m_pinPWM_1;
  uint8_t m_pinDIR_1;

  uint8_t m_pinPWM_2;
  uint8_t m_pinDIR_2;

  bool m_reverseMotor1;
  bool m_reverseMotor2;

  T m_voltInDriver;

  uint16_t m_pwmMax;
};

#include "Cytron_MDD10A.tpp"

#endif  // CYTRON_MDD10A_H