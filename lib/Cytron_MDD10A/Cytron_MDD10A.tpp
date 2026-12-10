#include "Cytron_MDD10A.h"

template <typename T>
Cytron_MDD10A<T>::Cytron_MDD10A()
{
}

template <typename T>
Cytron_MDD10A<T>::~Cytron_MDD10A()
{
}

template <typename T>
void Cytron_MDD10A<T>::config(T voltInDriver, uint16_t pwmMax)
{
  m_voltInDriver = voltInDriver;
  m_pwmMax = pwmMax;
}

template <typename T>
void Cytron_MDD10A<T>::configMotor1(uint8_t pinPWM_1, uint8_t pinDIR_1, bool reverse)
{
  m_pinPWM_1 = pinPWM_1;
  m_pinDIR_1 = pinDIR_1;
  m_reverseMotor1 = reverse;
}

template <typename T>
void Cytron_MDD10A<T>::configMotor2(uint8_t pinPWM_2, uint8_t pinDIR_2, bool reverse)
{
  m_pinPWM_2 = pinPWM_2;
  m_pinDIR_2 = pinDIR_2;
  m_reverseMotor2 = reverse;
}

template <typename T>
void Cytron_MDD10A<T>::init()
{
}

template <typename T>
void Cytron_MDD10A<T>::initMotor1()
{
  pinMode(m_pinPWM_1, OUTPUT);
  pinMode(m_pinDIR_1, OUTPUT);
}

template <typename T>
void Cytron_MDD10A<T>::initMotor2()
{
  pinMode(m_pinPWM_2, OUTPUT);
  pinMode(m_pinDIR_2, OUTPUT);
}

template <typename T>
void Cytron_MDD10A<T>::disableMotor1()
{
  digitalWrite(m_pinDIR_1, LOW);
  analogWrite(m_pinPWM_1, 0);
}

template <typename T>
void Cytron_MDD10A<T>::disableMotor2()
{
  digitalWrite(m_pinDIR_2, LOW);
  analogWrite(m_pinPWM_2, 0);
}

template <typename T>
void Cytron_MDD10A<T>::enableMotor1()
{
  digitalWrite(m_pinDIR_1, LOW);
  analogWrite(m_pinPWM_1, 0);
}

template <typename T>
void Cytron_MDD10A<T>::enableMotor2()
{
  digitalWrite(m_pinDIR_2, LOW);
  analogWrite(m_pinPWM_2, 0);
}

template <typename T>
void Cytron_MDD10A<T>::commandMotor1(T voltInMotor1)
{
  voltInMotor1 = voltInMotor1 * ((m_reverseMotor1 == true) ? -1 : 1);
  voltInMotor1 = constrain(voltInMotor1, -m_voltInDriver, m_voltInDriver);

  if(voltInMotor1 < 0)
  {
    voltInMotor1 = -voltInMotor1;
    digitalWrite(m_pinDIR_1, LOW);
  }
  else
  {
    digitalWrite(m_pinDIR_1, HIGH);
  }

  analogWrite(m_pinPWM_1, constrain(static_cast<int>(voltInMotor1 * static_cast<T>(m_pwmMax) / m_voltInDriver), static_cast<int>(0), static_cast<int>(m_pwmMax)));
}

template <typename T>
void Cytron_MDD10A<T>::commandMotor2(T voltInMotor2)
{
  voltInMotor2 = voltInMotor2 * ((m_reverseMotor2 == true) ? -1 : 1);
  voltInMotor2 = constrain(voltInMotor2, -m_voltInDriver, m_voltInDriver);

  if(voltInMotor2 < 0)
  {
    voltInMotor2 = -voltInMotor2;
    digitalWrite(m_pinDIR_2, LOW);
  }
  else
  {
    digitalWrite(m_pinDIR_2, HIGH);
  }

  analogWrite(m_pinPWM_2, constrain(static_cast<int>(voltInMotor2 * static_cast<T>(m_pwmMax) / m_voltInDriver), static_cast<int>(0), static_cast<int>(m_pwmMax)));
}

template <typename T>
void Cytron_MDD10A<T>::eStopDrive()
{
  digitalWrite(m_pinDIR_1, LOW);
  analogWrite(m_pinPWM_1, 0);
  digitalWrite(m_pinDIR_2, LOW);
  analogWrite(m_pinPWM_2, 0);
}

template <typename T>
void Cytron_MDD10A<T>::enableDrive()
{
  digitalWrite(m_pinDIR_1, LOW);
  analogWrite(m_pinPWM_1, 0);
  digitalWrite(m_pinDIR_2, LOW);
  analogWrite(m_pinPWM_2, 0);
}
