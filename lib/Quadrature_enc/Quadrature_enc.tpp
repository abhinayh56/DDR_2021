#include "Quadrature_enc.h"

template <typename T>
Quadrature_enc<T>::Quadrature_enc(uint8_t enc_ch, uint8_t pinA, uint8_t pinB) : m_enc_ch(enc_ch), m_pinA(pinA), m_pinB(pinB), m_encoder(enc_ch, pinA, pinB)
{
}

template <typename T>
void Quadrature_enc<T>::config(uint64_t cprOutput, bool reverse)
{
    m_cprOutput = cprOutput;
    m_reverse = reverse;
}

template <typename T>
void Quadrature_enc<T>::init()
{
    m_encoder.setInitConfig();
    m_encoder.init();

    m_time = micros();
    m_timePrev = m_time;
}

template <typename T>
void Quadrature_enc<T>::update()
{
    m_count = m_encoder.read();

    m_angle = static_cast<T>(m_count) / static_cast<T>(m_cprOutput) * 2.0 * M_PI;
    m_time = micros();

    uint64_t dt = m_time - m_timePrev;
    if (dt > 0)
    {
        m_angularSpeed = (m_angle - m_anglePrev) * 1e6 / (static_cast<T>(dt));
    }

    m_anglePrev = m_angle;
    m_timePrev = m_time;
}

template <typename T>
int64_t Quadrature_enc<T>::getCount()
{
    return m_count * ((m_reverse == true) ? -1 : 1);
}

template <typename T>
T Quadrature_enc<T>::getAngle()
{
    return m_angle * ((m_reverse == true) ? -1 : 1);
}

template <typename T>
T Quadrature_enc<T>::getAngularSpeed()
{
    return m_angularSpeed * ((m_reverse == true) ? -1 : 1);
}
