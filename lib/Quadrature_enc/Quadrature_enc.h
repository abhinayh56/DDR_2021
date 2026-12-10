#ifndef QUADRATURE_ENC
#define QUADRATURE_ENC

#include <stdint.h>
#include <Arduino.h>
#include <QuadEncoder.h>

template <typename T>
class Quadrature_enc
{
public:
    Quadrature_enc(uint8_t enc_ch, uint8_t pinA, uint8_t pinB);

    void config(uint64_t cprOutput, bool reverse);

    void init();

    void update();

    int64_t getCount();

    T getAngle();

    T getAngularSpeed();

private:
    uint8_t m_enc_ch;
    uint8_t m_pinA;
    uint8_t m_pinB;
    QuadEncoder m_encoder;

    uint64_t m_cprOutput;
    bool m_reverse;

    volatile int64_t m_count = 0;
    volatile int a = false;
    volatile int a_prev = false;
    volatile int b = false;
    volatile int b_prev = false;
    
    T m_angle = 0;
    T m_anglePrev = 0;
    T m_angularSpeed = 0;
    uint64_t m_time = 0;
    uint64_t m_timePrev = 0;
};

#include "Quadrature_enc.tpp"

#endif // QUADRATURE_ENC
