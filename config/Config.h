#ifndef CONFIG_ROBOT_PARAM_H
#define CONFIG_ROBOT_PARAM_H

#include <Arduino.h>

/* 1. select the dev / deploy */
#define DDR_DEVELOP
// #define DDR_DEPLOY

#define DDR_ID 0x01
#include "config_time_1.h"
#include "config_elec_connections_1.h"
#include "config_robot_specs_1.h"
#include "config_controller_param_1.h"

#if defined(DDR_DEVELOP)
    #define SERIAL_UART_T usb_serial_class
    #define SERIAL_UART_I Serial
#elif defined(DDR_DEPLOY)
    #define SERIAL_UART_T HardwareSerial
    #define SERIAL_UART_I Serial1
#endif

#endif // CONFIG_ROBOT_PARAM_H