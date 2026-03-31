/*
 * mikroe_compat.h
 *
 *  Created on: Mar 25, 2026
 *      Author: Michal
 */

#ifndef INC_MIKROE_COMPAT_H_
#define INC_MIKROE_COMPAT_H_

#include "stm32f3xx_hal.h"   // or your MCU family

typedef int32_t err_t;

#define C6DOFIMU24_OK     0
#define C6DOFIMU24_ERROR -1

typedef struct {
    I2C_HandleTypeDef *hi2c;
} i2c_master_t;

typedef uint8_t pin_name_t;   // not really used

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} digital_in_t;


#endif /* INC_MIKROE_COMPAT_H_ */
