#ifndef HOVERCAR_COMMS_H
#define HOVERCAR_COMMS_H

#include "stm32f1xx_hal.h"
#include "config.h"
#include <stdint.h>

#define HOVERCAR_FRAME_START 0xABCD

#if defined(VARIANT_HOVERCAR4WD_MASTER) || defined(VARIANT_HOVERCAR4WD_SLAVE)
typedef struct
{
    uint16_t start;
    int16_t pwml;
    int16_t pwmr;
    uint16_t checksum;
} SerialHovercar4WDSlave;
#endif

#ifdef VARIANT_HOVERCAR4WD_MASTER
void HovercarMotorCommandCreate(int16_t pwml, int16_t pwmr);
void Hovercar_SendMotorCommand();
#endif

#endif