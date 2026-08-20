#ifndef HOVERCAR_COMMS_H
#define HOVERCAR_COMMS_H

#include "stm32f1xx_hal.h"
#include "config.h"
#include <stdint.h>

#define HOVERCAR_FRAME_START 0xABCD

typedef struct
{
    uint16_t start;
    int16_t pwml;
    int16_t pwmr;
    uint16_t checksum;
} MotorCommand;

#ifdef HOVERCAR_MASTER
void HovercarMotorCommandCreate(int16_t pwml, int16_t pwmr);
void Hovercar_SendMotorCommand();
#endif

#if defined(HOVERCAR_SLAVE_USART2) || defined(HOVERCAR_SLAVE_USART3)

void Hovercar_ProcessRx(void);
void Hovercar_CommInit(void);

#endif

#endif