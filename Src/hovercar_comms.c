#include "hovercar_comms.h"
#include "config.h"
#include "util.h"
#include "defines.h"

#include <string.h>

#ifdef VARIANT_HOVERCAR4WD_MASTER
static SerialHovercar4WDSlave motorCommand;
extern volatile int16_t pwml;
extern volatile int16_t pwmr;
#endif

#ifdef VARIANT_HOVERCAR4WD_MASTER

extern UART_HandleTypeDef huart3;

void HovercarMotorCommandCreate(int16_t pwml, int16_t pwmr)
{
    motorCommand.start = HOVERCAR_FRAME_START;
    motorCommand.pwml = pwml;
    motorCommand.pwmr = pwmr;
    motorCommand.checksum =
        motorCommand.start ^
        motorCommand.pwml ^
        motorCommand.pwmr;
}

void Hovercar_SendMotorCommand()
{
    HovercarMotorCommandCreate((int16_t)pwml, (int16_t)pwmr);

    if (__HAL_DMA_GET_COUNTER(huart3.hdmatx) == 0)
    {
        HAL_UART_Transmit_DMA(
            &huart3,
            (uint8_t *)&motorCommand,
            sizeof(motorCommand));
    }
}
#endif
