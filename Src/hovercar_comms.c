#include "hovercar_comms.h"
#include "config.h"
#include "util.h"
#include "defines.h"

#include <string.h>

#if defined(HOVERCAR_SLAVE_USART3)
#define HOVERCAR_UART huart3
#elif defined(HOVERCAR_SLAVE_USART2)
#define HOVERCAR_UART huart2
#endif

#if defined(HOVERCAR_MASTER) || defined(HOVERCAR_SLAVE_USART2) || defined(HOVERCAR_SLAVE_USART3)
static MotorCommand motorCommand;
volatile int16_t hovercar_pwml = 0;
volatile int16_t hovercar_pwmr = 0;
#endif

#if defined(HOVERCAR_SLAVE_USART2) || defined(HOVERCAR_SLAVE_USART3)
static uint8_t hovercar_rx_buffer[SERIAL_BUFFER_SIZE];
static uint32_t hovercar_rx_buffer_len = sizeof(hovercar_rx_buffer);
static uint32_t hovercar_rx_old_pos = 0;

/*
 * Frame parser state
 */
static uint8_t hovercar_frame_buffer[sizeof(MotorCommand)];
static uint8_t hovercar_frame_pos = 0;

static uint16_t hovercar_last_command_time = 0;
static uint8_t hovercar_command_received = 0;

#endif

#if defined(HOVERCAR_SLAVE_USART2)
extern UART_HandleTypeDef huart2;
#endif

#if defined(HOVERCAR_MASTER) || defined(HOVERCAR_SLAVE_USART3)
extern UART_HandleTypeDef huart3;
#endif

#ifdef HOVERCAR_MASTER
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

#if defined(HOVERCAR_SLAVE_USART2) || defined(HOVERCAR_SLAVE_USART3)

static void Hovercar_ProcessMotorCommand()
{
    if (motorCommand.start != HOVERCAR_FRAME_START)
    {
        return;
    }

    uint16_t checksum =
        motorCommand.start ^
        motorCommand.pwml ^
        motorCommand.pwmr;

    if (motorCommand.checksum != checksum)
    {
        return;
    }

    hovercar_pwml = CLAMP(motorCommand.pwml, -1000, 1000);
    hovercar_pwmr = CLAMP(motorCommand.pwmr, -1000, 1000);

    /*
     * Valid command received.
     */
    hovercar_last_command_time = HAL_GetTick();
    hovercar_command_received = 1;
}

/*
 * Process one received byte.
 */
static void Hovercar_ProcessByte(uint8_t byte)
{
    /*
     * Waiting for start of frame.
     */
    if (hovercar_frame_pos == 0)
    {
        /*
         * MotorCommand starts with 0xABCD.
         * STM32 is little endian, therefore the bytes
         * on USART are:
         *
         *   0xCD 0xAB
         */
        if (byte == (uint8_t)(HOVERCAR_FRAME_START & 0xFF))
        {
            hovercar_frame_buffer[0] = byte;
            hovercar_frame_pos = 1;
        }

        return;
    }

    /*
     * We received the first byte (0xCD).
     * Check the second byte (0xAB).
     */
    if (hovercar_frame_pos == 1)
    {
        if (byte == (uint8_t)(HOVERCAR_FRAME_START >> 8))
        {
            hovercar_frame_buffer[1] = byte;
            hovercar_frame_pos = 2;
        }
        else
        {
            /*
             * Not a valid start sequence.
             * Start searching again.
             */
            hovercar_frame_pos = 0;

            /*
             * The current byte itself could be the first
             * byte of a new frame.
             */
            if (byte == (uint8_t)(HOVERCAR_FRAME_START & 0xFF))
            {
                hovercar_frame_buffer[0] = byte;
                hovercar_frame_pos = 1;
            }
        }

        return;
    }

    /*
     * Collect the remaining bytes.
     */
    hovercar_frame_buffer[hovercar_frame_pos++] = byte;

    /*
     * Complete frame received.
     */
    if (hovercar_frame_pos == sizeof(MotorCommand))
    {
        memcpy(
            &motorCommand,
            hovercar_frame_buffer,
            sizeof(MotorCommand));

        Hovercar_ProcessMotorCommand();

        /*
         * Ready for the next frame.
         */
        hovercar_frame_pos = 0;
    }
}

void Hovercar_CommInit(void)
{
    HAL_UART_Receive_DMA(
        &HOVERCAR_UART,
        hovercar_rx_buffer,
        sizeof(hovercar_rx_buffer));

    UART_DisableRxErrors(&HOVERCAR_UART);
}

void Hovercar_ProcessRx(void)
{

    if (hovercar_command_received &&
        (HAL_GetTick() - hovercar_last_command_time) > 500)
    {
        hovercar_pwml = 0;
        hovercar_pwmr = 0;
    }

    uint32_t pos =
        hovercar_rx_buffer_len -
        __HAL_DMA_GET_COUNTER(HOVERCAR_UART.hdmarx);

    if (pos == hovercar_rx_old_pos)
    {
        return;
    }

    /*
     * Process newly received bytes.
     */
    if (pos > hovercar_rx_old_pos)
    {
        /*
         * No wrap-around.
         */
        for (uint32_t i = hovercar_rx_old_pos; i < pos; i++)
        {
            Hovercar_ProcessByte(hovercar_rx_buffer[i]);
        }
    }
    else
    {
        /*
         * DMA buffer wrapped around.
         *
         * First process the bytes from old_pos to the
         * end of the buffer.
         */
        for (uint32_t i = hovercar_rx_old_pos;
             i < hovercar_rx_buffer_len;
             i++)
        {
            Hovercar_ProcessByte(hovercar_rx_buffer[i]);
        }

        /*
         * Then process the bytes from the beginning
         * of the buffer to the current DMA position.
         */
        for (uint32_t i = 0; i < pos; i++)
        {
            Hovercar_ProcessByte(hovercar_rx_buffer[i]);
        }
    }

    hovercar_rx_old_pos = pos;

    if (hovercar_rx_old_pos == hovercar_rx_buffer_len)
    {
        hovercar_rx_old_pos = 0;
    }
}

#endif