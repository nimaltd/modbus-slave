/**
 * @file        main.h
 * @brief       Host stub standing in for the CubeMX generated main.h and the HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 *
 * @note        This file exists only so the library can be compiled and tested
 *              on a PC. It is not part of the shipped library, and it is never
 *              on the include path of a real STM32 build. test_mbs.c plays the
 *              UART and the bus behind it.
 */

#ifndef MAIN_H
#define MAIN_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdint.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* CMSIS spells volatile this way. */
#define __IO                    volatile

/* As the HAL defines it with USE_FULL_ASSERT set, so the tests see a NULL
   argument stopped. The tests define assert_failed(). */
#define assert_param(expr)      ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))

/* As the HAL has it, for a function the application may replace. */
#define __weak                  __attribute__((weak))

/* The values the STM32G4 has. */
#define UART_WORDLENGTH_7B      0x10000000U
#define UART_WORDLENGTH_8B      0x00000000U
#define UART_WORDLENGTH_9B      0x00001000U
#define UART_PARITY_NONE        0x00000000U
#define UART_PARITY_EVEN        0x00000400U
#define UART_PARITY_ODD         0x00000600U
#define HAL_UART_STATE_READY    0x00000020U
#define HAL_UART_STATE_BUSY_RX  0x00000022U

/* Only the newer families have a FIFO, and a request that empties the receiver alone. The
   tests build with both and without. */
#ifndef STUB_NO_FIFO
#define UART_FIFOMODE_ENABLE            0x20000000U
#define UART_RXDATA_FLUSH_REQUEST       0x00000008U
#define __HAL_UART_SEND_REQ(h, request) uart_flush(h)
#else
#define __HAL_UART_FLUSH_DRREGISTER(h)  uart_flush(h)
#endif

#define __HAL_UART_CLEAR_OREFLAG(h)     uart_clear_overrun(h)

/* What a build with MBS_TRANSFER_DMA uses on top. */
#define UART_IT_PE                      0x00000028U
#define UART_IT_ERR                     0x00000060U
#define DMA_NORMAL                      0x00000000U
#define DMA_CIRCULAR                    0x00000020U
#define __HAL_UART_DISABLE_IT(h, it)    uart_disable_it((h), (it))
#define __HAL_DMA_GET_COUNTER(h)        dma_counter(h)

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What HAL functions return.
 */
typedef enum
{
    HAL_OK      = 0, /**< Done.    */
    HAL_ERROR   = 1, /**< Refused. */
    HAL_BUSY    = 2, /**< Busy.    */
    HAL_TIMEOUT = 3, /**< Late.    */

} HAL_StatusTypeDef;

/*****************************************************************************************************/
/**
 * @brief The level of a pin.
 */
typedef enum
{
    GPIO_PIN_RESET = 0, /**< Low.  */
    GPIO_PIN_SET   = 1, /**< High. */

} GPIO_PinState;

/*****************************************************************************************************/
/**
 * @brief A GPIO port.
 */
typedef struct
{
    uint32_t ODR; /**< The levels of its outputs. */

} GPIO_TypeDef;

/*****************************************************************************************************/
/**
 * @brief The settings of a UART the library looks at.
 */
typedef struct
{
    uint32_t BaudRate;   /**< Bits a second.                    */
    uint32_t WordLength; /**< UART_WORDLENGTH_, with the parity. */
    uint32_t Parity;     /**< UART_PARITY_.                     */

} UART_InitTypeDef;

/*****************************************************************************************************/
/**
 * @brief The settings of a DMA channel the library looks at.
 */
typedef struct
{
    uint32_t Mode; /**< DMA_NORMAL or DMA_CIRCULAR. */

} DMA_InitTypeDef;

/*****************************************************************************************************/
/**
 * @brief The HAL's handle of a DMA channel.
 */
typedef struct
{
    DMA_InitTypeDef Init;    /**< Its settings.                                     */
    uint32_t        Counter; /**< Bytes still to move. A register of the real one.  */

} DMA_HandleTypeDef;

/*****************************************************************************************************/
/**
 * @brief The HAL's handle of a UART.
 */
typedef struct
{
    UART_InitTypeDef  Init;        /**< Its settings.                             */
    __IO uint16_t     RxXferCount; /**< Bytes still to come, without DMA.         */
    __IO uint32_t     RxState;     /**< HAL_UART_STATE_BUSY_RX while it receives. */
    DMA_HandleTypeDef *hdmatx;     /**< The DMA that sends, or NULL.              */
    DMA_HandleTypeDef *hdmarx;     /**< The DMA that receives, or NULL.           */

} UART_HandleTypeDef;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Where a failed assert_param lands. The tests define it.
 */
void assert_failed(uint8_t *file, uint32_t line);

/*****************************************************************************************************/
/**
 * @brief The current tick, from the clock of the tests.
 */
uint32_t HAL_GetTick(void);

/*****************************************************************************************************/
/**
 * @brief PRIMASK, 1 while every interrupt is masked.
 */
uint32_t __get_PRIMASK(void);

/*****************************************************************************************************/
/**
 * @brief Set PRIMASK.
 */
void __set_PRIMASK(uint32_t priMask);

/*****************************************************************************************************/
/**
 * @brief Mask every interrupt.
 */
void __disable_irq(void);

/*****************************************************************************************************/
/**
 * @brief Set a pin's level.
 */
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);

/*****************************************************************************************************/
/**
 * @brief Send by interrupt. The bytes are read as they go out.
 */
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Receive by interrupt.
 */
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Send by DMA.
 */
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData,
                                        uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Receive by DMA.
 */
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Stop receiving.
 */
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Stop sending and receiving.
 */
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Turn the FIFO off.
 */
HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Forget that a byte was overwritten.
 */
void uart_clear_overrun(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Throw away the byte in the data register.
 */
void uart_flush(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Turn one of the UART's interrupts off, UART_IT_PE or UART_IT_ERR.
 */
void uart_disable_it(UART_HandleTypeDef *huart, uint32_t it);

/*****************************************************************************************************/
/**
 * @brief How many bytes a DMA has still to move.
 */
uint32_t dma_counter(const DMA_HandleTypeDef *hdma);

#endif /* MAIN_H */
