/**
 * @file        mbs.h
 * @brief       Modbus RTU slave on a UART, RS485 or RS232, on the STM32 HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

#ifndef MBS_H
#define MBS_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "mbs_config.h"
#include "mbs_version.h"

/*
 * ****************************************************************************************************
 * Configuration checks
 * ****************************************************************************************************
*/

/* The values MBS_TRANSFER takes. None is 0, so a misspelt one is an error here
   instead of quietly meaning one of them. */
#define MBS_TRANSFER_INTERRUPT  1
#define MBS_TRANSFER_DMA        2

#ifndef MBS_TRANSFER
#error "MBS_TRANSFER is not defined. Add it to mbs_config.h"
#elif (MBS_TRANSFER != MBS_TRANSFER_INTERRUPT) && (MBS_TRANSFER != MBS_TRANSFER_DMA)
#error "MBS_TRANSFER must be MBS_TRANSFER_INTERRUPT or MBS_TRANSFER_DMA"
#endif

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/** The bytes of the longest frame. The receiver goes round in as many, and 8 bits count them. */
#define MBS_FRAME_SIZE          256U

/** The kinds of coils and registers there are. */
#define MBS_TABLES              4U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a call returns, with the numbers of mbm. Above 100, the master got it as an
 *        exception: 100 and its code.
 */
typedef enum
{
    MBS_ERR_NONE     = 0,   /**< Done. From mbs_process(): a request was carried out just now. */
    MBS_ERR_INVALID  = 1,   /**< No init, a UART that does not fit, or arguments out of range. */
    MBS_ERR_BUSY     = 2,   /**< Nothing new.                                                  */
    MBS_ERR_UART     = 3,   /**< An answer did not go out, or the reception broke off.         */
    MBS_ERR_CRC      = 6,   /**< A request to this slave with a bit wrong. It gets no answer.  */
    MBS_ERR_FUNCTION = 101, /**< There is no such function, or no table for it.                */
    MBS_ERR_ADDRESS  = 102, /**< There is no such address, or not that many from there.        */
    MBS_ERR_VALUE    = 103, /**< Not a count or a value to take.                               */
    MBS_ERR_DEVICE   = 104, /**< It failed.                                                    */
    MBS_ERR_OCCUPIED = 106, /**< Not now. The master may try again later.                      */

} mbs_err_t;

/*****************************************************************************************************/
/**
 * @brief What a slave has for its master.
 */
typedef enum
{
    MBS_COILS        = 0, /**< Bits the master reads and writes, 0xxxx.      */
    MBS_INPUTS       = 1, /**< Bits it reads, 1xxxx.                         */
    MBS_HOLDING_REGS = 2, /**< Registers the master reads and writes, 4xxxx. */
    MBS_INPUT_REGS   = 3, /**< Registers it reads, 3xxxx.                    */

} mbs_table_t;

/*****************************************************************************************************/
/**
 * @brief What a master may want, by its number in the Modbus standard.
 */
typedef enum
{
    MBS_READ_COILS        = 1,  /**< Up to 2000 coils.             */
    MBS_READ_INPUTS       = 2,  /**< Up to 2000 inputs.            */
    MBS_READ_HOLDING_REGS = 3,  /**< Up to 125 holding registers.  */
    MBS_READ_INPUT_REGS   = 4,  /**< Up to 125 input registers.    */
    MBS_WRITE_COIL        = 5,  /**< One coil.                     */
    MBS_WRITE_REG         = 6,  /**< One holding register.         */
    MBS_WRITE_COILS       = 15, /**< Up to 1968 coils.             */
    MBS_WRITE_REGS        = 16, /**< Up to 123 holding registers.  */

} mbs_function_t;

/*****************************************************************************************************/
/**
 * @brief How the bytes A to D of a 32 bit value, A the highest, are in two registers.
 */
typedef enum
{
    MBS_ORDER_ABCD = 0, /**< The high half first. What the standard does. */
    MBS_ORDER_CDAB = 1, /**< The low half first. Common too.              */
    MBS_ORDER_BADC = 2, /**< The high half first, its bytes swapped.      */
    MBS_ORDER_DCBA = 3, /**< The low half first, its bytes swapped.       */

} mbs_order_t;

/*****************************************************************************************************/
/**
 * @brief The last request to this slave.
 */
typedef struct
{
    mbs_function_t function; /**< What the master wanted. From MBS_WRITE_COIL on, it wrote.    */
    uint16_t       address;  /**< The first coil or register.                                  */
    uint16_t       count;    /**< How many.                                                    */
    mbs_err_t      result;   /**< MBS_ERR_NONE, or why not. MBS_ERR_BUSY before the first one. */

} mbs_data_t;

/*****************************************************************************************************/
/**
 * @brief The coils or registers of one kind, from mbs_map().
 */
typedef struct
{
    uint16_t *values; /**< The values, yours.    */
    uint16_t address; /**< The first one.        */
    uint16_t count;   /**< How many. 0 for none. */

} mbs_range_t;

/*****************************************************************************************************/
/**
 * @brief What the library keeps for itself. Not yours to read or to change.
 */
typedef struct
{
    UART_HandleTypeDef *huart;                /**< The UART. NULL until mbs_init() has worked.    */
    GPIO_TypeDef       *de_port;              /**< Port of the driver enable, NULL without one.   */
    uint16_t           de_pin;                /**< Its pin.                                       */
    uint16_t           gap;                   /**< The silence before an answer, in ms.           */
    uint16_t           send_len;              /**< Bytes of the answer.                           */
    uint8_t            slave;                 /**< Our address.                                   */
    __IO uint8_t       step;                  /**< What it is doing.                              */
    uint32_t           start;                 /**< HAL_GetTick() at a new byte, or at an answer.  */
    __IO uint32_t      rounds;                /**< Bytes in the rounds the receiver has finished. */
    __IO uint32_t      seen;                  /**< Bytes there were at the last look.             */
    __IO uint32_t      judged;                /**< Bytes there were at the last silence.          */
    mbs_range_t        ranges[MBS_TABLES];    /**< What the master can get at.                    */
    uint8_t            frame[MBS_FRAME_SIZE]; /**< What came in, round and round. Or the answer.  */

} mbs_priv_t;

/*****************************************************************************************************/
/**
 * @brief A Modbus slave. Declare one for each UART and hand it to mbs_init().
 */
typedef struct
{
    mbs_data_t data; /**< The last request, for you to read. */
    mbs_priv_t priv; /**< The library's own.                 */

} mbs_t;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a slave on a UART, and the pin that lets its RS485 driver send, if it has one.
 */
mbs_err_t mbs_init(mbs_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin,
                   uint8_t slave);

/*****************************************************************************************************/
/**
 * @brief Keep the receiver going. Call it from HAL_UART_TxCpltCallback() and _RxCpltCallback().
 */
void mbs_irq(mbs_t *handle);

/*****************************************************************************************************/
/**
 * @brief Give the master coils, inputs or registers of yours, one uint16_t each.
 */
mbs_err_t mbs_map(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t *values,
                  uint16_t count);

/*****************************************************************************************************/
/**
 * @brief Answer the master, if it has asked. Never waits. Call it often.
 */
mbs_err_t mbs_process(mbs_t *handle);

/*****************************************************************************************************/
/**
 * @brief Whether the master may write a value. Says yes until you write your own.
 */
mbs_err_t mbs_write_cb(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t value);

/*****************************************************************************************************/
/**
 * @brief Make one 32 bit number of two registers.
 */
uint32_t mbs_to_u32(const uint16_t regs[2], mbs_order_t order);

/*****************************************************************************************************/
/**
 * @brief Make a float of two registers.
 */
float mbs_to_float(const uint16_t regs[2], mbs_order_t order);

/*****************************************************************************************************/
/**
 * @brief Put a 32 bit number in two registers.
 */
void mbs_from_u32(uint16_t regs[2], uint32_t value, mbs_order_t order);

/*****************************************************************************************************/
/**
 * @brief Put a float in two registers.
 */
void mbs_from_float(uint16_t regs[2], float value, mbs_order_t order);

#ifdef __cplusplus
}
#endif

#endif /* MBS_H */
