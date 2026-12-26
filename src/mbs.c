/**
 * @file        mbs.c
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

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include "mbs.h"

#include <stddef.h>
#include <string.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* The address that every slave listens to. For writes, and none answers. */
#define MBS_BROADCAST           0U

/* The last address a slave can have. */
#define MBS_SLAVE_MAX           247U

/* The bits of a character on the wire with its start, parity and stop. With no
   parity and one stop bit it is 10, and every time here is a little long. */
#define MBS_CHAR_BITS           11U

/* The silence that ends a frame: 3.5 characters, and never under 1.75 ms. */
#define MBS_GAP_TENTHS          35U
#define MBS_GAP_MIN_MS          2U

/* What sending may take beyond the time on the wire, for the interrupts. */
#define MBS_MARGIN_MS           10U

/* A request: slave, function, address, and a count or a value. A write of several goes
   on with a count of bytes and the bytes. The CRC is last in every frame, and the
   shortest has nothing but slave and function before it. */
#define MBS_AT_FUNCTION         1U
#define MBS_AT_ADDRESS          2U
#define MBS_AT_WORD             4U
#define MBS_AT_BYTES            6U
#define MBS_AT_DATA             7U
#define MBS_CRC_SIZE            2U
#define MBS_REQUEST_SIZE        8U
#define MBS_FRAME_MIN           4U

/* An answer to a read has its count of bytes and the bytes here. */
#define MBS_AT_ANSWER           3U

/* An exception: the function with this bit, and the code, which is its error less 100. */
#define MBS_EXCEPTION           0x80U
#define MBS_EXCEPTION_BASE      100U

/* What a coil is written with to be 1. */
#define MBS_COIL_ON             0xFF00U

/* The first address after the last one. */
#define MBS_ADDRESS_END         0x10000U

/* The two bits an mbs_order_t is made of. */
#define MBS_ORDER_WORDS         1U
#define MBS_ORDER_BYTES         2U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a slave is doing.
 */
typedef enum
{
    MBS_STEP_LISTEN = 0, /**< It hears everything on the bus. */
    MBS_STEP_SEND   = 1, /**< An answer is on its way out.    */

} mbs_step_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static mbs_err_t   mbs_judge(mbs_t *handle, uint32_t total);
static uint16_t    mbs_find(const mbs_t *handle, uint32_t total);
static bool        mbs_is_ours(const mbs_t *handle, uint8_t first);
static mbs_err_t   mbs_serve(mbs_t *handle, uint8_t first, uint16_t len);
static mbs_err_t   mbs_check(mbs_t *handle, uint8_t first, uint16_t len);
static mbs_err_t   mbs_write(mbs_t *handle, uint8_t first);
static uint16_t    mbs_value(const mbs_t *handle, uint8_t first, uint16_t i);
static mbs_err_t   mbs_answer(mbs_t *handle, uint8_t first, mbs_err_t result);
static mbs_err_t   mbs_send(mbs_t *handle, uint16_t len);
static mbs_err_t   mbs_listen(mbs_t *handle);
static mbs_err_t   mbs_receive(mbs_t *handle);
static bool        mbs_is_write(uint8_t function);
static mbs_table_t mbs_table(uint8_t function);
static uint16_t    mbs_count_max(uint8_t function);
static uint16_t    mbs_length(const mbs_t *handle, uint8_t first);
static void        mbs_drive(const mbs_t *handle, GPIO_PinState state);
static uint32_t    mbs_time(const mbs_t *handle, uint16_t len);
static uint8_t     mbs_byte(const mbs_t *handle, uint32_t at);
static uint16_t    mbs_word(const mbs_t *handle, uint32_t at);
static uint16_t    mbs_crc(const mbs_t *handle, uint8_t first, uint32_t len);

/*
 * ****************************************************************************************************
 * Public function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a slave on a UART, and the pin that lets its RS485 driver send, if it has one.
 *
 * @param[out] handle   Handle to set up.
 * @param[in]  huart    A UART for this alone, set up by CubeMX, with its global interrupt on. With
 *                      MBS_TRANSFER_DMA, a DMA for TX in Normal mode, and one for RX.
 * @param[in]  de_port  Port of the driver enable, an output that is high to send. NULL for none.
 * @param[in]  de_pin   Its pin.
 * @param[in]  slave    The address of this slave, 1 to 247.
 * @return MBS_ERR_NONE, MBS_ERR_INVALID for an address or a UART that does not fit, or MBS_ERR_UART.
 */
mbs_err_t mbs_init(mbs_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin,
                   uint8_t slave)
{
    mbs_err_t err = MBS_ERR_INVALID;
    uint32_t  gap;

    assert_param(handle != NULL);
    assert_param(huart != NULL);

    /* No UART marks the handle as not set up, and every call refuses it. No table has
       anything in it. */
    (void)memset(handle, 0, sizeof(*handle));
    handle->priv.de_port = de_port;
    handle->priv.de_pin  = de_pin;
    handle->priv.slave   = slave;
    handle->data.result  = MBS_ERR_BUSY;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if ((slave == MBS_BROADCAST) || (slave > MBS_SLAVE_MAX))
        {
            break;
        }

        /* The STM32 counts the parity as a bit of the word. So 8 bits of data are 8
           without a parity, and 9 with one. No baud rate: CubeMX's init comes later. */
        if ((huart->Init.BaudRate == 0U) ||
            (huart->Init.WordLength !=
             ((huart->Init.Parity == UART_PARITY_NONE) ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B)))
        {
            break;
        }

#if (MBS_TRANSFER == MBS_TRANSFER_DMA)
        /* A circular one would send the answer over and over. The one that receives may
           be either. */
        if ((huart->hdmatx == NULL) || (huart->hdmatx->Init.Mode != DMA_NORMAL) ||
            (huart->hdmarx == NULL))
        {
            break;
        }
#endif

        /* A tick may end right after it began, so the count of them is passed. */
        gap              = ((MBS_GAP_TENTHS * MBS_CHAR_BITS * 100U) / huart->Init.BaudRate) + 1U;
        handle->priv.gap = (uint16_t)((gap > MBS_GAP_MIN_MS) ? gap : MBS_GAP_MIN_MS);

#ifdef UART_FIFOMODE_ENABLE
        /* With the FIFO on, the HAL looks at the bytes only when enough of them are
           there, and the end of a request would stay in it. */
        (void)HAL_UARTEx_DisableFifoMode(huart);
#endif

        /* Whatever ran on the UART is over, and its receiver is free. */
        handle->priv.huart = huart;
        (void)HAL_UART_Abort(huart);
        mbs_drive(handle, GPIO_PIN_RESET);
        err = mbs_listen(handle);
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Keep the receiver going. Call it from HAL_UART_TxCpltCallback() and _RxCpltCallback().
 *
 * @param[in,out] handle  Handle from mbs_init().
 */
void mbs_irq(mbs_t *handle)
{
    assert_param(handle != NULL);

    if (handle->priv.huart == NULL)
    {
        /* The UART is somebody else's until mbs_init(). */
    }
    else if (handle->priv.step == (uint8_t)MBS_STEP_SEND)
    {
        /* The last bit is out. The master may ask again 3.5 characters from now. */
        mbs_drive(handle, GPIO_PIN_RESET);
        (void)mbs_listen(handle);
    }
    else
    {
        /* The frame buffer is full, and the next byte goes to its beginning. A circular
           DMA does that by itself. */
        handle->priv.rounds += MBS_FRAME_SIZE;

        if (handle->priv.huart->RxState != HAL_UART_STATE_BUSY_RX)
        {
            /* Refused, mbs_process() finds that nothing receives. */
            (void)mbs_receive(handle);
        }
    }
}

/*****************************************************************************************************/
/**
 * @brief Give the master coils, inputs or registers of yours, one uint16_t each.
 *
 * @param[in,out] handle   Handle from mbs_init().
 * @param[in]     table    Which kind. Each has one table, and a second call replaces the first.
 * @param[in]     address  The address of the first one, counted from 0.
 * @param[in]     values   Them. They stay yours, and have to stay where they are. A coil or an input
 *                         is 0, or anything else for 1.
 * @param[in]     count    How many.
 * @return MBS_ERR_NONE, or MBS_ERR_INVALID for a table that does not fit or without mbs_init().
 */
mbs_err_t mbs_map(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t *values,
                  uint16_t count)
{
    mbs_err_t err = MBS_ERR_INVALID;

    assert_param(handle != NULL);
    assert_param(values != NULL);

    if ((handle->priv.huart != NULL) && ((uint32_t)table < MBS_TABLES) && (count > 0U) &&
        (((uint32_t)address + count) <= MBS_ADDRESS_END))
    {
        handle->priv.ranges[table].values  = values;
        handle->priv.ranges[table].address = address;
        handle->priv.ranges[table].count   = count;
        err                                = MBS_ERR_NONE;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Answer the master, if it has asked. Never waits. Call it often, always from one thread.
 *
 * @param[in,out] handle  Handle from mbs_init().
 * @return MBS_ERR_BUSY when nothing is new. MBS_ERR_NONE when a request was carried out just now, or
 *         above 100 when it was refused, and handle->data tells of it. Or what went wrong.
 */
mbs_err_t mbs_process(mbs_t *handle)
{
    mbs_err_t err = MBS_ERR_BUSY;
    uint8_t   step;
    bool      receiving;
    uint32_t  total;
    uint32_t  elapsed;
    uint32_t  primask;

    assert_param(handle != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if (handle->priv.huart == NULL)
        {
            err = MBS_ERR_INVALID;
            break;
        }

        /* All at one moment. An interrupt in between could begin a new round of the
           frame, or take the time that then looks like silence. */
        primask = __get_PRIMASK();
        __disable_irq();

        step      = handle->priv.step;
        receiving = (handle->priv.huart->RxState == HAL_UART_STATE_BUSY_RX);
#if (MBS_TRANSFER == MBS_TRANSFER_DMA)
        total     = MBS_FRAME_SIZE - __HAL_DMA_GET_COUNTER(handle->priv.huart->hdmarx);
#else
        total     = MBS_FRAME_SIZE - handle->priv.huart->RxXferCount;
#endif
        total    += handle->priv.rounds;
        elapsed   = HAL_GetTick() - handle->priv.start;

        __set_PRIMASK(primask);

        if (step == (uint8_t)MBS_STEP_SEND)
        {
            /* mbs_irq() ends this step. */
            if (elapsed > (mbs_time(handle, handle->priv.send_len) + MBS_MARGIN_MS))
            {
                (void)HAL_UART_Abort(handle->priv.huart);
                mbs_drive(handle, GPIO_PIN_RESET);
                (void)mbs_listen(handle);
                err = MBS_ERR_UART;
            }
        }
        else if (!receiving)
        {
            /* The HAL gives up when a byte came before the last one was taken. */
            (void)mbs_listen(handle);
            err = MBS_ERR_UART;
        }
        else if (total != handle->priv.seen)
        {
            handle->priv.seen  = total;
            handle->priv.start = HAL_GetTick();
        }
        else if ((total != handle->priv.judged) && (elapsed > handle->priv.gap))
        {
            err = mbs_judge(handle, total);
        }
        else
        {
            /* Nothing new. */
        }
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Whether the master may write a value. Says yes until you write your own.
 *
 * Comes from inside mbs_process(), once for each coil or register of a request and before any of
 * them is written. Nothing is written when one is refused.
 *
 * @param[in] handle   The slave.
 * @param[in] table    MBS_COILS or MBS_HOLDING_REGS.
 * @param[in] address  Which one.
 * @param[in] value    What the master wants it to be. A coil is 0 or 1.
 * @return MBS_ERR_NONE to take it, or MBS_ERR_ADDRESS, _VALUE, _DEVICE or _OCCUPIED, which the master
 *         gets as an exception.
 */
__weak mbs_err_t mbs_write_cb(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t value)
{
    (void)handle;
    (void)table;
    (void)address;
    (void)value;

    return MBS_ERR_NONE;
}

/*****************************************************************************************************/
/**
 * @brief Make one 32 bit number of two registers.
 *
 * @param[in] regs   The two, in a table of yours.
 * @param[in] order  How the master writes them.
 * @return The number. Cast it to int32_t for a signed one.
 */
uint32_t mbs_to_u32(const uint16_t regs[2], mbs_order_t order)
{
    uint32_t swap = ((uint32_t)order & MBS_ORDER_WORDS);
    uint32_t value;

    assert_param(regs != NULL);

    value = ((uint32_t)regs[swap] << 16U) | regs[1U - swap];

    if (((uint32_t)order & MBS_ORDER_BYTES) != 0U)
    {
        value = ((value & 0x00FF00FFU) << 8U) | ((value >> 8U) & 0x00FF00FFU);
    }

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Make a float of two registers.
 *
 * @param[in] regs   The two, in a table of yours.
 * @param[in] order  How the master writes them.
 * @return The number.
 */
float mbs_to_float(const uint16_t regs[2], mbs_order_t order)
{
    uint32_t bits = mbs_to_u32(regs, order);
    float    value;

    (void)memcpy(&value, &bits, sizeof(value));

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Put a 32 bit number in two registers.
 *
 * @param[out] regs   The two, in a table of yours.
 * @param[in]  value  The number.
 * @param[in]  order  How the master reads them.
 */
void mbs_from_u32(uint16_t regs[2], uint32_t value, mbs_order_t order)
{
    uint32_t swap = ((uint32_t)order & MBS_ORDER_WORDS);

    assert_param(regs != NULL);

    if (((uint32_t)order & MBS_ORDER_BYTES) != 0U)
    {
        value = ((value & 0x00FF00FFU) << 8U) | ((value >> 8U) & 0x00FF00FFU);
    }

    regs[swap]      = (uint16_t)(value >> 16U);
    regs[1U - swap] = (uint16_t)value;
}

/*****************************************************************************************************/
/**
 * @brief Put a float in two registers.
 *
 * @param[out] regs   The two, in a table of yours.
 * @param[in]  value  The number.
 * @param[in]  order  How the master reads them.
 */
void mbs_from_float(uint16_t regs[2], float value, mbs_order_t order)
{
    uint32_t bits;

    (void)memcpy(&bits, &value, sizeof(bits));
    mbs_from_u32(regs, bits, order);
}

/*
 * ****************************************************************************************************
 * Private function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief See if what came before a silence is a request to this slave, and serve it.
 *
 * @param[in,out] handle  Handle that listens.
 * @param[in]     total   Bytes there are.
 * @return What came of it, MBS_ERR_CRC for a request with a bit wrong, or MBS_ERR_BUSY for others.
 */
static mbs_err_t mbs_judge(mbs_t *handle, uint32_t total)
{
    mbs_err_t err   = MBS_ERR_BUSY;
    uint32_t  since = total - handle->priv.judged;
    uint8_t   first = (uint8_t)handle->priv.judged;
    uint16_t  len;

    handle->priv.judged = total;

    /* Mostly it is one frame, and what is in it is not searched. */
    if ((since >= MBS_FRAME_MIN) && (since <= MBS_FRAME_SIZE) && (mbs_crc(handle, first, since) == 0U))
    {
        if (mbs_is_ours(handle, first))
        {
            err = mbs_serve(handle, first, (uint16_t)since);
        }
    }
    else
    {
        /* Several of them, when this is called too seldom to see each silence. Or the
           rest of one, when the master paused in the middle of it. The master waits
           after a request to this slave, so nothing comes behind that. */
        len = mbs_find(handle, total);

        if (len != 0U)
        {
            err = mbs_serve(handle, (uint8_t)(total - len), len);
        }
        else if ((since <= MBS_FRAME_SIZE) && (mbs_byte(handle, first) == handle->priv.slave))
        {
            err = MBS_ERR_CRC;
        }
        else
        {
            /* For another one, or noise. */
        }
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Find a request to this slave at the end of what came in.
 *
 * @param[in] handle  Handle that listens.
 * @param[in] total   Bytes there are.
 * @return Its length, or 0.
 */
static uint16_t mbs_find(const mbs_t *handle, uint32_t total)
{
    uint16_t found = 0U;
    uint32_t have  = (total < MBS_FRAME_SIZE) ? total : MBS_FRAME_SIZE;
    uint8_t  first;

    /* The longest one. A shorter one inside it is only what it has to write. */
    for (uint16_t len = MBS_REQUEST_SIZE; len <= have; len++)
    {
        first = (uint8_t)(total - len);

        if (mbs_is_ours(handle, first) && (mbs_length(handle, first) == len) &&
            (mbs_crc(handle, first, len) == 0U))
        {
            found = len;
        }
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Whether a frame is to this slave.
 *
 * @param[in] handle  Handle that listens.
 * @param[in] first   Where the frame begins.
 * @return true when it is.
 */
static bool mbs_is_ours(const mbs_t *handle, uint8_t first)
{
    uint8_t slave    = mbs_byte(handle, first);
    uint8_t function = mbs_byte(handle, first + MBS_AT_FUNCTION);

    /* An exception never comes from a master. And there is nothing to read from every
       slave at once. */
    return ((slave == handle->priv.slave) && (function < MBS_EXCEPTION)) ||
           ((slave == MBS_BROADCAST) && mbs_is_write(function));
}

/*****************************************************************************************************/
/**
 * @brief Carry a request out, and answer it.
 *
 * @param[in,out] handle  Handle that listens.
 * @param[in]     first   Where the request begins.
 * @param[in]     len     Bytes of it, with its CRC.
 * @return MBS_ERR_NONE, the error the master got as an exception, or MBS_ERR_UART.
 */
static mbs_err_t mbs_serve(mbs_t *handle, uint8_t first, uint16_t len)
{
    mbs_err_t err;
    mbs_err_t sent;

    /* The bus is silent, but noise could still write over the request. */
    (void)HAL_UART_AbortReceive(handle->priv.huart);

    err = mbs_check(handle, first, len);

    if ((err == MBS_ERR_NONE) && mbs_is_write((uint8_t)handle->data.function))
    {
        err = mbs_write(handle, first);
    }

    handle->data.result = err;

    if (mbs_byte(handle, first) == MBS_BROADCAST)
    {
        /* With every slave answering, nobody could read any of them. */
        sent = mbs_listen(handle);
    }
    else
    {
        sent = mbs_answer(handle, first, err);
    }

    return (sent == MBS_ERR_NONE) ? err : sent;
}

/*****************************************************************************************************/
/**
 * @brief Check a request, in the order the standard has.
 *
 * @param[in,out] handle  Handle that gets the function, the address and the count into its data.
 * @param[in]     first   Where the request begins.
 * @param[in]     len     Bytes of it, with its CRC.
 * @return MBS_ERR_NONE, MBS_ERR_FUNCTION, MBS_ERR_VALUE or MBS_ERR_ADDRESS.
 */
static mbs_err_t mbs_check(mbs_t *handle, uint8_t first, uint16_t len)
{
    mbs_err_t         err      = MBS_ERR_NONE;
    uint8_t           function = mbs_byte(handle, first + MBS_AT_FUNCTION);
    uint16_t          max      = mbs_count_max(function);
    const mbs_range_t *range   = &handle->priv.ranges[mbs_table(function)];
    uint16_t          address  = 0U;
    uint16_t          count    = 0U;
    uint16_t          word;

    if ((max == 0U) || (range->count == 0U))
    {
        err = MBS_ERR_FUNCTION;
    }
    else if (len != mbs_length(handle, first))
    {
        err = MBS_ERR_VALUE;
    }
    else
    {
        address = mbs_word(handle, first + MBS_AT_ADDRESS);
        word    = mbs_word(handle, first + MBS_AT_WORD);
        count   = (max == 1U) ? 1U : word;

        if ((count == 0U) || (count > max) ||
            ((function == (uint8_t)MBS_WRITE_COIL) && (word != 0U) && (word != MBS_COIL_ON)) ||
            ((function == (uint8_t)MBS_WRITE_COILS) &&
             (mbs_byte(handle, first + MBS_AT_BYTES) != ((count + 7U) / 8U))) ||
            ((function == (uint8_t)MBS_WRITE_REGS) &&
             (mbs_byte(handle, first + MBS_AT_BYTES) != (2U * count))))
        {
            err = MBS_ERR_VALUE;
        }
        else if ((address < range->address) ||
                 (((uint32_t)address - range->address + count) > range->count))
        {
            err = MBS_ERR_ADDRESS;
        }
        else
        {
            /* It can be done. */
        }
    }

    handle->data.function = (mbs_function_t)function;
    handle->data.address  = address;
    handle->data.count    = count;

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Write what a good request has, when the application takes all of it.
 *
 * @param[in,out] handle  Handle with the request in its data.
 * @param[in]     first   Where the request begins.
 * @return MBS_ERR_NONE, or why the application refused it.
 */
static mbs_err_t mbs_write(mbs_t *handle, uint8_t first)
{
    mbs_err_t         err    = MBS_ERR_NONE;
    mbs_table_t       table  = mbs_table((uint8_t)handle->data.function);
    const mbs_range_t *range = &handle->priv.ranges[table];
    uint16_t          count  = handle->data.count;
    uint16_t          *values;

    for (uint16_t i = 0U; (i < count) && (err == MBS_ERR_NONE); i++)
    {
        err = mbs_write_cb(handle, table, (uint16_t)(handle->data.address + i),
                           mbs_value(handle, first, i));
    }

    if (err == MBS_ERR_NONE)
    {
        values = &range->values[handle->data.address - range->address];

        for (uint16_t i = 0U; i < count; i++)
        {
            values[i] = mbs_value(handle, first, i);
        }
    }
    else if ((err < MBS_ERR_FUNCTION) || (err > MBS_ERR_OCCUPIED))
    {
        /* Not one a master knows. */
        err = MBS_ERR_DEVICE;
    }
    else
    {
        /* The master gets it as it is. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief One of the values a write brings.
 *
 * @param[in] handle  Handle with the request in its data.
 * @param[in] first   Where the request begins.
 * @param[in] i       Which one.
 * @return The value. A coil is 0 or 1.
 */
static uint16_t mbs_value(const mbs_t *handle, uint8_t first, uint16_t i)
{
    uint16_t value;

    switch (handle->data.function)
    {
        case MBS_WRITE_COIL:
            value = (mbs_word(handle, first + MBS_AT_WORD) != 0U) ? 1U : 0U;
            break;

        case MBS_WRITE_REG:
            value = mbs_word(handle, first + MBS_AT_WORD);
            break;

        case MBS_WRITE_COILS:
            /* Eight in a byte, the first one in its lowest bit. */
            value = (mbs_byte(handle, first + MBS_AT_DATA + (i / 8U)) >> (i % 8U)) & 1U;
            break;

        default:
            value = mbs_word(handle, first + MBS_AT_DATA + (2U * (uint32_t)i));
            break;
    }

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Answer a request.
 *
 * @param[in,out] handle  Handle with the request in its data.
 * @param[in]     first   Where the request begins.
 * @param[in]     result  What came of it.
 * @return MBS_ERR_NONE, or MBS_ERR_UART when the UART does not take the answer.
 */
static mbs_err_t mbs_answer(mbs_t *handle, uint8_t first, mbs_err_t result)
{
    uint8_t        *frame   = handle->priv.frame;
    uint8_t        *data    = &frame[MBS_AT_ANSWER];
    uint8_t        function = mbs_byte(handle, first + MBS_AT_FUNCTION);
    uint16_t       count    = handle->data.count;
    uint16_t       len      = MBS_AT_BYTES;
    uint8_t        head[MBS_AT_BYTES];
    const uint16_t *values;

    /* What a write is answered with. By way of head, because the answer goes where the
       request is, and that begins anywhere. */
    for (uint8_t i = 0U; i < sizeof(head); i++)
    {
        head[i] = mbs_byte(handle, (uint32_t)first + i);
    }

    (void)memcpy(frame, head, sizeof(head));

    if (result != MBS_ERR_NONE)
    {
        frame[1] = function | MBS_EXCEPTION;
        frame[2] = (uint8_t)((uint32_t)result - MBS_EXCEPTION_BASE);
        len      = MBS_AT_ANSWER;
    }
    else if (!mbs_is_write(function))
    {
        values = handle->priv.ranges[mbs_table(function)].values;
        values = &values[handle->data.address - handle->priv.ranges[mbs_table(function)].address];

        if (function <= (uint8_t)MBS_READ_INPUTS)
        {
            frame[2] = (uint8_t)((count + 7U) / 8U);
            (void)memset(data, 0, frame[2]);

            for (uint16_t i = 0U; i < count; i++)
            {
                if (values[i] != 0U)
                {
                    data[i / 8U] |= (uint8_t)(1U << (i % 8U));
                }
            }
        }
        else
        {
            frame[2] = (uint8_t)(2U * count);

            for (uint16_t i = 0U; i < count; i++)
            {
                data[2U * i]        = (uint8_t)(values[i] >> 8U);
                data[(2U * i) + 1U] = (uint8_t)values[i];
            }
        }

        len = MBS_AT_ANSWER + frame[2];
    }
    else
    {
        /* A write comes back as it went. */
    }

    return mbs_send(handle, len);
}

/*****************************************************************************************************/
/**
 * @brief Send the answer in the frame.
 *
 * @param[in,out] handle  Handle that does not receive.
 * @param[in]     len     Bytes of the answer without its CRC.
 * @return MBS_ERR_NONE, or MBS_ERR_UART when the UART does not take it.
 */
static mbs_err_t mbs_send(mbs_t *handle, uint16_t len)
{
    mbs_err_t         err = MBS_ERR_NONE;
    HAL_StatusTypeDef status;
    uint16_t          crc = mbs_crc(handle, 0U, len);

    /* The CRC is the one thing that goes out low byte first. */
    handle->priv.frame[len]      = (uint8_t)crc;
    handle->priv.frame[len + 1U] = (uint8_t)(crc >> 8U);
    handle->priv.send_len        = len + MBS_CRC_SIZE;

    /* The step first: the interrupt that ends it may come before this returns. */
    handle->priv.start = HAL_GetTick();
    handle->priv.step  = (uint8_t)MBS_STEP_SEND;
    mbs_drive(handle, GPIO_PIN_SET);

#if (MBS_TRANSFER == MBS_TRANSFER_DMA)
    status = HAL_UART_Transmit_DMA(handle->priv.huart, handle->priv.frame, handle->priv.send_len);
#else
    status = HAL_UART_Transmit_IT(handle->priv.huart, handle->priv.frame, handle->priv.send_len);
#endif

    if (status != HAL_OK)
    {
        mbs_drive(handle, GPIO_PIN_RESET);
        (void)mbs_listen(handle);
        err = MBS_ERR_UART;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Listen to the bus from now on.
 *
 * @param[in,out] handle  Handle that neither sends nor receives.
 * @return MBS_ERR_NONE, or MBS_ERR_UART when the UART refuses.
 */
static mbs_err_t mbs_listen(mbs_t *handle)
{
    handle->priv.rounds = 0U;
    handle->priv.seen   = 0U;
    handle->priv.judged = 0U;
    handle->priv.step   = (uint8_t)MBS_STEP_LISTEN;

    /* What the receiver heard of the answer, when it stays on meanwhile. */
    __HAL_UART_CLEAR_OREFLAG(handle->priv.huart);

    /* The HAL's own flush would do on every family, but it empties the transmitter
       too, and does not compile for an STM32F030 or F070, which cannot. */
#ifdef UART_RXDATA_FLUSH_REQUEST
    __HAL_UART_SEND_REQ(handle->priv.huart, UART_RXDATA_FLUSH_REQUEST);
#else
    __HAL_UART_FLUSH_DRREGISTER(handle->priv.huart);
#endif

    return mbs_receive(handle);
}

/*****************************************************************************************************/
/**
 * @brief Receive into the frame, from its beginning.
 *
 * @param[in,out] handle  Handle that does not receive.
 * @return MBS_ERR_NONE, or MBS_ERR_UART when the UART refuses.
 */
static mbs_err_t mbs_receive(mbs_t *handle)
{
    HAL_StatusTypeDef status;

#if (MBS_TRANSFER == MBS_TRANSFER_DMA)
    status = HAL_UART_Receive_DMA(handle->priv.huart, handle->priv.frame, MBS_FRAME_SIZE);

    /* With these on, the HAL ends a reception by DMA at the first byte with some noise
       on it, right or wrong. The CRC is the better judge. */
    __HAL_UART_DISABLE_IT(handle->priv.huart, UART_IT_PE);
    __HAL_UART_DISABLE_IT(handle->priv.huart, UART_IT_ERR);
#else
    status = HAL_UART_Receive_IT(handle->priv.huart, handle->priv.frame, MBS_FRAME_SIZE);
#endif

    return (status == HAL_OK) ? MBS_ERR_NONE : MBS_ERR_UART;
}

/*****************************************************************************************************/
/**
 * @brief Whether a function writes.
 *
 * @param[in] function  The function.
 * @return true for one of the four that do.
 */
static bool mbs_is_write(uint8_t function)
{
    return (function >= (uint8_t)MBS_WRITE_COIL) && (mbs_count_max(function) != 0U);
}

/*****************************************************************************************************/
/**
 * @brief The table a function is about.
 *
 * @param[in] function  The function.
 * @return The table. For a function that is none of ours, any of them.
 */
static mbs_table_t mbs_table(uint8_t function)
{
    mbs_table_t table;

    switch ((mbs_function_t)function)
    {
        case MBS_READ_INPUTS:
            table = MBS_INPUTS;
            break;

        case MBS_READ_HOLDING_REGS:
        case MBS_WRITE_REG:
        case MBS_WRITE_REGS:
            table = MBS_HOLDING_REGS;
            break;

        case MBS_READ_INPUT_REGS:
            table = MBS_INPUT_REGS;
            break;

        default:
            table = MBS_COILS;
            break;
    }

    return table;
}

/*****************************************************************************************************/
/**
 * @brief How many a function can move at once.
 *
 * @param[in] function  The function.
 * @return The number the standard gives, or 0 for a function that is none of ours.
 */
static uint16_t mbs_count_max(uint8_t function)
{
    uint16_t max;

    switch ((mbs_function_t)function)
    {
        case MBS_READ_COILS:
        case MBS_READ_INPUTS:
            max = 2000U;
            break;

        case MBS_READ_HOLDING_REGS:
        case MBS_READ_INPUT_REGS:
            max = 125U;
            break;

        case MBS_WRITE_COIL:
        case MBS_WRITE_REG:
            max = 1U;
            break;

        case MBS_WRITE_COILS:
            max = 1968U;
            break;

        case MBS_WRITE_REGS:
            max = 123U;
            break;

        default:
            max = 0U;
            break;
    }

    return max;
}

/*****************************************************************************************************/
/**
 * @brief How long a request has to be, by its function and its count of bytes.
 *
 * @param[in] handle  Handle with the request in its frame.
 * @param[in] first   Where it begins.
 * @return Bytes with the CRC, or 0 for a function that is none of ours.
 */
static uint16_t mbs_length(const mbs_t *handle, uint8_t first)
{
    uint8_t  function = mbs_byte(handle, first + MBS_AT_FUNCTION);
    uint16_t max      = mbs_count_max(function);
    uint16_t len      = MBS_REQUEST_SIZE;

    if (max == 0U)
    {
        len = 0U;
    }
    else if (function >= (uint8_t)MBS_WRITE_COILS)
    {
        len = MBS_AT_DATA + mbs_byte(handle, first + MBS_AT_BYTES) + MBS_CRC_SIZE;
    }
    else
    {
        /* All the others are as long. */
    }

    return len;
}

/*****************************************************************************************************/
/**
 * @brief Turn the RS485 driver on or off, if there is a pin for it.
 *
 * @param[in] handle  Handle with its pin.
 * @param[in] state   GPIO_PIN_SET to send.
 */
static void mbs_drive(const mbs_t *handle, GPIO_PinState state)
{
    if (handle->priv.de_port != NULL)
    {
        HAL_GPIO_WritePin(handle->priv.de_port, handle->priv.de_pin, state);
    }
}

/*****************************************************************************************************/
/**
 * @brief How long bytes take on the wire.
 *
 * @param[in] handle  Handle with its UART.
 * @param[in] len     How many.
 * @return Milliseconds, rounded up.
 */
static uint32_t mbs_time(const mbs_t *handle, uint16_t len)
{
    return (((uint32_t)len * MBS_CHAR_BITS * 1000U) / handle->priv.huart->Init.BaudRate) + 1U;
}

/*****************************************************************************************************/
/**
 * @brief A byte that came in.
 *
 * @param[in] handle  Handle with it in its frame.
 * @param[in] at      Which one, counted on past the end of the frame, where it begins again.
 * @return The byte.
 */
static uint8_t mbs_byte(const mbs_t *handle, uint32_t at)
{
    return handle->priv.frame[at % MBS_FRAME_SIZE];
}

/*****************************************************************************************************/
/**
 * @brief Two bytes that came in, as one value.
 *
 * @param[in] handle  Handle with them in its frame.
 * @param[in] at      The first one, as in mbs_byte().
 * @return The value.
 */
static uint16_t mbs_word(const mbs_t *handle, uint32_t at)
{
    return (uint16_t)(((uint16_t)mbs_byte(handle, at) << 8U) | mbs_byte(handle, at + 1U));
}

/*****************************************************************************************************/
/**
 * @brief CRC-16 of Modbus.
 *
 * @param[in] handle  Handle with the bytes in its frame.
 * @param[in] first   The first one.
 * @param[in] len     How many.
 * @return The CRC. 0 over a frame with its own CRC at the end.
 */
static uint16_t mbs_crc(const mbs_t *handle, uint8_t first, uint32_t len)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t i = 0U; i < len; i++)
    {
        crc ^= mbs_byte(handle, first + i);

        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 1U) != 0U) ? (uint16_t)((crc >> 1U) ^ 0xA001U) : (uint16_t)(crc >> 1U);
        }
    }

    return crc;
}
