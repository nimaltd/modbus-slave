/**
 * @file        test_mbs.c
 * @brief       Host unit tests for mbs, over a UART and a bus the tests make up.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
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

#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "mbs.h"
#include "unity.h"

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

#define DE_PIN              0x0040U

/* The slave under test. */
#define OURS                17U

/* The transfer this build has. The HAL calls of the other one are not there, so a
   use of them does not link. */
#if (MBS_TRANSFER == MBS_TRANSFER_DMA)
#define USES_DMA            true
#define HAL_TRANSMIT        HAL_UART_Transmit_DMA
#define HAL_RECEIVE         HAL_UART_Receive_DMA
#else
#define USES_DMA            false
#define HAL_TRANSMIT        HAL_UART_Transmit_IT
#define HAL_RECEIVE         HAL_UART_Receive_IT
#endif

/* The tables: where each begins, and how many it has. The rest of each array is there
   to see that nothing else is written. */
#define COILS_AT            100U
#define INPUTS_AT           10000U
#define HOLDING_AT          40000U
#define INPUT_REGS_AT       0U
#define BITS                2100U
#define REGS                200U
#define ROOM                2200U
#define MARGIN              50U

/*
 * ****************************************************************************************************
 * Global variables
 * ****************************************************************************************************
*/

static mbs_t              slave;
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef  dma_tx;
static DMA_HandleTypeDef  dma_rx;
static GPIO_TypeDef       port;
static bool               has_de;

/* The clock, in microseconds, and the tick it began with. */
static uint64_t now;
static uint32_t tick_base;
static uint32_t primask;
static bool     in_isr;

/* What the others put on the bus: each byte, and when its stop bit is over. */
static uint8_t  wire[70000];
static uint64_t wire_end[70000];
static uint32_t wire_size;
static uint32_t wire_done;
static uint32_t noisy;              /* The byte with noise on it. */
static uint64_t bus_quiet;          /* When the last byte on the bus was over. */

/* The sender. */
static const uint8_t     *tx_data;
static uint16_t          tx_size;
static uint16_t          tx_done;
static uint64_t          tx_start;
static bool              tx_over;   /* Its interrupt is due. */
static uint8_t           sent[300];
static uint32_t          answers;
static HAL_StatusTypeDef tx_answer;
static bool              tc_lost;
static bool              echo;

/* The receiver. */
static uint8_t  *rx_data;
static uint16_t rx_size;
static uint16_t rx_done;
static bool     rx_dma;             /* The DMA takes the bytes.                        */
static bool     rx_over;            /* Its interrupt is due.                           */
static bool     rx_error;           /* The one for a byte that is wrong is.            */
static bool     parity_it;          /* The UART's interrupts for bytes that are wrong. */
static bool     error_it;
static uint8_t  dr;
static bool     dr_full;
static bool     overrun;
static bool     fifo;
static uint32_t aborts;
static uint32_t refused;            /* How many times HAL_RECEIVE says no from now on. */

/* What was wrong on the bus. */
static uint32_t too_close;
static uint32_t collisions;
static uint64_t longest_wait;

/* The application. */
static uint16_t coils[ROOM];
static uint16_t inputs[ROOM];
static uint16_t holding[ROOM];
static uint16_t input_regs[ROOM];
static uint32_t asked;              /* Calls of mbs_write_cb().                 */
static uint32_t refuse_at;          /* The one that gets refuse_with, from 1 on. */
static mbs_err_t refuse_with;
static struct
{
    mbs_table_t table;
    uint16_t    address;
    uint16_t    value;
} asks[2000];

/* What mbs_process() has said other than MBS_ERR_BUSY. */
static mbs_err_t said;
static uint32_t  says;
static uint32_t  every;             /* Microseconds between two calls. */

static jmp_buf  assert_jump;
static bool     assert_expected;
static uint32_t seed;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static void hardware(void);
static void interrupts(void);

/*
 * ****************************************************************************************************
 * The CPU
 * ****************************************************************************************************
*/

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;

    if (!assert_expected)
    {
        TEST_FAIL_MESSAGE("assert_param failed");
    }

    longjmp(assert_jump, 1);
}

/* Time goes on, and the interrupts come when they are let. */
static void spend(uint64_t us)
{
    uint64_t until = now + us;

    while (now < until)
    {
        now++;
        hardware();

        if ((primask == 0U) && !in_isr)
        {
            in_isr = true;
            interrupts();
            in_isr = false;
        }
    }
}

uint32_t HAL_GetTick(void)
{
    uint32_t tick;

    /* An interrupt may come on either side of a look at the clock. */
    spend(1U);
    tick = tick_base + (uint32_t)(now / 1000U);
    spend(1U);

    return tick;
}

uint32_t __get_PRIMASK(void)
{
    return primask;
}

void __set_PRIMASK(uint32_t priMask)
{
    primask = priMask;
    spend(1U);
}

void __disable_irq(void)
{
    primask = 1U;
}

/*
 * ****************************************************************************************************
 * The bus and the UART
 * ****************************************************************************************************
*/

/* One character with what surrounds it, in microseconds. */
static uint32_t char_us(void)
{
    uint32_t bits = (uart.Init.Parity == UART_PARITY_NONE) ? 10U : 11U;

    return ((bits * 1000000U) + uart.Init.BaudRate - 1U) / uart.Init.BaudRate;
}

/* The CRC of Modbus the long way: from the highest bit on, mirrored in and out. */
static uint16_t crc_of(const uint8_t *data, size_t size)
{
    uint32_t crc    = 0xFFFFU;
    uint16_t mirror = 0U;

    for (size_t i = 0U; i < (8U * size); i++)
    {
        uint32_t bit = (data[i / 8U] >> (i % 8U)) & 1U;

        crc = (crc << 1U) ^ (((((crc >> 15U) & 1U) ^ bit) != 0U) ? 0x8005U : 0U);
    }

    for (uint32_t i = 0U; i < 16U; i++)
    {
        mirror = (uint16_t)((mirror << 1U) | ((crc >> i) & 1U));
    }

    return mirror;
}

/* A byte is in, from the bus or from the slave itself. */
static void arrive(uint8_t byte, bool noise)
{
    if (rx_dma)
    {
        rx_data[rx_done] = byte;
        rx_done++;
        dma_rx.Counter--;
        rx_error = rx_error || (noise && (error_it || parity_it));

        if (dma_rx.Counter == 0U)
        {
            rx_over = true;
            rx_dma  = (dma_rx.Init.Mode == DMA_CIRCULAR);

            if (rx_dma)
            {
                rx_done        = 0U;
                dma_rx.Counter = rx_size;
            }
        }
    }
    else if (dr_full)
    {
        overrun = true;
    }
    else
    {
        dr      = byte;
        dr_full = true;
    }
}

/* What happens on the wires and in the DMA, whatever the CPU does. */
static void hardware(void)
{
    if ((tx_data != NULL) && (tx_done < tx_size) &&
        (now >= (tx_start + ((tx_done + 1ULL) * char_us()))))
    {
        sent[tx_done] = tx_data[tx_done];
        tx_done++;
        bus_quiet   = now;
        collisions += (has_de && ((port.ODR & DE_PIN) == 0U)) ? 1U : 0U;

        if (echo)
        {
            arrive(sent[tx_done - 1U], false);
        }

        tx_over = (tx_done == tx_size);
    }

    if ((wire_done < wire_size) && (now >= wire_end[wire_done]))
    {
        collisions += (has_de && ((port.ODR & DE_PIN) != 0U)) ? 1U : 0U;
        bus_quiet   = now;
        wire_done++;
        arrive(wire[wire_done - 1U], (wire_done - 1U) == noisy);
    }
}

/* What the HAL does in the interrupts that are due. */
static void interrupts(void)
{
    if (!USES_DMA && (uart.RxState == HAL_UART_STATE_BUSY_RX) && (dr_full || overrun))
    {
        bool lost = overrun;

        overrun = false;

        if (dr_full)
        {
            dr_full          = false;
            rx_data[rx_done] = dr;
            rx_done++;
            uart.RxXferCount--;

            if (uart.RxXferCount == 0U)
            {
                uart.RxState = HAL_UART_STATE_READY;
                mbs_irq(&slave);
            }
        }

        /* The HAL's own way with a byte that was lost: over. */
        if (lost)
        {
            uart.RxState = HAL_UART_STATE_READY;
        }
    }

    if (rx_over)
    {
        rx_over = false;

        if (!rx_dma)
        {
            uart.RxState = HAL_UART_STATE_READY;
        }

        mbs_irq(&slave);
    }

    if (rx_error)
    {
        rx_error     = false;
        rx_dma       = false;
        uart.RxState = HAL_UART_STATE_READY;
    }

    if (tx_over)
    {
        tx_over = false;

        if (!tc_lost)
        {
            tx_data = NULL;
            mbs_irq(&slave);
        }
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    TEST_ASSERT_TRUE(has_de);
    TEST_ASSERT_EQUAL_PTR(&port, GPIOx);
    TEST_ASSERT_EQUAL_HEX16(DE_PIN, GPIO_Pin);
    port.ODR = (PinState == GPIO_PIN_SET) ? (port.ODR | GPIO_Pin) : (port.ODR & ~(uint32_t)GPIO_Pin);
}

HAL_StatusTypeDef HAL_TRANSMIT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    uint64_t wait = now - bus_quiet;

    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_TRUE(Size <= MBS_FRAME_SIZE);
    TEST_ASSERT_NULL(tx_data);

    /* With the receiver on, the slave would take its own answer for a request. */
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);

    if (tx_answer == HAL_OK)
    {
        too_close   += (((2U * wait) < (7U * char_us())) || (wait < 1750U)) ? 1U : 0U;
        longest_wait = (wait > longest_wait) ? wait : longest_wait;
        tx_data      = pData;
        tx_size      = Size;
        tx_done      = 0U;
        tx_start     = now;
        answers++;
    }

    return tx_answer;
}

HAL_StatusTypeDef HAL_RECEIVE(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    HAL_StatusTypeDef status = HAL_BUSY;

    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_EQUAL_PTR(slave.priv.frame, pData);
    TEST_ASSERT_EQUAL_UINT16(MBS_FRAME_SIZE, Size);

    if (refused > 0U)
    {
        refused--;
    }
    else if (uart.RxState == HAL_UART_STATE_READY)
    {
        status       = HAL_OK;
        rx_data      = pData;
        rx_size      = Size;
        rx_done      = 0U;
        uart.RxState = HAL_UART_STATE_BUSY_RX;
        parity_it    = (uart.Init.Parity != UART_PARITY_NONE);
        error_it     = true;

        /* With DMA the HAL leaves its own count as it was. */
        if (USES_DMA)
        {
            rx_dma         = true;
            dma_rx.Counter = Size;

            /* A byte left in the data register is the first one. */
            if (dr_full)
            {
                dr_full = false;
                arrive(dr, false);
            }
        }
        else
        {
            uart.RxXferCount = Size;
        }

        /* A byte that was lost ends a DMA before the library can turn that off. */
        if (USES_DMA && overrun && !in_isr)
        {
            rx_dma       = false;
            uart.RxState = HAL_UART_STATE_READY;
        }
    }
    else
    {
        /* It receives already. */
    }

    return status;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    uart.RxState = HAL_UART_STATE_READY;
    rx_dma       = false;
    rx_over      = false;
    rx_error     = false;
    dr_full      = false;
    overrun      = false;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
    aborts++;
    tx_data = NULL;
    tx_over = false;

    return HAL_UART_AbortReceive(huart);
}

HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    fifo = false;

    return HAL_OK;
}

void uart_clear_overrun(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    overrun = false;
}

void uart_flush(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    dr_full = false;
}

void uart_disable_it(UART_HandleTypeDef *huart, uint32_t it)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    parity_it = parity_it && (it != UART_IT_PE);
    error_it  = error_it && (it != UART_IT_ERR);
}

uint32_t dma_counter(const DMA_HandleTypeDef *hdma)
{
    uint32_t counter;

    TEST_ASSERT_EQUAL_PTR(&dma_rx, hdma);

    /* A byte may come in right before the look at it, or right after. */
    spend(1U);
    counter = hdma->Counter;
    spend(1U);

    return counter;
}

/*
 * ****************************************************************************************************
 * The application
 * ****************************************************************************************************
*/

mbs_err_t mbs_write_cb(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t value)
{
    TEST_ASSERT_EQUAL_PTR(&slave, handle);
    TEST_ASSERT_TRUE(asked < 2000U);
    asks[asked].table   = table;
    asks[asked].address = address;
    asks[asked].value   = value;
    asked++;

    return (asked == refuse_at) ? refuse_with : MBS_ERR_NONE;
}

/*
 * ****************************************************************************************************
 * Helpers
 * ****************************************************************************************************
*/

static uint32_t any(uint32_t below)
{
    seed = (seed * 1103515245U) + 12345U;

    return (seed >> 8U) % below;
}

static void settings(uint32_t baud, bool parity)
{
    uart.Init.BaudRate   = baud;
    uart.Init.Parity     = parity ? UART_PARITY_EVEN : UART_PARITY_NONE;
    uart.Init.WordLength = parity ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
}

/* A slave with something in all four tables. */
static void begin(uint32_t baud, bool parity)
{
    settings(baud, parity);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_init(&slave, &uart, has_de ? &port : NULL, DE_PIN, OURS));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_COILS, COILS_AT, &coils[MARGIN], BITS));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_INPUTS, INPUTS_AT, &inputs[MARGIN], BITS));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE,
                      mbs_map(&slave, MBS_HOLDING_REGS, HOLDING_AT, &holding[MARGIN], REGS));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE,
                      mbs_map(&slave, MBS_INPUT_REGS, INPUT_REGS_AT, &input_regs[MARGIN], REGS));
}

/* Bytes on the bus as they are, right behind what is on it already. */
static void put(const uint8_t *bytes, uint32_t size)
{
    uint64_t end = now;

    if ((wire_size > 0U) && (wire_end[wire_size - 1U] > now))
    {
        end = wire_end[wire_size - 1U];
    }

    TEST_ASSERT_TRUE((wire_size + size) <= sizeof(wire));

    for (uint32_t i = 0U; i < size; i++)
    {
        end                += char_us();
        wire[wire_size]     = bytes[i];
        wire_end[wire_size] = end;
        wire_size++;
    }
}

/* The loop of a program, that comes by every so many microseconds. */
static void run(uint64_t us)
{
    uint64_t until = now + us;

    while (now < until)
    {
        mbs_err_t err;

        spend(every);
        err = mbs_process(&slave);

        /* It never counts a byte that did not come. */
        TEST_ASSERT_TRUE(slave.priv.seen <= (slave.priv.rounds + rx_done));

        if (err != MBS_ERR_BUSY)
        {
            said = err;
            says++;
        }
    }
}

/* Until the bus is silent, and has been long enough for an answer to begin. */
static void settle(void)
{
    uint64_t gap = 6000U + (4U * char_us()) + (3U * every);

    do
    {
        run(gap);
    }
    while ((wire_done < wire_size) || (tx_data != NULL) || ((now - bus_quiet) < gap));
}

/* What mbs_process() says to a frame, and what comes back is in sent. */
static mbs_err_t hear(const uint8_t *bytes, uint32_t size)
{
    says    = 0U;
    said    = MBS_ERR_BUSY;
    answers = 0U;
    tx_done = 0U;
    put(bytes, size);
    settle();

    /* It says a thing once. */
    TEST_ASSERT_TRUE(says <= 1U);
    TEST_ASSERT_TRUE(answers <= 1U);
    TEST_ASSERT_EQUAL_UINT32(0U, port.ODR);

    return said;
}

/* The same for a frame that has no CRC yet. */
static uint32_t seal(uint8_t *bytes, uint32_t size)
{
    uint16_t crc = crc_of(bytes, size);

    bytes[size]      = (uint8_t)crc;
    bytes[size + 1U] = (uint8_t)(crc >> 8U);

    return size + 2U;
}

static mbs_err_t ask(uint8_t to, uint8_t function, uint16_t address, uint16_t word)
{
    uint8_t frame[8] = {to, function, (uint8_t)(address >> 8U), (uint8_t)address,
                        (uint8_t)(word >> 8U), (uint8_t)word, 0U, 0U};

    return hear(frame, seal(frame, 6U));
}

/* A write of several: what they are comes from data. */
static mbs_err_t ask_many(uint8_t to, uint8_t function, uint16_t address, uint16_t count,
                          const uint8_t *data, uint8_t bytes)
{
    uint8_t frame[300] = {to, function, (uint8_t)(address >> 8U), (uint8_t)address,
                          (uint8_t)(count >> 8U), (uint8_t)count, bytes};

    memcpy(&frame[7], data, bytes);

    return hear(frame, seal(frame, 7U + bytes));
}

/* An answer, byte for byte. */
static void expect_sent(const uint8_t *bytes, uint32_t size)
{
    TEST_ASSERT_EQUAL_UINT32(1U, answers);
    TEST_ASSERT_EQUAL_UINT16(size, tx_done);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(bytes, sent, size);
}

static void expect_exception(uint8_t function, uint8_t code)
{
    uint8_t frame[5] = {OURS, function | 0x80U, code, 0U, 0U};

    expect_sent(frame, seal(frame, 3U));
    TEST_ASSERT_EQUAL(100U + code, said);
    TEST_ASSERT_EQUAL(100U + code, slave.data.result);
    TEST_ASSERT_EQUAL(function, slave.data.function);
}

static void expect_data(uint8_t function, uint16_t address, uint16_t count)
{
    TEST_ASSERT_EQUAL(function, slave.data.function);
    TEST_ASSERT_EQUAL_UINT16(address, slave.data.address);
    TEST_ASSERT_EQUAL_UINT16(count, slave.data.count);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, slave.data.result);
}

/* That it still does its work. */
static void works(void)
{
    uint8_t frame[7] = {OURS, 4U, 2U, (uint8_t)(input_regs[MARGIN + 5U] >> 8U),
                        (uint8_t)input_regs[MARGIN + 5U], 0U, 0U};

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, 4U, INPUT_REGS_AT + 5U, 1U));
    expect_sent(frame, seal(frame, 5U));
    expect_data(4U, INPUT_REGS_AT + 5U, 1U);
}

void setUp(void)
{
    memset(&slave, 0, sizeof(slave));
    memset(&uart, 0, sizeof(uart));
    memset(&dma_tx, 0, sizeof(dma_tx));
    memset(&dma_rx, 0, sizeof(dma_rx));
    uart.RxState    = HAL_UART_STATE_READY;
    uart.hdmatx     = &dma_tx;
    uart.hdmarx     = &dma_rx;
    port.ODR        = 0U;
    has_de          = true;
    now             = 5000000U;
    tick_base       = 0U;
    primask         = 0U;
    in_isr          = false;
    wire_size       = 0U;
    wire_done       = 0U;
    noisy           = UINT32_MAX;
    bus_quiet       = 0U;
    tx_data         = NULL;
    tx_done         = 0U;
    tx_over         = false;
    answers         = 0U;
    tx_answer       = HAL_OK;
    tc_lost         = false;
    echo            = false;
    rx_dma          = false;
    rx_over         = false;
    rx_error        = false;
    dr_full         = false;
    overrun         = false;
    fifo            = true;
    aborts          = 0U;
    refused         = 0U;
    too_close       = 0U;
    collisions      = 0U;
    longest_wait    = 0U;
    asked           = 0U;
    refuse_at       = 0U;
    every           = 100U;
    assert_expected = false;
    seed            = 1U;

    for (uint32_t i = 0U; i < ROOM; i++)
    {
        coils[i]      = (uint16_t)any(2U);
        inputs[i]     = (uint16_t)(any(2U) * (1U + any(65535U)));
        holding[i]    = (uint16_t)any(65536U);
        input_regs[i] = (uint16_t)any(65536U);
    }
}

void tearDown(void)
{
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
    TEST_ASSERT_EQUAL_UINT32(0U, too_close);
    TEST_ASSERT_EQUAL_UINT32(0U, collisions);
}

/*
 * ****************************************************************************************************
 * Tests: setting up
 * ****************************************************************************************************
*/

/* Runs a call that must stop at an assert_param. */
#define STOPS(call)                                    \
    do                                                 \
    {                                                  \
        assert_expected = true;                        \
        if (setjmp(assert_jump) == 0)                  \
        {                                              \
            call;                                      \
            TEST_FAIL_MESSAGE("not stopped: " #call);  \
        }                                              \
        assert_expected = false;                       \
        primask         = 0U;                          \
    }                                                  \
    while (false)

static void test_null_pointers(void)
{
    STOPS((void)mbs_init(NULL, &uart, &port, DE_PIN, OURS));
    STOPS((void)mbs_init(&slave, NULL, &port, DE_PIN, OURS));
    begin(115200U, false);
    STOPS(mbs_irq(NULL));
    STOPS((void)mbs_map(NULL, MBS_COILS, 0U, coils, 1U));
    STOPS((void)mbs_map(&slave, MBS_COILS, 0U, NULL, 1U));
    STOPS((void)mbs_process(NULL));
    STOPS((void)mbs_to_u32(NULL, MBS_ORDER_ABCD));
    STOPS((void)mbs_to_float(NULL, MBS_ORDER_ABCD));
    STOPS(mbs_from_u32(NULL, 0U, MBS_ORDER_ABCD));
    STOPS(mbs_from_float(NULL, 0.0f, MBS_ORDER_ABCD));
}

static mbs_err_t init_with(uint32_t baud, uint32_t parity, uint32_t length, uint8_t address)
{
    uart.Init.BaudRate   = baud;
    uart.Init.Parity     = parity;
    uart.Init.WordLength = length;

    return mbs_init(&slave, &uart, &port, DE_PIN, address);
}

static void test_init_looks_at_the_uart_and_the_address(void)
{
    static const uint32_t parities[] = {UART_PARITY_NONE, UART_PARITY_EVEN, UART_PARITY_ODD};
    static const uint32_t lengths[]  = {UART_WORDLENGTH_7B, UART_WORDLENGTH_8B, UART_WORDLENGTH_9B};

    for (uint32_t p = 0U; p < 3U; p++)
    {
        for (uint32_t l = 0U; l < 3U; l++)
        {
            bool fits = (l == ((p == 0U) ? 1U : 2U));

            TEST_ASSERT_EQUAL(fits ? MBS_ERR_NONE : MBS_ERR_INVALID,
                              init_with(9600U, parities[p], lengths[l], 1U));
            TEST_ASSERT_EQUAL(fits ? MBS_ERR_BUSY : MBS_ERR_INVALID, mbs_process(&slave));
        }
    }

    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, init_with(0U, UART_PARITY_NONE, UART_WORDLENGTH_8B, 1U));

    for (uint32_t address = 0U; address < 256U; address++)
    {
        TEST_ASSERT_EQUAL(((address >= 1U) && (address <= 247U)) ? MBS_ERR_NONE : MBS_ERR_INVALID,
                          init_with(9600U, UART_PARITY_NONE, UART_WORDLENGTH_8B, (uint8_t)address));
    }
}

static void test_init_looks_at_the_dma(void)
{
    mbs_err_t without = USES_DMA ? MBS_ERR_INVALID : MBS_ERR_NONE;

    settings(9600U, false);

    uart.hdmatx = NULL;
    TEST_ASSERT_EQUAL(without, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
    uart.hdmatx = &dma_tx;

    uart.hdmarx = NULL;
    TEST_ASSERT_EQUAL(without, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
    uart.hdmarx = &dma_rx;

    dma_tx.Init.Mode = DMA_CIRCULAR;
    TEST_ASSERT_EQUAL(without, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
    dma_tx.Init.Mode = DMA_NORMAL;

    dma_rx.Init.Mode = DMA_CIRCULAR;
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
}

static void test_init_takes_the_uart(void)
{
    /* Something is going on already, and a byte is left from before. */
    port.ODR     = DE_PIN;
    uart.RxState = HAL_UART_STATE_BUSY_RX;
    rx_data      = sent;
    memset(&slave, 0xA5, sizeof(slave));
    settings(115200U, false);

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
    TEST_ASSERT_EQUAL_UINT32(1U, aborts);
    TEST_ASSERT_EQUAL_UINT32(0U, port.ODR);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_BUSY_RX, uart.RxState);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, slave.data.result);
    TEST_ASSERT_EQUAL_UINT16(0U, slave.data.count);
#ifdef UART_FIFOMODE_ENABLE
    TEST_ASSERT_FALSE(fifo);
#endif

    /* Nothing is in any table yet. */
    for (uint8_t function = 1U; function <= 16U; function++)
    {
        (void)ask(OURS, function, 0U, 1U);
        expect_exception(function, 1U);
    }

    /* A UART that does not receive. */
    refused = 1U;
    TEST_ASSERT_EQUAL(MBS_ERR_UART, mbs_init(&slave, &uart, &port, DE_PIN, OURS));
}

static void test_without_init(void)
{
    uart.RxState = HAL_UART_STATE_READY;
    mbs_irq(&slave);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    TEST_ASSERT_EQUAL_UINT32(0U, slave.priv.rounds);
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_process(&slave));
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_map(&slave, MBS_COILS, 0U, coils, 1U));

    /* One that fails takes back the one before it. */
    begin(115200U, false);
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_init(&slave, &uart, &port, DE_PIN, 0U));
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_process(&slave));
}

static void test_map_looks_at_the_table(void)
{
    begin(115200U, false);

    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_map(&slave, (mbs_table_t)4, 0U, coils, 1U));
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_map(&slave, MBS_COILS, 0U, coils, 0U));
    TEST_ASSERT_EQUAL(MBS_ERR_INVALID, mbs_map(&slave, MBS_COILS, 65535U, coils, 2U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_COILS, 1U, coils, 65535U));

    /* The last register there is. A second call replaces the first. */
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_HOLDING_REGS, 65535U, holding, 1U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, 6U, 65535U, 0x1234U));
    TEST_ASSERT_EQUAL_HEX16(0x1234U, holding[0]);
    (void)ask(OURS, 6U, HOLDING_AT, 1U);
    expect_exception(6U, 2U);
    (void)ask(OURS, 3U, 65535U, 2U);
    expect_exception(3U, 2U);
}

/*
 * ****************************************************************************************************
 * Tests: requests that are good
 * ****************************************************************************************************
*/

/* The examples that are all over the web, for slave 17. */
static void test_the_bytes_of_every_answer(void)
{
    static const uint8_t read_coils[]    = {0x11, 0x01, 0x00, 0x13, 0x00, 0x25, 0x0E, 0x84};
    static const uint8_t its_coils[]     = {0x11, 0x01, 0x05, 0xCD, 0x6B, 0xB2, 0x0E, 0x1B,
                                            0x45, 0xE6};
    static const uint8_t read_inputs[]   = {0x11, 0x02, 0x00, 0xC4, 0x00, 0x16, 0xBA, 0xA9};
    static const uint8_t its_inputs[]    = {0x11, 0x02, 0x03, 0xAC, 0xDB, 0x35, 0x20, 0x18};
    static const uint8_t read_holding[]  = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87};
    static const uint8_t its_holding[]   = {0x11, 0x03, 0x06, 0xAE, 0x41, 0x56, 0x52, 0x43, 0x40,
                                            0x49, 0xAD};
    static const uint8_t read_input[]    = {0x11, 0x04, 0x00, 0x08, 0x00, 0x01, 0xB2, 0x98};
    static const uint8_t its_input[]     = {0x11, 0x04, 0x02, 0x00, 0x0A, 0xF8, 0xF4};
    static const uint8_t write_coil[]    = {0x11, 0x05, 0x00, 0xAC, 0xFF, 0x00, 0x4E, 0x8B};
    static const uint8_t write_reg[]     = {0x11, 0x06, 0x00, 0x01, 0x00, 0x03, 0x9A, 0x9B};
    static const uint8_t write_coils[]   = {0x11, 0x0F, 0x00, 0x13, 0x00, 0x0A, 0x02, 0xCD, 0x01,
                                            0xBF, 0x0B};
    static const uint8_t coils_written[] = {0x11, 0x0F, 0x00, 0x13, 0x00, 0x0A, 0x26, 0x99};
    static const uint8_t write_regs[]    = {0x11, 0x10, 0x00, 0x01, 0x00, 0x02, 0x04, 0x00, 0x0A,
                                            0x01, 0x02, 0xC6, 0xF0};
    static const uint8_t regs_written[]  = {0x11, 0x10, 0x00, 0x01, 0x00, 0x02, 0x12, 0x98};
    static const uint8_t no_function[]   = {0x11, 0x2B, 0x0E, 0x01, 0x00};
    uint8_t              frame[8];

    begin(9600U, true);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_COILS, 0U, coils, 300U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_INPUTS, 0U, inputs, 300U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_HOLDING_REGS, 0U, holding, 300U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_INPUT_REGS, 0U, input_regs, 300U));

    for (uint32_t i = 0U; i < 40U; i++)
    {
        coils[0x13U + i]  = (its_coils[3U + (i / 8U)] >> (i % 8U)) & 1U;
        inputs[0xC4U + i] = (uint16_t)(((its_inputs[3U + ((i / 8U) % 3U)] >> (i % 8U)) & 1U) << 9U);
    }

    holding[0x6B]   = 0xAE41U;
    holding[0x6C]   = 0x5652U;
    holding[0x6D]   = 0x4340U;
    input_regs[8]   = 0x000AU;
    coils[0xAC]     = 0U;

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(read_coils, sizeof(read_coils)));
    expect_sent(its_coils, sizeof(its_coils));
    expect_data(1U, 0x13U, 0x25U);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(read_inputs, sizeof(read_inputs)));
    expect_sent(its_inputs, sizeof(its_inputs));
    expect_data(2U, 0xC4U, 0x16U);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(read_holding, sizeof(read_holding)));
    expect_sent(its_holding, sizeof(its_holding));
    expect_data(3U, 0x6BU, 3U);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(read_input, sizeof(read_input)));
    expect_sent(its_input, sizeof(its_input));
    expect_data(4U, 8U, 1U);

    TEST_ASSERT_EQUAL_UINT32(0U, asked);

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(write_coil, sizeof(write_coil)));
    expect_sent(write_coil, sizeof(write_coil));
    expect_data(5U, 0xACU, 1U);
    TEST_ASSERT_EQUAL_UINT16(1U, coils[0xAC]);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(write_reg, sizeof(write_reg)));
    expect_sent(write_reg, sizeof(write_reg));
    expect_data(6U, 1U, 1U);
    TEST_ASSERT_EQUAL_UINT16(3U, holding[1]);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(write_coils, sizeof(write_coils)));
    expect_sent(coils_written, sizeof(coils_written));
    expect_data(15U, 0x13U, 10U);

    for (uint32_t i = 0U; i < 10U; i++)
    {
        TEST_ASSERT_EQUAL_UINT16((0x01CDU >> i) & 1U, coils[0x13U + i]);
    }

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(write_regs, sizeof(write_regs)));
    expect_sent(regs_written, sizeof(regs_written));
    expect_data(16U, 1U, 2U);
    TEST_ASSERT_EQUAL_HEX16(0x000AU, holding[1]);
    TEST_ASSERT_EQUAL_HEX16(0x0102U, holding[2]);

    memcpy(frame, no_function, sizeof(no_function));
    TEST_ASSERT_EQUAL(MBS_ERR_FUNCTION, hear(frame, seal(frame, 5U)));
    expect_exception(0x2BU, 1U);
    TEST_ASSERT_EQUAL_UINT16(0U, slave.data.address);
    TEST_ASSERT_EQUAL_UINT16(0U, slave.data.count);
}

static void check_read(uint8_t function, uint16_t at, const uint16_t *values, uint32_t from,
                       uint32_t count)
{
    uint8_t frame[300] = {OURS, function};

    if (function <= 2U)
    {
        frame[2] = (uint8_t)((count + 7U) / 8U);

        for (uint32_t i = 0U; i < count; i++)
        {
            uint32_t bit = (values[MARGIN + from + i] != 0U) ? 1U : 0U;

            frame[3U + (i / 8U)] |= (uint8_t)(bit << (i % 8U));
        }
    }
    else
    {
        frame[2] = (uint8_t)(2U * count);

        for (uint32_t i = 0U; i < count; i++)
        {
            frame[3U + (2U * i)] = (uint8_t)(values[MARGIN + from + i] >> 8U);
            frame[4U + (2U * i)] = (uint8_t)values[MARGIN + from + i];
        }
    }

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, function, (uint16_t)(at + from), (uint16_t)count));
    expect_sent(frame, seal(frame, 3U + frame[2]));
    expect_data(function, (uint16_t)(at + from), (uint16_t)count);
}

static void test_reads_of_every_size(void)
{
    begin(460800U, false);

    for (uint32_t count = 1U; count <= 125U; count++)
    {
        check_read(3U, HOLDING_AT, holding, any(REGS - count + 1U), count);
        check_read(4U, INPUT_REGS_AT, input_regs, any(REGS - count + 1U), count);
    }

    for (uint32_t count = 1U; count <= 2000U; count += (count < 34U) ? 1U : 23U)
    {
        check_read(1U, COILS_AT, coils, any(BITS - count + 1U), count);
        check_read(2U, INPUTS_AT, inputs, any(BITS - count + 1U), count);
    }

    /* The most, from both ends. */
    check_read(1U, COILS_AT, coils, 0U, 2000U);
    check_read(2U, INPUTS_AT, inputs, BITS - 2000U, 2000U);
    check_read(3U, HOLDING_AT, holding, 0U, 125U);
    check_read(4U, INPUT_REGS_AT, input_regs, REGS - 125U, 125U);
    TEST_ASSERT_EQUAL_UINT32(0U, asked);
}

/* A write of several, and the whole table after it. */
static void check_write(uint8_t function, uint16_t at, uint16_t *values, uint32_t from, uint32_t count)
{
    static uint16_t expected[ROOM];
    uint8_t         data[250] = {0U};
    uint32_t        bytes     = (function == 15U) ? ((count + 7U) / 8U) : (2U * count);
    uint8_t         frame[8]  = {OURS, function, (uint8_t)((at + from) >> 8U), (uint8_t)(at + from),
                                 (uint8_t)(count >> 8U), (uint8_t)count, 0U, 0U};

    memcpy(expected, values, sizeof(expected));
    asked = 0U;

    /* Also bits behind the last coil, which mean nothing. */
    for (uint32_t i = 0U; i < bytes; i++)
    {
        data[i] = (uint8_t)any(256U);
    }

    for (uint32_t i = 0U; i < count; i++)
    {
        expected[MARGIN + from + i] =
            (function == 15U) ? ((data[i / 8U] >> (i % 8U)) & 1U)
                              : (uint16_t)((data[2U * i] << 8U) | data[(2U * i) + 1U]);
    }

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask_many(OURS, function, (uint16_t)(at + from), (uint16_t)count,
                                             data, (uint8_t)bytes));
    expect_sent(frame, seal(frame, 6U));
    expect_data(function, (uint16_t)(at + from), (uint16_t)count);
    TEST_ASSERT_EQUAL_HEX16_ARRAY(expected, values, ROOM);

    /* The application was asked about each of them. */
    TEST_ASSERT_EQUAL_UINT32(count, asked);

    for (uint32_t i = 0U; i < count; i++)
    {
        TEST_ASSERT_EQUAL((function == 15U) ? MBS_COILS : MBS_HOLDING_REGS, asks[i].table);
        TEST_ASSERT_EQUAL_UINT16(at + from + i, asks[i].address);
        TEST_ASSERT_EQUAL_HEX16(expected[MARGIN + from + i], asks[i].value);
    }
}

static void test_writes_of_every_size(void)
{
    begin(460800U, false);

    for (uint32_t count = 1U; count <= 123U; count++)
    {
        check_write(16U, HOLDING_AT, holding, any(REGS - count + 1U), count);
    }

    for (uint32_t count = 1U; count <= 1968U; count += (count < 34U) ? 1U : 23U)
    {
        check_write(15U, COILS_AT, coils, any(BITS - count + 1U), count);
    }

    check_write(15U, COILS_AT, coils, 0U, 1968U);
    check_write(15U, COILS_AT, coils, BITS - 1968U, 1968U);
    check_write(16U, HOLDING_AT, holding, 0U, 123U);
    check_write(16U, HOLDING_AT, holding, REGS - 123U, 123U);
}

static void test_writes_of_one(void)
{
    begin(115200U, false);

    for (uint32_t i = 0U; i < 4U; i++)
    {
        uint16_t from = (i < 2U) ? 0U : (BITS - 1U);
        uint16_t on   = (i % 2U) ^ 1U;

        coils[MARGIN + from] = on ^ 1U;
        asked                = 0U;
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, 5U, COILS_AT + from, (on != 0U) ? 0xFF00U : 0U));
        TEST_ASSERT_EQUAL_UINT16(on, coils[MARGIN + from]);
        TEST_ASSERT_EQUAL_UINT32(1U, asked);
        TEST_ASSERT_EQUAL(MBS_COILS, asks[0].table);
        TEST_ASSERT_EQUAL_UINT16(COILS_AT + from, asks[0].address);
        TEST_ASSERT_EQUAL_UINT16(on, asks[0].value);
    }

    asked = 0U;
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, 6U, HOLDING_AT + REGS - 1U, 0xBEEFU));
    TEST_ASSERT_EQUAL_HEX16(0xBEEFU, holding[MARGIN + REGS - 1U]);
    TEST_ASSERT_EQUAL(MBS_HOLDING_REGS, asks[0].table);
    TEST_ASSERT_EQUAL_UINT16(HOLDING_AT + REGS - 1U, asks[0].address);
    TEST_ASSERT_EQUAL_HEX16(0xBEEFU, asks[0].value);
}

static void test_a_write_to_every_slave(void)
{
    static const uint8_t two[] = {0x12, 0x34, 0x56, 0x78};

    begin(115200U, false);

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(0U, 6U, HOLDING_AT, 0x4321U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_HEX16(0x4321U, holding[MARGIN]);
    expect_data(6U, HOLDING_AT, 1U);

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask_many(0U, 16U, HOLDING_AT + 1U, 2U, two, 4U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_HEX16(0x5678U, holding[MARGIN + 2U]);

    coils[MARGIN] = 0U;
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(0U, 5U, COILS_AT, 0xFF00U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_UINT16(1U, coils[MARGIN]);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask_many(0U, 15U, COILS_AT, 8U, two, 1U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_UINT16(0U, coils[MARGIN]);

    /* One that is refused has no answer either. */
    TEST_ASSERT_EQUAL(MBS_ERR_ADDRESS, ask(0U, 6U, 5U, 1U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL(MBS_ERR_ADDRESS, slave.data.result);

    /* And there is nothing to read from every slave, or any other thing to do. */
    for (uint32_t function = 0U; function < 256U; function++)
    {
        if ((function != 5U) && (function != 6U) && (function != 15U) && (function != 16U))
        {
            TEST_ASSERT_EQUAL(MBS_ERR_BUSY, ask(0U, (uint8_t)function, HOLDING_AT, 1U));
            TEST_ASSERT_EQUAL_UINT32(0U, answers);
        }
    }

    works();
}

/*
 * ****************************************************************************************************
 * Tests: requests that are refused
 * ****************************************************************************************************
*/

static void test_what_there_is_not(void)
{
    begin(460800U, false);

    /* Functions. An answer with an exception comes from a slave, never from the master. */
    for (uint32_t function = 0U; function < 256U; function++)
    {
        bool ours = ((function >= 1U) && (function <= 6U)) || (function == 15U) || (function == 16U);

        if (!ours)
        {
            mbs_err_t err = ask(OURS, (uint8_t)function, HOLDING_AT, 1U);

            if (function < 128U)
            {
                TEST_ASSERT_EQUAL(MBS_ERR_FUNCTION, err);
                expect_exception((uint8_t)function, 1U);
            }
            else
            {
                TEST_ASSERT_EQUAL(MBS_ERR_BUSY, err);
                TEST_ASSERT_EQUAL_UINT32(0U, answers);
            }
        }
    }

    /* Addresses, on both sides of each table. */
    (void)ask(OURS, 1U, COILS_AT - 1U, 1U);
    expect_exception(1U, 2U);
    TEST_ASSERT_EQUAL_UINT16(COILS_AT - 1U, slave.data.address);
    TEST_ASSERT_EQUAL_UINT16(1U, slave.data.count);
    (void)ask(OURS, 1U, COILS_AT + BITS, 1U);
    expect_exception(1U, 2U);
    (void)ask(OURS, 2U, INPUTS_AT + BITS - 8U, 9U);
    expect_exception(2U, 2U);
    (void)ask(OURS, 3U, HOLDING_AT + REGS - 1U, 2U);
    expect_exception(3U, 2U);
    (void)ask(OURS, 4U, 65535U, 2U);
    expect_exception(4U, 2U);
    (void)ask(OURS, 5U, COILS_AT - 1U, 0U);
    expect_exception(5U, 2U);
    (void)ask(OURS, 6U, HOLDING_AT + REGS, 0U);
    expect_exception(6U, 2U);
    TEST_ASSERT_EQUAL_UINT32(0U, asked);
    works();
}

static void test_counts_and_values(void)
{
    static const uint16_t most[17]  = {0U, 2000U, 2000U, 125U, 125U};
    static uint16_t       big[2100];
    uint8_t               data[251] = {0U};

    begin(460800U, false);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_HOLDING_REGS, 0U, big, 2100U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_INPUT_REGS, 0U, big, 2100U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_COILS, 0U, big, 2100U));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_map(&slave, MBS_INPUTS, 0U, big, 2100U));

    for (uint8_t function = 1U; function <= 4U; function++)
    {
        (void)ask(OURS, function, 0U, 0U);
        expect_exception(function, 3U);
        (void)ask(OURS, function, 0U, most[function] + 1U);
        expect_exception(function, 3U);
        TEST_ASSERT_EQUAL_UINT16(most[function] + 1U, slave.data.count);
        (void)ask(OURS, function, 0U, 65535U);
        expect_exception(function, 3U);

        /* The count is looked at before the address. */
        (void)ask(OURS, function, 60000U, 0U);
        expect_exception(function, 3U);
    }

    (void)ask_many(OURS, 15U, 0U, 1969U, data, 247U);
    expect_exception(15U, 3U);
    (void)ask_many(OURS, 15U, 0U, 0U, data, 0U);
    expect_exception(15U, 3U);
    (void)ask_many(OURS, 15U, 0U, 8U, data, 2U);
    expect_exception(15U, 3U);
    (void)ask_many(OURS, 15U, 0U, 9U, data, 1U);
    expect_exception(15U, 3U);
    (void)ask_many(OURS, 16U, 0U, 0U, data, 0U);
    expect_exception(16U, 3U);
    (void)ask_many(OURS, 16U, 0U, 124U, data, 247U);
    expect_exception(16U, 3U);
    (void)ask_many(OURS, 16U, 0U, 2U, data, 3U);
    expect_exception(16U, 3U);

    /* 129 registers would be 258 bytes, which is 2 in the one byte there is. */
    (void)ask_many(OURS, 16U, 0U, 129U, data, 2U);
    expect_exception(16U, 3U);

    /* A coil is written with one of two values. */
    (void)ask(OURS, 5U, 0U, 1U);
    expect_exception(5U, 3U);
    (void)ask(OURS, 5U, 0U, 0xFF01U);
    expect_exception(5U, 3U);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, ask(OURS, 6U, 0U, 1U));
    TEST_ASSERT_EQUAL_UINT32(1U, asked);
}

static void test_frames_of_another_length(void)
{
    begin(115200U, false);

    for (uint8_t function = 1U; function <= 16U; function = (function == 6U) ? 15U : (function + 1U))
    {
        for (uint32_t size = 2U; size <= 254U; size += (size < 14U) ? 1U : 60U)
        {
            uint8_t frame[256] = {OURS, function, (uint8_t)(COILS_AT >> 8U), COILS_AT, 0U, 1U, 1U};
            bool    fits       = (size == ((function >= 15U) ? 8U : 6U));

            if (!fits)
            {
                TEST_ASSERT_EQUAL(MBS_ERR_VALUE, hear(frame, seal(frame, size)));
                expect_exception(function, 3U);
                TEST_ASSERT_EQUAL_UINT16(0U, slave.data.address);
                TEST_ASSERT_EQUAL_UINT16(0U, slave.data.count);
            }
        }
    }

    TEST_ASSERT_EQUAL_UINT32(0U, asked);
}

static void test_the_application_refuses(void)
{
    static const struct
    {
        int     returned;
        uint8_t code;
    } cases[] = {{MBS_ERR_FUNCTION, 1U}, {MBS_ERR_ADDRESS, 2U},  {MBS_ERR_VALUE, 3U},
                 {MBS_ERR_DEVICE, 4U},   {105, 5U},              {MBS_ERR_OCCUPIED, 6U},
                 {107, 4U},              {MBS_ERR_INVALID, 4U},  {MBS_ERR_BUSY, 4U},
                 {100, 4U}};
    static const uint8_t data[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    uint16_t             before[ROOM];

    begin(115200U, false);

    for (uint32_t i = 0U; i < (sizeof(cases) / sizeof(cases[0])); i++)
    {
        memcpy(before, holding, sizeof(before));
        refuse_with = (mbs_err_t)cases[i].returned;

        /* The last of three: the first two are not written either. */
        refuse_at = 3U;
        asked     = 0U;
        (void)ask_many(OURS, 16U, HOLDING_AT, 3U, data, 6U);
        expect_exception(16U, cases[i].code);
        TEST_ASSERT_EQUAL_UINT16(3U, slave.data.count);
        TEST_ASSERT_EQUAL_UINT32(3U, asked);

        /* The first of three: nothing more to ask. */
        refuse_at = 1U;
        asked     = 0U;
        (void)ask_many(OURS, 16U, HOLDING_AT, 3U, data, 6U);
        expect_exception(16U, cases[i].code);
        TEST_ASSERT_EQUAL_UINT32(1U, asked);
        TEST_ASSERT_EQUAL_HEX16_ARRAY(before, holding, ROOM);
    }
}

/*
 * ****************************************************************************************************
 * Tests: what else is on a bus
 * ****************************************************************************************************
*/

static void test_the_others(void)
{
    begin(115200U, false);

    /* What the master asks them, and what they say. */
    for (uint32_t other = 1U; other < 256U; other++)
    {
        if (other != OURS)
        {
            uint8_t frame[40] = {(uint8_t)other, 3U, 32U};

            TEST_ASSERT_EQUAL(MBS_ERR_BUSY, ask((uint8_t)other, 3U, HOLDING_AT, 1U));
            TEST_ASSERT_EQUAL_UINT32(0U, answers);
            TEST_ASSERT_EQUAL(MBS_ERR_BUSY, ask((uint8_t)other, 6U, HOLDING_AT, 1U));
            TEST_ASSERT_EQUAL_UINT32(0U, answers);
            TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(frame, seal(frame, 35U)));
            TEST_ASSERT_EQUAL_UINT32(0U, answers);
        }
    }

    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, slave.data.result);
    TEST_ASSERT_EQUAL_UINT32(0U, asked);
    works();
}

/* Two bytes that make the CRC of 17 bytes right, of which the last 8 are a write to this
   slave. */
static void hide_a_request(uint8_t *frame)
{
    bool found = false;

    frame[9]  = OURS;
    frame[10] = 6U;
    frame[11] = (uint8_t)(HOLDING_AT >> 8U);
    frame[12] = (uint8_t)HOLDING_AT;
    frame[13] = 0x77U;
    frame[14] = 0x77U;
    (void)seal(&frame[9], 6U);

    /* Two of its bytes make the CRC of the whole right as well. */
    for (uint32_t i = 0U; (i < 65536U) && !found; i++)
    {
        frame[7] = (uint8_t)(i >> 8U);
        frame[8] = (uint8_t)i;
        found    = (crc_of(frame, 9U) == 0xFFFFU);
    }

    TEST_ASSERT_TRUE(found);
}

static void test_a_request_inside_another_frame(void)
{
    uint8_t answer[17]  = {5U, 3U, 12U};
    uint8_t request[18] = {0xFFU, OURS, 16U, (uint8_t)(HOLDING_AT >> 8U), (uint8_t)HOLDING_AT, 0U, 4U,
                           8U};

    begin(115200U, false);

    /* What another slave says. */
    hide_a_request(answer);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(answer, sizeof(answer)));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_UINT32(0U, asked);

    /* What the master writes, also with noise before it. */
    hide_a_request(&request[1]);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(&request[1], 17U));
    expect_data(16U, HOLDING_AT, 4U);
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(request, 18U));
    expect_data(16U, HOLDING_AT, 4U);
    TEST_ASSERT_EQUAL_UINT32(8U, asked);
}

/* A frame with nothing but an address, for every address there is. */
static void test_the_shortest_frames(void)
{
    settings(115200U, false);

    for (uint8_t address = 1U; address <= 247U; address++)
    {
        uint8_t frame[3] = {address};

        TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_init(&slave, &uart, &port, DE_PIN, address));
        TEST_ASSERT_EQUAL(MBS_ERR_CRC, hear(frame, seal(frame, 1U)));
        TEST_ASSERT_EQUAL_UINT32(0U, answers);
    }
}

static void test_bits_that_are_wrong(void)
{
    uint8_t  good[13] = {OURS, 16U, (uint8_t)(HOLDING_AT >> 8U), (uint8_t)HOLDING_AT, 0U, 2U, 4U,
                         0x55U, 0x22U, 0x33U, 0x44U};
    uint8_t  frame[13];
    uint32_t size;

    begin(115200U, false);
    size = seal(good, 11U);

    for (uint32_t bit = 0U; bit < (8U * size); bit++)
    {
        memcpy(frame, good, sizeof(frame));
        frame[bit / 8U] ^= (uint8_t)(1U << (bit % 8U));
        TEST_ASSERT_EQUAL((bit < 8U) ? MBS_ERR_BUSY : MBS_ERR_CRC, hear(frame, size));
        TEST_ASSERT_EQUAL_UINT32(0U, answers);
        TEST_ASSERT_EQUAL_UINT32(0U, asked);
        TEST_ASSERT_EQUAL(MBS_ERR_BUSY, slave.data.result);
    }

    /* The end of it is missing, or the beginning. */
    for (uint32_t cut = 1U; cut < size; cut++)
    {
        TEST_ASSERT_EQUAL(MBS_ERR_CRC, hear(good, cut));
        TEST_ASSERT_EQUAL_UINT32(0U, answers);
        begin(115200U, false);
        TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(&good[cut], size - cut));
        TEST_ASSERT_EQUAL_UINT32(0U, answers);
    }

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(good, size));
    TEST_ASSERT_EQUAL_UINT32(1U, answers);
}

/* A driver that is turned on may look like a byte. */
static void test_noise_before_a_request(void)
{
    uint8_t frame[12] = {0U, 0xFFU, OURS, 4U, 0U, 5U, 0U, 1U};

    begin(115200U, false);
    (void)seal(&frame[2], 6U);

    for (uint32_t noise = 0U; noise <= 2U; noise++)
    {
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(&frame[2U - noise], 8U + noise));
        TEST_ASSERT_EQUAL_UINT32(1U, answers);
        expect_data(4U, 5U, 1U);
    }

    /* Noise alone. */
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(frame, 1U));

    /* And before what is no whole request of a kind it has. */
    frame[3] = 7U;
    (void)seal(&frame[2], 6U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(&frame[1], 9U));
    frame[3] = 4U;
    (void)seal(&frame[2], 7U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(&frame[1], 10U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    works();
}

/* A master whose bytes do not follow each other closely. */
static void test_pauses_in_a_request(void)
{
    static const uint32_t bauds[] = {1200U, 9600U, 19200U, 115200U};
    uint8_t               frame[8] = {OURS, 4U, 0U, 5U, 0U, 1U};

    (void)seal(frame, 6U);

    for (uint32_t b = 0U; b < 4U; b++)
    {
        for (uint32_t at = 1U; at < 8U; at++)
        {
            uint32_t pause;

            setUp();
            begin(bauds[b], false);
            pause   = (3U * char_us()) / 2U;
            said    = MBS_ERR_BUSY;
            says    = 0U;
            answers = 0U;

            /* One and a half characters is what the standard lets. */
            put(frame, at);
            run((at * char_us()) + pause);
            put(&frame[at], 8U - at);
            settle();
            TEST_ASSERT_EQUAL(MBS_ERR_NONE, said);
            TEST_ASSERT_EQUAL_UINT32(1U, says);
            TEST_ASSERT_EQUAL_UINT32(1U, answers);

            /* With far more the first half is a frame that is wrong. With the second
               half it is right again. */
            TEST_ASSERT_EQUAL(MBS_ERR_CRC, hear(frame, at));
            TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(&frame[at], 8U - at));
            TEST_ASSERT_EQUAL_UINT32(1U, answers);
            tearDown();
        }
    }
}

/*
 * ****************************************************************************************************
 * Tests: time
 * ****************************************************************************************************
*/

/* The slave answers after 3.5 characters, and not much later. HAL_TRANSMIT looks at the
   first, and tearDown() at what it found. */
static void test_silence_before_an_answer(void)
{
    static const uint32_t bauds[]  = {1200U, 9600U, 19200U, 38400U, 115200U, 921600U};
    static const uint32_t loops[]  = {1U, 90U, 333U, 1000U, 7001U};

    for (uint32_t b = 0U; b < 6U; b++)
    {
        for (uint32_t l = 0U; l < 5U; l++)
        {
            for (uint32_t parity = 0U; parity < 2U; parity++)
            {
                uint32_t silence;

                setUp();
                every = loops[l];
                begin(bauds[b], parity != 0U);

                /* At every place within a tick. */
                for (uint32_t i = 0U; i < 12U; i++)
                {
                    spend(any(1000U));
                    works();
                }

                silence = (77U * 500000U) / bauds[b];
                silence = (silence > 1750U) ? silence : 1750U;
                TEST_ASSERT_TRUE(longest_wait <= (silence + 3000U + (2U * (every + 10U))));
                tearDown();
            }
        }
    }
}

/* A master that asks as soon as it may. */
static void test_a_master_in_a_hurry(void)
{
    begin(9600U, false);

    for (uint32_t i = 0U; i < 20U; i++)
    {
        uint8_t frame[8] = {OURS, 4U, 0U, 5U, 0U, 1U};

        answers = 0U;
        tx_done = 0U;
        put(frame, seal(frame, 6U));

        do
        {
            run(every);
        }
        while ((answers == 0U) || (tx_data != NULL));

        TEST_ASSERT_EQUAL_UINT32(1U, answers);
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, said);

        while ((2U * (now - bus_quiet)) < (7U * char_us()))
        {
            spend(1U);
        }
    }
}

static void test_the_clock_runs_over(void)
{
    begin(9600U, false);

    /* From 20 ms before to 20 ms after. */
    tick_base = 0U - (uint32_t)(now / 1000U) - 20U;

    for (uint32_t i = 0U; i < 5U; i++)
    {
        works();
    }

    TEST_ASSERT_TRUE(longest_wait < 10000U);
}

/* A program that comes by so seldom that much has gone over the bus meanwhile. */
static void test_a_slow_loop(void)
{
    uint8_t others[100] = {9U, 3U, 95U};
    uint8_t frame[8]    = {OURS, 6U, (uint8_t)(HOLDING_AT >> 8U), (uint8_t)HOLDING_AT, 0U, 0U};

    (void)seal(others, 98U);

    for (uint32_t before = 0U; before <= 9U; before++)
    {
        setUp();
        begin(115200U, false);
        frame[5] = (uint8_t)(before + 1U);
        (void)seal(frame, 6U);
        says = 0U;

        for (uint32_t i = 0U; i < before; i++)
        {
            put(others, sizeof(others));
        }

        put(frame, sizeof(frame));
        spend(200000U);

        /* A look that finds them, and one that finds nothing new. */
        TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
        spend(5000U);
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, mbs_process(&slave));
        TEST_ASSERT_EQUAL_UINT16(before + 1U, holding[MARGIN]);
        settle();
        TEST_ASSERT_EQUAL_UINT32(1U, answers);
        TEST_ASSERT_EQUAL_UINT16(8U, tx_done);
        works();
        tearDown();
    }

    /* The same with a request to another one at the end. */
    frame[0] = 9U;
    asked    = 0U;
    put(others, sizeof(others));
    put(frame, seal(frame, 6U));
    spend(200000U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    spend(5000U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    TEST_ASSERT_EQUAL_UINT32(0U, asked);

    /* And with something that is wrong, a little or much of it. */
    memset(others, OURS, sizeof(others));

    for (uint32_t many = 1U; many <= 4U; many++)
    {
        for (uint32_t i = 0U; i < many; i++)
        {
            put(others, sizeof(others));
        }

        spend(200000U);
        TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
        spend(5000U);
        TEST_ASSERT_EQUAL((many <= 2U) ? MBS_ERR_CRC : MBS_ERR_BUSY, mbs_process(&slave));
        TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    }
}

/* The next request comes while nobody looks, and the first look right behind it. */
static void test_a_look_right_behind_a_request(void)
{
    uint8_t frame[8] = {OURS, 4U, 0U, 5U, 0U, 1U};

    begin(115200U, false);
    (void)seal(frame, 6U);
    works();
    answers = 0U;
    put(frame, sizeof(frame));

    while (answers == 0U)
    {
        run(every);
    }

    spend(10000U);
    TEST_ASSERT_NULL(tx_data);
    put(frame, sizeof(frame));
    spend((8U * char_us()) + 10U);
    TEST_ASSERT_EQUAL_UINT32(wire_size, wire_done);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    TEST_ASSERT_EQUAL_UINT32(1U, answers);
    settle();
    TEST_ASSERT_EQUAL_UINT32(2U, answers);
}

/* What was in the frame buffer before does not count. */
static void test_the_rest_of_an_old_request(void)
{
    uint8_t others[251] = {9U, 3U, 246U};
    uint8_t frame[8]    = {OURS, 5U, 0U, (uint8_t)COILS_AT, 0U, 0U};

    begin(115200U, false);
    (void)seal(others, 249U);
    (void)seal(frame, 6U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(others, sizeof(others)));
    TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_UINT32(1U, asked);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(&frame[5], 3U));
    TEST_ASSERT_EQUAL_UINT32(1U, asked);
}

/* More than 65536 bytes without one for this slave, and then some that are wrong. */
static void test_a_busy_bus(void)
{
    uint8_t others[250] = {9U, 3U, 245U};

    begin(921600U, false);
    (void)seal(others, 248U);

    for (uint32_t i = 0U; i < 265U; i++)
    {
        put(others, sizeof(others));
    }

    settle();
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, hear(others, 100U));
    works();
}

/* 512 bytes at one look. The first 256 are gone, and the others twice would be right. */
static void test_a_frame_longer_than_any(void)
{
    uint8_t twice[512];

    begin(115200U, false);
    memset(twice, 0, sizeof(twice));
    twice[0]   = OURS;
    twice[1]   = 7U;
    twice[254] = 0xEEU;
    twice[255] = 0x04U;
    memcpy(&twice[256], twice, 256U);
    TEST_ASSERT_EQUAL_HEX16(0U, crc_of(twice, sizeof(twice)));

    put(twice, sizeof(twice));
    spend(100000U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    spend(5000U);
    TEST_ASSERT_EQUAL(MBS_ERR_BUSY, mbs_process(&slave));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
}

/*
 * ****************************************************************************************************
 * Tests: the UART
 * ****************************************************************************************************
*/

/* A request at every place in the frame buffer, over its end too. */
static void round_and_round(void)
{
    uint8_t others[8] = {9U, 3U, 0U, 1U, 0U, 1U};
    uint8_t answer[8] = {OURS, 16U, (uint8_t)(HOLDING_AT >> 8U), (uint8_t)HOLDING_AT, 0U, 3U};
    uint8_t frame[15] = {OURS, 16U, (uint8_t)(HOLDING_AT >> 8U), (uint8_t)HOLDING_AT, 0U, 3U, 6U,
                         0xA1U, 0xB2U, 0xC3U, 0xD4U, 0xE5U, 0xF6U};

    (void)seal(others, 6U);
    (void)seal(frame, 13U);
    (void)seal(answer, 6U);

    for (uint32_t at = 0U; at < 600U; at++)
    {
        for (uint32_t i = 0U; i < 3U; i++)
        {
            holding[MARGIN + i] = 0U;
        }

        for (uint32_t i = 0U; i < (at / 8U); i++)
        {
            put(others, sizeof(others));
        }

        put(others, at % 8U);
        settle();
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(frame, sizeof(frame)));
        expect_sent(answer, sizeof(answer));
        TEST_ASSERT_EQUAL_HEX16(0xA1B2U, holding[MARGIN]);
        TEST_ASSERT_EQUAL_HEX16(0xC3D4U, holding[MARGIN + 1U]);
        TEST_ASSERT_EQUAL_HEX16(0xE5F6U, holding[MARGIN + 2U]);
        wire_size = 0U;
        wire_done = 0U;
    }
}

static void test_round_and_round(void)
{
    begin(921600U, false);
    round_and_round();
}

static void test_round_and_round_by_a_circular_dma(void)
{
    dma_rx.Init.Mode = DMA_CIRCULAR;
    begin(921600U, false);
    round_and_round();
}

/* Something else kept the CPU for longer than a byte takes. */
static void test_bytes_that_are_lost(void)
{
    uint8_t frame[8] = {OURS, 4U, 0U, 5U, 0U, 1U};

    begin(115200U, false);
    (void)seal(frame, 6U);
    says    = 0U;
    answers = 0U;
    put(frame, sizeof(frame));
    spend(150U);
    primask = 1U;
    spend(300U);
    primask = 0U;
    settle();

    /* The DMA has them all. */
    TEST_ASSERT_EQUAL_UINT32(1U, says);
    TEST_ASSERT_EQUAL(USES_DMA ? MBS_ERR_NONE : MBS_ERR_UART, said);
    TEST_ASSERT_EQUAL_UINT32(USES_DMA ? 1U : 0U, answers);
    works();
}

/* A byte that is right for all the noise on it. The CRC is the judge. */
static void test_bytes_with_noise(void)
{
    uint8_t frame[8] = {OURS, 4U, 0U, 5U, 0U, 1U};

    begin(115200U, true);
    (void)seal(frame, 6U);

    for (uint32_t at = 0U; at < 8U; at++)
    {
        noisy = wire_size + at;
        TEST_ASSERT_EQUAL(MBS_ERR_NONE, hear(frame, sizeof(frame)));
        TEST_ASSERT_EQUAL_UINT32(1U, answers);
    }
}

/* A receiver that is on all the time, as with /RE at ground. */
static void test_the_slave_hears_itself(void)
{
    echo = true;
    begin(115200U, false);

    for (uint32_t i = 0U; i < 3U; i++)
    {
        works();

        /* A byte left over would not let this one through. */
        TEST_ASSERT_EQUAL(MBS_ERR_FUNCTION, ask(OURS, 7U, 0U, 0U));
        expect_exception(7U, 1U);
    }
}

static void test_a_uart_that_does_not_send(void)
{
    begin(115200U, false);

    tx_answer = HAL_ERROR;
    TEST_ASSERT_EQUAL(MBS_ERR_UART, ask(OURS, 6U, HOLDING_AT, 0x5AA5U));
    TEST_ASSERT_EQUAL_UINT32(0U, answers);
    TEST_ASSERT_EQUAL_HEX16(0x5AA5U, holding[MARGIN]);
    expect_data(6U, HOLDING_AT, 1U);

    tx_answer = HAL_OK;
    works();
}

/* HAL_UART_TxCpltCallback() does not call mbs_irq(). */
static void test_an_answer_without_an_end(void)
{
    uint8_t  frame[8] = {OURS, 4U, 0U, 0U, 0U, 100U};
    uint64_t began;

    begin(9600U, true);
    (void)seal(frame, 6U);
    tc_lost = true;
    says    = 0U;
    answers = 0U;
    put(frame, sizeof(frame));

    while (answers == 0U)
    {
        run(every);
    }

    TEST_ASSERT_EQUAL(MBS_ERR_NONE, said);
    TEST_ASSERT_EQUAL_UINT32(1U, says);
    began = now;

    while (says == 1U)
    {
        run(every);
    }

    /* 205 bytes are 235 ms. The whole of them had their time. */
    TEST_ASSERT_EQUAL(MBS_ERR_UART, said);
    TEST_ASSERT_EQUAL_UINT16(205U, tx_done);
    TEST_ASSERT_TRUE((now - began) > 240000U);
    TEST_ASSERT_TRUE((now - began) < 250000U);
    TEST_ASSERT_EQUAL_UINT32(0U, port.ODR);

    tc_lost = false;
    works();
}

static void test_a_uart_that_does_not_receive(void)
{
    uint8_t frame[8]    = {OURS, 4U, 0U, 5U, 0U, 1U};
    uint8_t others[256] = {9U};

    begin(115200U, false);
    (void)seal(frame, 6U);

    /* After an answer. mbs_process() says so, and tries again. */
    says    = 0U;
    refused = 1U;
    put(frame, sizeof(frame));
    settle();
    TEST_ASSERT_EQUAL_UINT32(2U, says);
    TEST_ASSERT_EQUAL(MBS_ERR_UART, said);
    TEST_ASSERT_EQUAL_UINT32(1U, answers);
    works();

    /* The same with bytes that nobody takes before the next look. */
    answers = 0U;
    refused = 1U;
    put(frame, sizeof(frame));

    while (answers == 0U)
    {
        run(every);
    }

    spend(5000U);
    put(others, 3U);
    spend(5000U);
    TEST_ASSERT_TRUE(overrun);
    TEST_ASSERT_EQUAL(MBS_ERR_UART, mbs_process(&slave));
    works();

    /* And at the end of the frame buffer. */
    says    = 0U;
    refused = 2U;
    put(others, sizeof(others));
    settle();
    TEST_ASSERT_EQUAL_UINT32(2U, says);
    TEST_ASSERT_EQUAL(MBS_ERR_UART, said);
    works();
}

/* Then there is no pin to write to: HAL_GPIO_WritePin() looks. */
static void test_a_slave_without_a_driver(void)
{
    has_de = false;
    begin(115200U, false);
    works();
    tx_answer = HAL_ERROR;
    TEST_ASSERT_EQUAL(MBS_ERR_UART, ask(OURS, 4U, 0U, 1U));
    tx_answer = HAL_OK;
    works();
}

/*
 * ****************************************************************************************************
 * Tests: anything
 * ****************************************************************************************************
*/

/* What the standard says to do with a request, a second time and in another way. */
static uint32_t model(const uint8_t *frame, uint32_t size, uint8_t *answer)
{
    uint32_t function = frame[1];
    uint32_t address  = ((uint32_t)frame[2] << 8U) | frame[3];
    uint32_t word     = ((uint32_t)frame[4] << 8U) | frame[5];
    uint32_t count    = ((function == 5U) || (function == 6U)) ? 1U : word;
    bool     bits     = (function == 1U) || (function == 2U) || (function == 5U) || (function == 15U);
    bool     many     = (function == 15U) || (function == 16U);
    uint16_t *values  = NULL;
    uint32_t at       = 0U;
    uint32_t have     = bits ? BITS : REGS;
    uint32_t most     = 0U;
    uint32_t code     = 0U;
    uint32_t len      = 6U;

    switch (function)
    {
        case 1U: values = coils; at = COILS_AT; most = 2000U; break;
        case 2U: values = inputs; at = INPUTS_AT; most = 2000U; break;
        case 3U: values = holding; at = HOLDING_AT; most = 125U; break;
        case 4U: values = input_regs; at = INPUT_REGS_AT; most = 125U; break;
        case 5U: values = coils; at = COILS_AT; most = 1U; break;
        case 6U: values = holding; at = HOLDING_AT; most = 1U; break;
        case 15U: values = coils; at = COILS_AT; most = 1968U; break;
        case 16U: values = holding; at = HOLDING_AT; most = 123U; break;
        default: code = 1U; break;
    }

    if (code == 0U)
    {
        uint32_t bytes = bits ? ((count + 7U) / 8U) : (2U * count);

        if ((count == 0U) || (count > most) || (size != (many ? (9U + bytes) : 8U)) ||
            (many && (frame[6] != bytes)) || ((function == 5U) && (word != 0U) && (word != 0xFF00U)))
        {
            code = 3U;
        }
        else if ((address < at) || ((address + count) > (at + have)))
        {
            code = 2U;
        }
        else
        {
            values = &values[MARGIN + address - at];
        }
    }

    memset(answer, 0, 300U);
    memcpy(answer, frame, 6U);

    if (code != 0U)
    {
        answer[1] |= 0x80U;
        answer[2]  = (uint8_t)code;
        len        = 3U;
    }
    else if (function <= 4U)
    {
        memset(&answer[2], 0, 4U);

        for (uint32_t i = 0U; i < count; i++)
        {
            if (bits)
            {
                answer[3U + (i / 8U)] |= (uint8_t)((values[i] != 0U) ? (1U << (i % 8U)) : 0U);
            }
            else
            {
                answer[3U + (2U * i)] = (uint8_t)(values[i] / 256U);
                answer[4U + (2U * i)] = (uint8_t)(values[i] % 256U);
            }
        }

        answer[2] = (uint8_t)(bits ? ((count + 7U) / 8U) : (2U * count));
        len       = 3U + answer[2];
    }
    else
    {
        /* A write. The caller looks at the tables. */
    }

    return seal(answer, len);
}

static void test_anything(void)
{
    static const uint8_t functions[] = {1U, 2U, 3U, 4U, 5U, 6U, 15U, 16U, 7U, 23U};
    static const uint32_t starts[]   = {COILS_AT, INPUTS_AT, HOLDING_AT, INPUT_REGS_AT};
    uint8_t              frame[300];
    uint8_t              expected[300];
    uint32_t             done    = 0U;
    uint32_t             refusals = 0U;

    begin(460800U, false);

    for (uint32_t round = 0U; round < 4000U; round++)
    {
        uint8_t  function = functions[any(10U)];
        uint32_t address  = starts[any(4U)] + any(260U) - any(30U);
        uint32_t word     = 1U + any((any(3U) == 0U) ? 2200U : 60U);
        uint32_t size     = 6U;
        uint32_t len;

        every    = 1U + any(900U);
        asked    = 0U;
        frame[0] = OURS;
        frame[1] = function;

        if (function == 5U)
        {
            word = (any(2U) == 0U) ? 0xFF00U : (any(8U) == 0U);
        }

        frame[2] = (uint8_t)(address >> 8U);
        frame[3] = (uint8_t)address;
        frame[4] = (uint8_t)(word >> 8U);
        frame[5] = (uint8_t)word;

        if (function >= 15U)
        {
            uint32_t bytes = (function == 15U) ? ((word + 7U) / 8U) : (2U * word);

            bytes    = (bytes > 246U) ? 246U : bytes;
            bytes   += (any(20U) == 0U) ? 1U : 0U;
            frame[6] = (uint8_t)bytes;

            for (uint32_t i = 0U; i < bytes; i++)
            {
                frame[7U + i] = (uint8_t)any(256U);
            }

            size = 7U + bytes;
        }

        size = seal(frame, size);
        len  = model(frame, size, expected);

        /* What others say, or a byte of nothing, goes before it. */
        if (any(4U) == 0U)
        {
            uint8_t other[4] = {200U, (uint8_t)any(256U)};

            put(other, seal(other, 2U));
            settle();
        }

        (void)hear(frame, size);
        TEST_ASSERT_EQUAL_UINT32(1U, answers);
        TEST_ASSERT_EQUAL_UINT32(len, tx_done);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, sent, len);

        if (expected[1] >= 0x80U)
        {
            refusals++;
            TEST_ASSERT_EQUAL_UINT32(0U, asked);
        }
        else
        {
            done++;
        }

        if ((expected[1] == 16U) || (expected[1] == 6U))
        {
            uint32_t first = (function == 6U) ? 4U : 7U;

            for (uint32_t i = 0U; i < ((function == 6U) ? 1U : word); i++)
            {
                TEST_ASSERT_EQUAL_HEX16((frame[first + (2U * i)] << 8U) | frame[first + 1U + (2U * i)],
                                        holding[MARGIN + address - HOLDING_AT + i]);
            }
        }

        wire_size = 0U;
        wire_done = 0U;
    }

    /* It was a fair mix. */
    TEST_ASSERT_TRUE(done > 500U);
    TEST_ASSERT_TRUE(refusals > 500U);
}

static void test_the_four_orders(void)
{
    static const struct
    {
        mbs_order_t order;
        uint16_t    regs[2];

    } orders[] = {
        { MBS_ORDER_ABCD, { 0x4148U, 0xF5C3U } },
        { MBS_ORDER_CDAB, { 0xF5C3U, 0x4148U } },
        { MBS_ORDER_BADC, { 0x4841U, 0xC3F5U } },
        { MBS_ORDER_DCBA, { 0xC3F5U, 0x4841U } },
    };

    for (size_t i = 0U; i < 4U; i++)
    {
        uint16_t regs[2] = { 0U, 0U };

        TEST_ASSERT_EQUAL_HEX32(0x4148F5C3U, mbs_to_u32(orders[i].regs, orders[i].order));
        TEST_ASSERT_TRUE(mbs_to_float(orders[i].regs, orders[i].order) == 12.56f);
        mbs_from_u32(regs, 0x4148F5C3U, orders[i].order);
        TEST_ASSERT_EQUAL_HEX16_ARRAY(orders[i].regs, regs, 2U);
        memset(regs, 0, sizeof(regs));
        mbs_from_float(regs, 12.56f, orders[i].order);
        TEST_ASSERT_EQUAL_HEX16_ARRAY(orders[i].regs, regs, 2U);
    }
}

/*
 * ****************************************************************************************************
 * Main
 * ****************************************************************************************************
*/

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_null_pointers);
    RUN_TEST(test_init_looks_at_the_uart_and_the_address);
    RUN_TEST(test_init_looks_at_the_dma);
    RUN_TEST(test_init_takes_the_uart);
    RUN_TEST(test_without_init);
    RUN_TEST(test_map_looks_at_the_table);
    RUN_TEST(test_the_bytes_of_every_answer);
    RUN_TEST(test_reads_of_every_size);
    RUN_TEST(test_writes_of_every_size);
    RUN_TEST(test_writes_of_one);
    RUN_TEST(test_a_write_to_every_slave);
    RUN_TEST(test_what_there_is_not);
    RUN_TEST(test_counts_and_values);
    RUN_TEST(test_frames_of_another_length);
    RUN_TEST(test_the_application_refuses);
    RUN_TEST(test_the_others);
    RUN_TEST(test_a_request_inside_another_frame);
    RUN_TEST(test_the_shortest_frames);
    RUN_TEST(test_bits_that_are_wrong);
    RUN_TEST(test_noise_before_a_request);
    RUN_TEST(test_pauses_in_a_request);
    RUN_TEST(test_silence_before_an_answer);
    RUN_TEST(test_a_master_in_a_hurry);
    RUN_TEST(test_the_clock_runs_over);
    RUN_TEST(test_a_slow_loop);
    RUN_TEST(test_a_look_right_behind_a_request);
    RUN_TEST(test_the_rest_of_an_old_request);
    RUN_TEST(test_a_busy_bus);
    RUN_TEST(test_a_frame_longer_than_any);
    RUN_TEST(test_round_and_round);
    RUN_TEST(test_round_and_round_by_a_circular_dma);
    RUN_TEST(test_bytes_that_are_lost);
    RUN_TEST(test_bytes_with_noise);
    RUN_TEST(test_the_slave_hears_itself);
    RUN_TEST(test_a_uart_that_does_not_send);
    RUN_TEST(test_an_answer_without_an_end);
    RUN_TEST(test_a_uart_that_does_not_receive);
    RUN_TEST(test_a_slave_without_a_driver);
    RUN_TEST(test_anything);
    RUN_TEST(test_the_four_orders);

    return UNITY_END();
}
