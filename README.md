# 🎛️ modbus-slave

[![CI](https://github.com/nimaltd/modbus-slave/actions/workflows/ci.yml/badge.svg)](https://github.com/nimaltd/modbus-slave/actions/workflows/ci.yml)
[![Stars](https://img.shields.io/github/stars/nimaltd/modbus-slave?style=social)](https://github.com/nimaltd/modbus-slave)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE.md)

A Modbus RTU slave, over RS485 or RS232, written in C for the STM32 HAL.

It makes your board one that a PLC, an HMI, a PC or any other Modbus master can read and write. You say which arrays of yours are the coils and registers, and call one function in your loop. The bytes move by the UART's interrupt or by DMA, and the RS485 driver is turned around for you. It works on any STM32 family, bare metal or with an RTOS. The functions begin with `mbs_`, for Modbus slave.

For the other side of the bus there is [modbus-master](https://github.com/nimaltd/modbus-master).

---

## ✨ What you get

- All eight functions for coils, inputs and registers: 1, 2, 3, 4, 5, 6, 15 and 16
- As many at once as the standard allows: 125 registers or 2000 coils in one read
- Your own arrays as the tables, each beginning at any address
- `mbs_process()` never waits, and never looks at a frame in an interrupt
- A callback, if you want one, that can refuse a value before anything is written
- Exceptions as the standard has them, for a function, an address, a count or a value that does not fit
- Writes to every slave at once, carried out without an answer
- The traffic of the other slaves on the bus passed over, and a request found behind noise
- The UART's interrupt for every byte, or DMA for high baud rates and busy programs
- 32 bit numbers and floats in all four byte orders
- The RS485 driver on any GPIO pin, on the UART's own DE pin, or one that turns by itself
- The silence the standard wants before an answer, at every baud rate
- As many slaves as you have UARTs, each with a handle of its own
- Small: about 2 KB of flash, and 330 bytes of RAM for each slave besides your arrays
- Unit tested on every commit

Modbus ASCII and Modbus TCP are not in it.

---

## 📁 Layout

```
src/    mbs.h, mbs.c, mbs_config.h, mbs_version.h
test/   host unit tests, run on a PC
```

Installed into a project, the code keeps its `src/` folder, with the README, changelog and licence files around it. There is no `test/`: the section below about the tests refers to this repository, not to an installed copy.

`mbs_version.h` is for code that needs to know the version: `#if MBS_VERSION >= MBS_VERSION_OF(1, 0, 0)`, or `MBS_VERSION_STRING` to print it.

---

## ⚙️ Installing it

[libNIMA](https://github.com/nimaltd/libNIMA) copies the library into your project, `mbs_config.h` included, and adds it to your CMake, STM32CubeIDE, Keil, IAR or Makefile project for you. Your project file is backed up first.

Get it once per machine from [its releases page](https://github.com/nimaltd/libNIMA/releases/latest): the installer for Windows, macOS or Linux, which puts the `libnima` command on your PATH as well.

Then, from the root of your STM32 project:

```bash
libnima nimaltd/modbus-slave
```

### From a downloaded zip

Downloaded this repository with **Code**, **Download ZIP**? Give libNIMA the zip in place of `nimaltd/modbus-slave`, with no need to unpack it:

```bash
libnima D:/Downloads/modbus-slave-main.zip
```

Only the files the library needs are copied into your project, and the zip is left alone. An unpacked folder works the same way. [libNIMA's README](https://github.com/nimaltd/libNIMA#using-it) has every option, and how to install on a machine with no internet at all.

### Updating, and pinning a version

Run the same command again. Every file is replaced, and your settings in `mbs_config.h` are kept: whatever is between `USER CODE BEGIN MBS_CONFIGURATION` and `USER CODE END MBS_CONFIGURATION`. Anything you changed outside those lines is saved to a `.bak` file first.

By default you get the newest code on `main`. To hold a project on one version, add `--ref` with a commit:

```bash
libnima nimaltd/modbus-slave --ref 0000000
```

### Or copy the files in by hand

1. Copy `src/mbs.h`, `src/mbs_config.h` and `src/mbs_version.h` into your project's `Core/Inc`
2. Copy `src/mbs.c` into your project's `Core/Src`

### Or add the whole repository to a CMake build

If you keep this repository as a submodule rather than installing it:

```cmake
add_subdirectory(modbus-slave)
target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::mbs)
```

`target_link_libraries` has no `PRIVATE` on purpose. CubeMX links your application without one, and CMake refuses to mix the two forms on one target.

The target is INTERFACE, the same kind `libnima` writes: the sources compile as part of your own target, so they find `main.h` and the HAL with your include paths and defines.

---

## 🔌 Wiring and CubeMX

### The RS485 driver

A MAX3485, SP3485 or any other for 3.3 V:

| Driver | Goes to |
|---|---|
| DI | TX of the UART |
| RO | RX of the UART |
| DE and /RE, joined | Any GPIO pin |
| A and B | The bus. When nothing answers, try them the other way round: makers do not agree on which is which |

Give the bus a ground wire too, and 120 ohm between A and B at its two ends, and only there. With no resistors that hold A above B while nobody sends, 560 ohm to 3.3 V and to ground or what the driver's datasheet says, the receiver may see bytes that nobody sent.

A module with no DE pin turns by itself, and RS232 needs none. Both work the same.

### In CubeMX

- **The UART**: Mode **Asynchronous**. Baud rate, parity and stop bits as the master has them
- **Word Length** counts the parity: **8 Bits** with parity **None**, and **9 Bits (including Parity)** with **Even** or **Odd**. `mbs_init()` refuses anything else
- **NVIC Settings**: enable the UART's **global interrupt**
- **DMA Settings**: nothing, unless you choose [DMA](#by-interrupt-or-by-dma)
- **RX** pin: **Pull-up**. RO of the driver floats while the slave sends
- **DE** pin: **GPIO_Output**, **Push Pull**, output level **Low**, User Label `RS485_DE`

Many STM32 have a DE pin in the UART itself, as **Hardware Flow Control (RS485)**. With that on, give `mbs_init()` `NULL` and 0 in place of a pin.

The UART belongs to the library. Nothing else may send or receive on it, `printf()` included.

---

## 🚀 Getting started

```c
#include "mbs.h"

mbs_t    slave;
uint16_t measured[2];                  /* input registers 0 and 1       */
uint16_t settings[10] = { 1500, 20 };  /* holding registers 100 to 109  */
uint16_t relays[8];                    /* coils 0 to 7                  */

int main(void)
{
    /* ... HAL init, MX_GPIO_Init(), MX_USART1_UART_Init() ... */

    /* Slave 17. */
    mbs_init(&slave, &huart1, RS485_DE_GPIO_Port, RS485_DE_Pin, 17);
    mbs_map(&slave, MBS_INPUT_REGS, 0, measured, 2);
    mbs_map(&slave, MBS_HOLDING_REGS, 100, settings, 10);
    mbs_map(&slave, MBS_COILS, 0, relays, 8);

    while (1)
    {
        mbs_process(&slave);

        measured[0] = read_temperature();
        HAL_GPIO_WritePin(RELAY1_GPIO_Port, RELAY1_Pin, relays[0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}
```

And in a user code section of the same file, two callbacks that do the same:

```c
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        mbs_irq(&slave);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        mbs_irq(&slave);
    }
}
```

**The slave answers once and then `MBS_ERR_UART` comes without the first of them.** Both are short: they turn the driver around and keep the receiver going.

### The tables

| Table | What | The master reads it with | And writes it with |
|---|---|---|---|
| `MBS_COILS` | Bits, 0xxxx in many manuals | 1 | 5, 15 |
| `MBS_INPUTS` | Bits it can only read, 1xxxx | 2 | |
| `MBS_HOLDING_REGS` | Registers, 4xxxx | 3 | 6, 16 |
| `MBS_INPUT_REGS` | Registers it can only read, 3xxxx | 4 | |

- A table is an array of `uint16_t`, one for each coil, input or register. For a coil or an input, 0 is off and anything else is on, and a coil the master writes becomes 0 or 1
- Each kind has one table, from the address you give on. Another `mbs_map()` for the same kind replaces it
- For a kind with no table the master gets the exception 1, and for an address outside of it the exception 2
- The array has to stay where it is, so no local variable of a function that returns
- Write to the arrays and read them whenever you like. The library only touches them inside `mbs_process()`

**Addresses count from 0.** A master whose manual counts from 1 may have you type 40101 or 101 for holding register 100. When a value is always the neighbour's, this is why.

### When the master has written

`mbs_process()` returns `MBS_ERR_NONE` once for every request it has carried out, and `slave.data` tells which:

```c
if ((mbs_process(&slave) == MBS_ERR_NONE) && (slave.data.function >= MBS_WRITE_COIL))
{
    /* slave.data.count values from slave.data.address on are new. */
    save_settings();
}
```

| Member | What it is |
|---|---|
| `slave.data.function` | What the master wanted, such as `MBS_READ_HOLDING_REGS`. From `MBS_WRITE_COIL` on, it wrote |
| `slave.data.address`, `slave.data.count` | The first one, and how many |
| `slave.data.result` | `MBS_ERR_NONE`, or the exception it got |

The answer is on its way out while your code does this, so nobody waits for `save_settings()`. The next request is only answered after it, though.

### When not every value is good

Write an `mbs_write_cb()` of your own, and it is asked about every value before any of them is written:

```c
mbs_err_t mbs_write_cb(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t value)
{
    mbs_err_t err = MBS_ERR_NONE;

    if ((table == MBS_HOLDING_REGS) && (address == 100) && (value > 3000))
    {
        err = MBS_ERR_VALUE;
    }

    return err;
}
```

With one value refused, none of the request is written, and the master gets the exception: `MBS_ERR_ADDRESS`, `MBS_ERR_VALUE`, `MBS_ERR_DEVICE` or `MBS_ERR_OCCUPIED`. This is also how a holding register becomes one that can only be read. The callback comes from inside `mbs_process()`, not from an interrupt.

### 32 bits and floats

They take two registers, and the master has to know the order. `MBS_ORDER_ABCD` is what the standard does:

```c
mbs_from_float(&measured[0], 12.56f, MBS_ORDER_ABCD);

float limit = mbs_to_float(&settings[4], MBS_ORDER_ABCD);
```

| Order | The registers for 12.56, which is 0x4148F5C3 |
|---|---|
| `MBS_ORDER_ABCD` | `0x4148`, `0xF5C3`: what the standard does |
| `MBS_ORDER_CDAB` | `0xF5C3`, `0x4148` |
| `MBS_ORDER_BADC` | `0x4841`, `0xC3F5` |
| `MBS_ORDER_DCBA` | `0xC3F5`, `0x4841` |

`mbs_from_u32()` and `mbs_to_u32()` do the same for whole numbers. A signed one is a cast: `measured[0] = (uint16_t)temperature`, and the master casts it back.

### How often to call it

The bytes come in by themselves. `mbs_process()` finds the end of a request by the silence after it, checks it and starts the answer. That takes one look that finds the bytes, and one that finds that no more came. So the answer begins 2 to 4 ms after the request at 38400 baud and above, and 5 to 7 ms after it at 9600. When your loop takes longer than that for a turn, it is up to two turns.

A master waits 100 ms to a second for an answer. A loop that comes by every 10 ms is far from that. One with a `HAL_Delay(500)` in it is not.

### Settings

There is one, in `mbs_config.h`:

| Setting | As it ships | What it is |
|---|---|---|
| `MBS_TRANSFER` | `MBS_TRANSFER_INTERRUPT` | What moves the bytes: the UART's interrupt, or `MBS_TRANSFER_DMA` |

### By interrupt or by DMA

As it ships, the UART's interrupt moves the bytes, one at a time. At 9600 baud that is one interrupt in a millisecond, which no CPU notices, and it needs nothing more in CubeMX. The slave hears everything on the bus, so the interrupts also come for what goes to the others.

At 115200 baud a byte comes every 87 microseconds. When something keeps the interrupt waiting for longer than that, such as another one of a higher priority, a byte is lost. The request gets no answer, `mbs_process()` returns `MBS_ERR_UART`, and the master has to ask again. By DMA that cannot happen, and the CPU has nothing to do for the bytes. So take it above 38400 baud when your program has much to do:

1. In CubeMX, the UART, **DMA Settings**, **Add**: one for its **TX** in **Mode Normal**, and one for its **RX**, best in **Mode Circular**. Data width **Byte** for both, and **Use Fifo** off where there is one. A family with a GPDMA, such as the H5 and U5, has them on the GPDMA's own page instead: two channels, in **Standard Request Mode**, with the UART's TX and RX as their requests, and the address increment enabled on the memory's side
2. In `mbs_config.h`: `#define MBS_TRANSFER  MBS_TRANSFER_DMA`

The UART's global interrupt stays on, and the two callbacks still call `mbs_irq()`. Nothing else changes in your code. With several slaves, all of them go by DMA.

On an F7 or H7 with the data cache on, the DMA and the CPU can see different copies of the memory. The bytes are in the `mbs_t`, so keep it where the cache does not reach, or turn the cache off. On an H7, DMA1 and DMA2 cannot reach the DTCM RAM at `0x20000000`, so keep it in AXI SRAM at `0x24000000` or higher.

### With an RTOS

mbs never waits and takes nothing from an RTOS, so it works the same with any of them and with none. Give it a thread:

```c
void modbus_thread(void *argument)
{
    mbs_init(&slave, &huart1, RS485_DE_GPIO_Port, RS485_DE_Pin, 17);
    mbs_map(&slave, MBS_HOLDING_REGS, 100, settings, 10);

    while (1)
    {
        mbs_process(&slave);
        osDelay(1);
    }
}
```

Call `mbs_init()`, `mbs_map()` and `mbs_process()` of one slave from one thread only. Other threads may read and write single values in the tables at any time. For two that belong together, such as the halves of a float, hold a mutex around them and around `mbs_process()`.

`mbs_irq()` uses nothing of the RTOS, so the UART's interrupt may have any priority.

### Several slaves

Each has an `mbs_t` and a UART of its own, and an `if` of its own in the two callbacks. Two of them can share their tables.

---

## 🧰 API

| Function | What it does |
|---|---|
| `mbs_err_t mbs_init(mbs_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin, uint8_t slave)` | Set up a slave with the address 1 to 247. `NULL` and 0 for no DE pin |
| `void mbs_irq(mbs_t *handle)` | From `HAL_UART_TxCpltCallback()` and `HAL_UART_RxCpltCallback()` |
| `mbs_err_t mbs_map(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t *values, uint16_t count)` | Give the master a table of yours |
| `mbs_err_t mbs_process(mbs_t *handle)` | Answer the master, if it has asked. Never waits |
| `mbs_err_t mbs_write_cb(mbs_t *handle, mbs_table_t table, uint16_t address, uint16_t value)` | Yours to write, if you want to refuse values |
| `uint32_t mbs_to_u32(const uint16_t regs[2], mbs_order_t order)`, `float mbs_to_float(...)` | One number of two registers |
| `void mbs_from_u32(uint16_t regs[2], uint32_t value, mbs_order_t order)`, `void mbs_from_float(...)` | Two registers of one number |

| From `mbs_process()` | Means |
|---|---|
| `MBS_ERR_BUSY` | Nothing new. It says this nearly always |
| `MBS_ERR_NONE` | A request was carried out just now, and `data` tells of it. It is 0 |
| `MBS_ERR_INVALID` | The handle is not set up |
| `MBS_ERR_UART` | An answer did not go out, as `mbs_irq()` was not called or something else uses the UART. Or a byte was lost, as an interrupt of a higher priority took too long: [DMA](#by-interrupt-or-by-dma) helps there |
| `MBS_ERR_CRC` | A request to this slave with a bit wrong. It gets no answer, and the master asks again |
| `MBS_ERR_FUNCTION`, 101 | The master got the exception 1: no such function, or no table for it |
| `MBS_ERR_ADDRESS`, 102 | The exception 2: no such address, or not as many from there on |
| `MBS_ERR_VALUE`, 103 | The exception 3: a count or a value that cannot be |
| `MBS_ERR_DEVICE`, 104, and `MBS_ERR_OCCUPIED`, 106 | The exceptions 4 and 6, which only your `mbs_write_cb()` gives |

`mbs_init()` returns `MBS_ERR_INVALID` for an address or a UART that does not fit, and `mbs_map()` for a table that does not. Neither they nor the errors above need anything from you to go on: the slave listens again by itself.

Only `mbs_irq()` may be called from an interrupt.

A `NULL` pointer is a bug in the calling code, so it is not returned as an error: `assert_param()` stops at it, the way the HAL does. That needs **Enable Full Assert** in CubeMX (Project Manager, Code Generator), which defines `USE_FULL_ASSERT`. Turn it on while developing, and a `NULL` lands in `assert_failed()` with the file and line. Without it, nothing checks.

---

## 🧪 Running the tests

The tests run on your PC, not on hardware. They have a UART, a DMA and a bus of their own, and a clock that moves by the microsecond. The master asks for every count there is, with every function, and for what there is not. Its requests come with each of their bits wrong, cut short, in pieces, behind noise and between what others say, and thousands of them at random are compared with a second slave written another way. Every answer is checked byte for byte, and for the silence before it. You need cmake and any C compiler, nothing else: [Unity](https://github.com/ThrowTheSwitch/Unity) is vendored into `test/unity/`, so there is nothing to install.

One command does everything:

```bash
python test/run_tests.py
```

It configures, builds and runs the suite by interrupt and by DMA, then tells you plainly whether it passed. Add `--clean` to start from an empty build folder.

If you prefer doing it by hand:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

---

## 🛠️ Troubleshooting

**`MBS_ERR_INVALID` from `mbs_init()`.** The word length does not count the parity: **9 Bits (including Parity)** with Even or Odd, and 8 with None. Or `mbs_init()` comes before `MX_USART1_UART_Init()`. Or the address is 0 or above 247. With `MBS_TRANSFER_DMA`, also when the UART has no DMA for its TX and its RX, or one for its TX that is Circular.

**The master gets no answer, and `mbs_process()` always returns `MBS_ERR_BUSY`.** The slave hears nothing for it. In this order: A and B the other way round, its address, baud rate and parity, a ground wire, DE, which has to be low while the slave listens, and the UART's global interrupt in CubeMX. With DMA there are two more: `MX_DMA_Init()` has to come before the UART's init in `main()`, which you set in **Project Manager**, **Advanced Settings**, and on an H7 the `mbs_t` must not be in DTCM RAM.

**`MBS_ERR_NONE`, and still no answer at the master.** DE does not go high, or the master stops waiting before your loop comes by: see [How often to call it](#how-often-to-call-it).

**`MBS_ERR_UART` after every answer.** `HAL_UART_TxCpltCallback()` does not call `mbs_irq()`. When it comes now and then on a busy bus, look at `HAL_UART_RxCpltCallback()`.

**`MBS_ERR_CRC` now and then.** Bytes on the bus that nobody sent. Set the RX pin to Pull-up, put the 120 ohm resistors at the two ends only, and hold A above B with resistors as above. With every request, look at the baud rate.

**The master gets the exception 2 for an address you have.** It counts from 1: take 1 off there. Or it asks for an input register and yours is a holding register, or the other way round.

## 🤝 Contributing

Bug reports and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the style rules and how to run the tests. Nothing to sign, just open a pull request.

---

## 💖 Support

I write these libraries in my own time and give them away, because good tools should be easy to get. If this one saved you an afternoon, there are two things that genuinely help:

**⭐ Star the repo.** It costs you one click, it helps other engineers find the library, and it is the main reason I keep going.

**☕ [Buy me a coffee on Ko-fi](https://ko-fi.com/nimaltd).** Any amount is a real motivation to keep writing, documenting and maintaining this work.

[![GitHub](https://img.shields.io/badge/GitHub-Follow-black?style=for-the-badge&logo=github)](https://github.com/NimaLTD)
[![YouTube](https://img.shields.io/badge/YouTube-Subscribe-red?style=for-the-badge&logo=youtube)](https://youtube.com/@nimaltd)
[![Instagram](https://img.shields.io/badge/Instagram-Follow-purple?style=for-the-badge&logo=instagram)](https://instagram.com/github.nimaltd)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-Connect-blue?style=for-the-badge&logo=linkedin)](https://linkedin.com/in/nimaltd)
[![Email](https://img.shields.io/badge/Email-Contact-red?style=for-the-badge&logo=gmail)](mailto:nima.askari@gmail.com)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Support-orange?style=for-the-badge&logo=ko-fi)](https://ko-fi.com/nimaltd)

---

## 📜 License

Apache License 2.0. See [LICENSE.md](LICENSE.md).

You are free to use this in commercial and closed source products. What the license asks in return is that you keep the copyright notice and pass along the [NOTICE](NOTICE) file, so the credit travels with the code.

The test folder vendors [Unity](https://github.com/ThrowTheSwitch/Unity) under its own MIT license, kept in [test/unity/LICENSE.txt](test/unity/LICENSE.txt). It is only used for testing and is not part of what you flash to a device.
