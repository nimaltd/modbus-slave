# Changelog

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0] - 2026-12-26

The first version.

### Added

- `mbs`, a Modbus RTU slave on the STM32 HAL: functions 1, 2, 3, 4, 5, 6, 15 and 16,
  exceptions, and writes to every slave.
- Your own arrays as its tables, through `mbs_map()`.
- `mbs_process()`, which never waits, and `mbs_write_cb()`, which can refuse a value.
- The UART's interrupt or DMA to move the bytes, and the RS485 driver turned around by
  an interrupt.
- Unit tests, with CI on every commit.
- `libnima.yml`, so [libNIMA](https://github.com/nimaltd/libNIMA) can install it.
