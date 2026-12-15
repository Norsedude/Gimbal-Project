# Lab 5 submission: Mateo Ortega (@Norsedude)

Code: [`lab5_adc_uart_crc.cpp`](lab5_adc_uart_crc.cpp).

**Status:** builds clean (CCS 2100, TI Arm Clang 5.1.1.LTS, 0 errors). It
**hasn't been run on hardware yet.** Everything below is checked against the
code only.

Commit hashes marked "old repo" are in the team's earlier course repository
(`chafaa123/CMPE146-2026`). That code was brought into this repository when
it was created.

## Role 2: UART driver (mine)

Old repo `f31c5e0` (driver) and `9adccfd` (configures itself on construction;
bitfields written as shifts).

`serial_driver` in `lab5_adc_uart_crc.cpp`. Register-level, with no DriverLib:

- **Pins:** UART1 on PA8 (TX) and PA9 (RX), which are BoosterPack pins 4 and
  3. It doesn't use the XDS110 backchannel (PA10/PA11).
- **Baud rate:** the divider is computed from the 32 MHz bus clock at 16x
  oversampling, then split into IBRD and FBRD. Out-of-range rates are rejected
  before any register is touched.
- **Frame format:** 8 data bits. Stop bits and all five parity modes (none,
  odd, even, forced 0, forced 1) come from `settings`.
- **Receive:** interrupt-driven. `UART1_IRQHandler` drains every byte in the
  RX FIFO into a 256-byte circular buffer, which is larger than one 132-byte
  packet. `receive_cursor()` returns the index where the next byte will go,
  as `serial.hpp` specifies.
- **Transmit:** a polled write that waits while TXFF is set.
- **Setup:** the constructor calls `driver_configure({})`, so the driver is
  ready as soon as it's constructed.

Rubric: UART transmit (10) and UART receive (15).

## Role 1: ADC driver integration (mine)

- **`45d346c` (old repo):** fixed the temperature conversion. The live sample
  was converted with the 3.3 V VDDA reference, but the factory trim value
  with an incorrect 1.4 V reference, which skews every reading. Both now use
  VDDA, matching the SDK's `adc12_internal_temp_sensor_mathacl` example.
- **`6bcc804` (old repo):** moved the DMA setup from direct register writes
  to DriverLib (`DL_DMA_*`), which the lab rules require for the ADC driver.
  Moved the wake-up to `ADC0_IRQHandler` on `DL_ADC12_IIDX_DMA_DONE`, as the
  README specifies.

## How to check the UART driver on one board

This hasn't been done yet.

1. Build with `this_device = device_role::sensor` and flash it, with the
   debugger attached (`printf` uses semihosting).
2. Put a jumper from BoosterPack pin 4 (PA8, TX) to pin 3 (PA9, RX).
3. Press S2. The CIO console should print one CRC benchmark line.
4. `serial_driver::m_head` should go up by exactly 132 for each press (128
   payload bytes + 4 CRC bytes), modulo 256. That shows the driver both sends
   and receives.

With the loopback, `request_task` sees its own transmitted bytes. A sample of
exactly 16.5 °C (165 tenths, one byte of which is `0xA5`) can start an extra
batch. That's harmless.

---

### Other roles

- **ADC:** the original `adc_driver` was written by a teammate.
- **CRC driver and `transmit_task` (role 3):** chafaa, old repo `02e3968`.
- **Application (role 4):** unassigned. The sensor-side task wiring in
  `main()` and `request_task`, plus a single-board S2 test trigger, were added
  later in `b48c363` and `4f555ea`. `display_task` isn't implemented.
