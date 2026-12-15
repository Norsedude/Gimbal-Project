# Lab 5 submission: Mateo Ortega (@Norsedude)

Code: [`lab5_adc_uart_crc.cpp`](lab5_adc_uart_crc.cpp).

**Status:** builds clean (CCS 2100, TI Arm Clang 5.1.1.LTS, 0 errors) and was
**run on one LP-MSPM0G3507 on 2026-12-15** with a PA8 -> PA9 loopback jumper.
That bench test found two bugs, fixed on 2026-12-15 (see "Fixes found on
hardware" below). The results below are from the fixed build.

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

## Hardware test (2026-12-15, one board, PA8 -> PA9 loopback)

| Check | Result |
|---|---|
| S2 / UART request -> `sampler_task` | Works: one batch per request |
| ADC + DMA, 64 samples | Works: samples read 21.5-22.4 degC. Sample 0 of each batch reads high (386.3 degC), an apparent first-conversion settling issue that is not fixed |
| Hardware vs software CRC-32 | Match after fix 2 below: ~114 vs ~1250 timer ticks |
| UART transmit | Works |
| UART receive | Works after fix 1 below: a 132-byte packet loops back into the circular buffer |

How to repeat it:

1. Build with `this_device = device_role::sensor` and flash it, with the
   debugger attached (`printf` uses semihosting).
2. Jumper PA8 (TX, BoosterPack J1 pin 4) to PA9 (RX). On the LP-MSPM0G3507,
   J1 pin 3 carries PB23 by default; PA9 only reaches it through jumper J14.
3. Press S2. The CIO console prints one CRC benchmark line, with matching
   hardware and software CRCs.
4. `serial_driver::m_head` goes up by 132 per batch (128 payload bytes + 4
   CRC bytes), modulo 256.

With the loopback, `request_task` sees its own transmitted bytes. A sample of
exactly 16.5 degC (165 tenths, one byte of which is `0xA5`) can start an extra
batch. That's harmless.

## Fixes found on hardware (2026-12-15)

Both bugs were in the code as committed in November and only showed up when
it first ran on a board. They were fixed on 2026-12-15, after the lab
deadline, so the fixed behavior is not what was originally submitted.

1. **UART receive (role 2, mine):** PA9's IOMUX entry never set `INENA`
   (PINCM bit 18), so the pin's input buffer stayed off and the driver could
   transmit but never receive. Fixed by adding `input_enable` to PA9's pin
   mux value.
2. **Hardware CRC (role 3, chafaa's code):** the constructor enabled power and
   then asserted the peripheral reset, which also clears PWREN. The
   accelerator stayed unpowered, `CRCOUT` read 0, and every checksum came out
   0xFFFFFFFF, so `transmit_task` dropped every packet as a CRC mismatch.
   Fixed by resetting first, then powering on. This changes a teammate's
   role; it was done only so the chain could be tested.

---

### Other roles

- **ADC:** the original `adc_driver` was written by a teammate.
- **CRC driver and `transmit_task` (role 3):** chafaa, old repo `02e3968`.
- **Application (role 4):** unassigned. The sensor-side task wiring in
  `main()` and `request_task`, plus a single-board S2 test trigger, were added
  later in `b48c363` and `4f555ea`. `display_task` isn't implemented.
