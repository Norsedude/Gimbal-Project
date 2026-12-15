# Lab 5 submission: ADC + UART + CRC

Code: [`lab5_adc_uart_crc.cpp`](lab5_adc_uart_crc.cpp). Only the sensor board
is implemented; the display board's `display_task` is still the empty starter
stub.

## Status

| What | Status |
|---|---|
| Builds (TI Arm Clang 5.1.1.LTS, CCS 2100) | Yes, 0 errors |
| Run on hardware | **No.** Nothing in this lab has been flashed and run yet |
| Display board (`display_task`) | Not implemented |

Everything below is checked against the code and the git history only. None
of it has been confirmed on a board.

## Role owners

| Role | Rubric | Owner | Where the work came from |
|---|---|---|---|
| 1. ADC | 25 | `<ADC teammate>` wrote the driver; **Mateo Ortega (@Norsedude)** integrated and fixed it | See below |
| 2. UART | 25 | **Mateo Ortega (@Norsedude)** | Old course repo `f31c5e0`, `9adccfd` |
| 3. CRC | 20 | chafaa (@chafaa123) | Old course repo `02e3968` |
| 4. Application | 25 | Nobody yet | See below |

The commit hashes refer to the team's earlier course repository
(`chafaa123/CMPE146-2026`). The code was brought into this repository when it
was created.

### Role 1: ADC

A teammate wrote the original `adc_driver` (ADC0 + DMA, temperature sensor on
channel 11, 12-bit to 16-bit upscaling). Mateo's changes:

- `45d346c`: fixed the temperature conversion. The live sample used the 3.3 V
  VDDA reference, but the factory trim value was converted with an incorrect
  1.4 V reference, which skews every reading. Both now use VDDA, matching the
  SDK's `adc12_internal_temp_sensor_mathacl` example.
- `6bcc804`: moved the DMA setup from direct register writes to DriverLib
  (`DL_DMA_*`), which the lab rules require for the ADC driver. Moved the
  wake-up from the DMA interrupt to `ADC0_IRQHandler` on
  `DL_ADC12_IIDX_DMA_DONE`, as the README specifies.

### Role 2: UART (Mateo)

`serial_driver` is register-level, with no DriverLib:

- UART1 on PA8 (TX) and PA9 (RX), which are BoosterPack pins 4 and 3. It
  doesn't use the XDS110 backchannel (PA10/PA11).
- The baud divider is computed from the 32 MHz bus clock at 16x oversampling,
  then split into IBRD and FBRD. Out-of-range baud rates are rejected before
  any register is touched.
- Stop bits and all five parity modes (none, odd, even, forced 0, forced 1)
  come from `settings`. Frames are always 8 bits.
- RX is interrupt-driven. `UART1_IRQHandler` drains every byte in the FIFO
  into a 256-byte circular buffer, which is larger than one 132-byte packet.
  `receive_cursor()` returns the index where the next byte will go.
- TX is a polled write that waits on TXFF.
- The constructor calls `driver_configure({})`, so the driver is ready as
  soon as it's constructed.

### Role 3: CRC (chafaa)

`crc32_hardware`, the hardware-vs-software benchmark, `transmit_task`, and the
S1 bit flip for corrupting a packet.

### Role 4: Application

Nobody owns this role. To make the sensor board runnable, these were added to
this repository afterwards (commits `b48c363` and `4f555ea`):

- In `main()`: the static semaphore, the queue, and the three sensor tasks.
  Before this, `main()` created no tasks.
- The body of `request_task`.
- An S2 bench trigger (PB21) so a single board can be demonstrated. **This is
  not part of the lab spec.**

`display_task` is still an empty loop.

## Rubric coverage (code only, not run on hardware)

| Item | Pts | In the code? |
|---|---|---|
| ADC + DMA | 15 | Yes |
| Temperature conversion (0.1 °C resolution) | 10 | Yes |
| UART transmit | 10 | Yes |
| UART receive (circular buffer, `receive_cursor`) | 15 | Yes |
| CRC driver + benchmark | 15 | Yes |
| Corrupted-data demonstration | 5 | Half: the sensor flips the bit, but no display board catches it |
| Sensor task architecture | 10 | Yes |
| Display role | 15 | No |
| End-to-end demo | 15 | No (needs the display board and hardware) |
| Code submission | 10 | This PR |

## How to check the UART driver on one board

This hasn't been done yet. These are the steps for the hardware check:

1. Build with `this_device = device_role::sensor` and flash it, with the
   debugger attached (`printf` uses semihosting).
2. Put a jumper from BoosterPack pin 4 (PA8, TX) to pin 3 (PA9, RX).
3. Press S2. The CIO console should print one CRC benchmark line.
4. In the debugger, `serial_driver::m_head` should go up by exactly 132 for
   each press (128 payload bytes + 4 CRC bytes), modulo 256. That shows the
   driver both sends and receives.

With the loopback, transmitted bytes come back into the RX buffer, and
`request_task` checks each byte for `0xA5`. A sample of exactly 16.5 °C (165
tenths, one byte of which is `0xA5`) can therefore start an extra batch.
That's harmless.
