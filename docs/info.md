<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project implements a 32-bit quadrature motor controller and measurement unit operating at a 10 MHz master clock. It decodes 4X quadrature encoder signals (`enc_a`, `enc_b`) with a two-stage anti-metastability synchronizer, tracks signed 32-bit pulse counts, and calculates both rotational speed in RPM (over a 1-second measurement window) and angular position in degrees (`0°` to `359°`, with sign).

The user selects the active measurement mode via `uio[2]` (`0` = RPM velocity, `1` = angular position in degrees) and configures the encoder resolution from `1` to `255` pulses per revolution (PPR) using the 8-bit input `ui[7:0]` (with built-in division-by-zero protection when `PPR = 0`). The selected value is converted from 32-bit binary to BCD using a sequential Double Dabble state machine and driven onto a 6-digit multiplexed common-anode 7-segment display (`5` numeric digits plus `1` negative sign indicator).

## How to test

1. Set the encoder resolution (PPR, `1` to `255`) on the dedicated inputs `ui[7:0]` (for example, `100` PPR = `0x64`, which yields `400` quadrature edges per revolution).
2. Select the display mode on `uio[2]`: set `uio[2] = 1` to view angular position in degrees (`00000` to `00359` or `-00001` to `-00359`), or `uio[2] = 0` to view rotational speed in RPM.
3. Pulse the reset pin (`rst_n = 0` then `1`) to clear internal counters to zero.
4. Apply quadrature square waves (`A` leading `B` for forward rotation, `B` leading `A` for reverse rotation) on `uio[0]` (`enc_a`) and `uio[1]` (`enc_b`) at a frequency below 10 MHz, and observe the multiplexed 7-segment output on `uo[6:0]` and digit enables on `uo[7]` (`an[0]`) and `uio[7:3]` (`an[5:1]`).

## External hardware

* **Incremental Quadrature Encoder** (channels A and B connected to `uio[0]` and `uio[1]`, operating at 3.3 V logic).
* **8-bit DIP Switch** (connected to `ui[7:0]` to configure the encoder PPR value).
* **Toggle Switch** (connected to `uio[2]` to switch between RPM and angular position modes).
* **6-Digit Common-Anode 7-Segment LED Display** (segments `a–g` connected to `uo[6:0]` and digit anodes `an[0..5]` connected to `uo[7]` and `uio[7:3]` with current-limiting resistors).
