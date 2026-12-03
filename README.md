# Flipper Zero: Honda TPMS receiver

Reads the sensor IDs (and pressure) of one specific kind of Honda OEM TPMS sensor on a Flipper Zero.
It was written to get the IDs needed for [Honda TPMS K-line ID registration](https://github.com/romans6sec/honda-tpms-kline-id-registration), where the four new sensor IDs had to be known before they could be written to the car's TPMS unit.

## Scope (read this first)
- **Tested only on one sensor type:** OEM Honda sensors, 315 MHz 2-FSK, the TRW PPA-GF33 format (FCC ID GQ4-36T per rtl_433's decoder). Tested on one 2013 Honda Civic LX's sensor set, four sensors, all decoded.
- **Stock Flipper Zero only, no add-on.** It uses the Flipper's built-in Sub-GHz radio. No external radio module or antenna board is needed, and none was used.
- Not tested on other makes, other Honda sensor types, other frequencies, or other regions. It will not decode anything else.
- **Receive only.** It cannot register sensors, wake them, or write anything. Replaying captured packets can't register a sensor with the car either.
- The code was built and run on a Flipper with Unleashed firmware `unlshd-095` before the app was renamed to "Honda TPMS". The renamed version has not been rebuilt, and other firmware is untested.

## Why a custom app
These sensors use 50 us FSK chips. The Flipper's stock Sub-GHz receive modes (async, including Read RAW with any preset) could not pass chips that short; 100 us and longer were fine. This app puts the built-in radio in packet mode instead: the radio does the bit timing at 20 kBaud and syncs on part of the sensor's 23-bit marker, and the app decodes the Manchester data and CRC in software.

Radio settings: 315.000 MHz, 2-FSK, 20 kBaud, RX bandwidth 203 kHz, deviation 25.4 kHz, sync word `0xAE35` (15/16 bits), fixed 17-byte packet. See `honda_tpms.c`.

## Use
1. Build the app (see Build below) and copy it to the Flipper's SD card.
2. Open **Honda TPMS**. It listens on 315.00 MHz.
3. The sensors only transmit while the vehicle is moving, about once a minute. Drive, with the Flipper near the wheels, and IDs appear on screen with pressure, count and last-seen time.
4. Each new burst is appended to `apps_data/honda_tpms/log.csv` on the SD card (`date,time,id,psi,temp_c,flags`).

The 8-hex-digit ID shown is what the Honda TPMS unit stores, byte for byte. Pressure uses raw*0.2 PSI. The temperature field follows rtl_433's formula (raw minus 50, in Celsius) but we did not check it against a thermometer.

## Build
Uses [ufbt](https://github.com/flipperdevices/flipperzero-ufbt). With your Flipper's firmware channel set up: copy this folder, run `ufbt`, and copy `dist/honda_tpms.fap` to `apps/Sub-GHz/` on the SD card.

PC-side check of the decoder against a real captured packet (no Flipper needed):
```
gcc -I. -o pctest tests/pctest.c && ./pctest      # prints: OK ID 1A2B3C4D 35.6 PSI 20 C (a made-up test packet)
```

## Credits and license
- The decoder core `honda_trw_core.h` is a port of the Honda (TRW PPA-GF33) decoder from [rtl_433](https://github.com/merbanan/rtl_433) (`src/devices/tpms_honda.c`, copyright (C) 2026 Benjamin Larsson, GPL-2.0-or-later; see merbanan/rtl_433#3447). Without that work this wouldn't exist.
- The AGC register values are marked in the source as taken from ProtoView's TPMS settings.
- Licensed **GPL-3.0-or-later** (rtl_433's grant is "version 2 or any later version", so this is permitted; it also fits the Flipper SDK's license). Full text in `LICENSE`.
- Research by Romans6 (romans6sec).
