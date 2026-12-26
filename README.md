# WS281xReceiver
A library to decode and forward the WS281x protocol.

## Overview

This library provides classes for handling WS281x LED signals on RP2040 microcontrollers, enabling reception, processing, and transmission of LED data.

### Classes

* **LEDReceiver**: This class handles the reception and processing of LED data from WS281x signals. It manages the connection state (Online, Offline, Error, DataMissing, Unknown), detects data changes, and provides methods to access the current state and check for data updates. The class uses a WS281xProcessor instance for low-level signal processing and includes mechanisms for reconnection and error handling.

* **WS281xProcessor**: Class for processing WS281x LED signals on RP2040 microcontrollers. It handles signal reception and repetition using PIO state machines, manages DMA transfers for efficient data gathering, and provides callback mechanisms for data reception and error handling.

* **WS2812Sender**: Class for sending WS2812 LED data using PIO on RP2040 microcontrollers. It initializes a PIO state machine to output LED signals on a specified pin and provides methods to set the color of a status LED in RGB or HSV formats.

## Usage

```cpp
#include "LEDReceiver.h"

const uint LEDS = 2;                      // LEDs used by this module
uint8_t ledData[LEDS * 3];
LEDReceiver* receiver;

void setup() {
  // the LEDs behind the skipped ones are forwarded to pin 14, the first LED of the output is the status LED
  receiver = new LEDReceiver(ledData, LEDS, LEDS - 1, 15, 14);
}

void loop() {
  receiver->loop();
  if (receiver->hasDataChanged()) {       // reading resets the flag, call it only once per loop()
    // use ledData
  }
}
```

Requires an RP2040 with the Arduino-Pico core (earlephilhower).

A module can read 1 to 10, 12, 14, 16, 18, 20, 24, 28 or 32 LEDs. Other values stop the program with a message, this can be checked at compile time:

```cpp
#include "WS281xProcessor.h"
static_assert(WS281xProcessor::isSupportedLedCount(LEDS), "number of LEDs is not supported");
```

## Release notes

### 1.2.0

- Up to 32 LEDs can be read, the maximum was 10 before.
- New: `WS281xProcessor::isSupportedLedCount()`

### 1.1.1

- No hang after a frame which ends within the data of an LED.
- No crash at startup if old data are left in the PIO.
- Only complete frames with the correct assignment to the LEDs are delivered, also if interrupts were blocked, e.g. by writing the flash. After an error the next frame is only used for synchronization.
- Fixed a heap overflow, the reconnect filter and the error reporting.
- `delete` of a receiver stops interrupts and DMA first.
- The public interface is unchanged.

Known limitation: if interrupts are blocked for a long time, the LEDs may originate from two successive frames. The assignment to the LEDs is still correct.

# License / Lizenz #
EN: This module is licensed under the Business Source License 1.1 (BSL). Non-commercial use is permitted. Commercial use requires prior authorization. On December 31 2035 this code will convert to LGPL-2.1. See LICENSE.txt for details.

DE: Dieses Modul ist unter der Business Source License 1.1 (BSL) lizenziert. Eine Nutzung für nicht-kommerzielle Zwecke ist gestattet. Für kommerzielle Nutzungen ist eine Genehmigung erforderlich. Am 31. Dezember 2035 wird dieser Code automatisch unter die LGPL-2.1 gestellt. Details finden Sie in der LICENSE.txt Datei.
