# IoT-Based Child Tracking and Monitoring System

An ESP32-based GPS and GSM tracking prototype that reads location data from a NEO-6M GPS module and sends status or location information through a SIM800L 2G modem.

## Features

- Reads GPS position, speed, date, and time from a NEO-6M module
- Diagnoses SIM800L modem, SIM card, signal, and network registration status
- Automatically retries network selection for unregistered, denied, or searching states
- Searches supported 2G bands without assuming a fixed local frequency
- Sends diagnostic SMS messages and GPS coordinates
- Provides serial commands for SMS testing, GSM diagnostics, and tower scanning

## Hardware

- ESP32-WROOM-32 DevKit V1
- NEO-6M GPS module
- SIM800L GSM modem
- Active GPS antenna
- GSM antenna
- Stable 4.0 V supply for the SIM800L

## Wiring

| ESP32 | Peripheral |
| --- | --- |
| GPIO16 | GPS TX |
| GPIO17 | GPS RX |
| GPIO26 | SIM800L TX |
| GPIO27 | SIM800L RX |
| GPIO25 | SIM800L RST |
| GND | GPS GND, SIM800L GND, ESP32 GND |

Do not power the SIM800L directly from an ESP32 GPIO or the ESP32 3.3 V rail. Use a supply rated for burst GSM currents and connect all grounds together.

## Software Setup

1. Install PlatformIO.
2. Copy `src/config.h.example` to `src/config.h`.
3. Set `TARGET_PHONE_NUMBER` in `src/config.h`.
4. Build and upload with PlatformIO.

```bash
pio run --target upload
pio device monitor
```

The serial monitor uses 115200 baud.

## Serial Commands

| Command | Action |
| --- | --- |
| `GSM` | Run modem, SIM, signal, and network diagnostics |
| `SCAN` | Query supported bands and scan nearby 2G towers |
| `TESTSMS` | Send a modem SMS test message |
| `SEND` | Send the latest valid GPS coordinates |
