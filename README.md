# Bare-Metal I²C- & BME280-Treiber (TM4C123, ARM Cortex-M4)

Eigener I²C-Treiber + BME280-Sensortreiber in C auf Register Ebene.
Kein HAL, kein DriverLib - nur Datenblatt.

## Features
- I²C-Master mit Fehlerbehandlung und Bus-Recovery
  (9 Clock-Pulse, STOP-Sequenz, Reinitialisierung)
- BME280-Treiber mit Datenblatt-Kompensation
  (Aktuell nur Temperatur)


## Aufbau
- `I2C.c/h` – Treiber
- `BME280.c/h` – Sensor + Kompensation
- ...

## Status
In Entwicklung. Geplant: Unit Tests,
Logic-Analyzer-Validierung der Bus-Recovery

## Hardware
- TM4C123GH6PM LaunchPad
- BME280
- Logic Analyzer (sigrok/PulseView)