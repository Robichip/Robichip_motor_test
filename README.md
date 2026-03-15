# Rbichip Motor Test Firmware

This repository contains the firmware for motor control testing, based on the **STM32 Motor Control SDK (MCSDK) v6.4.1**. The project is designed for the **STM32G431CBUx** microcontroller, leveraging its advanced analog peripherals and mathematical acceleration features for high-performance Field Oriented Control (FOC).

## Project Overview

The project is a specialized test firmware for motor drivers and PMSM (Permanent Magnet Synchronous Motor) systems. It includes both the standard MCSDK-generated FOC control loop and custom self-test diagnostic routines to verify hardware integrity before full motor operation.

### Key Features
- **Control Strategy**: Sensorless Field Oriented Control (FOC).
- **Speed/Position Feedback**: State Observer (STO) with PLL.
- **Current Sensing**: Internal Current Sensing (ICS) utilizing STM32G4 internal OpAmps and ADCs.
- **Math Acceleration**: Uses the hardware **CORDIC** engine for efficient trigonometric calculations.
- **Diagnostics**: Custom self-test routines for:
  - **UVW Phases**: Connection and toggle verification (PB3, PB4, PB5).
  - **Current Sensors (Isns)**: Bidirectional current sensor offset and range validation (PB14, PB15).
  - **Temperature Sensor (Tsns)**: ADC value validation for thermal protection.
- **Communication**: USART3 with DMA for real-time monitoring and debugging.

## Hardware Specifications
- **Microcontroller**: STM32G431CBUx
- **Timers**: 
  - `TIM1`: High-frequency PWM generation for motor control.
- **Analog**:
  - `ADC1` & `ADC2`: Phase current, bus voltage, and temperature measurement.
- **IO Pins (Test Points)**:
  - Phase U Test: `PB3`
  - Phase V Test: `PB4`
  - Phase W Test: `PB5`
  - Current Sense U: `PB15`
  - Current Sense V: `PB14`

## Software Requirements
- **STM32CubeIDE**: Recommended version 1.15.0 or later.
- **STM32 Motor Control SDK (MCSDK)**: v6.4.1-Full.
- **STM32CubeMX**: Integrated within IDE or standalone for `.ioc` configuration.

## Project Structure
- `firmware/inittest/`: Main project directory.
  - `Src/main.c`: Application entry point with custom diagnostic logic.
  - `Src/mc_tasks.c`: Motor control task management.
  - `Inc/mc_config.h`: MCSDK configuration and handler declarations.
  - `STM32CubeIDE/`: Project files and linker scripts (`STM32G431CBUX_FLASH.ld`).
  - `Drivers/`: STM32 HAL and CMSIS drivers.

## Getting Started
1. Clone the repository.
2. Open **STM32CubeIDE**.
3. Import the project from `firmware/inittest/STM32CubeIDE/`.
4. Build the project to generate the `.elf` or `.bin` file.
5. Flash the firmware to your STM32G431 target board.

## Diagnostic Logic
The firmware performs a startup self-check:
1. **Voltage Check**: Ensures the Isns center point is within a valid range (approx. 1.65V for bidirectional 3.3V systems).
2. **Phase Toggle**: Briefly toggles test pins to verify driver activation.
3. **Sensor Validation**: Checks if the temperature sensor ADC values are within a realistic range.

---
*Note: This project is part of the Rbichip motor control testing suite.*
