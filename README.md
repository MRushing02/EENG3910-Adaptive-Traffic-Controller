# Adaptive Four-Way Traffic Light Controller

**University of North Texas**

**Course:** EENG 3910 - Embedded System Design

## Project Overview

This project implements an adaptive four-way traffic light intersection using the STM32 NUCLEO-L476RG microcontroller. Four infrared break-beam sensors detect vehicles approaching the intersection, allowing the controller to adjust traffic signal timing based on vehicle presence.

North and South traffic operate as one signal group, while East and West traffic operate as a second signal group. Each approach has an independent vehicle detector.

## Hardware

- STM32 NUCLEO-L476RG
- Four Treedix IR break-beam sensor pairs
- Four red LEDs
- Four yellow LEDs
- Four green LEDs
- Twelve 470-ohm resistors
- Two breadboards
- Jumper wires

## Software

- STM32CubeMX
- STM32CubeIDE
- Embedded C
- STM32 HAL libraries
- PuTTY serial terminal

## System Operation

The controller uses a six-state finite state machine to manage traffic signal transitions. A TIM3 hardware interrupt provides a 10 ms timing reference for signal timing and sensor sampling.

Vehicle detection influences the duration of each green phase. Minimum and maximum green times are enforced to maintain predictable operation and prevent one road from permanently holding the green signal.

| Signal phase | Duration |
|---|---|
| Minimum green | 8 seconds |
| Maximum green | 15 seconds |
| Yellow | 2 seconds |
| All-red clearance | 1 second |

Sensor stabilization reduces unwanted input changes, while vehicle request latching allows detected traffic requests to be remembered until the appropriate direction receives a green signal.

## GPIO Configuration

| Function | STM32 pin |
|---|---|
| North/South Red | PA10 |
| North/South Yellow | PB3 |
| North/South Green | PB5 |
| East/West Red | PB4 |
| East/West Yellow | PB10 |
| East/West Green | PA8 |
| North Sensor | PA0 |
| South Sensor | PA1 |
| East Sensor | PA4 |
| West Sensor | PB0 |

## UART Communication

USART2 is configured at 115200 baud, 8 data bits, 1 stop bit, and no parity.

The serial terminal provides information about the current traffic signal state, vehicle detection, and stored traffic requests. Pressing S requests the current system status.

## Running the Project

1. Download or clone this repository.
2. Import the project into STM32CubeIDE.
3. Connect the NUCLEO-L476RG through USB.
4. Connect the LEDs and IR sensors according to the GPIO configuration.
5. Build and program the microcontroller.
6. Open PuTTY to monitor system operation.
7. Interrupt the infrared beams to simulate vehicle presence.

## Course Concepts Applied

- GPIO input and output
- Hardware timers
- Interrupt handling
- UART communication
- Digital sensor processing
- Finite state machines
- Embedded hardware and software integration

## Project Status

The core traffic light controller, vehicle sensors, LED outputs, and timer-based operation have been implemented and tested on physical hardware.

This project was completed individually as the final project for EENG 3910.
