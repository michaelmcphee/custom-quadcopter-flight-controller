# STM32 Quadcopter Flight Controller

This project is a custom-built flight controller for a 5-inch quadrotor drone. The system is designed, implemented, and validated from scratch, including hardware, firmware, and control algorithms.

The goal is to demonstrate stable manual flight using a fully custom embedded flight controller based on an STM32 microcontroller.

## Project Scope

The drone uses off-the-shelf components for propulsion and structure, while all control electronics and firmware are custom developed.

### Custom-built components
- Flight controller PCB (KiCad design)
- Embedded firmware (STM32)
- IMU sensor integration
- Receiver signal processing
- Motor control outputs (ESC interface)
- Attitude estimation and stabilization control

### Off-the-shelf components
- 5-inch carbon fiber frame
- Brushless motors and ESCs
- LiPo battery system
- Radio transmitter and receiver

## Key Features

- Real-time IMU-based attitude estimation
- Closed-loop PID stabilization control
- Manual RC flight mode
- Failsafe handling on signal loss
- Full hardware bring-up and bench validation

## Development Approach

The project is structured into staged phases:
1. System design and PCB development
2. Procurement and fabrication
3. Assembly and bench testing
4. Flight testing and tuning
5. Documentation and release

Each phase includes verification tests before progressing to flight.

## Repository Contents

- `/hardware` – PCB design files (KiCad), schematics, and layout
- `/firmware` – STM32 embedded firmware source code
- `/mechanical` – CAD models for mounting and integration
- `/docs` – design notes, diagrams, and build documentation
- `/logs` – test data and development notes

## Status

In development (June–September 2026)

Initial focus: hardware design and firmware architecture.

## Goals

- Achieve stable manual hover
- Validate custom flight controller hardware in real flight conditions
- Build a complete embedded systems portfolio project