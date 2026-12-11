# Programmable Digital Controller for a Synchronous Buck Converter

## Overview

This project implements and analyses a synchronous buck converter using MATLAB, with a digitally implemented Proportional-Integral (PI) controller for closed-loop output voltage regulation.

The project compares open-loop and closed-loop converter performance under varying input voltage and load conditions using a switching-level mathematical model.


## Objectives

- Model the switching behaviour of a synchronous buck converter.
- Implement a digital PI feedback controller.
- Generate complementary PWM signals with dead-time insertion.
- Analyse output voltage regulation under input and load disturbances.
- Compare open-loop and closed-loop control performance.

## System Specifications

| Parameter | Value |
|---|---:|
| Nominal input voltage | 12 V |
| Reference output voltage | 5 V |
| Switching frequency | 50 kHz |
| Inductance | 1 mH |
| Capacitance | 220 µF |
| Initial load resistance | 10 Ω |
| Final load resistance | 5 Ω |
| Dead time | 400 ns |

## Methodology

1. Developed a mathematical switching model of a synchronous buck converter.
2. Implemented a digital PI controller using proportional and integral control.
3. Generated complementary PWM signals for high-side and low-side switching.
4. Incorporated dead-time compensation and duty-cycle saturation.
5. Applied input voltage variations (12 V, 10 V and 14 V).
6. Applied load variations (10 Ω and 5 Ω).
7. Compared open-loop and closed-loop output voltage, duty cycle and inductor current.

## Simulation Results

The closed-loop controller maintained an output close to the 5 V reference under all four simulated operating conditions.

| Performance metric | Open-loop | Closed-loop |
|---|---:|---:|
| Mean steady-state voltage error | 0.65123 V | 0.00330 V |
| Mean absolute percentage error | 13.02% | 0.066% |

**Reduction in mean steady-state voltage error: 99.49%**


## Results and Visualisation

The `Results` folder contains:

- Output voltage comparison
- Duty cycle comparison
- Inductor current comparison
- Input voltage variation
- Load resistance variation
- Closed-loop voltage error

The simulation generates six plots and exports CSV and MAT files containing the simulation results.

## Limitations

This project uses a simplified switching-level mathematical model. It does not include transistor-level device modelling, parasitic effects or hardware validation. Results are simulation-based.

## Author

Developed as an independent power electronics and digital control simulation project.
