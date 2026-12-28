# Power stage sizing

Calculated on paper from the datasheets named below. Nothing was simulated as a circuit, built or tested.

## Load
24 V supply. The simulated swing-up peaks at 9.4 A in the motor and 74 W (3.1 A) from the supply. This comes from the project's own simulation with its placeholder masses.

## Input: U8, Q7, U9, Q8, RS4
**Ideal diode (LM74700-Q1).** Blocks a reversed supply and stops current flowing back. Q7 loses about 65 mW at 3.1 A, using 6.8 mohm for the CSD18563Q5A. TI suggests a gate threshold of 2 V at most. Q7 can reach 2.4 V, which the roughly 13 V gate drive covers.

**Hot swap (LM5069-2).** Limits the inrush into C1 and C2 and disconnects on a fault.

| Setting | Formula (TI LM5069 datasheet) | Result |
|---|---|---|
| Current limit | 55 mV / RS4 (48.5 to 61.5 mV) | 5.5 A (4.85 to 6.15 A) |
| Power limit | R38 = 1.3e5 x RS4 x (P - 1.18 mV x V / RS4) | 25 W with 27.4 k at 32 V |
| Start time for 720 uF | C/2 x (V^2/P + P/I^2) | 9.4 ms at 25.2 V |
| Fault timer | C62 x 4 V / 85 uA | 22 ms (15 ms worst case) |
| Undervoltage | R35 to R37, 2.5 V threshold, 21 uA hysteresis | on at 19.1 V, off at 17.1 V |
| Overvoltage | same divider | off at 32.2 V, on again at 30.1 V |

The text copy of the datasheet garbled the power-limit formula. The form above reproduces TI's own example (15.8 k for 39.23 W at 4 mohm).

Q8 heating: 25 W x 1.3 C/W junction to case is at most 33 C above the case. Not checked: Q8's safe operating area graph, because only the text of the datasheet was readable.

## Brake chopper: U12, U13, Q9
The ideal diode stops the arm's energy from going back to the supply, so it charges C1 and C2 instead. An upper bound: the arm falling from upright to hanging releases 2.67 J (link masses from `params.m`). With no losses, that would lift the 24 V bus to about 89 V, which is above every rating here.

- Turns on at 1.242 V x (1 + 100/4.75 + 100/220) = 28.0 V and off 1.5 V lower, at 26.5 V.
- The reference tolerance moves the turn-on point between 27.2 and 28.7 V, so it stays above a 24 V +5% supply and below the overvoltage cut-off.
- A 10 ohm resistor draws 2.8 A and 78 W at 28 V. All 2.67 J would take about 35 ms.
- Example resistor, off the board: Vishay RH05010R00FE02, 50 W on a heat sink.
- It is hardware only, but it needs the 3.3 V and 5 V logic supplies.

## Supplies
| Rail | Source | Notes |
|---|---|---|
| +5V | Buck inside the DRV8323RS, 600 mA | Encoders and Hall sensors only. 0.765 x (1 + 54.9/10) = 4.96 V |
| V5_LOGIC | LM5164, 1 A | 1.2 x (1 + 158/49.9) = 5.00 V, 396 kHz, 0.30 A ripple. Starts at 16.5 V |
| +3V3 | AP2112K, linear | Kept linear so that the ADC supply stays quiet. About 0.2 W lost at an estimated 150 mA |
| VDDA | +3V3 through FB1 | Now also the reference of the motor current amplifiers, so they and the ADC share it |

Two separate 5 V converters mean a shorted encoder cable cannot reset the microcontroller.

## Snubbers and gate resistors
R56 to R58 (2.2 ohm) and C74, C75, C81 (1 nF) are starting values. They are normally tuned by measuring the ringing on a real board. Loss is about 12 mW each. There are no gate resistors, because the DRV8323RS sets the gate current in its registers.

## Sources
TI datasheets: LM74700-Q1, LM5069, INA238, TLV3012, UCC27517A, LM5164, DRV8323, CSD18563Q5A. Vishay: WSK (30108), RH series. NorComp drawing 684M5W5203L461.
