# Hardware configuration

Confirmed with the vehicle owner on 2026-09-17:

| Item | Configured value | Status |
|---|---:|---|
| KYDAS CAN bitrate | 500 kbit/s | Confirmed |
| Rated motor speed | 3000 rpm | Confirmed |
| Effective track spacing | Current ADC-selected profile | Confirmed against vehicle |
| Wheel/sprocket diameter | Current ADC-selected profile | Confirmed against vehicle |
| Reduction ratio | Current ADC-selected profile | Confirmed against vehicle |
| STM32 power source | Regulated 12 V from the 48 V traction system | Confirmed |
| STM32 auxiliary stop threshold | 10.0 V | Configured |
| STM32 auxiliary warning/recovery | 10.5 V / 11.0 V | Configured |

The STM32 voltage field reports the regulated 12 V auxiliary rail. It does not
represent 48 V traction-battery state of charge.

The source currently uses KYDAS address 1. Confirm the address from the first
successful CAN feedback test before ground motion.
