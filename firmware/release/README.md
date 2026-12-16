# Firmware releases

- `Diff_Car_2026-09-17_safety-can-v1.hex`: final build from this source tree with Keil ARM Compiler 5.06 update 7; 0 errors and 0 warnings.
- `Diff_Car_2026-09-17_build.log`: full rebuild log.
- `legacy/Diff_Car_2025-12-17_unmodified.hex`: original binary copied from the source archive; it does not contain the safety changes.

Confirmed settings: KYDAS CAN 500 kbit/s, rated motor speed 3000 rpm, existing vehicle geometry/reduction parameters, and a regulated 12 V STM32 supply. Confirm KYDAS address 1 from the first CAN feedback test before ground motion.
