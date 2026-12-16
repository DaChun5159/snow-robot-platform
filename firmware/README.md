# Snow Robot Base Firmware

STM32F4 lower-controller firmware for the tracked snow-removal robot.

## Active build target

- Keil target: `Diff_Car`
- Motion model: two-track differential/skid steering
- Motor driver: KYDAS4860-2E, general extended-frame CAN protocol
- CAN bitrate in firmware: 500 kbit/s
- Driver address in firmware: 1

## Control behavior

1. Power-on leaves the KYDAS driver under the directly-wired C7 RC receiver.
2. Pressing START on the PS2 controller requests STM32 CAN takeover.
3. During CAN takeover, all speed frames pass the emergency-stop, software-stop,
   voltage and CAN-health gate before transmission.
4. Pressing START again, or losing the USB PS2 connection, sends one zero-speed
   frame and then stops CAN traffic so the driver can return to RC control.
5. ROS/serial commands time out after 500 ms. The C7 RC path is unaffected.

Configure the C7 receiver's fail-safe outputs to neutral on both drive channels.

## Safety changes in this copy

- Moved CAN speed transmission behind `Turn_Off()`.
- Added a 300 ms CAN-feedback watchdog and TX-mailbox failure counter.
- Rejected stale wheel-speed feedback when CAN is inactive or timed out.
- Separated USART1 and USART3 frame parser state.
- Removed periodic blocking delays from CAN speed transmission.
- Rejects unimplemented ADC vehicle profiles 6-8 and prevents zero-parameter arithmetic.
- Removed boot-time CAN enable on the V1.0 hardware path.
- Corrected voltage warnings and APP power indication for the regulated 12 V auxiliary rail.

## Build and release

Open `USER/WHEELTEC.uvprojx` in Keil MDK and select `Diff_Car`. The clean copy was verified with ARM Compiler 5.06 update 7. Build artifacts
belong in `OBJ/` and must not be committed. Put reviewed release binaries in
`release/` together with their build date and SHA-256 checksum.

`release/legacy/Diff_Car_2025-12-17_unmodified.hex` is the original binary and
does **not** include the changes in this source tree.

See `CONFIGURATION_REQUIRED.md` before compiling or moving the vehicle.
