# Wheel control notes (Malak's part)

## Use
Copy `Core/Inc/*.h` and `Core/Src/*.c` into `firmware/stm32/Core/`. Do not copy `tests/stm32f4xx_hal.h` into `Core`.

    /* after all MX_..._Init() */
    if (!wheel_control_init()) Error_Handler();
    while (1) { wheel_control_poll(); /* + Omar's comms */ }

## .ioc requests for Omar
- TIM1-4: Encoder Mode TI1 and TI2, prescaler 0, period 0xFFFF (TIM2: 0xFFFFFFFF). Add an input filter (e.g. 4-8).
- TIM9/10/11: PWM, 20 kHz. With an 84 MHz timer clock: prescaler 0, period 4199.
- Keep PA4-PA7, PB0, PB1, PB12, PB13 free (direction, set up by motor_init).

## Motor data (JGB37-520, RAM Electronics page)
- 12 V, ratio 90:1, encoder 11 PPR, encoder supply 3.3-5 V.
- No-load: 110 RPM (11.5 rad/s), up to 120 mA. Rated: 85 RPM (8.9 rad/s), up to 1 A, 10 kg.cm.
- Maximum torque 15 kg.cm, stall current 2.3 A.

## Assumptions (check them)
- Two L298N modules: IN1/IN2 for direction, PWM on ENA/ENB.
- Ticks per wheel rev = 11 x 4 x 90 = 3960 (from the page, not yet measured).
- Max speed (8 rad/s), PID gains and signs are placeholders.
- Stop means coast (enable low), not active braking.

## Hardware cautions
- PA0 (encoder FR) is also the Black Pill KEY button, which shorts it to GND. Do not press it with the encoder connected.
- PA4-PA7 also go to the optional SPI flash footprint. Fine if no flash chip is soldered.
- Power the encoders from 3V3, not from the L298N 5 V output.
- Stall current is 2.3 A and an L298N channel is rated 2 A: do not hold a motor stalled. Fuse the battery line.

## ISR / DMA safety
- motors_set_target, motors_stop and the two getters copy all 4 values with IRQs briefly disabled, and restore PRIMASK.
- A motors_stop() that arrives during a PID update is not overwritten by that update.
- wheel_control_update must have one caller only (main loop or one timer ISR).
- With a timer ISR, the FPU is used in interrupt context; HAL startup normally enables lazy stacking.
- Nothing blocks. The DMA buffers belong to Omar's code; hand over only CRC-checked, fully decoded floats.
- The 200 ms timeout is in comms. If the main loop hangs while the PID runs in an ISR, that timeout never fires.
  Use the main-loop option, or add the independent watchdog (IWDG).
- A disconnected or reversed encoder drives that motor to ROBOT_MAX_DUTY. There is no stall detection.

## Bring-up, wheels OFF the ground
1. Set ROBOT_MAX_DUTY to 0.3.
2. Turn each wheel forward by hand: its tick count must go up. If not, flip its ROBOT_ENCODER_SIGNS entry.
3. Call motor_set_duty(wheel, 0.2f) after wheel_control_init, without calling poll: the wheel must turn forward.
   If not, flip its ROBOT_MOTOR_SIGNS entry. Do steps 2 and 3 before closing the loop.
4. Turn a wheel 10 turns by hand: ticks / 10 should be about 3960. If not, set ROBOT_TICKS_PER_REV to what you measured.
5. Fixed target, no serial: `float t[4] = {4, 4, 4, 4}; motors_set_target(t);` then poll.
6. Tune: KI = 0, adjust KF then KP, then add KI. Watch speeds with Live Expressions.
7. Restore ROBOT_MAX_DUTY and measure the maximum speed on the ground.

At 3960 ticks/rev and 200 Hz, one tick is about 0.32 rad/s, so measured speed is still coarse at low speed.
Lower ROBOT_SPEED_FILTER_ALPHA if needed.

## Wiring (per motor)
| Wheel | IN1 | IN2 | PWM to EN | Encoder |
|---|---|---|---|---|
| FL | PA4 | PA5 | PA2 (module 1 ENA) | PA8, PA9 |
| FR | PA6 | PA7 | PA3 (module 1 ENB) | PA0, PA1 |
| RL | PB0 | PB1 | PB8 (module 2 ENA) | PB4, PB5 |
| RR | PB12 | PB13 | PB9 (module 2 ENB) | PB6, PB7 |

Motor: red and white to the L298N output pair. Encoder: blue to 3V3, black to GND, yellow (A) and green (B) to the two
timer pins (order only changes the sign). Colours vary between sellers, so check the labels on the motor board.
Common ground between battery, both L298N modules and the Black Pill.
