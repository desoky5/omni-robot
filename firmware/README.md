# Firmware (STM32)

Shared working notes for **Omar** and **Malak Boshra**. The [root README](../README.md) describes the whole robot; this file
covers only what runs on the STM32, who does what, and where the two parts meet.

Labels used below: **[Spec]** is already written in the root README. **[Proposal]** is a suggestion neither of you has
agreed yet. Section 6 lists the decisions, made and still open.

## 1. What the firmware does

1. Receives a target speed for each of the 4 motors over serial.
2. Runs a PID on each motor to hold that speed.
3. Reads the 4 encoders.
4. Sends the odometry data back over serial.

```mermaid
flowchart LR
    PI["Raspberry Pi<br/>ROS 2 bridge"]
    subgraph STM["STM32"]
        COM["Serial communication<br/>(Omar)"]
        CTL["PID, motors, encoders<br/>(Malak)"]
    end
    HW["4 motor drivers,<br/>motors and encoders"]
    PI -- "target speeds" --> COM
    COM -- "target speeds" --> CTL
    CTL -- "ticks, measured speeds" --> COM
    COM -- "odometry data" --> PI
    CTL -- "PWM, direction" --> HW
    HW -- "encoder A/B" --> CTL
```

## 2. Who does what

| | Omar: communication | Malak: motors and encoders |
|---|---|---|
| Owns | UART setup, receiving and sending frames, CRC check, protocol messages | Motor PWM and direction, encoder reading, speed measurement, PID and its tuning |
| Gives the other | The latest target speed per wheel | Encoder ticks and measured speed per wheel |
| Can test alone with | A PC and a USB-serial adapter, using fake encoder values | Fixed target speeds set in code, no serial link needed |

Agree together before changing: the shared interface (section 3), the pin map (section 5), and anything in the serial protocol.

### Files and owners

Inside `firmware/stm32/`, which is the full CubeIDE project (`omni_firmware.ioc`). `wheel_test/` is a separate motor-only
test project. Each `.c` module has a matching `.h` with the same owner.

| File | What it does | Owner |
|---|---|---|
| `protocol.c` | Builds and reads message frames, checks the CRC | Omar |
| `uart_link.c` | Sends and receives bytes over UART with DMA | Omar |
| `comms.c` | Handles commands, sends feedback, detects the 200 ms timeout | Omar |
| `tests/test_protocol.c`, `test_uart_link.c`, `test_comms.c` | PC tests for the three modules above | Omar |
| `tests/pi_link_test.py` | Talks to the STM32 from the Pi and checks the link rules | Omar |
| `tests/sim_stm32.c` | A simulated STM32 on a PC, for trying the Pi side without hardware | Omar |
| CubeMX `.ioc` file | Pins, timers and UART setup | Omar |
| `motor.c` | PWM, direction and stop | Malak |
| `encoder.c` | Tick counts and measured speed | Malak |
| `pid.c` | PID calculation for one wheel | Malak |
| `wheel_control.c` | Runs the PID loop on all 4 wheels | Malak |
| `robot_config.h` | Wheel order, units, limits, ticks per revolution | Both |
| `main.c` | Starts everything and connects the two parts | Both |

Only Omar edits the `.ioc` file and regenerates code from it. Malak tells Omar which timers and pins the motors and encoders
need.

## 3. Where the two parts meet

Only this data crosses between the two parts. Every array uses the same wheel order: **FL, FR, RL, RR** **[Spec]**.

| Data | From → to | Type | Unit |
|---|---|---|---|
| Target wheel speed | Omar → Malak | 4 × `float` | rad/s, at the wheel |
| Measured wheel speed | Malak → Omar | 4 × `float` | Same unit as the target |
| Encoder ticks, running total | Malak → Omar | 4 × `int32_t` | ticks |
| Stop | Omar → Malak | call | Motors go to zero |

**[Proposal]** The interface as C functions, written by Malak and called by Omar's code:

```c
void motors_set_target(const float speed[4]);
void motors_stop(void);                /* zero output and reset the PID integrators */
void encoders_get_ticks(int32_t ticks[4]);
void encoders_get_speed(float speed[4]);
```

**[Proposal]** Rules for both sides:

- Speeds are at the **wheel**, after the gearbox, not at the motor shaft.
- Positive means the wheel drives the robot **forward**. Malak handles the mirrored left and right motors, so nobody else
  has to flip signs. Ticks count up in the same direction.
- Serial and PID run at different rates, so copy all 4 values together. The PID must never use half of an old command and
  half of a new one.
- Serial code must not block the PID loop.

## 4. Serial link **[Spec]**

The full definition is in [section 4 of the root README](../README.md#4-pi--stm32-serial-protocol-v1). In short:

- USART6 at 115200 baud, DMA receive and send. The main loop reads the DMA buffer and must never stall for 22 ms.
- Frame: `AA 55 | TYPE | LEN | PAYLOAD | CRC16`, little endian.
- `CMD_WHEEL_VEL` (Pi to STM32) arrives at 50 Hz with 4 target speeds. `FEEDBACK` (STM32 to Pi) goes out at 100 Hz with
  time, 4 tick counts and 4 measured speeds.
- The STM32 stays silent until it receives `HELLO`, and again after 1 s without a valid frame.
- After `CMD_STOP` it ignores speed commands until a new `HELLO`.
- Any protocol change must be made in the Python side too, and it bumps the version.

**Safety:** motors go to zero if no CRC-valid command arrives for **200 ms**. **[Proposal]** Omar's code detects the timeout
and calls `motors_stop()`; Malak's code makes the stop work. Test this together before the robot drives on the ground.

### Testing the link on the board

**Not done yet:** so far the link has only been tested on a PC. The command for each PC test is at the top of its file.

1. Disconnect the motor battery. Program the board with an ST-Link, and leave the board's USB cable unplugged.
2. Connect the Pi: pin 8 (TX) to PA12, pin 10 (RX) to PA11, pin 6 to GND. Set up the Pi UART as in the root README.
3. On the Pi, run `python3 pi_link_test.py /dev/serial0 --check`. Every line must say `PASS`. The motors stay at zero.
4. Run it without `--check` and turn each wheel forward by hand. Only that wheel's ticks must change, and they must go up.
5. Do Malak's bring-up steps in `stm32/NOTES.md`, then try `--speed 2 2 2 2` with the wheels **off the ground**.
6. While the wheels turn, unplug the Pi's TX wire: they must stop within 200 ms.

## 5. Hardware

**[Spec]** STM32F401 Black Pill, 4 DC gear motors with quadrature encoders, 4 Mecanum wheels in the X roller layout,
PID at about 200 Hz, motor PWM at about 20 kHz. The motor driver is only an example so far (TB6612).

**[Proposal]** Pin map. Check it in STM32CubeMX and against the Black Pill pinout before wiring.

| Function | Peripheral | Pins | Owner |
|---|---|---|---|
| Encoder FL | TIM1 | PA8, PA9 | Malak |
| Encoder FR | TIM2 | PA0, PA1 | Malak |
| Encoder RL | TIM3 | PB4, PB5 | Malak |
| Encoder RR | TIM4 | PB6, PB7 | Malak |
| PWM, 4 motors | TIM9 CH1/CH2, TIM10, TIM11 | PA2, PA3, PB8, PB9 | Malak |
| Motor direction | GPIO | Any free pins | Malak |
| Link to the Pi | USART6 | PA11 (TX), PA12 (RX) | Omar |

- USART1 on PA9/PA10 clashes with encoder TIM1, and USART2 on PA2/PA3 clashes with TIM9. That is why USART6 is proposed.
  PA11/PA12 are also the board's USB data pins, so the USB port can't be used for data at the same time.
- The usual I2C1 pins (PB6/PB7 or PB8/PB9) are taken here, so the later IMU needs a different I2C peripheral.
- The STM32 is a 3.3 V part. Check the encoder output voltage before connecting it: 5 V signals need 5 V-tolerant pins or
  level shifting.

## 6. Open points

| # | Question | Who | Notes |
|---|---|---|---|
| 1 | RPM or rad/s on the serial link? | Both | **Chosen:** rad/s, to match the protocol and ROS 2. Malak can convert to RPM inside the PID: `RPM = rad/s × 60 / (2π)` |
| 2 | What does "odometry" on the serial link contain? | Omar | The root README sends ticks and wheel speeds, and the Pi computes the robot's x, y and heading. Proposal: keep that |
| 3 | Is the STM32 accepted instead of the Arduino Uno? | Omar | **Decided:** yes, approved |
| 4 | Motor driver model | Malak | Decides the direction pins and PWM wiring |
| 5 | Encoder ticks per wheel revolution, gear ratio, encoder voltage | Malak | Measure ticks by turning a wheel by hand. The Pi also needs this number for odometry |
| 6 | Maximum wheel speed under load | Malak | The Pi needs it to limit commands |
| 7 | Toolchain (STM32CubeIDE, PlatformIO, ...) | Both | Use the same one, so the project opens on both laptops |

## 7. Suggested order of work **[Proposal]**

1. **Together:** settle point 7 and confirm the pin map.
2. **Omar:** frames in and out with fake encoder data. **Malak:** one motor with encoder and PID, then all four.
3. **Together:** join the two parts with the wheels **off the ground**. Check wheel order, signs, and the 200 ms stop by
   unplugging the serial cable.
4. **Together:** connect to the ROS 2 bridge on the Pi, then drive on the ground.

The course deadline is **30 December 2026**.

## 8. Working on the `firmware` branch

All firmware work happens on the `firmware` branch and stays inside this folder. The root README plans the STM32 project
in `firmware/stm32/`.

First time:

```
git clone https://github.com/desoky5/omni-robot.git
cd omni-robot
git switch firmware
```

Every time:

```
git pull --rebase
# work, then:
git add firmware
git commit -m "feat: short description"
git push
```

- Pull before you start and push small commits, since you both share this branch.
- Avoid editing the same file at the same time. The CubeMX `.ioc` file is hard to merge, so only Omar changes it.
- `firmware` goes into `main` through a pull request once the two parts work together.
