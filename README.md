# CYT4BB7 Wheel-Leg Balance Car

这是一个基于 CYT4BB7 的轮腿平衡车工程。当前项目已经完成硬件适配层、IMU raw polling 姿态输出、电机小驱逻辑映射、2ms 控制节拍、balance PD 主环和低增益 speed PI 漂移抑制的 bring-up。

`reference/` 目录保留旧 TC264 轮腿平衡车参考代码，只作为移植参考，不直接参与当前工程编译。

## Hardware

- MCU: CYT4BB7
- IMU: 逐飞 IMU660RC
- Motor driver board: CYT2BL3 small driver, through existing UART protocol wrapper
- Motor driver UART: `UART_4`
- UART baudrate: `460800`
- UART pins: `UART4_TX_P14_1`, `UART4_RX_P14_0`
- Brushless motor direct pins, if using direct control later: A `P08_1`, B `P08_2`, DIR `P05_3`, PWM `P05_2`
- Motor: BDS3260
- Servo: BDS300 channels are disabled by default until the actual servo pins are confirmed.

## Project Layout

- `user/main_cm7_0.c`: CM7_0 entry and main loop.
- `user/cm7_0_isr.c`: interrupt handlers, including PIT tick and UART4 receive callback path.
- `control/`: hardware adapters and bring-up control code.
- `code/small_driver_uart_control.*`: existing motor small-driver UART protocol implementation.
- `libraries/`: SDK, zf drivers, and device drivers.
- `reference/`: old TC264 wheel-leg reference code.
- `iar/`: IAR project files. Debug output folders are ignored by Git.

## Control Status

The current control is intentionally still a bring-up controller:

- 2ms PIT control tick on `PIT_CH0`.
- PIT ISR only sets `control_2ms_flag`.
- Main loop calls `control_2ms_task()`.
- `imu_adapter_update()` runs every 2ms.
- `control_core_2ms_task()` runs every 2ms.
- `Leg_UpdateTarget()` and `Leg_ApplyIK()` run about every 8ms.
- Motor command output/stop is applied every 2ms.
- Debug serial output is divided by `CONTROL_DEBUG_PRINT_DIV = 25`, about 50ms.

Current IMU mode:

- `IMU_ADAPTER_USE_QUATERNION_MODE = 0`
- Raw acc/gyro polling is used.
- Pitch gyro is mapped as `-gy`.
- Startup static calibration uses 500 accepted 2ms samples.
- Fused pitch uses complementary filtering.

Current motor mapping has been tested with logical wheel commands:

- Logical `L+ R+` means both wheels move forward.
- Logical speed is positive when the car moves forward.
- Physical command mapping is implemented in `control/motor_adapter.c`.

## Current Bring-Up Parameters

The current mechanically tuned balance point and controller constants live in `control/control_config.h`.

```c
#define CONTROL_TARGET_PITCH            (-5.99f)
#define BALANCE_KP                      (300.0f)
#define BALANCE_KI                      (0.0f)
#define BALANCE_KD                      (26.0f)
#define BALANCE_OUTPUT_LIMIT            (1600.0f)
#define BALANCE_INTEGRAL_LIMIT          (200.0f)
#define MOTOR_DUTY_LIMIT                (1600)

#define SPEED_KP                        (1.0f)
#define SPEED_KI                        (0.2f)
#define SPEED_KD                        (0.0f)
#define SPEED_OUTPUT_LIMIT              (150.0f)
#define SPEED_INTEGRAL_LIMIT            (80.0f)

#define CONTROL_BALANCE_OUTPUT_SIGN     (-1.0f)
#define CONTROL_ENABLE_TURN_LOOP        (0)
```

`CONTROL_TARGET_PITCH` must be measured under the same startup calibration posture. Do not copy target pitch values across different mechanical setup or different calibration posture.

Leg parameters ported from `reference/control.c` and `reference/vmc.*`:

```c
#define LEG_ZERO_X                      (18.0f)
#define LEG_BASE_Y                      (40.0f)
#define LEG_SERVO_FREQ_HZ               (300u)
#define LEG_SERVO_PWM1_CHANNEL          (TCPWM_CH_NUM)
#define LEG_SERVO_PWM2_CHANNEL          (TCPWM_CH_NUM)
#define LEG_SERVO_PWM3_CHANNEL          (TCPWM_CH_NUM)
#define LEG_SERVO_PWM4_CHANNEL          (TCPWM_CH_NUM)
```

## Debug Output

Current debug output includes:

- `target_pitch`
- `pitch`
- `pitch_error`
- `pitch_gyro`
- `balance_p`
- `balance_i`
- `balance_d`
- `balance_out`
- `speed_avg_filt`
- `speed_error`
- `speed_p`
- `speed_i`
- `speed_d`
- `speed_out`
- `leg_x`
- `leg_y_l`
- `leg_y_r`
- `leg_roll_out`
- `ik`
- `motor_cmd_sum`
- `fault`

The print period is about 50ms. Control still runs at 2ms.

## Safety Notes

- Keep the car supported by hand or lifted during first tests after parameter changes.
- `CONTROL_ENABLE_MOTOR_OUTPUT` is currently enabled.
- Fault pitch is `30 deg`.
- Turn loop, VMC, and EKF are not enabled.
- Leg target generation and inverse kinematics are enabled; BDS300 PWM output is disabled until servo pins are confirmed.
- Do not change IMU signs or motor mapping casually; both were validated during bring-up.

## Build Notes

The intended project is the IAR workspace under `iar/`.

Useful files:

- Top-level workspace: `iar/cyt4bb7.eww`
- CM7_0 project config: `iar/project_config/cyt4bb7_cm_7_0.ewp`
- Linker script: `iar/icf/linker_directives_tviibh.icf`

This repository ignores IAR generated output such as `iar/Debug_m7_0/`, object files, browse info, and list files.

## Current TODO

- Continue hand-held balance tuning around the current target pitch.
- Decide whether balance stiffness is acceptable or if `BALANCE_KD` should be backed off.
- Tune speed integral only after balance main loop feels stable.
- Add turn loop later.
- Verify the four BDS300 PWM channels match the actual harness.
- Tune leg speed-to-X gain and bridge roll compensation after static servo direction tests.
- Add VMC and EKF later if needed.

## Leg Control

The old TC264 leg helper path is split into `control/leg_control.*`.

- `Leg_Init()` corresponds to `SERVO_init()`: it sets `IKParam.XLeft/XRight = 18`, `IKParam.YLeft/YRight = 40`; BDS300 PWM initialization is disabled until servo pins are confirmed.
- `Leg_UpdateTarget()` corresponds to `Get_aim_leg_xy()`: speed output adjusts X with 0.3/0.7 smoothing; bridge/ramp/n1/jump states adjust Y; X/Y limits match the old behavior.
- `Leg_ApplyIK()` corresponds to `inverseKinematics()`: it keeps the five-link geometry `L1=60, L2=100, L3=100, L4=60, L5=37` and outputs the four servo angles.
- Servo offsets are kept: PWM1 `servoRightRear + 7`, PWM2 `servoRightFront - 3`, PWM3 `servoLeftRear`, PWM4 `servoLeftFront - 7`.
- New code does not import the old `IF` or `Total_Controler`; callers pass `LegControlState_t` with bridge/ramp/jump state, `speedControlOutput`, `rollCompensateOutput`, `rollAngle`, and `rollGyroX`.
