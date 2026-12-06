# Self-balancing robot controller (ROBT402 Option 1, Raspberry Pi 5)

Balances using only the **IMU** (MinIMU-9 v5) and the **two motor encoders**. It reuses the Project 3 code: `I2CDevice`, Madgwick, the lgpio encoder decoding, and sysfs hardware PWM.

## Files

| File | What |
|---|---|
| `balance_robot.cpp` | threads, safety state machine (DISARMED / ARMED / FALLEN / FAULT), commands, logging, bring-up tests |
| `controller.h/.cpp` | **the control law only**: balance, position and heading hold, motor friction compensation |
| `params.h/.cpp` | **one table of every setting**: config file, command line, live commands, `save` |
| `robot_hw.h` | pins and wheel geometry |
| `robot.conf` | our tuned settings, read at start-up |
| `lsm6ds33.*`, `motor_driver.*`, `encoders.*`, `rp1_gpio.h` | hardware layer (IMU, MC33926, quadrature encoders, GPIO chip) |
| `I2CDevice.*`, `MadgwickAHRS.*` | responsible for I2C connection and orientation in space |
| `joystick_server.py`,  `index.html` | phone joystick (WebSocket bridge + page) |
| `analyze_log.py` | log summary for tuning and the report |

## One-time Pi setup

```bash
sudo apt install liblgpio-dev i2c-tools
```
Add these lines to `/boot/firmware/config.txt` (edit it with `sudo nano`), then reboot:
```
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
dtparam=sd_cqe=off
```
Build:
```bash
make
```

## Running

```bash
sudo ./balance_robot
```
- Settings come from `robot.conf`, and any `--name value` on the command line overrides them (e.g. `sudo ./balance_robot --kp 20`). `--help` lists every setting with its range.
- Keep the robot **still** for the first 2 s (gyro calibration).
- Hold it upright, and type `arm` or press `arm` button on controller(joystick). Past `fall_deg` (60°) of tilt the motors switch off (**FALLEN**); stand it up and type `arm` again.
  The motors also switch off (**FAULT**, the reason is printed) if the IMU or the encoder data stops for 50 ms, or if a wheel is
  driven at ≥ 95 % for `stall_trip_s` (1.5 s) without turning (jammed wheel or unplugged encoder; `stall_trip_s 0` = warn only).
- UDP commands are accepted only from the Pi itself (the joystick bridge). To send them from another computer, start with `--udp-any`.
- Quit with **Ctrl+C** or `quit`. On exit the motor pins are held low.

**Live commands** (keyboard or phone):

| Command | Effect |
|---|---|
| `arm` / `off` | start / stop balancing |
| `estop` / `resume` | zero the joystick references while still balancing / allow driving again |
| `zero` | (disarmed, held at the balance point) measure `theta0` |
| `trim ±deg` | shift `theta0` |
| `<setting> <value>` | e.g. `kp 20`, `kd 0.6`, `hyst 6`, `dz 40` (`dz` sets both motors) |
| `params` | show the current settings |
| `save` | write them to `robot.conf` |
| `status` | state, tilt, speed, motor commands, loop timing |
| `help` | list all commands and settings |

## Bring-up tests

| Command | Pass when |
|---|---|
| `sudo ./balance_robot --test-imu` | upright reads about `theta0`; tilting **forward** makes pitch go **up** (else set `imu_sign -1`). An upside-down IMU is detected automatically. |
| `sudo ./balance_robot --test-encoders` | about 980 counts per wheel turn, by hand |
| `sudo ./balance_robot --test-motors` (lifted) | "+" steps roll **forward** with **positive** counts; it suggests `gain_l` / `gain_r` |
| `sudo ./balance_robot --test-ramp` (lifted) | breakaway duty (going up) and stopping duty (going down) per motor; it suggests `dz_l` / `dz_r` |

## Control law (`controller.cpp`)

```
tilt = theta - theta0                         (> 0 = leaning forward)
vRef = vmax * stick_y, ramped with amax;  xRef moves at vRef (never more than 15 cm from the robot)
uBal = kp*tilt + kd*rate_filtered + kv*(v - vRef) + clamp(kx*(x - xRef) + ki*int, +-pos_max) + kit*leaky_int(tilt)
turn = joystick turn + heading hold (kh, khd, khi: keeps the left-right wheel distance difference constant)
left = motor(uBal + turn),  right = motor(uBal - turn)
motor(u): direction hysteresis (hyst) -> motor gain (gain_l/r) -> breakaway offset (dz_l/r),
          faded in over |u| < dz_band and faded down to dz_run x offset once the wheel already turns (dz_vblend)
```
- **Rates:** IMU 400 Hz; control 200 Hz with a fixed period (`clock_nanosleep`, SCHED_FIFO).
- **Motor safety:** the motor thread stops the motors if the controller is silent for 50 ms.
- **Stall warning:** if a wheel is driven above 60 % for 1 s without moving, the program prints a warning;
  at ≥ 95 % for `stall_trip_s` it switches the motors off (FAULT).
- **Heading hold:** `kh`/`khd` (limited to `hold_max`) plus `khi`, an integral that learns a constant left/right
  imbalance (up to 30 %). Logs 23–26 show the right wheel turning 30–40 % slower than the left at the same duty on the
  floor; without `khi` the hold saturates and the robot turns right. If the hold stays at its limit for 1 s the
  program warns which wheel lags.
- **IMU read:** one combined I2C transfer per sample (`I2CDevice::readBlock`), no memory allocation in the loop.


## Phone joystick

Run the bridge in a second terminal:
```bash
python3 joystick_server.py
```
Then open `http://<pi-ip>:8080` on a phone/computer on the same Wi-Fi. The page has:
- a joystick, ARM / MOTORS OFF / E-STOP and a live status panel;
- **max speed** (`vmax`), **turn** (`kturn`) and **accel** (`amax`) sliders;
- **Setup**: ZERO (measure `theta0` while disarmed and held at the balance point), trim ±0.1°, SAVE, refresh;
- **Tuning**: the main settings filled in with the robot's current values, plus a field for any setting.
Robot messages (arm refused, zero result, saved, unknown setting) appear in the status panel.

- The stick sets a **speed** reference (`vmax` at full stick, ramped with `amax`) and the turn (`kturn`).
  The robot tracks that speed, so it can no longer run away faster than `vmax`.
- If no stick message arrives for 0.5 s, both return to zero and the robot keeps balancing.
- Protocol (UDP 5005 on 127.0.0.1, plain text; `SAVE` over UDP always writes `robot.conf`): `J <x> <y>`, `ARM`, `OFF`, `ESTOP`, `RESUME`, `ZERO`, `SAVE`, `GETPARAMS`,
  `<setting> <value>` (also `trim <deg>`). `balance_robot` answers with
  `S <state> <tilt> <rate> <v> <uL> <uR> <loopHz> <estop>` five times per second,
  `P <name> <value> ...` (live settings) after any command, and `M <text>` for messages.

## Log columns (`balance_log.csv`)
The robot writes one row per control step: 200 rows per second, one every 5 ms.

| Column | Unit | Meaning |
|---|---|---|
| `time_s` | s | Pi clock reading at this control step. It starts at an arbitrary value; subtract the first row's value to get time since the log started. |
| `state` | – | Safety state: `DISARMED` (motors off), `ARMED` (balancing), `FALLEN` (tilt past the fall limit, motors cut), `FAULT` (IMU/encoder data stopped or a wheel jammed, motors cut). |
| `theta_deg` | ° | Raw pitch angle from the IMU. Tilt from balance = `theta_deg − theta0` (theta0 ≈ 3.2°). |
| `theta_dot_dps` | °/s | Pitch rate from the gyroscope (how fast the robot is tipping). |
| `v_ref_mps` | m/s | Target speed from the joystick: stick × `vmax`, ramped by `amax`. Drops to 0 after 0.5 s without phone input or after E-STOP. |
| `v_mps` | m/s | Measured ground speed: mean of both wheel speeds, corrected for the body's rotation. |
| `x_m` | m | Distance from the hold point, which moves at `v_ref`. Not distance from the start; limited to about ±0.15 m. |
| `u_bal` | % duty | Balance command: `kp·tilt + kd·rate + kv·(v − v_ref) + kx·x`, limited to ±100 %. Positive drives forward. |
| `turn` | % duty | Steering command: joystick turn plus heading hold. Uses only the power left over by balancing. |
| `u_left`, `u_right` | % duty | Motor commands actually sent: `u_bal ± turn`, plus start-up offset and right-motor gain. 0 when not `ARMED`. |
| `period_ms` | ms | Time since the previous control step (should be 5.000). |
| `imu_age_ms` | ms | Age of the IMU reading used in this step. Normally 0–2.5 ms; above 50 ms the robot goes to `FAULT`. |
| `v_left`, `v_right` | m/s | Speed of each wheel relative to the body, from its encoder. |

Speeds and distances are computed with the 69.3 mm wheel in `robot_hw.h`; the real wheels are about 125 mm, so real values are about 1.8× larger.
