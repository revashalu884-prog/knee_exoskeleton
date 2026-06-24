# EMG-Triggered Motor Controller (ESP32)

An ESP32-based motor controller that drives a DC motor to a target encoder position, triggered by EMG (electromyography) signals or serial commands. An MPU6050 IMU monitors acceleration while the motor holds position and automatically reverses if a physical disturbance is detected.

---

## Hardware

| Component | Pin |
|---|---|
| Encoder Channel A | GPIO 18 |
| Encoder Channel B | GPIO 19 |
| Motor Driver IN1 | GPIO 25 |
| Motor Driver IN2 | GPIO 26 |
| Motor Driver ENA (PWM) | GPIO 27 |
| EMG Sensor (analog) | GPIO 34 |
| MPU6050 (I²C) | SDA/SCL (default) |

### Dependencies

Install via the Arduino Library Manager:

- `Adafruit MPU6050`
- `Adafruit Unified Sensor`

---

## How It Works

1. **EMG trigger** — When the EMG analog reading exceeds `2000` while in `IDLE`, the motor drives forward to encoder position `2000`.
2. **PID control** — A PD/PID loop (tunable `Kp`, `Ki`, `Kd`) controls motor speed as it approaches the target.
3. **Hold** — Once position `2000` is reached, the motor stops and the MPU6050 records a baseline accelerometer X value.
4. **Auto-reverse** — If the acceleration on the X axis shifts by `≥ 1.0 m/s²` from baseline (indicating a physical load change), the motor reverses back to position `0`.
5. **Cooldown** — After returning to `0`, a 5-second cooldown prevents immediate re-triggering.

---

## States

| State | Description |
|---|---|
| `IDLE` | Motor off, waiting for EMG signal or `s` command |
| `MOVING_FORWARD` | Driving to encoder position 2000 via PID |
| `HOLDING` | At position 2000, monitoring accelerometer |
| `MOVING_REVERSE` | Returning to position 0 via PID |
| `MANUAL_REVERSE` | Running reverse at fixed speed (150) until `x` |
| `COOLDOWN` | 5-second lockout after returning to 0 |

---

## Serial Commands

Connect at **115200 baud**.

| Key | Action |
|---|---|
| `s` | Start — move forward to position 2000 (from IDLE only) |
| `b` | Return — move back to position 0 |
| `r` | Manual reverse at fixed speed |
| `x` | Stop motor immediately |
| `e` | Toggle EMG trigger on/off |

---

## PID Tuning

Adjust these constants at the top of the sketch:

```cpp
double Kp = 2.0, Ki = 0.0, Kd = 0.0;
```

- Start with `Kp` only and increase until the motor responds without oscillating.
- Add `Kd` to dampen overshoot.
- `Ki` is protected against wind-up via clamping.

---

## Serial Output

Each loop iteration prints a one-line status:

```
EMG:<value> | Enc:<count> | Err:<error> | PID:<output> | State:<state> | AccX:<value> [| Diff:<accel_diff>]
```

Every 500 ms, full IMU data (accelerometer, gyroscope, temperature) is printed as well.

---

## Notes

- The encoder ISR uses ESP32 `portMUX` for safe access from both core contexts.
- `ledcAttach` is used for PWM (ESP32 Arduino Core ≥ 3.x API).
- EMG triggers only when in `IDLE`; it is ignored in all other states.
- The `MANUAL_REVERSE` state bypasses PID and runs at a fixed PWM of `150`.
