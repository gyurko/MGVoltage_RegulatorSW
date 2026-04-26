# MGB Voltage Regulator

Firmware for a solid-state voltage regulator replacing the original electromechanical
regulator on a 1968 MGB GT. Controls the alternator/generator field coil via PWM to
hold battery voltage at a temperature-compensated setpoint.

## Hardware

- **MCU**: SparkFun Pro Micro (ATmega32U4, 16 MHz, 5 V). PlatformIO env
  `sparkfun_promicro16`. The schematic symbol is labeled "Arduino_Pro_Mini_Socket"
  but the pin numbering (A0=D18, A1=D19, A2=D20) is the Pro Micro / 32U4
  convention — it's a Pro Micro.
- **5 V rail**: AP7370-50FDC LDO from B+ (T1, always-live battery feed).
  The LDO's GND pin runs to "SWGND" — switched ground via Q2 — so the regulator
  is only powered when the ignition is on.
- **Power switch**: Q2 = AM2336N-CT N-MOSFET, low-side on the LDO ground return.
  Gate is held high through the dash warning LED from the IGN+ feed (T2). When the
  key is on, current through the LED + R5 (+ Q3, see below) lifts Q2's gate to
  ~12 V → Q2 conducts → SWGND = GND → Arduino runs. Key off → gate falls → Arduino off.
- **Dash warning LED**: external indicator wired between IGN+ (dashboard) and T2.
  Replicates the original MGB charge-warning bulb behaviour. R5 (1 kΩ) sets LED
  current and serves as the pull-down on Q2's gate. Q3 (small-signal N-MOSFET, e.g.
  2N7002) sits between R5 and GND with its gate driven from D3 (`WARN_LED_CTL`):
  D3 HIGH → LED on (engine not running), D3 LOW → LED's path to ground is broken
  → LED off (engine running). Q2 stays on regardless because IGN+ keeps the gate
  pulled up through the LED.
- **Field-coil drive**: Q1 = AM2336N-CT N-MOSFET, low-side, gate on D2 through R3.
  D1 = 1N4005 flyback diode across the field coil.
- **Battery sense**: 36 k / 15 k divider into A0. Scale = 60.2112 counts/V.
- **Field current sense**: ACS723LLCTR-10AU (unidirectional, 400 mV/A,
  0.5 V offset at 0 A) → A2. `IFLD = (counts - 102) * 0.01222 A`.
- **Thermistor**: 10 k NTC (B = 4072) in 10 k / 10 k divider to VCC, mid-node into A1.
  The divider's low rail is SWGND, so it's energised whenever the regulator is
  powered — no firmware power-gating needed.

### Pin map

| Signal           | Arduino pin | AVR pin |
|------------------|-------------|---------|
| BATTERY_V_IN     | A0 / D18    | PF7     |
| TEMPSENSE_IN     | A1 / D19    | PF6     |
| FIELD_CURRENT_IN | A2 / D20    | PF5     |
| WARN_LED_CTL     | D3          | PD0     |
| FIELDCOIL_CTL    | D2          | PD1     |
| RX_LED / TX_LED  | 17 / 30     | -       |

> D2 is **not** a hardware-PWM pin on the 32U4 — the field drive is software PWM
> generated in the Timer1 COMPA ISR. See `pwmInit()` / ISR in `src/main.cpp`.

## Firmware overview (`src/main.cpp`)

- **Soft PWM**: Timer1 CTC, prescaler 8, TOP = 199 → 10 kHz tick → 100 Hz PWM
  with 1 % resolution. ISR sets/clears PD1 directly.
- **Control loop**: 20 ms cadence (`LOOP_MS`). PI on voltage error with anti-windup
  clamp (`I_CLAMP`). `KP` / `KI` are runtime-tunable via serial.
- **Setpoint**: 14.2 V @ 25 °C, slope −18 mV/°C, clamped to [13.2 V, 15.0 V].
  Override with `v <volts>`; `v 0` restores temperature compensation.
- **Temperature task**: single periodic sample of the always-live divider every
  500 ms (`TEMP_MS`).
- **Warning LED**: driven from `controlTask()` based on Vbat with hysteresis
  (on below 12.5 V, off above 13.0 V). Mirrors the original MGB charge-warning
  bulb — lit when the engine isn't running or the alternator isn't producing,
  dark once Vbat is sitting at charging voltage.
- **No sleep**: the LowPower lib was removed; the regulator runs continuously
  while powered. UVLO at 11.5 V holds duty at 0 when the engine is off.

### Safety thresholds

| Condition          | Threshold     | Action                  |
|--------------------|---------------|-------------------------|
| UVLO               | Vbat < 11.5 V | duty = 0 (auto only)    |
| OVP                | Vbat > 16 V   | duty = 0                |
| Field overcurrent  | Ifld > 5 A    | duty = 0                |
| Field foldback     | Ifld > 4 A    | duty -= 50 %/A overage  |
| Temp foldback      | T > 90 °C     | duty linearly scaled    |
| Temp shutdown      | T > 110 °C    | duty = 0                |

OVP, IFLD_MAX, and TEMP_SHUTDOWN are also enforced in MANUAL mode. UVLO is
auto-mode only so you can bench-test below 11.5 V.

## Serial console (115200 baud)

| cmd          | action                                               |
|--------------|------------------------------------------------------|
| `h` / `?`    | help                                                 |
| `s`          | status snapshot                                      |
| `a`          | AUTO mode (closed-loop PI, default)                  |
| `d <0-100>`  | MANUAL open-loop duty                                |
| `x`          | DISABLE (force duty = 0)                             |
| `v <volts>`  | setpoint override; `v 0` returns to temp comp        |
| `kp <f>`     | set Kp at runtime                                    |
| `ki <f>`     | set Ki at runtime                                    |
| `g`          | print gains                                          |
| `i`          | clear integrator                                     |
| `m <ms>`     | telemetry period; `m 0` disables                     |
| `f`          | toggle 50 Hz CSV log: `t_ms,vbat,ifld,duty`          |

Default telemetry line: `Vbat=.. Vset=.. Ifld=.. T=..C duty=..%` every 500 ms.

## Tuning notes

- `KP` = 25, `KI` = 40 are conservative starting values. Watch for oscillation
  (lower KP) or sluggish recovery on a load step (raise KI).
- A typical bench-tune flow: `d 0` → ramp `d 30` while logging with `f` to see
  the open-loop Vbat slew, then `a` and dial KP/KI.
- `IFLD_MAX` is a guess — pick from the AM2336N SOA and the actual coil
  steady-state current draw.
- The thermistor is assumed to represent battery / ambient. If it ends up on
  the MOSFET heatsink instead, add a separate battery-temp probe — the
  charge-voltage compensation should track battery temperature, not board temp.

## Project layout

```
platformio.ini      # sparkfun_promicro16, framework=arduino
src/main.cpp        # all firmware
include/, lib/      # unused (stubs)
test/               # unused
Schematic.pdf       # hardware reference
```

Build / upload with PlatformIO (`pio run -t upload`) or the VS Code PIO toolbar.
