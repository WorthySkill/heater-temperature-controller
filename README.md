# Heater Temperature Controller

A closed-loop digital temperature controller built on an Arduino Uno. An LM35 sensor measures a 12 V ceramic heater ten times per second, and a PI controller sets the heater power by PWM through a MOSFET. A potentiometer sets the target, and an LCD shows the state and the safety warnings. Built and tested on real hardware for CSE352 Digital Control Systems at MSA University.

![Measured closed-loop run](demo.gif)

## Result

Step from 39.5 to 50 °C on the real heater: 0.2 °C overshoot, no steady-state error, settled within 0.5 °C after about 900 s.

| Plant model | Value | How |
|---|---|---|
| Gain K | 2.39 (dimensionless) | (35.86 °C / 100 °C sensor range) ÷ (15 % / 100 % heater range) |
| 63.2 % time | 302 s | time from the step until 45.04 °C |
| Dead time θ | 55 s | curve fit |
| Time constant τ | 247 s | 63.2 % time minus the dead time |
| Gain margin | about 4x | Routh-Hurwitz: stable up to Kp = 4.1, used Kp = 1.0 |

![Step test](figures/step_test.png)

## What was corrected

The submitted report had two weaknesses, pointed out in the assessment:

- **τ** came from a two-point formula, 1.5 (t63 − t28), and a curve fit (257 s). It is now read from its definition, the 63.2 % point. The same rule on a cooling curve uses the time until 36.8 % is left.
- **K** was given in °C per % duty. Each change is now divided by the full range of its signal, so K has no units. The number stays 2.39 because both ranges are 100.

The corrected τ is 4 % lower, which does not change the choice of PI gains. Simulating the logged run with the corrected model follows the measured temperature within 0.47 °C RMS:

![Closed loop](figures/closed_loop.png)

## How it works

```mermaid
flowchart LR
  POT[Potentiometer<br>0 to 60 °C] --> PI
  PI[Arduino Uno<br>PI, every 0.1 s] -->|PWM, pin 9| FET[IRFZ44N MOSFET]
  FET --> HEAT[12 V ceramic heater]
  HEAT --> LM35[LM35DZ sensor]
  LM35 -->|A0| PI
  PI --> LCD[16x2 LCD]
```

- **Control:** Kp = 1.0, Ki = 0.005, Kd = 0, Ts = 0.1 s. The integral only acts within 5 °C of the target, so it cannot wind up while the plate heats.
- **Safety:** heater off above 75 °C and on a sensor fault, with a warning if full power does not raise the temperature.

| Part | Connects to |
|---|---|
| LM35DZ output | A0 (1.1 V reference), 0.1 µF across its supply |
| MOSFET gate | pin 9 through 220 Ω, 10 kΩ to ground |
| MOSFET drain / source | heater (−) / common ground |
| Heater (+) | +12 V |
| Potentiometer wiper | A1 |
| LCD RS, E, D4 to D7 | 12, 11, 5, 4, 3, 2 |

## How to run

The analysis runs without hardware (Python 3.12 or newer):

```bash
git clone https://github.com/WorthySkill/heater-temperature-controller
cd heater-temperature-controller
pip install -r requirements.txt
python main.py
```

For the hardware, open `firmware/HeaterControl/HeaterControl.ino` in the Arduino IDE and upload it to an Uno.

**The heater gets hot enough to burn. Fix it in place, keep it away from anything flammable and never leave it unattended.**

## Files

| File | Purpose |
|---|---|
| `firmware/` | Arduino code |
| `identify.py` | K and τ from the step test |
| `simulate.py` | the firmware's control loop on the model, stability check |
| `main.py` | figures, demo and `results.json` |
| `data/` | measured curves |
| `docs/report.pdf` | project report, with a correction sheet in front |

## Limits

- The original serial logs are lost. The curves in `data/` were read back from the report's figures (about 0.3 °C accuracy). The start, final and 63.2 % readings come from the original log.
- In the logged closed-loop run, one sample in five was an ADC glitch that briefly pulsed the heater. The glitches are left out of the plot. The firmware here contains the fix, but **it was not tested on hardware afterwards**. Simulation predicts settling in about 556 s without the glitch.
- Disturbance rejection and the safety warnings are implemented but were never bench-tested.
- The plant was identified from a single 15 % step.

## Team

Mahmoud Hegazy, Hamza Ahmed Abbas, Zeyad Mohamed Ahmed and Tarek Fahim Abdelaziz.
