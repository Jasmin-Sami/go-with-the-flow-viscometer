# Go with the Flow: Arduino Rotational Viscometer

A rotational viscometer built for our Fluid Mechanics course. A geared DC motor turns a spindle in the fluid; the thicker the fluid, the slower it spins. An encoder measures the speed, and the Arduino converts it to viscosity in mPa·s.

## Features

- Live temperature, RPM and viscosity readings on a 16x2 LCD and the Serial Monitor
- Calibration with glycerin or any fluid of known viscosity, saved in EEPROM
- Error check against a known fluid
- Running average over up to 15 readings (about 5 minutes)
- Reports "below limit" when a fluid is too thin to measure reliably
- Stops the motor if the spindle stalls or the encoder signal is lost

## How it works

    viscosity = K × (1/rpm − 1/rpm_air)

`rpm_air` is the spindle speed in air and `K` is found by calibration. Subtracting the air term removes the baseline load of the motor and spindle. The motor runs at a fixed PWM (200 by default), and each reading counts encoder pulses over 20 seconds.

## Hardware

- Arduino Uno or Nano
- N20 gear motor with encoder (7 PPR, 100:1 gearbox, 2800 counts per revolution)
- MX1508 motor driver
- DS18B20 temperature sensor and 4.7 kΩ resistor
- 16x2 I2C LCD (address 0x27)
- External motor supply (2–10 V adapter)

## Wiring

| Connection | Arduino pin |
|---|---|
| MX1508 IN1 / IN2 | D10 / D11 |
| Encoder A / B | D2 / D4 |
| LCD SDA / SCL | A4 / A5 |
| DS18B20 DATA | D6 (4.7 kΩ to 5 V) |

The motor supply and the Arduino must share a ground.

## Setup

1. Install the `LiquidCrystal_I2C`, `OneWire` and `DallasTemperature` libraries in the Arduino IDE.
2. Wire the circuit and upload the sketch.
3. Open the Serial Monitor at 9600 baud.

## Calibration and use

1. With the spindle in air, send `a` (about 2 minutes).
2. Immerse the spindle in a known fluid and send `c <viscosity>`, e.g. `c 950`. For **pure** glycerin, send `g` and the value is calculated from the temperature (Cheng, 2008).
3. Place your sample, send `m` to restart the average, and read the result.

Use the same immersion depth, spindle position and container each time.

| Command | Action |
|---|---|
| `a` | Measure speed in air |
| `g` | Calibrate with pure glycerin |
| `c <mPa.s>` | Calibrate with a known fluid |
| `v <mPa.s>` | Check error against a known fluid |
| `m` | Restart the average for a new sample |
| `k` | Show calibration constants |
| `p <60-255>` | Set motor PWM (erases calibration) |
| `s` | Stop or start the motor |
| `r` | Erase calibration |

## Results

| Fluid | Measured (mPa·s) | Notes |
|---|---|---|
| Glycerin (not pure) | 929 | At 18.9 °C; concentration unknown |
| TotalEnergies Quartz 5W-40 motor oil | 254 | At 18.9 °C |
| Water | 3 | Close to the true value of about 1 mPa·s |

## Limitations

- Thin fluids such as water are not measured reliably.
- Viscosity changes strongly with temperature.
- Changing the spindle, container, depth or PWM requires recalibration.

## Team

- Karma Ahmed: [LinkedIn](https://www.linkedin.com/in/karma-negm-50a094293/)
- Jasmin Sami: [LinkedIn](https://www.linkedin.com/in/jasmin-sami-95907121b/)
- Gamila Emad: [LinkedIn](https://www.linkedin.com/in/gamila-emad-20b62032a/)
- Habiba Amr: [LinkedIn](https://www.linkedin.com/in/habiba-amr-ezz-eldin-7481ba336/)
- Rokia Elkady: [LinkedIn](https://www.linkedin.com/in/eng-rokia-elkady/)
- Omnia Ali: [LinkedIn](https://www.linkedin.com/in/omnia-ali-733471342/)
- Menna Ibrahem: [LinkedIn](https://www.linkedin.com/in/menna-ibrahem-9661b7422/)
- Rawan Felfel: [LinkedIn](https://www.linkedin.com/in/rawan-felfel-94995632a/)

## Acknowledgements

Thanks to Dr. Essam Nabil Ahmed, Eng. Aya Khaled and Eng. Hagar ElHalawani for their support and guidance.
