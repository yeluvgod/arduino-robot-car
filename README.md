# Arduino Robot Car

[![tests](https://github.com/yeluvgod/arduino-robot-car/actions/workflows/tests.yml/badge.svg)](https://github.com/yeluvgod/arduino-robot-car/actions/workflows/tests.yml)

![Top view of the robot car: Arduino Uno in the middle, motor driver at the back, ultrasonic sensor and two IR sensors at the front](robot-car.jpg)

A small two-wheel-drive car I'm building with an Arduino Uno. The Uno reads the sensors and drives the motors, and Python on a laptop decides what to do. The code covers obstacle avoidance and line following.

## Status

| Part | Now |
|---|---|
| Car | Chassis, two motors, Arduino Uno, motor driver and ultrasonic sensor are mounted |
| IR sensors | Two are mounted facing forward, not wired yet |
| Obstacle avoidance | Works in simulation; next to test on the car |
| Line following | Works in simulation; the car still needs three line sensors facing the floor |

The firmware compiles for the Uno. Version 2 has not been run on the car yet.

## Try it without the car

```
pip install -r requirements.txt
python -m robot_car line --sim
python -m robot_car avoid --sim
python -m pytest
```

## Run it on the car

1. Upload `firmware/robot_car/robot_car.ino` with the Arduino IDE.
2. Lift the wheels off the ground.
3. Check the sensors first: `python -m robot_car sensors --port COM3`
4. Then drive: `python -m robot_car avoid --port COM3 --log run.csv`

Use your own port in place of `COM3`.

## Wiring

These are the pins the code uses. Check them against your own wiring before you power the motors.

| Part | Arduino pin |
|---|---|
| Motor driver inputs, left motor (forward, reverse) | 3, 5 |
| Motor driver inputs, right motor (forward, reverse) | 6, 9 |
| Ultrasonic sensor TRIG, ECHO | 7, 8 |
| Line sensors left, center, right (not on the car yet) | A0, A1, A2 |

Any two-motor driver with two inputs per motor should work. If yours has enable jumpers, leave them on. Connect the driver ground to the Arduino ground.

## How it works

- **Line following:** three line sensors give an error from -1 (line on the left) to 1 (line on the right). A PD controller turns that into a speed difference between the wheels.
- **Obstacle avoidance:** drive forward, and when something is within 20 cm, back up and turn right.
- **Safety:** the Arduino stops the motors if it hears nothing from Python for half a second.

## What changed from version 1

The January 2026 version is in `v1/`. Reviewing it turned up three problems:

1. **It steered the wrong way.** With the line on the left, the left wheel sped up, which turned the car right, away from the line.
2. **The distance reading couldn't work.** An echo from 20 cm lasts about 1.2 ms. Version 1 timed it from Python over USB, which is too slow. The Arduino now times it.
3. **It doesn't run on current Python.** pyFirmata uses a function removed in Python 3.11.

Version 2 was written with help from Claude (AI).

## Next

- Test obstacle avoidance on the car and add a video
- Add three line sensors facing the floor
- Tune the PD gains and measure line-following error from the logged data
