# Arduino Robot Car

[![tests](https://github.com/yeluvgod/arduino-robot-car/actions/workflows/tests.yml/badge.svg)](https://github.com/yeluvgod/arduino-robot-car/actions/workflows/tests.yml)

A small two-wheel-drive car that follows a dark line or avoids obstacles. An Arduino Uno reads the sensors and drives the motors. Python on a laptop decides what to do.

**Status:** Version 2 passes its tests and simulation, and the firmware compiles for the Uno. It has not been tested on the car yet.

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
4. Then drive: `python -m robot_car line --port COM3 --log run.csv`

Use your own port in place of `COM3`.

## Wiring

| Part | Arduino pin |
|---|---|
| L298N IN1, IN2 (left motor) | 3, 5 |
| L298N IN3, IN4 (right motor) | 6, 9 |
| HC-SR04 TRIG, ECHO | 7, 8 |
| IR sensors left, center, right | A0, A1, A2 |

Leave the L298N enable jumpers on. Connect the L298N ground to the Arduino ground.

## How it works

- **Line following:** three IR sensors give an error from -1 (line on the left) to 1 (line on the right). A PD controller turns that into a speed difference between the wheels.
- **Obstacle avoidance:** drive forward, and when something is within 20 cm, back up and turn right.
- **Safety:** the Arduino stops the motors if it hears nothing from Python for half a second.

## What changed from version 1

The January 2026 version is in `v1/`. Reviewing it turned up three problems:

1. **It steered the wrong way.** With the line on the left, the left wheel sped up, which turned the car right, away from the line.
2. **The distance reading couldn't work.** An echo from 20 cm lasts about 1.2 ms. Version 1 timed it from Python over USB, which is too slow. The Arduino now times it.
3. **It doesn't run on current Python.** pyFirmata uses a function removed in Python 3.11.

Version 2 was written with help from Claude (AI).

## Next

- Test on the car and tune the PD gains
- Add a photo and a video
- Measure line-following error from the logged data
