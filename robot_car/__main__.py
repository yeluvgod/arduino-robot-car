"""python -m robot_car line --port COM3     (or --sim to run without the car)"""
import argparse
import csv
import math
import time

from .car import Car
from .control import LineFollower, ObstacleAvoider
from .sim import SimCar

DT = 0.05


def main():
    p = argparse.ArgumentParser(prog="robot_car")
    p.add_argument("mode", choices=["line", "avoid", "sensors"])
    where = p.add_mutually_exclusive_group(required=True)
    where.add_argument("--port", help="COM3, /dev/ttyACM0, ...")
    where.add_argument("--sim", action="store_true", help="run without hardware")
    p.add_argument("--seconds", type=float, default=20)
    p.add_argument("--log", help="save readings to this CSV file")
    a = p.parse_args()

    if a.sim:
        car = SimCar(path=lambda x: 0.05 * math.sin(3 * x), wall_x=1.5 if a.mode == "avoid" else None)
    else:
        car = Car(a.port)
    follower, avoider = LineFollower(), ObstacleAvoider()
    rows, start, last = [], time.monotonic(), None
    try:
        for i in range(int(a.seconds / DT)):
            now = i * DT if a.sim else time.monotonic() - start
            if not a.sim and now > a.seconds:
                break
            reading = car.read()
            if reading is None:  # damaged or missing reply: stop and try again
                car.drive(0, 0)
                continue
            dt = DT if last is None else max(now - last, 0.001)
            last = now
            distance, sensors = reading
            if a.mode == "line":
                power = follower.step(sensors, dt)
            elif a.mode == "avoid":
                power = avoider.step(distance, dt)
            else:
                power = (0.0, 0.0)
            car.drive(*power)
            rows.append([round(now, 3), distance, *sensors, *power])
            if a.mode == "sensors" or i % 10 == 0:
                shown = "none" if distance is None else f"{distance:.0f} cm"
                print(f"{now:5.1f}s  distance {shown:>7}  line " + " ".join(f"{s:.2f}" for s in sensors))
            if a.sim:
                car.advance(DT)
            else:
                time.sleep(max(0.0, DT - (time.monotonic() - start - now)))
    except KeyboardInterrupt:
        pass
    finally:
        car.close()
    if a.log:
        with open(a.log, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "distance_cm", "left", "center", "right", "left_power", "right_power"])
            w.writerows(rows)


if __name__ == "__main__":
    main()
