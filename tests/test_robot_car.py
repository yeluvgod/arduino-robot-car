import math

from robot_car.car import parse_status
from robot_car.control import LineFollower, ObstacleAvoider, line_error
from robot_car.sim import SimCar

DT = 0.05


def test_steers_toward_the_line():
    left, right = LineFollower().step((0, 0, 1), DT)
    assert left > right  # line on the right: turn right
    left, right = LineFollower().step((1, 0, 0), DT)
    assert left < right  # line on the left: turn left


def test_lost_line_keeps_turning_the_same_way():
    f = LineFollower()
    f.step((0, 0.2, 0.9), DT)
    left, right = f.step((0, 0, 0), DT)
    assert left > right
    assert line_error(0, 0, 0) is None


def run_line(car, seconds):
    f, worst = LineFollower(), 0
    for i in range(int(seconds / DT)):
        car.drive(*f.step(car.read()[1], DT))
        car.advance(DT)
        if i * DT > 2:
            worst = max(worst, abs(car.y - car.path(car.x)))
    return worst


def test_follows_straight_and_curved_lines_in_simulation():
    straight = SimCar(y=0.02)
    assert run_line(straight, 15) < 0.03
    assert straight.x > 2
    curved = SimCar(path=lambda x: 0.05 * math.sin(3 * x))
    assert run_line(curved, 15) < 0.04
    assert curved.x > 2


def test_never_hits_the_wall_in_simulation():
    car, a, states = SimCar(wall_x=1.0), ObstacleAvoider(), set()
    for _ in range(200):
        car.drive(*a.step(car.read()[0], DT))
        car.advance(DT)
        states.add(a.state)
        assert car.x < 1.0
    assert states == {"forward", "back", "turn"}


def test_no_echo_means_clear_path():
    assert ObstacleAvoider().step(None, DT) == (0.5, 0.5)


def test_bad_serial_lines_are_rejected():
    assert parse_status("S,23,0,1023,0") == (23, (0, 1, 0))
    assert parse_status("S,-1,0,0,0")[0] is None
    for bad in ("", "S,23,1", "S,x,0,0,0", "hello"):
        assert parse_status(bad) is None
