"""Serial link to the Arduino."""
import time


def parse_status(text):
    """'S,23,100,900,120' -> (23, (0.10, 0.88, 0.12)). None if the line is damaged."""
    parts = text.strip().split(",")
    if len(parts) != 5 or parts[0] != "S":
        return None
    try:
        distance, *raw = (int(p) for p in parts[1:])
    except ValueError:
        return None
    return (None if distance < 0 else distance), tuple(v / 1023 for v in raw)


class Car:
    def __init__(self, port):
        import serial  # pyserial, only needed with the real car

        self.link = serial.Serial(port, 115200, timeout=0.1)
        time.sleep(2)  # the Uno resets when the port opens
        self.link.reset_input_buffer()

    def drive(self, left, right):
        self.link.write(f"M,{int(left * 255)},{int(right * 255)}\n".encode())

    def read(self):
        self.link.write(b"?\n")
        return parse_status(self.link.readline().decode("ascii", "ignore"))

    def close(self):
        self.drive(0, 0)
        self.link.close()
