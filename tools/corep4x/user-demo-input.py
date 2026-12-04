"""Generate timed pointer input for the factory UserDemo checker."""

import sys


def drag(start, x, end_x, milliseconds, steps):
    for step in range(steps + 1):
        time = start + milliseconds * step / (1000 * steps)
        position = round(x + (end_x - x) * step / steps)
        print(f"{time:.6f} touch {position} 245 1")
    print(f"{start + (milliseconds + 20) / 1000:.6f} touch {end_x} 245 0")


kind = sys.argv[1]
if kind == "tap":
    print("8.20 touch 240 245 1\n8.32 touch 240 245 0")
elif kind == "return":
    drag(8.2, 390, 90, 1000, 64)
    drag(10.1, 90, 390, 300, 30)
else:
    milliseconds, steps = {"drag-300ms": (300, 30), "drag-1000ms": (1000, 64)}[kind]
    drag(8.2, 390, 90, milliseconds, steps)
