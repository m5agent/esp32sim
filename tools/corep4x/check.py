"""Check the display, IMU and touch captures from run.sh against the docs sketches."""

import re
import struct
import sys
from pathlib import Path
from zlib import decompress


def frame(path):
    png = path.read_bytes()
    assert png[:8] == b"\x89PNG\r\n\x1a\n", "not a PNG capture"
    assert struct.unpack_from(">IIBBBBB", png, 16) == (480, 480, 8, 2, 0, 0, 0)
    chunks = []
    offset = 8
    while offset < len(png):
        length, kind = struct.unpack_from(">I4s", png, offset)
        if kind == b"IDAT":
            chunks.append(png[offset + 8:offset + 8 + length])
        offset += 12 + length
    pixels = decompress(b"".join(chunks))
    assert len(pixels) == 480 * 1441, "incomplete framebuffer"
    assert not any(pixels[::1441]), "expected unfiltered esp32sim rows"
    return pixels


def pixel(pixels, x, y):
    offset = y * 1441 + 1 + x * 3
    return tuple(pixels[offset:offset + 3])


def main():
    parser_usage = "usage: check.py display|imu|touch|multi-touch|user-demo CAPTURE_DIR"
    if len(sys.argv) != 3 or sys.argv[1] not in {"display", "imu", "touch", "multi-touch", "user-demo"}:
        raise SystemExit(parser_usage)
    case, directory = sys.argv[1], Path(sys.argv[2])
    if case == "user-demo":
        for capture in ("idle", "function", "drag-300ms", "drag-1000ms", "tap", "return-mid", "return"):
            console = (directory / f"{capture}.log").read_text(errors="replace")
            model = (directory / f"{capture}.model").read_text(errors="replace")
            assert "Ethernet initialization failed: ESP_FAIL" in console
            assert "stop: Halted" in model
            assert re.search(r"DSI scans=[1-9]\d* panel_ready=true visible=true", model)
            assert not re.search(r"Guru Meditation|assert failed|abort\(\) was called", console)
        idle = frame(directory / "idle.png")
        for capture in ("function", "drag-300ms", "drag-1000ms", "return-mid"):
            function = frame(directory / f"{capture}.png")
            assert function != idle, f"{capture} did not leave Startup"
            # Detect the Function toolbar and SD-card icon in the factory UI.
            assert pixel(function, 10, 50) == (230, 222, 230), capture
            assert pixel(function, 300, 105) == (98, 93, 98), capture
        assert frame(directory / "tap.png") == idle, "tap left Startup"
        assert frame(directory / "return.png") == idle, "right swipe did not return to Startup"
        print("user-demo PASS (fast and continuous swipes, tap, return)")
        return
    console = (directory / "console.log").read_text(errors="replace")
    model = (directory / "model.log").read_text(errors="replace")
    assert "save to NVS : board:31" in console, "Core P4X board detection missing"
    assert "stop: Halted" in model, "guest did not stop normally"
    assert re.search(r"DSI scans=[1-9]\d* panel_ready=true visible=true", model), "no visible DSI scanout"
    assert not re.search(r"Guru Meditation|assert failed|abort\(\) was called", console)
    pixels = frame(directory / "frame.png")

    if case == "display":
        assert "display: 480 x 480" in console
        expected = [(255, 0, 0), (255, 255, 0), (0, 255, 0),
                    (0, 255, 255), (0, 0, 255), (255, 0, 255)]
        assert [pixel(pixels, 60 + 66 * n, 438) for n in range(6)] == expected
    elif case == "imu":
        assert "IMU enabled: yes" in console
        assert re.search(r"A: -?0\.000 -?0\.000 -1\.000 \| G: -?0\.000 -?0\.000 -?0\.000", console)
        assert pixel(pixels, 240, 231) == (0, 255, 0), "stationary sample marker missing"
    elif case == "touch":
        assert "Touch clicked at 160, 230" in console, "tap not acknowledged"
        assert pixel(pixels, 275, 245) == (123, 125, 123), "drag release marker missing"
    else:
        assert re.findall(r"Touch points: (\d+)", console) == ["1", "2", "2", "1", "0"]
        assert "Point 1: X:190 Y:250" in console, "drag not acknowledged"
        assert "Point 2: X:310 Y:260" in console, "second contact missing"
    print(f"{case} PASS")


if __name__ == "__main__":
    main()
