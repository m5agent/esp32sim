"""Build local media fixtures and verify the images used by the Tab5 matrix."""

from hashlib import file_digest
import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from urllib.request import urlopen
import wave
import zlib


STOCK = {
    "uiflow2-v2.5.3.bin": (
        "https://m5burner-cdn.m5stack.com/community/1/1897200000000002379/2098280943676772353/bin/2098280943676772354.bin",
        "787d5e3c282bc3d200be941a48d7b7ff24acdbe0d9e682a2cfc14796b392feec",
    ),
    "uiflow2-v2.5.4.bin": (
        "https://m5burner-cdn.m5stack.com/community/1/1897200000000002379/2116031597838635009/bin/2116031597838635010.bin",
        "94b6b43c02a95cfac1e7c70a6166ad669f308d0d16389c272de5ca7c2d45ef37",
    ),
    "maker-fighter-1.4.bin": (
        "https://m5burner-cdn.m5stack.com/community/45457/2106926270773600257/2121159555465297922/bin/2121159555465297923.bin",
        "d96962362b262bcc4e5abcf6a720a2de1a53f0869c87916fd3f798eb845e08b6",
    ),
}

DOC_CASES = (
    "touch-1", "touch-2", "imu-1", "power-1", "rtc-1", "rtc-2", "microsd-1",
    "wakeup-1", "wakeup-2", "wifi-1", "wifi-2", "wifi-3", "wifi-1-softap",
    "mic-1", "speaker-1-corrected",
)

SECTOR_BYTES = 512
PART_START = 2048
CARD_SECTORS = 131072


def verify(path, expected):
    with path.open("rb") as binary:
        actual = file_digest(binary, "sha256").hexdigest()
    if actual != expected:
        raise ValueError(f"{path}: SHA-256 {actual}, expected {expected}")


def prepare_firmware(source, out):
    archive = source / "arduino-docs"
    if archive.is_dir():
        for case in DOC_CASES:
            root = archive / case
            manifest = json.loads((root / "firmware.json").read_text())
            name = manifest["merged_image"]
            verify(root / name, manifest["files"][name]["sha256"])
    out.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=out) as tmp:
        for name, (url, expected) in STOCK.items():
            target = out / name
            if target.is_file():
                verify(target, expected)
                continue
            local = source / name
            partial = Path(tmp) / name
            if local.is_file():
                shutil.copyfile(local, partial)
            else:
                with urlopen(url, timeout=60) as response, partial.open("wb") as binary:
                    shutil.copyfileobj(response, binary)
            verify(partial, expected)
            partial.replace(target)


def png(path, width, height, rgb):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    pixels = (b"\0" + bytes(rgb) * width) * height
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) +
                     chunk(b"IDAT", zlib.compress(pixels)) + chunk(b"IEND", b""))


def sd_seeds(out):
    card = out / "tab5-sd-seed.img"
    with card.open("wb") as image:
        image.truncate(CARD_SECTORS * SECTOR_BYTES)
        image.seek(446)
        image.write(struct.pack("<8sII", bytes.fromhex("00feffff0cfeffff"), PART_START,
                                CARD_SECTORS - PART_START))
        image.seek(510)
        image.write(b"\x55\xaa")
    volume = f"{card}@@{PART_START * SECTOR_BYTES}"
    subprocess.run(["mformat", "-i", volume, "-F", "-H", str(PART_START),
                    "-T", str(CARD_SECTORS - PART_START), "-v", "M5FIXTURE", "::"], check=True)
    with TemporaryDirectory(dir=out) as directory:
        fixtures = Path(directory)
        first = fixtures / "TestPicture01.png"
        second = fixtures / "TestPicture02.png"
        colors = ((32, 88, 200), (176, 72, 32))
        png(first, 320, 240, colors[0])
        png(second, 320, 240, colors[1])
        subprocess.run(["mcopy", "-i", volume, first, second, "::"], check=True)
        render = out / "tab5-sd-render-seed.img"
        shutil.copyfile(card, render)
        images = []
        for number, color in enumerate(colors, 1):
            path = fixtures / f"tab5_test_picture_1280_x_720_{number:02}.png"
            png(path, 1280, 720, color)
            images.append(path)
        subprocess.run(["mcopy", "-i", f"{render}@@{PART_START * SECTOR_BYTES}", *images, "::"],
                       check=True)


def mic_inputs(out):
    rate = 17000
    for filename, amplitude in (("mic-tone.wav", 4096), ("mic-silence.wav", 0)):
        samples = [int(amplitude * math.sin(2 * math.pi * 733 * n / rate)) for n in range(10 * rate)]
        with wave.open(str(out / filename), "wb") as target:
            target.setparams((1, 2, rate, 0, "NONE", "not compressed"))
            target.writeframes(struct.pack(f"<{len(samples)}h", *samples))


if __name__ == "__main__":
    source, out = map(Path, sys.argv[1:])
    prepare_firmware(source, out / "firmware")
    sd_seeds(out)
    mic_inputs(out)
