# SPDX-License-Identifier: MIT
"""Pack recorded lines into the one file the head chip plays.

    python make_voice.py <folder with .wav files> ../head/voice/voice.bin

Each recording is named after its line in head/voice/lines.txt, such as hello.wav.
Lines without a recording are left out, and the penguin chirps instead. Needs numpy.
Any 16-bit .wav works. To convert one on a Mac:

    afconvert -f WAVE -d LEI16@16000 -c 1 hello.m4a hello.wav
"""
import pathlib
import re
import struct
import sys
import wave

import numpy as np

RATE = 16000
LIMIT = 280_000  # bytes, so that the head program still fits with some room to spare
ROOT = pathlib.Path(__file__).resolve().parents[1]
STEPS = [int(x) for x in re.search(r"kSteps\[89\] = \{(.*?)\}", (ROOT / "shared/src/voice.cpp").read_text(),
                                  re.S).group(1).split(",")]
MOVE = [-1, -1, -1, -1, 2, 4, 6, 8]


def lines():
    for row in (ROOT / "head/voice/lines.txt").read_text().splitlines():
        if row and row[0] != "#":
            number, name, text = row.split(None, 2)
            yield int(number), name, text


def load(path):
    """Read, make mono, change to 16 kHz, cut the silence and even out the loudness."""
    with wave.open(str(path)) as w:
        if w.getsampwidth() != 2:
            raise SystemExit(f"{path}: save it as 16-bit")
        x = np.frombuffer(w.readframes(w.getnframes()), "<i2").reshape(-1, w.getnchannels()).mean(1)
        rate = w.getframerate()
    if rate != RATE:
        n = round(len(x) * RATE / rate)
        x = np.fft.irfft(np.fft.rfft(x)[:n // 2 + 1], n) * n / len(x)
    level = np.abs(x)
    if not level.max():
        raise SystemExit(f"{path}: silent")
    loud = np.flatnonzero(level > level.max() * 0.02)
    x = x[max(0, loud[0] - 320):loud[-1] + 1600]
    fade = np.minimum(1, np.minimum(np.arange(len(x)), np.arange(len(x))[::-1]) / 160)
    return x * fade * 29000 / level.max()


def encode(x):
    """IMA ADPCM: store each change in 4 bits, with a step size that adapts."""
    codes, now, i = [], 0, 0
    for want in np.round(x).astype(int).tolist():
        step, d = STEPS[i], want - now
        code, d = (8, -d) if d < 0 else (0, d)
        code |= min(7, d * 4 // step)
        c = step >> 3
        c += step if code & 4 else 0
        c += step >> 1 if code & 2 else 0
        c += step >> 2 if code & 1 else 0
        now = max(-32768, min(32767, now - c if code & 8 else now + c))
        i = max(0, min(88, i + MOVE[code & 7]))
        codes.append(code)
    codes += [0] * (len(codes) % 2)
    return bytes(a | b << 4 for a, b in zip(codes[::2], codes[1::2]))


def main(folder, out):
    found = [(n, name, load(p)) for n, name, _ in lines() if (p := pathlib.Path(folder) / f"{name}.wav").exists()]
    head = b"PGVC" + struct.pack("<2H", 1, len(found))
    at, table, sound = 8 + 12 * len(found), b"", b""
    for n, name, x in found:
        table += struct.pack("<3I", n, at + len(sound), len(x))
        sound += encode(x)
        print(f"{name:15} {len(x) / RATE:.1f} s")
    data = head + table + sound
    if len(data) > LIMIT:
        raise SystemExit(f"{len(data)} bytes is too much, the limit is {LIMIT}")
    pathlib.Path(out).write_bytes(data)
    print(f"{len(found)} of {len(list(lines()))} lines, {len(data)} bytes")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(*sys.argv[1:])
