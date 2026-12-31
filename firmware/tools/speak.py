# SPDX-License-Identifier: MIT
"""Speak the lines in head/voice/lines.txt with Kokoro, a free computer voice.

Only needed to change the words or the voice. Download kokoro-v1.0.int8.onnx and
voices-v1.0.bin (about 120 MB) from
https://github.com/thewh1teagle/kokoro-onnx/releases/tag/model-files-v1.0 and then:

    uv run --no-project --python 3.13 --with kokoro-onnx,numpy speak.py <folder with both files> recordings
    uv run --no-project --with numpy make_voice.py recordings ../head/voice/voice.bin
"""
import pathlib
import sys
import wave

import numpy as np
from kokoro_onnx import Kokoro

from make_voice import lines

VOICE = "af_heart"
PITCH = 1.3  # higher sounds smaller

if len(sys.argv) != 3:
    raise SystemExit(__doc__)
model, out = map(pathlib.Path, sys.argv[1:])
out.mkdir(exist_ok=True)
kokoro = Kokoro(str(model / "kokoro-v1.0.int8.onnx"), str(model / "voices-v1.0.bin"))
for _, name, text in lines():
    # Speak slowly, then play it faster: the pitch rises and the pace stays about the same.
    x, rate = kokoro.create(text, voice=VOICE, speed=1 / PITCH, lang="en-us")
    with wave.open(str(out / f"{name}.wav"), "wb") as w:
        w.setparams((1, 2, round(rate * PITCH), 0, "NONE", ""))
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())
