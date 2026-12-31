# The penguin's voice

`voice.bin` holds the 16 recorded lines listed in [lines.txt](lines.txt), packed for the head chip. A computer spoke them; no person was recorded.

| What | Detail |
| --- | --- |
| Voice | [Kokoro-82M](https://huggingface.co/hexgrad/Kokoro-82M) version 1.0 by hexgrad, voice `af_heart`, pitch raised by 1.3 |
| Licence | The voice model is under the Apache 2.0 licence. Its author says it was trained only on audio that may be used this way |
| Run with | [kokoro-onnx](https://github.com/thewh1teagle/kokoro-onnx) 0.7.0, MIT licence |

To change the words, edit `lines.txt` and follow the steps at the top of [speak.py](../../tools/speak.py). The voice model is not stored in this repository.
