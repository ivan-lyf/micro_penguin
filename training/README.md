# Training

This folder holds the simulations that work out how the penguin walks, before any real parts are at risk.

| Folder | What it is |
| --- | --- |
| [waddle/](waddle/) | A simple simulated penguin that repeats one fixed waddle. It showed that these legs can walk and turn at the planned weight. |
| [rl/](rl/) | A thousand simulated penguins that learn to balance and walk by trial and error (reinforcement learning, or RL). The result runs on the real penguin. |

## Try the waddle

You need Python 3. From the main folder of the project:

```sh
cd training/waddle
pip install -r requirements.txt
python evaluate.py
```

It prints how far the penguin walked, or when it fell, for different weights, floors and motor strengths.

`waddle.py` and `turn.py` search for a new walk and a new turn. They take much longer and overwrite the saved ones, `gait.npy` and `turn.npy`.

- [moves/](moves/): getting up after a fall, sitting down, rising, and how far away a backflip is. Simulation only.
