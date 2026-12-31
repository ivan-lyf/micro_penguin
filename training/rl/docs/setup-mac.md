# Train on a Mac

This is the first path to try. It uses the Mac's processor and needs an Apple chip (M1 or newer) with macOS 14 or newer.

**1. Install uv.** It fetches Python and everything else. Open Terminal and paste:

```sh
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Close Terminal and open it again.

**2. Get the project,** or update it if you already have it:

```sh
git clone https://github.com/ivan-lyf/micro_penguin
cd micro_penguin/training/rl
```

**3. Time your Mac.** This takes about two minutes, plus downloads the first time:

```sh
uv run penguin benchmark
```

The last line says roughly how long a full training run would take on your Mac. Plug it in and close heavy apps first.

**4. Train.** Begin with the walk that already works and practise a little more. This is about a sixth of a full run, so 5 to 10 minutes on an M1 Pro:

```sh
caffeinate -i uv run penguin train --name first --start-from policies/walk-v3.pt
```

Use the same command after you change a size, a weight or a reward in `penguin.toml`. To begin from nothing instead, leave out `--start-from`. That takes six times as long.

`caffeinate` stops the Mac from falling asleep; keep the lid open. Press Control-C to stop; it saves first. To carry on later:

```sh
caffeinate -i uv run penguin train --name first --resume
```

**5. Test and watch the result:**

```sh
uv run penguin test runs/first/policy.bin
uv run penguin video runs/first/policy.bin
open runs/first/policy.mp4
```

## Reading the progress line

| Word | Meaning | Good sign |
| --- | --- | --- |
| ticks | Practice so far, 50 ticks per simulated second | |
| points | Total reward per second | Rises, then levels off |
| speed, turn | How well it follows requests | Rises |
| steps | Feet on and off the floor in time | Rises |
| s between falls | Average time on its feet | Rises early |

## If something goes wrong

- **The Mac is slow while training:** use fewer penguins, for example `--robots 512`. It learns from less at a time, so it may need more ticks.
- **`uv: command not found`:** open a new Terminal window.
- **It is too slow:** train on the PC instead, with [the Windows guide](setup-windows-wsl2.md). The policy file is the same either way.

Source: [uv installation](https://docs.astral.sh/uv/getting-started/installation/).
