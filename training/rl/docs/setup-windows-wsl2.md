# Train on a Windows PC with an NVIDIA card

Use this if the Mac is too slow. You don't need to replace Windows with Ubuntu: WSL2 runs Ubuntu inside Windows and can use the graphics card.

You need Windows 11, or Windows 10 version 2004 or newer, and about 30 GB of free disk space.

**1. Update the graphics driver in Windows.** Install the latest one from [NVIDIA](https://www.nvidia.com/drivers), then restart. You need version 580 or newer.

> Never install a graphics driver inside Ubuntu. The Windows driver is shared with it, and a second one breaks that.

**2. Install WSL2.** Right-click the Start button, choose Terminal (Admin) or PowerShell (Admin), and run:

```powershell
wsl --install
```

Restart the PC. Open **Ubuntu** from the Start menu and choose a username and password when asked. The password stays invisible while you type.

**3. Check that Ubuntu sees the card.** Everything from here is typed in the Ubuntu window:

```sh
nvidia-smi
```

You should see your card's name and its memory. If not, go back to step 1, then run `wsl --update` in PowerShell.

**4. Install the tools and the project:**

```sh
sudo apt update && sudo apt install -y git curl libegl1
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.bashrc
cd ~
git clone https://github.com/ivan-lyf/micro_penguin
cd micro_penguin/training/rl
```

Keep the project in this Ubuntu home folder, not under `/mnt/c`, where files are much slower.

**5. Time the card.** The first run downloads several gigabytes:

```sh
uv run --extra gpu penguin benchmark --device gpu
```

**6. Train, test and film:**

```sh
uv run --extra gpu penguin train --device gpu --name first
uv run --extra gpu penguin test runs/first/policy.bin
MUJOCO_GL=egl uv run --extra gpu penguin video runs/first/policy.bin
explorer.exe runs\\first
```

The last command opens the folder in Windows. Always include `--extra gpu`; without it, uv removes the graphics card parts.

Turn off sleep in Windows' power settings while training.

## Graphics memory

A 4060 Ti reports 8 GB "dedicated" and 16 GB "shared". Only the dedicated 8 GB counts; shared memory is ordinary RAM and far slower.

By default 4096 penguins train at once. If you see "out of memory", close games and browsers, then halve the number: add `--robots 2048`, then `--robots 1024`.

## If something goes wrong

- **`wsl --install` only prints help:** WSL is already there. Run `wsl --install -d Ubuntu`.
- **The install stops at 0.0%:** run `wsl --install --web-download -d Ubuntu`.
- **"No NVIDIA graphics card found":** check step 3, and that the command has `--extra gpu`.

Sources, checked 2026-12-31: [Microsoft's WSL install guide](https://learn.microsoft.com/en-us/windows/wsl/install), [NVIDIA's CUDA on WSL guide](https://docs.nvidia.com/cuda/wsl-user-guide/index.html), [uv installation](https://docs.astral.sh/uv/getting-started/installation/).
