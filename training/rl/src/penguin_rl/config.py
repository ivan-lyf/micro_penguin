"""Reads penguin.toml, the one file that holds every size, weight and setting."""
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def load(experiment=None) -> dict:
    """penguin.toml, with the few values in experiments/<name>.toml replaced if a name is given."""
    cfg = tomllib.loads((ROOT / "penguin.toml").read_text(encoding="utf-8"))
    if experiment:
        path = ROOT / "experiments" / f"{experiment}.toml"
        if not path.exists():
            raise SystemExit(f"No experiment called {experiment}. Available: {', '.join(sorted(p.stem for p in path.parent.glob('*.toml')))}")
        for section, values in tomllib.loads(path.read_text(encoding="utf-8")).items():
            for key, value in values.items():
                if key not in cfg.get(section, {}):
                    raise SystemExit(f"{path.name}: penguin.toml has no [{section}] {key}")
                cfg[section][key] = value
    return cfg
