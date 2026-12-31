"""Reads penguin.toml, the one file that holds every size, weight and setting."""
import tomllib
from pathlib import Path

DEFAULT = Path(__file__).resolve().parents[2] / "penguin.toml"


def load(path=None) -> dict:
    return tomllib.loads(Path(path or DEFAULT).read_text(encoding="utf-8"))
