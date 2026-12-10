"""Locate and describe the checked-in HTS20L MuJoCo model."""

from __future__ import annotations

from pathlib import Path


HERE = Path(__file__).resolve().parent
MODEL_PATH = HERE.parent.parent / "nematode_model" / "hts20l_nematode.xml"
JOINT_COUNT = 10
MODULE_COUNT = JOINT_COUNT + 1
UNDERBODY_MODES = ("wheels",)


def build_model_file(underbody: str = "wheels") -> Path:
    """Return the authoritative MJCF path; never regenerate or overwrite it."""
    if underbody != "wheels":
        raise ValueError("The HTS20L model currently defines the wheel underbody only")
    if not MODEL_PATH.is_file():
        raise FileNotFoundError(f"MuJoCo model not found: {MODEL_PATH}")
    return MODEL_PATH
