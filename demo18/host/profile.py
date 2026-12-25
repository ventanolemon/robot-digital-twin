"""Parameters of one physical assembly. Never load a simulator profile."""

import json
from pathlib import Path


LIMITS = {
    "elbow_hold_us": (976, 1980),
    "elbow_extended_mv": (100, 3200),
    "drive_pwm": (1, 40),
    "travel_mm": (200, 300),
    "drive_timeout_ms": (100, 5000),
    "turn_us": (1000, 2000),
    "half_turn_ms": (100, 2500),
}
MODES = ("prepare", "drive", "grip", "turn", "check_turn", "place", "full")
ARM_MODES = ("prepare", "grip", "place", "full")


def checked(profile):
    required = {"schema", "assembly", "carry18_record", *LIMITS}
    if (type(profile) is not dict or set(profile) != required or
            profile.get("schema") != "demo18-physical-v1"):
        raise ValueError("Ожидается профиль demo18-physical-v1 для стенда")
    for key in ("assembly", "carry18_record"):
        if type(profile[key]) is not str or profile[key] != profile[key].strip():
            raise ValueError(f"Некорректная строка {key}")
    for key, (lo, hi) in LIMITS.items():
        value = profile[key]
        if value is None:
            continue
        if type(value) is not int or not lo <= value <= hi:
            raise ValueError(f"{key} должен быть целым числом от {lo} до {hi}")
    return dict(profile)


def unique_keys(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError("В профиле повторяется ключ")
    return result


def load_profile(path):
    return checked(json.loads(Path(path).read_text(encoding="utf-8-sig"),
                              object_pairs_hook=unique_keys))


def missing(profile, mode):
    fields = ["assembly"]
    if mode in ARM_MODES:
        fields += ["carry18_record", "elbow_hold_us", "elbow_extended_mv"]
    if mode in ("drive", "full"):
        fields += ["drive_pwm", "travel_mm", "drive_timeout_ms"]
    if mode in ("turn", "check_turn", "place", "full"):
        fields.append("turn_us")
    if mode in ("check_turn", "place", "full"):
        fields.append("half_turn_ms")
    names = [name for name in fields if not profile[name]]
    return "Заполните " + ", ".join(names) if names else ""
