"""Record the observed working elbow reference from passive monitoring. Never guess a pulse."""
from argparse import ArgumentParser
import json
from pathlib import Path
from statistics import median

from .host.profile import checked, load_profile


def reference(lines):
    latest, rows = None, []
    for raw in lines:
        s = json.loads(raw)
        if "profile" in s:
            continue
        if s.get("phase") in ("connecting", "stopped"):
            continue
        if (s.get("phase") != "monitor" or s.get("state") != "IDLE" or s.get("active")
                or s.get("drive") or s.get("turn") or s.get("us") != [None]*3):
            raise ValueError("Выберите журнал наблюдения без команд движения")
        ms = s.get("scan_ms")
        if ms == latest:
            continue
        mv = s["mv"]
        if (type(ms) is not int or type(s.get("age_ms")) is not int or s["age_ms"] > 180 or
                len(mv) != 3 or any(type(v) is not int or not 10 <= v <= 5099 for v in mv)):
            rows.clear()
            continue
        if latest is not None and not 0 < ms - latest <= 180:
            rows.clear()
        rows.append(mv)
        latest = ms
    window = rows[-5:]
    if len(window) < 5 or any(max(c)-min(c) > 12 for c in zip(*window)):
        raise ValueError("В конце нужны пять свежих стабильных точек")
    a, b, c = map(median, zip(*window))
    if not (150 <= a <= 194 and (1854 <= c <= 1878 or 2400 <= c <= 2430)):
        raise ValueError("Нужны поднятое плечо и начальная позиция губок")
    return a, b, c


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("log", type=Path)
    p.add_argument("assembly")
    p.add_argument("--output", type=Path, default=Path("working.json"))
    args = p.parse_args()
    with args.log.open(encoding="utf8") as src:
        a, b, c = reference(src)
    profile = load_profile(Path(__file__).with_name("host") / "robot.example.json")
    result = checked(dict(profile, assembly=args.assembly, elbow_extended_mv=b))
    with args.output.open("x", encoding="utf8") as out:
        json.dump(result, out, ensure_ascii=False, indent=2)
        out.write("\n")
    print("Медианы CH4 / CH8 / CH6, мВ", a, b, c)
    print("Сохранён ориентир CH8 для окна. Импульс удержания неизвестен. Управление рукой не включено.")


if __name__ == "__main__":
    main()
