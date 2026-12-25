"""Offline, repeatable DEMO18 bench. No hardware or serial devices required."""
import argparse
import csv
import hashlib
import json
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from twin.boards import BoardConfig, BENCH
from twin.demo18_lab import CASES, INPUT, ROOT, load_archive, simulate
from twin.power_report import write_html


def version():
    sources = [ROOT / name for name in (
        'model/robot_model.json', 'model/demo18_2512.json', 'twin/boards.py',
        'twin/demo18_lab.py', 'twin/usb_cdc.py', 'twin/twin.py', 'twin/logic.py',
        'twin/power_report.py', 'run_board_lab.py', 'twin/uno_native.py',
        'twin/circuit.py', 'twin/devices.py', 'demo18/host/control.py',
        'demo18/host/wheels.json', 'demo18/host/profile.py',
        'demo18/firmware/firmware.ino.hex', 'demo18/firmware/controller.cpp',
        'demo18/firmware/firmware.ino', 'demo18/firmware/tests/bench.cpp')]
    sources.extend((ROOT / 'demo18/firmware/tests').rglob('*.h'))
    sources.extend(p for p in (ROOT / 'twin/avr_demo18').glob('*') if p.is_file())
    return {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(sources)}


def save_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + '\n',
                    encoding='utf8')


def export(directory, runs, archive, config):
    summary, rows, display = [], [], []
    for run in runs:
        summary.append({k: v for k, v in run.items() if k not in ('samples', 'avr')})
        display.append({k: v for k, v in run.items() if k != 'avr'})
        for n, panel in enumerate(run['panels'], 1):
            rows.append(dict(case=run['case'], firmware=run['firmware'], panel=n,
                             **{k: v for k, v in panel.items() if k not in ('usb', 'last_mv')},
                             **{k + '_v_min': v for k, v in run['power']['min_v'].items()},
                             pi_resets=run['power']['pi_resets'], uno_resets=run['power']['uno_resets']))
    save_json(directory / 'summary.json', summary)
    save_json(directory / 'inputs.json', dict(boards=asdict(config), archive=archive, sha256=version()))
    with (directory / 'comparison.csv').open('w', encoding='utf8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        w.writerows(rows)
    write_html(directory / 'report.html', display)


def main():
    p = argparse.ArgumentParser(description='Локальная проверка DEMO18. Только виртуальные платы.')
    p.add_argument('--case', choices=CASES, nargs='+', help='Без выбора выполняются все опыты C++')
    p.add_argument('--hex', action='store_true', help='Исполнять HEX на AVR вместо быстрого C++')
    p.add_argument('--archive', type=Path, default=INPUT)
    p.add_argument('--config', type=Path, help='JSON с изменёнными полями BoardConfig')
    p.add_argument('--out', type=Path, help='Новый или пустой каталог отчёта')
    p.add_argument('--open', action='store_true', help='Открыть HTML после локального расчёта')
    args = p.parse_args()
    cases = args.case or [name for name in CASES if name != 'avr']
    if len(set(cases)) != len(cases):
        p.error('повторяющиеся сценарии')
    directory = args.out or ROOT / 'out/sessions' / datetime.now().strftime('%Y%m%d_%H%M%S_twin')
    if directory.exists() and any(directory.iterdir()):
        p.error('укажите пустой каталог, чтобы сохранить предыдущий прогон')
    directory.mkdir(parents=True, exist_ok=True)
    archive = load_archive(args.archive)
    config = BoardConfig(**(asdict(BENCH) | (json.loads(args.config.read_text(encoding='utf8')) if args.config else {})))
    runs = []
    for case in cases:
        result = simulate(case, archive=archive, config=config,
                          firmware='hex' if args.hex else 'native',
                          log_path=directory / f'{case}.csv')
        save_json(directory / f'{case}.json', result)
        runs.append(result)
        for row in result['panels']:
            print(f"{case:<12} {result['firmware']:6}  {row['duration_s']:8.3f} с   "
                  f"{row['status_count']:5} STATUS   {row['phase']}  "
                  f"{row['flags']}  {row['error']}", flush=True)
    export(directory, runs, archive, config)
    print(directory / 'report.html')
    if args.open:
        import webbrowser
        webbrowser.open((directory / 'report.html').resolve().as_uri())


if __name__ == '__main__':
    main()
