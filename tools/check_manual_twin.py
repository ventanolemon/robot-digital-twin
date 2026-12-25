"""Запустить набор MuJoCo и собрать протокол. Работа только с локальными файлами."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'out/mv_twin'
CASES={**{f'run{n}':['--steps',str(n)] for n in range(1,7)},
       **{s:['--case',s] for s in ('teach','ring','grip','blocked')}}


def report():
    lines=['# Пульт 13.3 в MuJoCo','',
           'Данные относятся к модели. Переносить команды и напряжения на робота нельзя.',
           'Порядок в каждой тройке — CH4, CH8, CH6. Порог ошибки ±12 мВ. Значения в мВ.',
           '', '| Условие | Записано | Воспроизведено | Ошибка | Максимум за 2 с | Обе губки |',
           '|---|---|---|---|---:|---:|']
    times=[]
    for name in CASES:
        folder=OUT/name
        r=json.loads((folder/'result.json').read_bytes())
        assert r['source']=='simulation_only' and r['commands_after_fault']==0
        with (folder/'telemetry.csv').open(encoding='utf-8-sig') as f:
            rows=list(csv.DictReader(f))
        assert len({row['q8'] for row in rows if row['q8']})==1
        if name=='blocked':
            assert r['status']=='protective_stop' and 'CH8' in r['reason']
            diff=r['trigger']['mv8']-r['initial'][1]
            lines+=['',f'В [сцене со смещением кольца](blocked/telemetry.csv) CH8 отклонился на {diff:+} мВ. '
                    'Пульт прекратил передачу при превышении допуска.']
            continue
        assert r['status']=='passed' and 'Ошибка АЦП' in r['ain1_stop']
        times.extend([r['jog_recovery_s'],r['go_recovery_s']])
        assert max(times)<1.5
        assert r['onboard']==(name=='teach')
        assert max(map(abs,r['error_mv']))<=12 and r['max_hold_error_mv']<=12
        assert all(abs(x-y)<=12 for x,y in zip(r['released'],r['start']))
        held='—'
        if r['ring_mm']:
            held=f"{r['both_jaws']}/{r['hold_samples']}"
        if name=='grip':
            assert r['both_jaws']==r['hold_samples']
        label={'ring':'Кольцо А','grip':'Кольцо Б','teach':'Мастер CAL и GO'}.get(name,'Шагов на ось — '+str(r['steps']))
        vals=[' / '.join(map(str,r[k])) for k in ('recorded','replayed','error_mv')]
        lines.append(f'| [{label}]({name}/telemetry.csv) | '+ ' | '.join(vals+[str(r['max_hold_error_mv']),held])+' |')
    lines+=['','В девяти завершённых циклах после GO проверены удержание, ручное раскрытие и возврат на старт. '
            'Мастер CAL измерил старт и границы в модели, записал пять пар во временный профиль и передал управление пульту.',
            '',f'В {len(times)} коротких пропусках AIN1 восстановление заняло до {max(times):g} с после обнаружения. '
            'Пропуск в ручном режиме проверялся с отбрасыванием шага. В GO проверено ожидание R. '
            'При постоянном обрыве в течение 1,5 с передавалось прежнее задание. За 2 с после защитной остановки новых команд не было.',
            '', 'Контакты учитывались по геометрии MuJoCo 20 раз в секунду. Кольца А и Б расположены на 60 мм впереди '
            'и на 36,5 и 35,5 мм левее оси соответственно. Стартовое раскрытие губок также различается. '
            'Совпадение мВ само по себе не доказывает захват. Подъём кольца в этих сценариях не проверялся.']
    draft=ROOT/'out/point_grasp_13/captured/grasp_01_M_draft.json'
    if draft.exists():
        data=json.loads(draft.read_bytes())
        mv=[]
        for entry in data['evidence']:
            raw=(draft.parent/entry['file']).read_bytes()
            assert hashlib.sha256(raw).hexdigest()==entry['sha256']
            mv.extend(x['data']['points']['arm']['mv'][1] for x in json.loads(raw))
        valid=[v for v in mv if v is not None]
        lines+=['','## Архив стенда','',
                f'«захват_01» остаётся черновиком. Из {len(mv)} ответов монитора CH8 пропущен в {len(mv)-len(valid)}. '
                f'Границы {min(valid)} и {max(valid)} мВ, разброс {max(valid)-min(valid)} мВ. '
                'Сверены контрольные суммы трёх исходных файлов. Это архивные ответы HTTP, среди них есть повторы.']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print(OUT/'REPORT.md')


if __name__=='__main__':
    if not __debug__:
        raise SystemExit('Нужен Python без -O')
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--report-only',action='store_true')
    if not ap.parse_args().report_only:
        for name,options in CASES.items():
            subprocess.run([sys.executable,'-B',str(ROOT/'run_mv_twin.py'),*options,
                            '--output',str(OUT/name)],cwd=ROOT,check=True)
    report()
