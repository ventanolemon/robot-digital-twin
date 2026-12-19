# robot_main_ver_13 — главная программа робота

| Файл | Что делает |
|---|---|
| `robot_main_ver_13.py` | **Мастер-программа.** Связывается с Uno, читает пульт и клавиатуру, показывает состояние робота на экране терминала, ведёт ручной режим, а в авто-режиме — подрежимы Ожидание / Поиск / Сбор / Возврат / Аварийный останов (текущий пишется во второй строке экрана), принимает команды «Пуск», «Остановка», «Возврат», показывает заряд АКБ и пишет CSV-журнал. |

## Запуск

```
cd ~/robot_ver_13_3/robot/main/robot_main_ver_13
python3 robot_main_ver_13.py              # 1 — ручной режим, 2 — авто (Ожидание), 2 ещё раз — «Пуск»
python3 robot_main_ver_13.py --no-vision  # без камер, только ручной режим
python3 robot_main_ver_13.py --no-pad     # без пульта
python3 robot_main_ver_13.py --no-journal # не вести CSV-журнал
python3 robot_main_ver_13.py --stream     # + видео камер: http://robot.local:8000
python3 robot_main_ver_13.py --vision моя_программа   # зрение команды из папки vision/
python3 robot_main_ver_13.py --vision vision_object_ver_13 --grasp calc   # 13_2: предмет по пропорциям + захват по расчёту
python3 robot_main_ver_13.py --auto       # без экрана: сразу авто и «Пуск», после отчёта — выход
python3 robot_main_ver_13.py /dev/ttyACM0  # порт Uno вручную (обычно находится сам)
```

Зрение и захват можно не писать в командной строке, а один раз записать в `calib/data/auto.json`: `"vision": "vision_object_ver_13"`, `"grasp": "calc"`.

## Команды оператора в авто-режиме

| Команда | Клавиша | Текстом (Enter → слово → Enter) | Пульт |
|---|---|---|---|
| Пуск | 2 (второй раз) | `Пуск` / `Старт` | START |
| Остановка (Аварийный останов) | пробел | `Остановка` / `Стоп` | HOME |
| Возврат в зону старта | V | `Возврат` | — |
| Ручной режим | 1 | — | BACK |

## Чем пользуется

- `common/robot_common_ver_13.py` — связь с Uno, настройки, ограничители суставов;
- `common/battery_ver_13.py` — заряд АКБ; `common/journal_ver_13.py` — CSV-журнал;
- `gamepad/gamepad_ver_13.py` — пульт 8BitDo;
- `vision/…` — камеры (если запуск без `--no-vision`);
- `auto/mission_ver_13.py` (подрежимы), `auto/…` и `manipulator/grasp_ver_13.py` или `manipulator/calc_grasp_ver_13.py` (`--grasp calc`) — авто-режим;
- `calib/data/` — калибровки, маршрут `route.json`, настройки `auto.json`, `battery.json` (читает при запуске; клавиши G и U записывают точку захвата и позу «положить в резервуар»).

Пишет: `logs/journal/журнал_<дата>_<время>.csv`.

Клавиши и пульт — в общем `README.md`, раздел «Управление»; подрежимы — раздел 12.
