#!/usr/bin/env python3
"""
journal_ver_13.py — CSV-журнал выполнения задания (комплекс 13).

Главная программа пишет одну строку каждый цикл (20 раз в секунду, период 50 мс) в файл
logs/journal/журнал_ГГГГ-ММ-ДД_ЧЧ-ММ-СС.csv. Разделитель «;», кодировка UTF-8 с BOM — файл
сразу открывается в Excel по-русски. Новый файл — при каждом запуске программы.

Поля (требование SYS-060 и сверх него):
  время_с, время            — с начала записи и часы
  режим, подрежим, этап     — РУЧНОЙ/АВТО; Ожидание/Поиск/Сбор/Возврат/Аварийный останов; этап автомата
  событие                   — команда оператора, смена подрежима, причина остановки, отказ (пусто — нет)
  x_см, y_см, курс_град     — положение и курс от точки старта (x вправо, y вперёд, курс 0…360°, по часовой)
  цели_вблизи, цели_вдали   — результаты обнаружения: «цвет x/y см» и «цвет пеленг°/м»
  собрано                   — сколько трубочек собрано
  vл_%, vп_%                — команды двигателям (заданная скорость бортов, %)
  шим_л_%, шим_п_%          — что подала Uno на моторы
  сонар_л_мм, сонар_ц_мм, сонар_п_мм — расстояния до препятствий (пусто — датчика нет)
  омега_град_с              — угловая скорость платформы (гироскоп)
  акб_в, акб_%              — напряжение и уровень заряда АКБ
  энк_пл, энк_пп, энк_зл, энк_зп — показания энкодеров (импульсы с начала работы)
  статус_uno                — биты статуса телеметрии Uno (шестнадцатеричное)
  рука                      — углы суставов (нижний/средний/захват)
  сообщение                 — строка состояния программы
"""
import csv
import datetime
import os
import time

FIELDS = ['время_с', 'время', 'режим', 'подрежим', 'этап', 'событие', 'x_см', 'y_см', 'курс_град',
          'цели_вблизи', 'цели_вдали', 'собрано', 'vл_%', 'vп_%', 'шим_л_%', 'шим_п_%',
          'сонар_л_мм', 'сонар_ц_мм', 'сонар_п_мм', 'омега_град_с', 'акб_в', 'акб_%',
          'энк_пл', 'энк_пп', 'энк_зл', 'энк_зп', 'статус_uno', 'рука', 'рука_измерено', 'рука_вольты', 'рука_статус', 'сообщение']


class Journal:
    def __init__(self, folder, period_s=0.05):
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.path = os.path.join(folder, f'журнал_{stamp}.csv')
        self.f = open(self.path, 'w', newline='', encoding='utf-8-sig')
        self.w = csv.DictWriter(self.f, fieldnames=FIELDS, delimiter=';', extrasaction='ignore')
        self.w.writeheader()
        self.t0 = time.monotonic()
        self.period = period_s
        self.last = 0.0
        self.last_flush = self.t0
        self.events = []
        self.rows = 0

    def event(self, text):
        """Событие попадёт в ближайшую строку (несколько — через « | »)."""
        if text:
            self.events.append(str(text))

    def write(self, row, force=False):
        now = time.monotonic()
        if not force and not self.events and now - self.last < self.period * 0.9:
            return
        self.last = now
        row = dict(row)
        row['время_с'] = f'{now - self.t0:.2f}'
        row['время'] = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        row['событие'] = ' | '.join(self.events)
        self.events = []
        self.w.writerow(row)
        self.rows += 1
        if now - self.last_flush > 1.0:          # раз в секунду — на карту памяти
            self.f.flush()
            self.last_flush = now

    def close(self):
        try:
            self.f.flush()
            self.f.close()
        except (OSError, ValueError):
            pass
