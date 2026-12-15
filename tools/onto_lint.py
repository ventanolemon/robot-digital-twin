# -*- coding: utf-8 -*-
"""Линтер онтологии и сверка со схемой v6.

Пишет logs/ontology_issues.jsonl (машинный лог) и logs/ontology_issues.md (для чтения).
Серия T — находки по электронике и сверке «онтология ↔ схема v6 ↔ модель»; серии A/E/R
взяты из разбора соседнего чата (sources/prior_review) и здесь не дублируются.

Запуск: python tools/onto_lint.py
"""
import datetime
import hashlib
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ttl_lite
from ttl_lite import IRI, Literal, RDF_TYPE

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TTL = os.path.join(ROOT, 'sources', 'ontology_copy.ttl')
HTML = os.path.join(ROOT, 'sources', 'robot_scheme_ver_6.html')
PRIOR = os.path.join(ROOT, 'sources', 'prior_review', 'findings.json')
OUT_DIR = os.path.join(ROOT, 'logs')
RDFS = 'http://www.w3.org/2000/01/rdf-schema#'

ALLOW_SUBJECT = {
    ':phy044': 'требование относится к месту установки батареи, а не к самому узлу',
    ':phy078': 'субъект текста — линии Trig/Echo датчика', ':phy084': 'субъект текста — линии Trig/Echo датчика',
    ':phy090': 'субъект текста — линии Trig/Echo датчика',
    ':phy109': 'требование относится к колесу мотора', ':phy116': 'требование относится к колесу мотора',
    ':phy123': 'требование относится к колесу мотора', ':phy130': 'требование относится к колесу мотора',
    ':phy159': 'в тексте два субъекта',
}

DECISIONS = {
    'T-09': dict(status='deferred', date='2026-12-07',
                 note='Владелец решил оставить как есть: требования phy006, phy018 не выполняются, сигнал batteryStatusSignal не имеет источника.'),
    'T-11': dict(status='accepted', date='2026-12-07',
                 note='Владелец решил пока не трогать: сонары в модели не установлены.'),
    'T-13': dict(status='confirmed', date='2026-12-07',
                 note='Владелец подтвердил 4WD: четыре приводных колеса. Запись clarify11 «Wild Thumper 6WD» в онтологии нужно исправить.'),
    'T-14': dict(status='confirmed', date='2026-12-07',
                 note='Владелец подтвердил 115. В схеме v6 нужно исправить математическую модель: «90 = стоп» → «115 = стоп».'),
    'T-30': dict(status='accepted', date='2026-12-07',
                 note='Владелец решил оставить как есть: наклон цели при переносе не управляется, размещение с наклоном допускается. '
                      'Кистевой сустав не добавляется, резервуар остаётся на втором ярусе. '
                      'После решения компоновка изменена по CAD-сборке 4WD: резервуар стоит на отдельных стойках позади руки.'),
}

CROSS = [
    dict(id='T-04', sev='conflict', prior=None,
         title='Питание энкодеров: онтология требует 5,1 В от линии датчиков, схема v6 питает их от 5 В Uno',
         ttl_re=r'Энкодер .* должен получать питание напряжением 5,1 В с линии датчиков',
         html_re=[r'энкодеры — от 5 В Uno', r'V = 5 В Uno'],
         detail='В схеме v6 энкодеры запитаны от рядов G-V-S шилда (5 В Uno, через USB-кабель и предохранитель 0,5 А). '
                'Требование phy133/136/139/142 не выполняется. Для двойника это означает, что ток энкодеров идёт через Pi и Uno, '
                'а не через LM2596; в целевом варианте ont энкодеры перенесены на линию датчиков.'),
    dict(id='T-05', sev='conflict', prior=None,
         title='Линия сервоприводов: онтология требует отдельный преобразователь, в схеме v6 один LM2596 на всё',
         ttl_re=r'линию сервоприводов напряжением 5,1 В отдельным понижающим преобразователем',
         html_re=[r'LM2596 один и питает Pi, Uno, PCA9685 и 4 сервопривода', r'Один LM2596 несёт всё 5-вольтовое'],
         detail='При одновременном упоре четырёх сервоприводов (2,8 А по схеме) суммарный ток 5 В превышает 3 А — предел модуля. '
                'Модель показывает провал шины и аварийное отключение Pi в варианте v6; в варианте ont линия сервоприводов выделена.'),
    dict(id='T-06', sev='gap', prior=None,
         title='Предохранители 5 А на линиях двигателей (phy172) в схеме v6 отсутствуют',
         ttl_re=r'линии двигателей плавкими предохранителями на ток 5 А',
         html_re=[], html_absent=[r'предохранител'],
         detail='Защита от короткого замыкания на линии двигателей не предусмотрена: ток ограничен только батареей и BMS (40 А). '
                'В варианте ont предохранитель 5 А добавлен.'),
    dict(id='T-07', sev='gap', prior=None,
         title='Выключатель линии двигателей (phy170) в схеме v6 отсутствует',
         ttl_re=r'отключать питание двигателей выключателем оператора',
         html_re=[], html_absent=[r'выключател'],
         detail='Обесточить двигатели оператор может только отключением батареи; аварийный останов в схеме программный. '
                'В варианте ont выключатель добавлен.'),
    dict(id='T-08', sev='conflict', prior=None,
         title='Формат телеметрии: онтология требует кадр 0x5A длиной 7 байт, схема v6 — кадры 0x5B/0x5C/0x5D',
         ttl_re=r'кадр телеметрии длиной 7 байт с заголовком 0x5A',
         html_re=[r'кадры 0x5B[^.]*', r'0x5C (колёса[^)]*)', r'0x5D (настройки[^)]*)'],
         detail='Требование phy012 не соответствует действующей схеме. В модели логики платы принят формат v6 (по решению владельца); '
                'раскладка полей кадров 0x5B/0x5C/0x5D предварительная и должна быть сверена с README комплекса 12.'),
    dict(id='T-09', sev='conflict', prior=None,
         title='Измерение напряжения батареи (phy006, phy018) невыполнимо: свободного аналогового входа нет',
         ttl_re=r'напряжение (?:аккумуляторной батареи на аналоговом входе|измерительного делителя батареи на свободный аналоговый вход)',
         html_re=[r'Свободных выводов у Uno не осталось'], html_absent=[r'делител'],
         detail='В схеме v6 заняты A0–A3 (энкодеры) и A4/A5 (I2C); делителя на схеме нет. Сигнал batteryStatusSignal и функция '
                '«Оценить оставшийся заряд» не имеют источника. Варианты: отдельный АЦП или монитор на I2C (INA219 на 0x41), мультиплексор, '
                'либо отказ от требования. Решение за владельцем.'),
    dict(id='T-10', sev='gap', prior=None,
         title='Обратная связь манипулятора (ADS1115 и четыре потенциометра) в схеме v6 отсутствует',
         ttl_re=r'Аналого-цифровой преобразователь обратной связи должен преобразовывать',
         html_re=[], html_absent=[r'ADS1115', r'потенциометр'],
         detail='Требования phy181–phy200, ts12 и правила D-10…D-12 не реализованы в схеме v6: сервоприводы управляются без обратной связи. '
                'В варианте ont обратная связь добавлена (ADS1115 на I2C 0x48, четыре потенциометра на линии датчиков).'),
    dict(id='T-11', sev='gap', prior=None,
         title='Выводы сонаров в онтологии не заданы, в схеме v6 правому сонару выводов нет',
         ttl_re=r'Номера выводов уточняются по Н-12', ttl_pred='hasVerificationCriterion',
         html_re=[r'правому сонару выводов нет', r'Сонары пока не установлены'],
         detail='Требования phy078/084/090 отсылают к параметру Н-12, которого нет в онтологии. В схеме v6 центральный сонар занимает D8/D9, '
                'левый возможен только при снятии каналов B задних энкодеров, правому выводов не хватает. Три сонара одновременно не реализуются.'),
    dict(id='T-12', sev='conflict', prior=None,
         title='Балансировочные отводы B1/B2 (phy041) у фактической батареи отсутствуют',
         ttl_re=r'балансировочные отводы B1',
         html_re=[r'имеет только 2 провода', r'нужна сборка с балансным разъёмом'],
         detail='Без отводов BMS 3S не выполняет защиту по банкам и балансировку. Требование phy041 не выполняется на имеющейся батарее.'),
    dict(id='T-13', sev='question', prior=None,
         title='Шасси: «Wild Thumper 6WD» (clarify11) против четырёх приводных колёс',
         ttl_re=r'Модель шасси по паспорту — Wild Thumper 6WD', ttl_pred='hasParameterValue',
         html_re=[r'Шасси на 4 колёсах'],
         detail='Шасси 6WD имеет шесть колёс; в схеме v6 и в source09 — четыре привода. Уточнить: 6WD с четырьмя моторами или 4WD.'),
    dict(id='T-14', sev='conflict', prior=None,
         title='Сервопривод поворота: в схеме v6 «стоп = 115» и одновременно «90 = стоп»',
         ttl_re=None, html_re=[r'стоп = 115', r'90 = стоп'],
         detail='В разделе «Потоки» указано «SG90 360°, стоп = 115», в математической модели — «θ1 — скорость, 90 = стоп». '
                'В двойнике принято 115 (параметр servo360.stop_deg); при команде 90 база вращается со скоростью −25 °/с.'),
    dict(id='T-15', sev='info', prior=None,
         title='Вывод D12 Uno неисправен (отмечено в схеме v6)',
         ttl_re=None, html_re=[r'D12 неисправен', r'неисправный D12'],
         detail='Канал A энкодера заднего правого мотора перенесён на D10. В модели D12 не используется; при изменении схемы это нужно учесть.'),
]


class Ctx:
    def __init__(self):
        with open(TTL, 'rb') as f:
            self.sha = hashlib.sha256(f.read()).hexdigest()
        self.g = ttl_lite.load(TTL)
        self.P = self.g.prefixes['']
        with open(TTL, encoding='utf-8') as f:
            self.lines = f.read().split('\n')
        with open(HTML, encoding='utf-8') as f:
            self.html = f.read().split('\n')
        self.start = {}
        for i, ln in enumerate(self.lines):
            m = re.match(r'^:([A-Za-z_][\w-]*)\s', ln)
            if m:
                self.start.setdefault(':' + m.group(1), i)

    def q(self, x):
        return self.g.qname(x)

    def label(self, s):
        return str(self.g.one(s, RDFS + 'label') or '')

    def ev_ttl(self, s, pred, maxlen=230):
        key = ':' + pred
        i0 = self.start.get(self.q(s))
        if i0 is None:
            return {'source': 'ontology', 'locator': self.q(s), 'line': None, 'text': ''}
        for i in range(i0, min(i0 + 40, len(self.lines))):
            ln = self.lines[i]
            if i > i0 and re.match(r'^:([A-Za-z_][\w-]*)\s', ln):
                break
            if ln.lstrip().startswith(key + ' '):
                return {'source': 'ontology', 'locator': self.q(s) + ' / ' + pred, 'line': i + 1, 'text': ln.strip()[:maxlen]}
        return {'source': 'ontology', 'locator': self.q(s) + ' / ' + pred, 'line': i0 + 1, 'text': ''}

    def find_ttl(self, pred, pattern, limit=6):
        rx = re.compile(pattern)
        out = []
        for s in sorted(self.g.subjects_of(self.P + pred), key=str):
            for o in self.g.objects(s, self.P + pred):
                if rx.search(str(o)):
                    out.append(self.ev_ttl(s, pred))
                    break
            if len(out) >= limit:
                break
        return out

    def find_html(self, pattern, limit=3, width=110):
        rx = re.compile(pattern, re.I)
        out = []
        for i, ln in enumerate(self.html, 1):
            m = rx.search(ln)
            if m:
                a = max(0, m.start() - width)
                out.append({'source': 'scheme_v6', 'locator': 'robot_scheme_ver_6.html', 'line': i, 'text': ln[a:m.end() + width].strip()})
                if len(out) >= limit:
                    break
        return out


def issue(iid, kind, sev, title, detail, evidence, check, prior=None):
    return dict(id=iid, kind=kind, severity=sev, title=title, detail=detail, evidence=evidence, check=check,
                prior_review=prior, status='open', ontology_sha256=None)


def check_garbled(c):
    rx = re.compile(r'[A-Za-zА-Яа-яЁё-]\d{3,}\s*мс')
    hits = {}
    for s, p, o in c.g.triples:
        if isinstance(o, Literal) and rx.search(str(o)):
            hits.setdefault(c.q(s), []).append(c.ev_ttl(s, c.q(p).lstrip(':')))
    out = []
    for subj, ev in hits.items():
        out.append(issue('T-01', 'ontology', 'error',
                         'Испорченный текст требования %s: «GY-521000 мс»' % subj,
                         'В тексте и критерии проверки требования %s результат глобальной замены « с » → «000 мс»: '
                         '«модуль GY-521 с микросхемой MPU-6050» превратилось в «GY-521000 мс микросхемой». '
                         'Следует восстановить исходный текст и проверить онтологию на другие следы этой замены.' % subj,
                         ev, 'garbled_text'))
    return out


def check_subject_device(c):
    rx = re.compile(r'^(.*?)\s+долж(?:ен|на|ны|но)\s')
    bad = []
    for s in sorted(c.g.subjects(RDF_TYPE, IRI(c.P + 'PhysicalRequirement')), key=str):
        q = c.q(s)
        dev = c.g.one(s, c.P + 'appliesToDevice')
        txt = str(c.g.one(s, c.P + 'hasRequirementText') or '')
        m = rx.match(txt)
        subj = m.group(1) if m else ''
        if subj and subj != c.label(dev) and q not in ALLOW_SUBJECT:
            bad.append((q, subj, c.label(dev), c.ev_ttl(s, 'hasRequirementText')))
    out = []
    k = 0
    for q, subj, dev, ev in bad:
        if 'Исполнительный контроллер' in subj:
            out.append(issue('T-02', 'ontology', 'error',
                             'Требование %s: субъект текста «%s» не совпадает с узлом «%s»' % (q, subj, dev),
                             'Требование закреплено за узлом «%s», но сформулировано для исполнительного контроллера. '
                             'Рекомендуемая формулировка: «6-осевой датчик движения должен быть выполнен на модуле GY-521 с микросхемой MPU-6050».' % dev,
                             [ev], 'subject_vs_device'))
        else:
            k += 1
            out.append(issue('T-03' + ('b' if k > 1 else ''), 'ontology', 'error',
                             'Требование %s относится к плате защиты, но закреплено за узлом «%s»' % (q, dev),
                             'Субъект текста — «%s». Требования к BMS следует закрепить за :batteryProtection; '
                             'сейчас у этого узла нет ни одного собственного требования (см. T-16).' % subj,
                             [ev], 'subject_vs_device'))
    return out


def check_nodes_without_requirements(c):
    have = set()
    for s in c.g.subjects(RDF_TYPE, IRI(c.P + 'PhysicalRequirement')):
        have.update(c.g.objects(s, c.P + 'appliesToDevice'))
    ev = []
    names = []
    for n in sorted(c.g.subjects(RDF_TYPE, IRI(c.P + 'PhysicalNode')), key=str):
        if n not in have:
            names.append('%s («%s»)' % (c.q(n), c.label(n)))
            ev.append(c.ev_ttl(n, 'hasDeviceModel'))
    if not names:
        return []
    return [issue('T-16', 'ontology', 'info',
                  'Узлы без собственных требований: ' + ', '.join(names),
                  'Требования к этим узлам закреплены за другими узлами (батареей, распределителем напряжения, бортовым компьютером). '
                  'Для двойника это означает отсутствие проверяемых параметров: например, у LM2596 нет требований к выходному току, КПД и пульсациям.',
                  ev, 'nodes_without_requirements')]


def check_labels(c):
    out = []
    ev = []
    for s in sorted(c.g.subjects(RDF_TYPE, IRI(c.P + 'SystemWideRequirement')), key=str):
        m = re.match(r'^:ts(\d+)$', c.q(s))
        nums = re.findall(r'\d+', c.label(s))
        if m and nums and int(nums[0]) != int(m.group(1)):
            ev.append(c.ev_ttl(s, 'label'))
    if ev:
        out.append(issue('T-17', 'ontology', 'info',
                         'Метки ts11/ts12 не совпадают с идентификаторами: ts11 → «ТС.10», ts12 → «ТС.11»',
                         'Дополняет A-12 (пропуск ts10): пропущен не только идентификатор, но и номер в метке. Либо переименовать ts11/ts12 в ts10/ts11, '
                         'либо исправить метки на «ТС.11» и «ТС.12».', ev, 'id_vs_label', prior='A-12'))
    ev = []
    for s, p, o in c.g.triples:
        if c.q(p) == 'rdfs:seeAlso' and isinstance(o, IRI) and str(o).startswith(c.P):
            ev.append({'source': 'ontology', 'locator': c.q(s) + ' / rdfs:seeAlso', 'line': c.start.get(c.q(s), 0) + 1, 'text': str(o)})
    if ev:
        out.append(issue('T-18', 'ontology', 'info',
                         'rdfs:seeAlso: внутренние узлы записаны полным IRI вместо префикса',
                         'Дополняет A-16: значения вида https://example.org/ontology#source13 следует записывать как :source13, '
                         'иначе они не совпадают с узлами графа при сравнении строк.', ev, 'full_iri_in_seealso', prior='A-16'))
    return out


def check_cross(c):
    out = []
    for spec in CROSS:
        ev = []
        if spec.get('ttl_re'):
            ev += c.find_ttl(spec.get('ttl_pred', 'hasRequirementText'), spec['ttl_re'])
            if not ev:
                continue
        for pat in spec.get('html_re', []):
            ev += c.find_html(pat)
        for pat in spec.get('html_absent', []):
            if not c.find_html(pat):
                ev.append({'source': 'scheme_v6', 'locator': 'robot_scheme_ver_6.html', 'line': None,
                           'text': 'в схеме v6 не найдено: «%s»' % pat})
        out.append(issue(spec['id'], 'cross', spec['sev'], spec['title'], spec['detail'], ev, 'cross_source', spec.get('prior')))
    return out


def check_twin():
    """Находки, полученные из моделирования двойником (вариант v6)."""
    sys.path.insert(0, ROOT)
    from twin.twin import Twin, load_model
    model = load_model()
    out = []
    P = lambda n: model['params'][n]['v']
    tw = Twin(model, 'v6')
    tw.force_bridge = [(1.0, True), (1.0, True)]
    tw.run(2.0)
    v = tw.motors['mlf'].wheel_speed
    pct = 100.0 * v / P('v_max')
    out.append(issue('T-19', 'twin', 'info',
                     'Уставка 100 %% недостижима: на полном ШИМ скорость %.2f м/с (%.0f %% от v_max = %.3f м/с)' % (v, pct, P('v_max')),
                     'Падение на ключах L298P (≈2,2 В) и сопротивление моста ограничивают напряжение на моторе: при 11,1 В на шине мотор получает '
                     'около 8,6 В вместо 11,1 В. При исходной уставке ПИД 100 %% (v_max = %.3f м/с) и колёсах Ø%.0f мм '
                     'регулятор выходит на насыщение. Уточните v_max по измерениям скорости.' % (P('v_max'), 1000 * P('wheel.d')),
                     [{'source': 'twin', 'locator': 'v6, полный ШИМ', 'line': None,
                       'text': 'v = %.3f м/с, напряжение на моторе %.2f В, ток канала %.3f А' % (v, tw.bridges[0].v_motor(), tw.bridges[0].i_out)}],
                     'twin_simulation'))

    def scen(tw_, t):
        tw_.pi.vl = tw_.pi.vr = 70 if t < 1.0 else 0
        if 1.0 <= t < 1.6:
            tw_.pi.vl, tw_.pi.vr = -70, -70
    tw = Twin(model, 'v6')
    s = tw.run(2.5, scen)
    peak = max(s['i_m'][0][1], s['i_m'][1][1])
    verdict = 'превышает предел L298P 2 А (phy025)' if peak > 2.0 else 'укладывается в предел 2 А, но запас %.0f %%' % (100.0 * (2.0 - peak) / 2.0)
    out.append(issue('T-20', 'twin', 'info',
                     'Реверс с +70 %% на −70 %%: пик тока канала %.2f А — %s' % (peak, verdict),
                     'При смене знака уставки оба мотора борта оказываются под полным напряжением против противо-ЭДС; ток одного мотора %.2f А '
                     'при требовании «до 1,0 А» (phy105). Рекомендация: ограничить скорость изменения уставки в прошивке.' % (peak / 2.0),
                     [{'source': 'twin', 'locator': 'v6, сценарий реверса', 'line': None,
                       'text': 'пик тока канала M1 %.2f А, M2 %.2f А, пик тока батареи %.2f А' % (s['i_m'][0][1], s['i_m'][1][1], s['i_bat'][1])}],
                     'twin_simulation'))
    out.append(issue('T-21', 'twin', 'info',
                     'На входе Pi напряжение %.2f В вместо 5,1 В' % s['v_pi'][0],
                     'Падение на кабеле micro-USB и предохранителе Pi (в модели 0,15 Ом) при токе около 1,1 А даёт 0,17 В. '
                     'Это ниже 5,1 В на выходе LM2596 и близко к порогу предупреждения Pi (≈4,63 В). Рекомендуется поднять выход LM2596 до 5,2–5,3 В '
                     'или использовать более короткий и толстый кабель. Значение сопротивления кабеля — допущение, проверить измерением.',
                     [{'source': 'twin', 'locator': 'v6, холостой ход', 'line': None,
                       'text': 'шина 5,1 В: %.3f В, на Pi: %.3f В, на Uno: %.3f В' % (s['v_5V1'][0], s['v_pi'][0], s['v_5vu'][0])}],
                     'twin_simulation'))
    return out


def check_geometry():
    """Находки по геометрической модели (model/geometry.json), если она собрана."""
    path = os.path.join(ROOT, 'model', 'geometry.json')
    if not os.path.exists(path):
        return []
    sys.path.insert(0, ROOT)
    from twin.geometry import check, load_geometry
    geo = load_geometry(path)
    r = check(geo)
    a = geo['arm']
    l1, l2 = a['link1']['len'], a['link2']['len']
    m1 = a['link1']['servo_mass'] + a['link1']['link_mass']
    m2 = a['link2']['servo_mass'] + a['link2']['link_mass']
    m3 = a['gripper']['palm_mass'] + a['gripper']['servo_mass'] + 2 * a['gripper']['jaw_mass']
    moment = (m1 * l1 / 2 + m2 * (l1 + l2 / 2) + m3 * (l1 + l2) + 0.05 * (l1 + l2 + a['gripper']['jaw_len'])) * 9.81
    stall = a['link1']['stall_nm']
    srcs = {}
    for p in geo['parts']:
        srcs[p.get('source')] = srcs.get(p.get('source'), 0) + 1
    reach = r['reach_floor']['reach_from_front'] * 100
    enough = ' Этого хватает на все четыре сочетания из E-03 (центр цели на 9,5…13,5 см).' if reach >= 13.5 else ''
    out = [issue('T-22', 'twin', 'info',
                 'Вылет манипулятора на уровне пола %.1f см при требовании 10 см' % reach,
                 'Геометрия (звенья %.1f и %.1f см, база на верхней пластине) даёт вылет %.1f см от переднего края.%s '
                 'Из %d деталей %d взяты из CAD-сборки, %d — допущения, %d — из онтологии, %d — по обмерам.'
                 % (l1 * 100, l2 * 100, reach, enough, len(geo['parts']), srcs.get('cad', 0), srcs.get('assumed', 0),
                    srcs.get('ontology', 0), srcs.get('measured', 0)),
                 [{'source': 'geometry', 'locator': 'model/geometry.json', 'line': None,
                   'text': 'поза захвата цели на 10 см: невязка %.4f м; поза размещения над резервуаром: невязка %.4f м' % (
                       pose_dist(geo), r['place']['dist'])}], 'geometry_check')]
    out.append(issue('T-23', 'twin', 'info',
                     'Момент упора MG90S (%.2f Н·м) меньше момента руки с объектом при горизонтальном вылете (%.2f Н·м)' % (stall, moment),
                     'При полностью вытянутой горизонтально руке с целевым объектом 50 г нагрузка на нижний сустав превышает момент '
                     'упора сервопривода: удерживать объект на полном вылете нельзя. Момент упора и массы звеньев — оценки, '
                     'их нужно уточнить измерением.',
                     [{'source': 'geometry', 'locator': 'model/geometry.json', 'line': None,
                       'text': 'массы: звено 1 %.3f кг, звено 2 %.3f кг, захват %.3f кг, объект 0,05 кг' % (m1, m2, m3)}], 'geometry_check'))
    tm = r['mass']
    out.append(issue('T-24', 'twin', 'info',
                     'Неучтённая масса %.2f кг из %.2f кг (%.0f %%)' % (tm['unaccounted'], geo['shared']['mass'],
                                                                     100 * tm['unaccounted'] / geo['shared']['mass']),
                     'Сумма масс деталей, колёс и манипулятора по геометрии — %.2f кг; остаток отнесён к шасси (провода, крепёж, '
                     'кронштейны). Масса робота 2 кг — допущение; часть масс деталей взята из CAD-сборки, часть — оценка. '
                     'После взвешивания значение chassis.mass нужно уточнить.' % tm['sum'],
                     [{'source': 'geometry', 'locator': 'model/geometry.json', 'line': None,
                       'text': 'детали %.3f + колёса %.3f + манипулятор %.3f кг' % (tm['parts'], tm['wheels'], tm['arm'])}], 'geometry_check'))
    return out


def pose_dist(geo):
    from twin.geometry import pose_for_target
    front = geo['params']['front_edge_x']['v']
    return pose_for_target(geo, (front + 0.10, 0.0, 0.01))['dist']


STEP_NAMES = {'drive': 'подъезд', 'pre': 'предзахват', 'grasp': 'захват', 'close': 'сжатие', 'lift': 'подъём',
              'rotate': 'поворот', 'place': 'размещение', 'release': 'отпускание', 'retreat': 'возврат', 'done': 'готово'}


def e12_angle(geo):
    """Угол между оптической осью ближней камеры и направлением на центр резервуара, градусы."""
    cam = next(c for c in geo['cameras'] if c['name'] == 'cam_near')
    resv = next(p for p in geo['parts'] if p['name'] == 'reservoir')
    pitch = math.radians(cam['pitch_deg'])
    d = (math.cos(pitch), 0.0, math.sin(pitch))
    v = [resv['pos'][k] - cam['pos'][k] for k in range(3)]
    cosang = sum(d[k] * v[k] for k in range(3)) / math.sqrt(sum(x * x for x in v))
    return math.degrees(math.acos(max(-1.0, min(1.0, cosang))))


def check_grasp():
    """Находки по сценарию захвата с контактами (out/grasp/results.json)."""
    path = os.path.join(ROOT, 'out', 'grasp', 'results.json')
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as f:
        res = json.load(f)
    sys.path.insert(0, ROOT)
    from twin.geometry import load_geometry
    geo = load_geometry()
    resv = next(p for p in geo['parts'] if p['name'] == 'reservoir')
    rim = resv['pos'][2] + resv['size'][2] / 2.0
    cam = next(c for c in geo['cameras'] if c['name'] == 'cam_near')
    out = []
    main_cases = {k: v for k, v in res.items() if 'поперёк' not in k}
    across = [v for k, v in res.items() if 'поперёк' in k]
    n = len(main_cases)
    placed = sum(1 for v in main_cases.values() if v['inside_reservoir'])
    flat = sum(1 for v in main_cases.values() if v.get('placed_flat'))
    rolling = sum(1 for v in main_cases.values() if v.get('placed_flat') and v['object_speed'] > 0.005)
    sq = [v['max_squeeze_n'] for v in main_cases.values()]
    cur = [v['max_servo_current_a'] for v in main_cases.values()]
    tilt = [v['object_tilt_deg'] for v in main_cases.values() if 'object_tilt_deg' in v]
    carry = [v['carry_tilt_deg'] for v in main_cases.values() if 'carry_tilt_deg' in v]
    rel = [v['release_tilt_deg'] for v in main_cases.values() if 'release_tilt_deg' in v]
    lean = ['%s — %.0f°' % (k, v['object_tilt_deg']) for k, v in main_cases.items()
            if not v.get('placed_flat') and 'object_tilt_deg' in v]
    upright = ' (в том числе стоит торцом)' if any(x >= 80.0 for x in tilt) else ''
    note = ' (в %d из них цель ещё катится в момент окончания прогона)' % rolling if rolling else ''
    out.append(issue('T-25', 'twin', 'info',
                     'Захват с контактами: центр цели в резервуаре в %d из %d случаев, плашмя — в %d из %d' % (placed, n, flat, n),
                     'Сценарий «подъезд → захват → перенос → размещение» через цепочку Pi → Uno → PCA9685 → сервоприводы '
                     'с контактами в MuJoCo. Центр цели оказывается в резервуаре в %d из %d сочетаний E-03 (остановка 7/10 см, '
                     'цель 5/7 см) в обоих вариантах. Плашмя на дне цель лежит в %d из %d случаев%s; в остальных она остаётся '
                     'с наклоном%s: %s. Сила сжатия %.1f…%.1f Н при пределе 10 Н, ток сервоприводов до %.2f А.'
                     % (placed, n, flat, n, note, upright, '; '.join(lean), min(sq), max(sq), max(cur)),
                     [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None,
                       'text': '; '.join('%s → %s' % (k, 'в резервуаре' if v['inside_reservoir'] else 'мимо') for k, v in main_cases.items())}],
                     'grasp_simulation', prior='E-03'))
    brown = {k: v for k, v in main_cases.items() if k.startswith('v6') and v['pi_brownout_ever']}
    if brown:
        ont_v = [v['min_5v'] for k, v in main_cases.items() if k.startswith('ont')]
        ev, where, amps, walls = [], set(), [], []
        for k, v in brown.items():
            st = v.get('steps', {})
            worst = min(st, key=lambda s: st[s]['min_5v']) if st else None
            w = st.get(worst, {})
            where.add(STEP_NAMES.get(worst, '—'))
            amps.append(w.get('max_servo_i_a', 0.0))
            walls.append(w.get('max_wall_n', 0.0))
            ev.append('%s: 5 В мин. %.2f В на шаге «%s», ток серво до %.2f А%s; Pi отключался: да'
                      % (k, w.get('min_5v', v['min_5v']), STEP_NAMES.get(worst, '—'), w.get('max_servo_i_a', 0.0),
                         ', сила на стенке до %.1f Н' % w['max_wall_n'] if w.get('max_wall_n', 0.0) > 0.5 else ''))
        touch = ' (цель касается стенки резервуара, до %.1f Н)' % max(walls) if max(walls) > 0.5 else ''
        out.append(issue('T-26', 'twin', 'conflict',
                         'В варианте v6 при переносе цели Pi отключается по провалу питания',
                         'В варианте v6 (один LM2596 на всё, без обратной связи манипулятора) при переносе цели шина 5,1 В '
                         'проседает до %.2f…%.2f В, и напряжение на Pi падает ниже порога 4,5 В: модель зафиксировала отключение Pi '
                         'в %d из %d случаев. Просадка приходится на шаг «%s» при суммарном токе сервоприводов до %.2f А%s. '
                         'В целевом варианте линия управления не проседает (%.2f В). Подтверждает T-05. Ограничения модели: провал '
                         'питания смоделирован как сброс тока Pi до 0,1 А и пауза связи 2 с, а не реальная перезагрузка; жёсткость '
                         'сервоприводов (kp = 1,5 Н·м/рад) — допущение, от неё зависит провисание руки.'
                         % (min(v['min_5v'] for v in brown.values()), max(v['min_5v'] for v in brown.values()), len(brown),
                            sum(k.startswith('v6') for k in main_cases),
                            ', '.join(sorted(where)), max(amps), touch, min(ont_v) if ont_v else 0.0),
                         [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None, 'text': '; '.join(ev)}],
                         'grasp_simulation', prior='T-05'))
    if across and not across[0]['inside_reservoir']:
        a = across[0]
        if a['max_object_z'] > 0.05:
            title = 'Цель поперёк направления движения в прогоне выдавлена из захвата'
            body = ('В одном прогоне (v6, остановка 10 см, цель 5 см, ось цели поперёк движения) губки сжали торцы цели, и она '
                    'была выдавлена из захвата: конечное положение %s, в резервуаре — нет. ' % a['object_pos'])
        else:
            far = math.hypot(a['object_pos'][0] - a['robot_x'], a['object_pos'][1])
            title = 'Цель поперёк направления движения в прогоне не поднята и не попадает в резервуар'
            body = ('В одном прогоне (v6, остановка 10 см, цель 5 см, ось цели поперёк движения) цель не была поднята: '
                    'максимальная высота %.3f м при сжатии %.1f Н; конечное положение %s (в %.1f м от робота), в резервуаре — нет. '
                    % (a['max_object_z'], a['max_squeeze_n'], a['object_pos'], far))
        out.append(issue('T-27', 'twin', 'info', title,
                         body + 'Это исход конкретного прогона, а не общий закон: дальность зависит от модели контакта. '
                         'Практический вывод: цель нужно подбирать сбоку или доворачивать её до захвата.',
                         [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None,
                           'text': 'конечное положение цели: %s, в резервуаре: %s, макс. высота %.3f м'
                                   % (a['object_pos'], 'да' if a['inside_reservoir'] else 'нет', a['max_object_z'])}],
                         'grasp_simulation'))
    tip_v6 = [v['tip_carry_z'] for k, v in main_cases.items() if k.startswith('v6') and 'tip_carry_z' in v]
    tip_ont = [v['tip_carry_z'] for k, v in main_cases.items() if k.startswith('ont') and 'tip_carry_z' in v]
    if tip_v6 and tip_ont:
        lo6, hi6, loo, hio, rm = min(tip_v6) * 100, max(tip_v6) * 100, min(tip_ont) * 100, max(tip_ont) * 100, 100 * rim
        m6, mo = sum(tip_v6) / len(tip_v6) * 100, sum(tip_ont) / len(tip_ont) * 100
        sag = ('В варианте v6 без обратной связи рука провисает под нагрузкой сильнее: в среднем на %.1f см ниже, чем в ont. ' % (mo - m6)
               if m6 < mo else '')
        low = 'В части случаев кончик оказывается ниже края резервуара. ' if min(lo6, loo) < rm else ''
        out.append(issue('T-28', 'twin', 'info',
                         'Высота кончика захвата в конце подъёма: %.1f…%.1f см (v6) и %.1f…%.1f см (ont) при крае резервуара %.1f см'
                         % (lo6, hi6, loo, hio, rm),
                         'Поза переноса задаётся сценарием выше края резервуара. В конце шага подъёма кончик захвата оказывается '
                         'на высоте %.1f…%.1f см в v6 и %.1f…%.1f см в ont; запас над краем резервуара — от %.1f до %.1f см в v6 '
                         'и от %.1f до %.1f см в ont. %s%sПри разработке исходной модели поза переноса поднималась с 15 до 18,5 см: '
                         'при 15 см ладонь задевала стенки резервуара при повороте основания.'
                         % (lo6, hi6, loo, hio, lo6 - rm, hi6 - rm, loo - rm, hio - rm, sag, low),
                         [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None,
                           'text': 'кончик захвата в конце подъёма: v6 %s м, ont %s м' % (
                               ', '.join('%.3f' % x for x in tip_v6), ', '.join('%.3f' % x for x in tip_ont))}],
                         'grasp_simulation'))
    ang = e12_angle(geo)
    out.append(issue('T-29', 'twin', 'info',
                     'E-12: резервуар вне поля зрения ближней камеры — %.1f° от оптической оси' % ang,
                     'Ближняя камера смотрит вперёд и вниз. Угол между её оптической осью и направлением на центр резервуара — '
                     '%.1f° при поле зрения %.0f° по вертикали, то есть резервуар заведомо не попадает в кадр. Контролировать '
                     'заполнение резервуара по этой камере нельзя: нужен поворот камеры, отдельная камера или датчик наполнения.'
                     % (ang, cam['fovy_deg']),
                     [{'source': 'geometry', 'locator': 'model/geometry.json', 'line': None,
                       'text': 'камера %s: позиция %s, наклон %.0f°, поле зрения %.0f°; центр резервуара %s'
                               % (cam['name'], cam['pos'], cam['pitch_deg'], cam['fovy_deg'], resv['pos'])}],
                     'geometry_check', prior='E-12'))
    if carry and rel:
        arm = geo['arm']
        z_vert = arm['base']['pos'][2] + arm['shoulder_h'] + arm['link1']['len'] - (arm['link2']['len'] + arm['gripper']['jaw_len'] + 0.008)
        out.append(issue('T-30', 'twin', 'gap',
                         'У манипулятора нет кистевого сустава: наклон цели при переносе не управляется',
                         'У манипулятора нет кистевого сустава, поэтому наклон цели задаётся положением предплечья. Цель зажата '
                         'поперёк ширины губок и следует за ними, постепенно проворачиваясь в губках, поэтому в переносе её ось '
                         'наклонена на %.0f…%.0f° к горизонту, а при отпускании — на %.0f…%.0f°. После отпускания цель падает и '
                         'ложится как придётся: плашмя в %d из %d случаев, в остальных остаётся с наклоном%s. Чтобы класть цель '
                         'плашмя, нужен кистевой сустав (ещё одна степень свободы) или другая компоновка: при вертикальном '
                         'предплечье кончик захвата поднимается не выше %.1f см при крае резервуара %.1f см.'
                         % (min(carry), max(carry), min(rel), max(rel), flat, n, upright, 100 * z_vert, 100 * rim),
                         [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None,
                           'text': 'наклон оси цели, градусы: в переносе %s; при отпускании %s; в конце %s' % (
                               ', '.join('%.0f' % x for x in carry), ', '.join('%.0f' % x for x in rel),
                               ', '.join('%.0f' % x for x in tilt))}],
                         'grasp_simulation'))
    hits = {}
    for k, v in main_cases.items():
        st = v.get('steps', {})
        if st:
            worst = max(st, key=lambda s: st[s]['max_wall_n'])
            if st[worst]['max_wall_n'] > 20.0:
                hits[k] = (worst, st[worst]['max_wall_n'])
    if hits:
        top = max(hits.values(), key=lambda x: x[1])
        out.append(issue('T-31', 'twin', 'gap',
                         'Сила контакта цели со стенкой резервуара до %.0f Н' % top[1],
                         'В %d из %d случаев нормальная сила контакта цели со стенкой резервуара превышает 20 Н и достигает %.0f Н '
                         'на шаге «%s». Момент упора сервоприводов 0,15–0,18 Н·м даёт на вылете руки не больше нескольких ньютонов, '
                         'поэтому такие значения не объясняются приводами и требуют разбора: глубокое проникновение при контакте, '
                         'упор в ограничение сустава или численный выброс решателя.'
                         % (len(hits), n, top[1], STEP_NAMES.get(top[0], top[0])),
                         [{'source': 'twin', 'locator': 'out/grasp/results.json', 'line': None,
                           'text': '; '.join('%s: %.0f Н на шаге «%s»' % (k, f, STEP_NAMES.get(s, s)) for k, (s, f) in hits.items())}],
                         'grasp_simulation'))
    return out


def main():
    c = Ctx()
    issues = check_garbled(c) + check_subject_device(c) + check_nodes_without_requirements(c) + check_labels(c) + check_cross(c) + check_twin() + check_geometry() + check_grasp()
    issues.sort(key=lambda i: i['id'])
    now = datetime.datetime.now().isoformat(timespec='seconds')
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, 'ontology_issues.jsonl')
    old = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            for ln in f:
                if ln.strip():
                    r = json.loads(ln)
                    old[r['id']] = r
    with open(path, 'w', encoding='utf-8') as f:
        for it in issues:
            it['ontology_sha256'] = c.sha
            it['last_seen'] = now
            it['first_seen'] = old.get(it['id'], {}).get('first_seen', now)
            dec = DECISIONS.get(it['id'])
            if dec:
                it['status'], it['note'], it['decision_date'] = dec['status'], dec['note'], dec['date']
            else:
                for k in ('status', 'note', 'known_in_prior_review'):
                    if k in old.get(it['id'], {}):
                        it[k] = old[it['id']][k]
            f.write(json.dumps(it, ensure_ascii=False) + '\n')
    prior = []
    if os.path.exists(PRIOR):
        with open(PRIOR, encoding='utf-8') as f:
            prior = json.load(f).get('findings', [])
    md = ['# Журнал проблем онтологии и схемы', '',
          'Онтология: sources/ontology_copy.ttl (sha256 %s)' % c.sha, '',
          'Сформировано: %s. Проверки: python tools/onto_lint.py.' % now, '',
          'Серия **T** — находки этого проекта (электроника, сверка «онтология ↔ схема v6 ↔ модель»). '
          'Серии **A/E/R** — разбор соседнего чата (sources/prior_review), здесь не дублируются.', '',
          '| ID | Тип | Серьёзность | Статус | Находка | Связь с прежним разбором |', '|---|---|---|---|---|---|']
    for it in issues:
        md.append('| %s | %s | %s | %s | %s | %s |' % (it['id'], it['kind'], it['severity'], it.get('status', 'open'), it['title'], it['prior_review'] or '—'))
    for it in issues:
        md += ['', '## %s. %s' % (it['id'], it['title']), '', it['detail'], '']
        if it.get('note'):
            md += ['**Решение владельца (%s):** %s' % (it.get('decision_date', 'без даты'), it['note']), '']
        for ev in it['evidence']:
            loc = ev['locator'] + (', строка %s' % ev['line'] if ev.get('line') else '')
            md.append('- %s — %s' % (loc, ev['text']))
    if prior:
        md += ['', '## Прежний разбор (серии A/E/R)', '',
               'Всего замечаний: %d. Статусы и тексты — в sources/prior_review/FINDINGS.md.' % len(prior), '',
               '| ID | Статус | Название |', '|---|---|---|']
        for p in prior:
            md.append('| %s | %s | %s |' % (p['id'], p.get('status'), p.get('title')))
    with open(os.path.join(OUT_DIR, 'ontology_issues.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(md) + '\n')
    print('находок серии T: %d' % len(issues))
    for it in issues:
        print(' ', it['id'], it['severity'], it['title'][:110])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
