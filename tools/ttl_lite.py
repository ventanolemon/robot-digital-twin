# -*- coding: utf-8 -*-
"""Минимальный парсер Turtle (подмножество, используемое в онтологии робота).

Не требует внешних зависимостей. Поддерживает: @prefix, subject; pred obj, obj;
литералы со строковыми кавычками, @lang и ^^datatype, числа, true/false, a, [].
"""
import re

_TOKEN = re.compile(r"""
    (?P<ws>\s+|\#[^\n]*)
  | (?P<iri><[^<>"{}|^\\\x60\s]*>)
  | (?P<str>"(?:[^"\\]|\\.)*"|'(?:[^'\\]|\\.)*')
  | (?P<lang>@[A-Za-z][A-Za-z0-9-]*)
  | (?P<dt>\^\^)
  | (?P<pname>(?:[A-Za-z_][\w.-]*)?:(?:[\w.-]*[\w-])?)
  | (?P<num>[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][+-]?\d+)?)
  | (?P<kw>[A-Za-z_][\w.-]*|[;,.()\[\]])
""", re.X)

_ESC = {"t": "\t", "n": "\n", "r": "\r", '"': '"', "'": "'", "\\": "\\"}


def _unescape(s):
    if "\\" not in s:
        return s
    return re.sub(r"\\(u[0-9A-Fa-f]{4}|.)",
                  lambda m: chr(int(m.group(1)[1:], 16)) if m.group(1)[0] == "u" else _ESC.get(m.group(1), m.group(1)), s)


class IRI(str):
    """Строка-идентификатор (не литерал)."""


class Literal(str):
    def __new__(cls, value, lang=None, datatype=None):
        o = str.__new__(cls, value)
        o.lang = lang
        o.datatype = datatype
        return o


RDF_TYPE = IRI("http://www.w3.org/1999/02/22-rdf-syntax-ns#type")


class Graph:
    def __init__(self, prefixes=None):
        self.prefixes = dict(prefixes or {})
        self.triples = []
        self._spo = {}
        self._po = {}

    def add(self, s, p, o):
        self.triples.append((s, p, o))
        self._spo.setdefault(s, {}).setdefault(p, []).append(o)
        self._po.setdefault(p, {}).setdefault(o, []).append(s)

    def objects(self, s, p):
        return list(self._spo.get(s, {}).get(p, ()))

    def one(self, s, p):
        v = self.objects(s, p)
        return v[0] if v else None

    def subjects(self, p, o):
        return list(self._po.get(p, {}).get(o, ()))

    def subjects_of(self, p):
        """Субъекты, у которых есть предикат p."""
        out = []
        for objs in self._po.get(p, {}).values():
            for s in objs:
                if s not in out:
                    out.append(s)
        return out

    def types(self, s):
        return self.objects(s, RDF_TYPE)

    def all_subjects(self):
        return list(self._spo)

    def qname(self, iri):
        iri = str(iri)
        for pfx, base in self.prefixes.items():
            if iri.startswith(base):
                return (pfx + ":" if pfx else ":") + iri[len(base):]
        return iri


def parse(text):
    g = Graph()
    pos, n = 0, len(text)
    bnode = 0

    def toks():
        nonlocal pos
        while pos < n:
            m = _TOKEN.match(text, pos)
            if not m:
                line = text.count("\n", 0, pos) + 1
                raise SyntaxError("Turtle: не разобран фрагмент %r (строка %d)" % (text[pos:pos + 40], line))
            pos = m.end()
            k = m.lastgroup
            if k == "ws":
                continue
            yield (k, m.group())

    it = toks()

    def nxt():
        return next(it)

    def expand(tok):
        k, v = tok
        if k == "iri":
            return IRI(v[1:-1])
        if k == "pname":
            pfx, local = v.split(":", 1)
            if pfx not in g.prefixes:
                raise SyntaxError("Turtle: неизвестный префикс %r" % pfx)
            return IRI(g.prefixes[pfx] + local)
        raise SyntaxError("Turtle: ожидался IRI, получено %r" % (tok,))

    def parse_object(tok):
        nonlocal bnode
        k, v = tok
        if k in ("iri", "pname"):
            return expand(tok)
        if k == "str":
            s = _unescape(v[1:-1])
            t2 = nxt()
            if t2[0] == "lang":
                return Literal(s, lang=t2[1][1:])
            if t2[0] == "dt":
                return Literal(s, datatype=str(expand(nxt())))
            return Literal(s)
        if k == "num":
            dt = "http://www.w3.org/2001/XMLSchema#decimal" if ("." in v or "e" in v.lower()) else "http://www.w3.org/2001/XMLSchema#integer"
            return Literal(v, datatype=dt)
        if k == "kw":
            if v == "[":
                t2 = nxt()
                if t2 == ("kw", "]"):
                    bnode += 1
                    return IRI("_:b%d" % bnode)
                raise SyntaxError("Turtle: пустые узлы с содержимым не поддерживаются")
            if v in ("true", "false"):
                return Literal(v, datatype="http://www.w3.org/2001/XMLSchema#boolean")
        raise SyntaxError("Turtle: неожиданный объект %r" % (tok,))

    cur = None
    for tok in it:
        k, v = tok
        if k == "kw" and v == ".":
            cur = None
            continue
        if k == "lang" and v == "@prefix":
            pname = nxt()[1]
            iri = nxt()[1]
            end = nxt()
            if end != ("kw", "."):
                raise SyntaxError("Turtle: ожидалась точка после @prefix")
            g.prefixes[pname[:-1]] = iri[1:-1]
            continue
        if k == "lang" and v == "@base":
            raise SyntaxError("Turtle: @base не поддерживается")
        if cur is None:
            if k == "kw" and v == "[":
                t2 = nxt()
                if t2 == ("kw", "]"):
                    bnode += 1
                    cur = IRI("_:b%d" % bnode)
                    continue
                raise SyntaxError("Turtle: пустые узлы с содержимым не поддерживаются")
            cur = expand(tok)
            continue
        if k == "kw" and v == "a":
            pred = RDF_TYPE
        else:
            pred = expand(tok)
        while True:
            g.add(cur, pred, parse_object(nxt()))
            t2 = nxt()
            if t2 == ("kw", ","):
                continue
            if t2 == ("kw", ";"):
                t3 = nxt()
                if t3 == ("kw", ".") or t3 == ("kw", "]"):
                    break
                if t3[0] == "kw" and t3[1] == "a":
                    pred = RDF_TYPE
                else:
                    pred = expand(t3)
                continue
            if t2 == ("kw", "."):
                cur = None
                break
            raise SyntaxError("Turtle: неожиданный токен %r" % (t2,))
    return g


def load(path, encoding="utf-8"):
    with open(path, "r", encoding=encoding) as f:
        return parse(f.read())
