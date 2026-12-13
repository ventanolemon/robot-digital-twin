# -*- coding: utf-8 -*-
"""Выгрузка экземпляров класса онтологии в компактный текст.

Использование: python tools/onto_dump.py <ttl> <Класс> [файл_вывода]
"""
import sys, os, io
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ttl_lite
from ttl_lite import IRI, RDF_TYPE

OWL = 'http://www.w3.org/2002/07/owl#'
RDFS = 'http://www.w3.org/2000/01/rdf-schema#'

def fmt(g, o):
    if isinstance(o, IRI):
        return g.qname(o)
    return str(o)

def main(path, cls, out=None):
    g = ttl_lite.load(path)
    C = IRI(g.prefixes[''] + cls)
    buf = io.StringIO()
    items = sorted(g.subjects(RDF_TYPE, C), key=str)
    buf.write('== %s: %d ==\n' % (cls, len(items)))
    for s in items:
        buf.write('%s\n' % g.qname(s))
        for p, objs in sorted(g._spo.get(s, {}).items(), key=lambda kv: str(kv[0])):
            if str(p) in (RDF_TYPE, RDFS + 'label'):
                continue
            buf.write('    %s: %s\n' % (g.qname(p), ' | '.join(fmt(g, o) for o in objs)))
    text = buf.getvalue()
    if out:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, 'w', encoding='utf-8') as f:
            f.write(text)
        print('written', out, len(text))
    else:
        sys.stdout.write(text)

if __name__ == '__main__':
    main(*sys.argv[1:])
