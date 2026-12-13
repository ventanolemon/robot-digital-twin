# -*- coding: utf-8 -*-
"""Сводка по онтологии: классы, свойства, число экземпляров, висячие ссылки."""
import sys, os, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ttl_lite
from ttl_lite import IRI, Literal, RDF_TYPE

OWL = 'http://www.w3.org/2002/07/owl#'
RDFS = 'http://www.w3.org/2000/01/rdf-schema#'

def q(g, iri):
    return g.qname(iri)

def main(path):
    g = ttl_lite.load(path)
    lab = lambda s: (g.one(s, RDFS + 'label') or '')
    classes = g.subjects(RDF_TYPE, IRI(OWL + 'Class'))
    props = [s for s in g.all_subjects() if any(str(t).startswith(OWL) and str(t) != OWL + 'Class' and str(t) != OWL + 'Ontology' for t in g.types(s))]
    print('== КЛАССЫ (%d) ==' % len(classes))
    for c in sorted(classes, key=str):
        parents = [q(g, p) for p in g.objects(c, RDFS + 'subClassOf')]
        print('%-28s %-40s <- %s' % (q(g, c), lab(c), ', '.join(parents)))
    print()
    print('== СВОЙСТВА (%d) ==' % len(props))
    for p in sorted(props, key=str):
        t = [q(g, x) for x in g.types(p)]
        d = [q(g, x) for x in g.objects(p, RDFS + 'domain')]
        r = [q(g, x) for x in g.objects(p, RDFS + 'range')]
        print('%-30s %-28s %-22s dom=%s rng=%s' % (q(g, p), lab(p), ','.join(t).replace('owl:', ''), ','.join(d), ','.join(r)))
    print()
    print('== ЭКЗЕМПЛЯРЫ ПО КЛАССАМ ==')
    cnt = collections.Counter()
    untyped = []
    for s in g.all_subjects():
        ts = g.types(s)
        if not ts:
            untyped.append(s)
        for t in ts:
            cnt[q(g, t)] += 1
    for k, v in sorted(cnt.items(), key=lambda kv: (-kv[1], kv[0])):
        print('%-40s %d' % (k, v))
    print()
    print('== СУБЪЕКТЫ БЕЗ ТИПА (%d) ==' % len(untyped))
    for s in untyped[:80]:
        print('  ', q(g, s), '|', lab(s), '|', ', '.join(q(g, p) for p in g._spo.get(s, {})))
    print()
    # висячие ссылки: объект, который не является субъектом и не литерал
    dangling = collections.defaultdict(list)
    for s, p, o in g.triples:
        if isinstance(o, IRI) and not str(o).startswith('http://www.w3.org/') and o not in g._spo:
            dangling[str(p)].append((q(g, s), q(g, o)))
    print('== ВИСЯЧИЕ ССЫЛКИ ==')
    for p, lst in sorted(dangling.items()):
        print(q(g, IRI(p)), len(lst), sorted(set(o for _, o in lst))[:25])

if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'sources/ontology_copy.ttl')
