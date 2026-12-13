# -*- coding: utf-8 -*-
"""Компактный список физических требований: код | узел | тип | приоритет | текст | критерий."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ttl_lite
from ttl_lite import IRI, RDF_TYPE

g = ttl_lite.load(sys.argv[1])
P = g.prefixes['']
C = IRI(P + 'PhysicalRequirement')
out = []
for s in sorted(g.subjects(RDF_TYPE, C), key=str):
    q = lambda n: (g.one(s, P + n) or '')
    out.append(' | '.join([g.qname(s), g.qname(q('appliesToDevice')), str(q('hasRequirementKind')), g.qname(q('hasPriority')).replace(':priority', ''), str(q('hasRequirementText')), str(q('hasVerificationCriterion'))]))
with open(sys.argv[2], 'w', encoding='utf-8') as f:
    f.write('\n'.join(out) + '\n')
print(len(out), 'требований')
