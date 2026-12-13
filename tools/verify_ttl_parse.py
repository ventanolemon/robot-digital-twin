# -*- coding: utf-8 -*-
"""Независимая проверка парсера Turtle: сверка числа триплетов и субъектов
с подсчётом разделителей в исходном тексте (без использования парсера)."""
import sys, os, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ttl_lite
from ttl_lite import IRI, Literal

def main(path):
    with open(path, encoding='utf-8') as f:
        text = f.read()
    g = ttl_lite.load(path)
    lines = text.split('\n')
    odd = [i + 1 for i, ln in enumerate(lines) if ln.count('"') % 2 == 1]
    stripped = re.sub(r'"[^"\\]*(?:\\.[^"\\]*)*"', '""', text)
    stripped = re.sub(r'<[^<>]*>', '<>', stripped)
    stripped = re.sub(r'#[^\n]*', '', stripped)
    n_prefix = len(re.findall(r'@prefix', stripped))
    n_semi = stripped.count(';')
    n_comma = stripped.count(',')
    n_end = len(re.findall(r'\.\s*(?:\n|$)', stripped))
    subjects_text = n_end - n_prefix
    triples_text = n_semi + n_comma + subjects_text
    n_lit_parse = sum(1 for _, _, o in g.triples if isinstance(o, Literal))
    n_lit_text = len(re.findall(r'"[^"\\]*(?:\\.[^"\\]*)*"', text)) + len(re.findall(r'(?<![\w.:])[+-]?\d+(?:\.\d+)?(?![\w.])', stripped)) + len(re.findall(r'(?<![\w:])true|false(?![\w])', stripped))
    ok = True
    print('строк:', len(lines), '| строк с нечётным числом кавычек:', len(odd), odd[:5])
    print('субъектов: парсер %d, текст %d' % (len(g.all_subjects()), subjects_text))
    print('триплетов: парсер %d, текст %d ( ; = %d, , = %d, субъектов = %d )' % (len(g.triples), triples_text, n_semi, n_comma, subjects_text))
    print('литералов: парсер %d, текст %d' % (n_lit_parse, n_lit_text))
    ok = ok and len(g.all_subjects()) == subjects_text and len(g.triples) == triples_text
    print('ИТОГ:', 'совпало' if ok else 'НЕ СОВПАЛО')
    return 0 if ok else 1

if __name__ == '__main__':
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else 'sources/ontology_copy.ttl'))
