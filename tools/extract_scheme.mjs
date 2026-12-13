// Извлечение топологии из HTML-схемы робота (массивы N, W, F, D, LY, NET).
// Использование: node tools/extract_scheme.mjs <html> <out.json>
import fs from 'node:fs';
import vm from 'node:vm';

const [htmlPath, outPath] = process.argv.slice(2);
const html = fs.readFileSync(htmlPath, 'utf8');
const m = html.match(/<script>([\s\S]*?)<\/script>/g);
if (!m || !m.length) throw new Error('script не найден');
const code = m[m.length - 1].replace(/^<script>/, '').replace(/<\/script>$/, '');

const el = () => ({ innerHTML: '', textContent: '', value: '0', style: {}, dataset: {}, insertAdjacentHTML() {}, setAttribute() {}, onchange: null, onclick: null });
const document = {
  getElementById: () => el(),
  querySelectorAll: () => [],
  addEventListener() {},
};
const ctx = vm.createContext({ document, console, Math, JSON, Set, Object, Array, String, Number, Boolean });
const dump = vm.runInContext(code + '\n;JSON.stringify({N, W, F, D, LY, NET})', ctx);
const data = JSON.parse(dump);
fs.writeFileSync(outPath, JSON.stringify(data, null, 1), 'utf8');
console.log('узлов', Object.keys(data.N).length, 'проводов', data.W.length, 'шин', data.F.length);
