"""Standalone comparison of DEMO18 simulation runs with physical trial 46."""
import json
from pathlib import Path


def write_html(path: Path, results: list[dict]) -> None:
    """Write an offline report. All inputs are embedded, including the traces."""
    payload = json.dumps(results, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    # Keep input strings inert, including a literal closing script tag.
    payload = payload.replace("<", r"\u003c")
    path.write_text(_PAGE.replace("##RESULTS##", payload), encoding="utf-8")


_PAGE = r"""<!doctype html>
<html lang="ru"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>4WD · Питание плат и связь DEMO18</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#eff3f6;color:#193344;font:15px/1.48 "Segoe UI",system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1170px;margin:auto;padding:26px 24px 60px}
section{margin:15px 0;padding:20px 23px;background:white;border-radius:15px;border:1px solid #dbe3ea}
h1,h2,p{margin:0}h1{font-size:clamp(24px,3vw,35px);letter-spacing:-.8px}
h2{font-size:19px;margin-bottom:8px}
small,.note,label{color:#536a78;font-size:14px}
.eyebrow{color:#086d6a;font-weight:700;font-size:13px;letter-spacing:1.3px}
.controls,.stats,.legend,.between{display:flex;flex-wrap:wrap;align-items:center;gap:12px 23px}
.controls label{flex:1;min-width:200px}.controls label:first-child{flex:2}
select{font:inherit;font-weight:600;color:#193344;background:#f5f9fa;border:1px solid #cddbe1;border-radius:7px;width:100%;padding:9px;margin:5px 0}
.between{justify-content:space-between}
.cols{display:grid;grid-template-columns:1fr 1fr;gap:15px}
.cols section{margin:0}
.value{font-size:21px;font-weight:650;display:block}
.accent{border-top:4px solid #087872}.real{border-top:4px solid #516578}
.fail{color:#ac3241}
.stats{margin:11px 0}.stats div{flex:auto}.stats .value{font-size:18px}
.legend{font-size:13px}.legend span:before{content:"";display:inline-block;background:var(--c);width:14px;height:4px;vertical-align:middle;margin-right:6px}
svg{display:block;width:100%;touch-action:pan-y;cursor:crosshair}
svg text{fill:#496275;font-size:14px}
input{accent-color:#087872}input[type=range]{display:block;width:93%;margin:0 1.8% 0 5.2%}
.readout{margin:12px 0 0;background:#f2f7f8;padding:10px 14px;border-radius:8px}
summary{cursor:pointer;font-weight:600}
table{border-collapse:collapse;width:100%;font-size:14px}
td,th{padding:6px 8px;text-align:left;border-bottom:1px solid #e1e8ed}
.scroll{overflow:auto;max-height:310px}
.note{margin-top:7px}#desc{margin-top:8px}
@media(max-width:720px){.cols{grid-template-columns:1fr}main{padding:12px}section{padding:14px}.stats{gap:9px 16px}.legend{gap:5px 13px}svg text{font-size:17px}}
@media print{body{background:white}main{padding:0}.controls,input{display:none}section{break-inside:avoid}}
</style>
<main>
<div class="eyebrow">4WD &nbsp; / &nbsp; DEMO18 &nbsp; / &nbsp; 25.12.2026</div>
<h1>Питание плат и обмен по USB</h1>
<p>С предупреждением Raspberry Pi о питании совпал один из двух отказов опроса. На стенде напряжение Uno не измеряли.</p>
<section>
<div class="controls">
<label>Условия моделирования<select id="scenario"></select></label>
<label>Пуск пульта<select id="panel"></select></label>
</div>
<p id="desc"></p><p class="note" id="scope"></p>
</section>
<div class="cols">
<section class="real"><h2>Стенд · испытание №46</h2>
<div id="actual"></div><p class="note">В обоих случаях пульт сообщил о неполном ответе STATUS. Задержки и байты не записаны. Причина потери ответа неизвестна.</p></section>
<section class="accent"><h2>Двойник · <span id="name"></span></h2>
<div id="outcome" class="value"></div>
<p id="difference"></p><p class="note" id="error"></p></section>
</div>
<section id="plot">
<div class="between"><h2>Напряжения и загрузка CPU в модели</h2>
<label><input type="checkbox" id="all"> Весь сценарий</label></div>
<div class="legend">
<span style="--c:#687c8d">Источник</span><span style="--c:#087872">Pi</span>
<span style="--c:#3759bc">Uno</span><span style="--c:#87459d">CPU Pi</span>
<span style="--c:#f4c469">Предупреждение в модели</span>
<span style="--c:#ac3241">Сбой в модели</span></div>
<p class="note" id="reference">Верхняя полоса — журнал стенда. Оранжевым отмечено низкое питание Pi, ромбом — сбой опроса.</p>
<svg id="chart" viewBox="0 0 1000 314" role="img" aria-label="Расчёт питания и загрузки процессора по времени"></svg>
<input type="range" min="0" max="1000" value="0" id="scrub" aria-label="Выбрать время на графике">
<div class="readout" id="readout"></div>
<p class="note">Выберите отсчёт на графике или ползунком. Время в секундах от начала модели. Жёлтый фон показывает предупреждение о питании Pi в модели. Оно само по себе не означает перезагрузку платы. График отображает сохранённые отсчёты, краткие провалы могут быть между ними.</p>
</section>
<section>
<h2>USB · выбранный пуск</h2><div id="timings" class="stats"></div>
<p class="note">Задержки приведены в мс. P95 — значение, в пределах которого завершились 95 % обменов. Таймаут чтения 95 мс относится к ожиданию очередного байта.</p>
</section>
<section>
<h2>Энергия и состояние плат · весь сценарий</h2>
<div id="power" class="stats"></div>
<div id="energy" class="stats"></div>
<p class="note">Напряжения, токи и энергия рассчитаны. Выход БП компьютера включает нагрузки и потери проводки. В режиме двух БП манипулятор питается отдельно. Параметры блоков и кабеля приняты для сравнения. Реальные напряжения неизвестны.</p>
<details><summary id="evsummary">События модели</summary><div class="scroll">
<table><thead><tr><th>Время, с</th><th>Событие</th><th>Значение</th></tr></thead><tbody id="events"></tbody></table></div></details>
</section>
<p class="note">Основание сравнения — журналы двух пусков DEMO18 и ядра Raspberry Pi 3 B+ от 25 декабря 2026 года. Интервалы предупреждений от загрузки Pi составили 16,477–18,493, 476,125–480,161 и 562,813–760,381 с. Глубина просадки и причина возможного сброса на физическом роботе неизвестны.</p>
</main>
<script id="data" type="application/json">##RESULTS##</script>
<script>
"use strict";
const $=id=>document.getElementById(id);
const put=(id,value)=>$(id).textContent=value;
const rows=JSON.parse($('data').textContent);
const num=(x,n=2)=>Number.isFinite(x)?x.toLocaleString('ru-RU',{minimumFractionDigits:n,maximumFractionDigits:n}):'—';
const n3=x=>num(x,3);
const unit=(x,u,n=2)=>Number.isFinite(x)?num(x,n)+' '+u:'—';
function stats(id,items){
  const parent=$(id);parent.replaceChildren();
  for(const [label,value] of items){
    const box=document.createElement('div'),cap=document.createElement('small'),v=document.createElement('span');
    cap.textContent=label;v.className='value';v.textContent=value??'—';box.append(cap,v);parent.append(box);
  }
}
function options(id,labels,sel){
  const el=$(id);el.replaceChildren();
  labels.forEach((s,i)=>el.add(new Option(s,i)));el.selectedIndex=Math.max(0,sel);
}
let samples=[],a=0,b=1;
const x=t=>52+930*(t-a)/(b-a);
function graph(r,p){
  samples=r.samples||[];
  $('plot').hidden=!samples.length;if(!samples.length)return;
  const first=samples[0].t,last=samples.at(-1).t;
  const length=Math.max(p.duration_s||0,p.expected_s||0,.01);
  const full=$('all').checked||p.start_s==null;
  a=full?first:Math.max(first,p.start_s-length*.045);
  b=full?last:Math.min(last,p.start_s+length*1.06);
  if(!(b>a)){a=first;b=Math.max(first+.001,last)}
  const view=samples.filter(s=>s.t>=a&&s.t<=b);
  const min=Math.floor(Math.min(4.55,...view.map(s=>Math.min(s.v_pi,s.v_uno,s.v_out)))*10-1)/10;
  const max=Math.ceil(Math.max(5.15,...view.map(s=>s.v_out))*10+1)/10;
  const y=v=>167-137*(v-min)/(max-min);
  let svg='';
  function line(x1,y1,x2,y2,c='#d9e3e9',dash=''){
    svg+='<line x1="'+x1+'" y1="'+y1+'" x2="'+x2+'" y2="'+y2+'" stroke="'+c+'" stroke-width="1.3" stroke-dasharray="'+dash+'"/>';
  }
  function label(px,py,s,align='end'){
    svg+='<text x="'+px+'" y="'+py+'" text-anchor="'+align+'">'+s+'</text>';
  }
  $('reference').hidden=p.expected_s==null;
  if(p.expected_s!=null){
    line(52,11,982,11);
    for(const [start,end] of [[16.476925,18.492970],[476.125080,480.161055],[562.813060,760.380932]]){
      const left=x(Math.max(a,start)),right=x(Math.min(b,end));
      if(right>left)svg+='<rect x="'+left+'" y="7" width="'+(right-left)+'" height="8" rx="2" fill="#bd6509"/>';
    }
    for(const t of [686.682,921.205]){
      if(t>=a&&t<=b)svg+='<path d="M '+x(t)+' 3 l 8 8 -8 8 -8 -8 Z" fill="#85293b"/>';
    }
  }
  for(let i=0;i<samples.length;i++){
    const t=samples[i].t,end=samples[i+1]?.t??b;
    if(t>=b||end<=a||!(Number(samples[i].flags)&1))continue;
    const left=x(Math.max(a,t)),w=x(Math.min(b,end))-left;
    svg+='<rect x="'+left+'" y="22" width="'+(w+.2)+'" height="255" fill="#fff0cc"/>';
  }
  for(const v of [min,(min+max)/2,max]){line(52,y(v),982,y(v));label(45,y(v)+5,num(v,2))}
  for(const v of [0,50,100]){line(52,276-v*.7,982,276-v*.7);label(45,281-v*.7,v+'%')}
  label(45,17,'В');
  for(let i=0;i<=5;i++){
    const t=a+(b-a)*i/5;line(x(t),22,x(t),276);
    label(x(t),302,num(t,b-a>=20?1:3)+' с',i===0?'start':i===5?'end':'middle');
  }
  for(const [key,color] of [['v_out','#687c8d'],['v_pi','#087872'],['v_uno','#3759bc'],['cpu','#87459d']]){
    let path='';
    for(const s of view){
      const v=key==='cpu'?276-70*s.cpu:y(s[key]);
      path+=(path?' L':'M')+x(s.t).toFixed(2)+' '+v.toFixed(2);
    }
    svg+='<path fill="none" stroke="'+color+'" stroke-width="2.5" stroke-linejoin="round" d="'+path+'"/>';
  }
  svg+='<line id="cursor" y1="22" y2="276" stroke="#142d3d" stroke-width="1.5"/>';
  for(const q of full?r.panels:[p]){
    if(q.fault_s!=null&&q.fault_s>=a&&q.fault_s<=b)svg+='<line x1="'+x(q.fault_s)+'" x2="'+x(q.fault_s)+'" y1="22" y2="276" stroke-width="3" stroke="#ac3241" stroke-dasharray="6 3"/>';
    if(q.start_s>=a&&q.start_s<=b)line(x(q.start_s),22,x(q.start_s),276,'#46616f','3 5');
  }
  $('chart').innerHTML=svg;
  $('scrub').value=Math.round(1000*((p.fault_s??p.start_s??a)-a)/(b-a));
  inspect();
}
function inspect(){
  const t=a+(b-a)*Number($('scrub').value)/1000;
  const s=samples.reduce((u,v)=>Math.abs(v.t-t)<Math.abs(u.t-t)?v:u);
  const px=x(Math.min(b,Math.max(a,s.t)));
  for(const key of ['x1','x2'])$('cursor').setAttribute(key,px);
  put('readout',[unit(s.t,'с',3),'Источник '+unit(s.v_out,'В',3),'Pi '+unit(s.v_pi,'В',3)+(s.pi_up?'':' · недоступна'),
    'Uno '+unit(s.v_uno,'В',3)+(s.uno_up?'':' · недоступна'),'CPU '+unit(s.cpu*100,'%',1),
    unit(s.temp_c,'°C',1),unit(s.load_a,'А',3),'Флаги '+s.flags].join('   ·   '));
}
function show(){
  const r=rows[$('scenario').selectedIndex],p=r.panels[$('panel').selectedIndex]||{};
  put('name',r.title);put('desc',r.description);
  const observed=p.camera?'С камерой · 686,682 с от загрузки Pi. Сбой через 126,322 с опроса во время предупреждения.':
    'Без камеры · 921,205 с от загрузки Pi. Сбой через 51,969 с опроса, спустя 160,824 с после восстановления.';
  put('actual',p.expected_s!=null?observed:'С камерой сбой через 126,322 с, без камеры через 51,969 с от начала опроса.');
  put('scope',r.case==='replay'?'Сравните с «Только просадки» и «Только задержка USB», чтобы разделить влияние двух факторов.':
    p.expected_s==null?'Отдельная проверка модели. Прямого совпадения времени со стендом не ожидается.':'Для сравнения выбрана та же конфигурация камеры, что и на стенде.');
  const failed=p.fault_s!=null,elapsed=failed?p.fault_s-p.start_s:p.duration_s;
  $('outcome').className='value'+(failed?' fail':'');
  put('outcome',!r.panels.length?'Нет пусков':(failed?'Сбой через ':'Без сбоя за ')+unit(elapsed,'с',3));
  const delta=elapsed-p.expected_s;
  put('difference',failed&&p.expected_s!=null?'Разница длительности опроса со стендом '+(delta>0?'+':'')+n3(delta)+' с.':'');
  put('error',p.error||'');
  stats('timings',[['Обменов STATUS',p.status_count],['Таймаутов',p.timeouts],['P95',num(p.p95_ms)],['Максимум',num(p.max_ms)],
    ['Последний обмен',num(p.elapsed_ms)],['До первого байта',num(p.first_ms)],['Получено байтов',p.last_bytes],['scan_ms',p.last_scan_ms]]);
  const w=r.power,j=w.joules;
  stats('power',[['Мин. Pi',unit(w.min_v.pi,'В',3)],['Мин. Uno',unit(w.min_v.uno,'В',3)],['Пик тока',unit(w.peak_a,'А',3)],
    ['Предупреждение Pi',unit(w.uv_s,'с',3)],['Сбросы Pi / Uno',w.pi_resets+' / '+w.uno_resets],['Пик ОЗУ Pi',unit(w.peak_ram_mib,'МиБ',0)]]);
  stats('energy',[['Выход источника Pi',unit(j.source,'Дж')],['Pi',unit(j.pi,'Дж')],['Камера',unit(j.camera,'Дж')],
    ['Ветвь Uno',unit(j.usb,'Дж')],['Прочие нагрузки',unit(j.aux,'Дж')],['Проводка',unit(j.inlet+j.cable,'Дж')],
    ['БП руки · минимум',unit(w.min_arm_v,'В',3)],['БП руки · энергия',unit(w.arm_j,'Дж')],
    ['Режим Uno',r.firmware==='hex'?'HEX · AVR':'C++']]);
  $('events').replaceChildren();
  put('evsummary','События модели · '+r.events.length);
  const labels={start:'Пуск пульта',end:'Конец наблюдения',injected:'Заданное нарушение',
    pi_flags:'Флаги Pi',pi_reset:'Сброс Pi',uno_reset:'Сброс Uno',
    pi_boot:'Загрузка Pi',uno_boot:'Загрузка Uno',fault:'Сбой пульта'};
  for(const e of r.events){
    const v=e.kind==='start'?'№ '+(1+Number(e.value)):
      typeof e.value==='object'?JSON.stringify(e.value):e.value;
    const row=$('events').insertRow();for(const value of [n3(e.t),labels[e.kind]||e.kind,v])row.insertCell().textContent=value;
  }
  graph(r,p);
}
function choose(){
  const r=rows[$('scenario').selectedIndex],old=$('panel').selectedIndex;
  options('panel',r.panels.map((p,i)=>(i+1)+' · '+(p.camera?'С камерой':'Без камеры')),Math.min(old,r.panels.length-1));
  show();
}
$('chart').onclick=event=>{
  const bounds=$('chart').getBoundingClientRect();
  $('scrub').value=1000*((event.clientX-bounds.left)*1000/bounds.width-52)/930;inspect();
};
$('scrub').oninput=inspect;$('scenario').onchange=choose;$('panel').onchange=show;$('all').onchange=show;
if(rows.length){
  options('scenario',rows.map(r=>r.title),rows.findIndex(r=>r.case==='replay'));choose();
}else document.querySelector('main').textContent='Нет результатов моделирования.';
</script></html>
"""
