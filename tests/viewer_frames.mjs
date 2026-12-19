// Execute the viewer module with real Three.js scene math and a simulated browser clock.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const {model, snapshot} = JSON.parse(readFileSync(0, 'utf8'));
const vendor = readFileSync(new URL('../viewer/vendor/three.module.js', import.meta.url));
const three = await import('data:text/javascript;base64,' + vendor.toString('base64'));
const html = readFileSync(new URL('../viewer/index.html', import.meta.url), 'utf8');
const source = html.split('<script type="module">')[1].split('</script>')[0].replace(/^import .*$/m, '');
const element = {
  classList: {toggle(){}, contains(){return false;}}, style: {setProperty(){}},
  appendChild(){}, querySelectorAll(){return [];}, addEventListener(){}, setAttribute(){},
  parentElement: {}, clientWidth: 800, clientHeight: 700
};
const elements = new Map();
function getElementById(id) {
  if (!elements.has(id)) elements.set(id, {...element, style: {...element.style}});
  return elements.get(id);
}
let next, stream, renders = 0;
class Renderer {
  shadowMap = {};
  setPixelRatio(){} setSize(){}
  render(scene, camera) {
    scene.updateMatrixWorld();
    camera.updateMatrixWorld();
    const vp = new three.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    const frustum = new three.Frustum().setFromProjectionMatrix(vp);
    let visible = 0;
    scene.traverseVisible(o => {
      if (o.isMesh && o.geometry.type === 'BufferGeometry' && frustum.intersectsObject(o)) visible++;
    });
    if (renders === 0 || renders === 3) assert.ok(visible >= 40, 'robot missing from default view');
    renders++;
  }
}
const ctx = vm.createContext({
  THREE: {...three, WebGLRenderer: Renderer}, console, performance, setTimeout, clearTimeout,
  requestAnimationFrame(fn) { next = fn; },
  document: {...element, body: element, documentElement: element, createElement:()=>element, getElementById},
  window: {...element, innerWidth: 1440},
  EventSource: class {constructor() { stream = this; }},
  fetch: async () => ({ok:true, json:async()=>model})
});
vm.runInContext(source, ctx, {filename:'viewer/index.html'});
stream.onmessage({data:JSON.stringify(snapshot)});
await new Promise(resolve=>setImmediate(resolve));
for (const view of ['iso','cam_near','cam_far','iso']) {
  vm.runInContext('Object.assign(cam, PRESETS.' + view + ')', ctx);
  const callback = next;
  next = null;
  callback(performance.now());
  assert.equal(typeof next, 'function');
}
assert.equal(renders, 4);
if (snapshot.stack13?.test) {
  assert.equal(getElementById('demo13').hidden, false);
  if (snapshot.tel.on_floor) assert.match(getElementById('ring-state').textContent, /Кольцо на полу/);
}
// Layer switches must affect geometry only, leaving onboard cameras available.
for (const [layer, shown, hidden] of [
  ['upper', 'tray_pi', 'tray_uno'], ['lower', 'tray_uno', 'target_0_geom'],
  ['fit', 'axle_bolt_1_1_1', 'pi_pcb'], ['fit', 'camera_shoe', 'pi_pcb'],
  ['fit', 'servo_pivot_elbow', 'pi_pcb'], ['fit', 'sonar_mount', 'pi_pcb'], ['all', snapshot.stand ? 'perimeter_0' : 'target_0_geom', null]
]) {
  const visible = vm.runInContext(`
    $('layer').value = '${layer}';
    showLayer();
    bodyGroups.flatMap(g => g.children.filter(o => o.isMesh && o.visible).map(o => o.name))
  `, ctx);
  assert.ok(visible.includes(shown), layer + ': missing ' + shown);
  if (hidden) assert.ok(!visible.includes(hidden), layer + ': still visible ' + hidden);
  assert.equal(vm.runInContext('onboard.size', ctx), 2);
}

// The compact status bar stays visible when the controls drawer is closed.
if (snapshot.stand) {
  assert.equal(getElementById('stand').value, snapshot.stand);
  assert.equal(getElementById('bench').hidden, false);
  assert.equal(getElementById('terrain-settings').hidden, snapshot.stand !== 'terrain');
  for (const camera of ['map','chase','wheel']) {
    ctx.selectCamera(camera);
    next(performance.now());
  }
  const commands = [];
  ctx.fetch = async (url, options) => commands.push(JSON.parse(options.body));
  getElementById('power').value = 40;
  vm.runInContext(`
    keys.add('w'); drive();
    snapCur.drive.allowed.forward = false;
    updateStand(snapCur);
    keys.add('a'); drive();
    keys.delete('a');
    keys.add('s'); drive();
    snapCur.drive.allowed.forward = true;
    keys.delete('s'); drive();
  `, ctx);
  assert.deepEqual(commands.map(c => [c.vl,c.vr]), [[40,40],[-40,40],[-40,-40],[0,0]]);
  process.exit(0);
}
const lab = {ticks:[0,0], gyro:0, oval:true, gripping:true, frozen:true, phase:'Ручное управление'};
lab.hand = {target:[0,125,80,79], pauseAfter:true, moving:false};
ctx.updateUI({...snapshot, collection:lab});
assert.equal(getElementById('hand-panel').hidden, false);
assert.equal(getElementById('ha-3').value, 79);
assert.equal(getElementById('step1').textContent, 'Рука · пауза');
assert.equal(getElementById('t-mode').textContent, 'Рука · пауза');
assert.match(getElementById('grip-reading').textContent, /Обод в губках/);
ctx.updateUI({...snapshot, collection:{...lab, hand:null, phase:'Автоматика готова'}});
assert.equal(getElementById('hand-panel').hidden, true);
assert.equal(getElementById('step1').textContent, 'Автоматика готова');
assert.equal(getElementById('collect').disabled, true);
