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
  appendChild(){}, querySelectorAll(){return [];}, addEventListener(){}, clientWidth: 800, clientHeight: 700
};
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
  document: {...element, body: element, documentElement: element, createElement:()=>element, getElementById:()=>element},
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
// Layer switches must affect geometry only, leaving onboard cameras available.
for (const [layer, shown, hidden] of [
  ['upper', 'tray_pi', 'tray_uno'], ['lower', 'tray_uno', 'target_0_geom'],
  ['fit', 'sonar_mount', 'pi_pcb'], ['all', 'target_0_geom', null]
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
