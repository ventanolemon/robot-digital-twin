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
  appendChild(){}, querySelectorAll(){return [];}, addEventListener(type,fn){this['on'+type]=fn;},
  setAttribute(name,value){this[name]=value;}, blur(){}, setPointerCapture(){},
  getBoundingClientRect(){return {left:0,top:0,width:this.clientWidth,height:this.clientHeight};},
  parentElement: {}, clientWidth: 800, clientHeight: 700
};
const elements = new Map();
function getElementById(id) {
  if (!elements.has(id)) elements.set(id, {...element, style: {...element.style}});
  return elements.get(id);
}
let next, stream, renders = 0;
const binView = getElementById('bin-view');
binView.dataset = {cam:html.match(/data-cam="([^"]+)" id="bin-view"/)[1]};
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
  document: {...element, body: element, documentElement: element, createElement:()=>element, getElementById,
    querySelectorAll: selector => selector==='[data-cam]' ? [binView] : []},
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

if (snapshot.stand) {
  assert.equal(getElementById('stand').value, snapshot.stand);
  assert.equal(getElementById('bench').hidden, false);
  assert.equal(getElementById('navigation').hidden, false);
  assert.equal(getElementById('gather').disabled,!!snapshot.navigation?.active);
  assert.equal(getElementById('object-count').textContent,String(snapshot.objects?.length || 0));
  assert.equal(getElementById('obstacle-count').textContent,String(snapshot.obstacles.length));
  assert.equal(getElementById('obstacle-list').hidden,!snapshot.obstacles.length);
  assert.equal(getElementById('obstacle-reset').hidden,snapshot.stand !== 'blocks');
  assert.equal(binView.hidden,false);
  assert.equal(binView.textContent,'Резервуар · '+(snapshot.cargo?.length || 0));
  assert.equal(getElementById('terrain-settings').hidden, snapshot.stand !== 'terrain');
  assert.equal(getElementById('tyres').value, snapshot.tyres);
  const surface = getElementById('surface');
  assert.equal(surface.value, snapshot.surface || 'dry');
  assert.equal(getElementById('braking').hidden, !snapshot.drive.braking);
  assert.equal(getElementById('tyre-state').hidden, false);
  assert.equal(vm.runInContext('deformableWheels.length', ctx), snapshot.tyres === 'tread' ? 4 : 0);
  for (const camera of ['map','chase','wheel','res']) {
    ctx.selectCamera(camera);
    next(performance.now());
  }
  // Check both endpoints in the chassis frame. A fresh echo can change
  // the active beam without changing the sensor's mounting position.
  const rays = vm.runInContext('rays',ctx);
  assert.equal(rays.length,3);
  function checkRays(drive) {
    rays.forEach((line,i) => {
      const {pos,quat:[w,x,y,z]} = model.rays[i];
      const origin = new three.Vector3(...pos);
      const echo = drive.mm[i] !== drive.none;
      const axis = echo && drive.ray_axes?.[i];
      const direction = axis ? new three.Vector3(...axis).normalize()
        : new three.Vector3(0,0,1).applyQuaternion(new three.Quaternion(x,y,z,w));
      const dist = (echo ? drive.mm[i] : drive.limits[i])/1000;
      assert.ok(line.visible);
      assert.ok(new three.Vector3().applyMatrix4(line.matrix).distanceTo(origin) < 1e-7);
      const end = new three.Vector3(0,0,1).applyMatrix4(line.matrix);
      assert.ok(end.distanceTo(origin.addScaledVector(direction,dist)) < 1e-7);
    });
  }
  checkRays(snapshot.drive);
  const pose = structuredClone(snapshot);
  pose.drive.mm = [238,329,307];
  const a = 8*Math.PI/180;
  pose.drive.ray_axes = [[Math.cos(a),0,Math.sin(a)],
    [Math.cos(2*a),Math.sin(2*a),0], [1,0,0]];
  for (let frame=0; frame<3; frame++) {
    if (frame===1) pose.drive.mm[0] = pose.drive.none;
    if (frame===2) delete pose.drive.ray_axes;
    stream.onmessage({data:JSON.stringify(pose)});
    next(performance.now()+200);
    checkRays(pose.drive);
  }
  stream.onmessage({data:JSON.stringify(snapshot)});
  const commands = [];
  ctx.fetch = async (url, options) => commands.push(JSON.parse(options.body));
  getElementById('power').value = 40;
  vm.runInContext(`
    snapCur.drive.allowed = {forward:true,reverse:true,left:true,right:true};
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
  const demo = structuredClone(snapshot);
  demo.drive.allowed = {forward:true,reverse:true,left:true,right:true};
  demo.drive.locked = false;
  const brake = demo.drive.braking = {phase:'free', mu:.35, speed_mm_s:125,
    distance_mm:demo.drive.none, threshold_mm:149, path_mm:112.5, last_mm:null, confidence:0, slip_m_s:null};
  ctx.updateStand(demo);
  assert.equal(getElementById('braking').hidden,false);
  assert.equal(getElementById('brake-phase').textContent,'Без торможения');
  assert.equal(getElementById('brake-distance').textContent,'—');
  assert.equal(getElementById('brake-sensor').textContent,'');
  assert.equal(getElementById('brake-last').textContent,'—');
  assert.equal(getElementById('brake-confidence').textContent,'0%');
  assert.equal(getElementById('brake-slip').textContent,'—');
  brake.phase = 'slow';
  brake.sensor = 'R';
  brake.distance_mm = 204;
  brake.confidence = .72;
  brake.slip_m_s = .0384;
  ctx.updateStand(demo);
  assert.equal(getElementById('drive-notice').textContent,'Снижение скорости');
  assert.equal(getElementById('brake-distance').textContent,'204 мм');
  assert.equal(getElementById('brake-sensor').textContent,' · П');
  assert.equal(getElementById('brake-speed').textContent,'125 мм/с');
  assert.equal(getElementById('brake-mu').textContent,'0,35');
  assert.equal(getElementById('brake-confidence').textContent,'72%');
  assert.equal(getElementById('brake-slip').textContent,'38,4 мм/с');
  assert.equal(getElementById('brake-threshold').textContent,'149 мм');
  assert.equal(getElementById('brake-path').textContent,'112,5 мм');
  demo.drive.allowed = {forward:false,reverse:true,left:false,right:true};
  brake.trigger = {sensor:'L'};
  brake.sensor = 'C';
  for (const [phase,label] of [['brake','Торможение'],['hold','Ожидание команды'],['escape','Отход от препятствия']]) {
    brake.phase = phase;
    ctx.updateStand(demo);
    assert.equal(getElementById('brake-phase').textContent,label);
    assert.equal(getElementById('brake-sensor').textContent,' · Ц');
    assert.equal(getElementById('brake-at-stop').hidden,phase === 'escape');
    if (phase !== 'escape') assert.match(getElementById('brake-at-stop').textContent,/при стопе · Л/);
    assert.match(getElementById('drive-notice').textContent,/Можно назад, вправо/);
  }
  brake.last_mm = 0;
  ctx.updateStand(demo);
  assert.equal(getElementById('brake-last').textContent,'0,0 мм');
  const panel = getElementById('navigation'), canvas = getElementById('nav-map');
  const calls = [];
  const drawing = {
    fillRect(...args){calls.push([this.fillStyle, ...args]);},
    arc(x,y,r){calls.push([r===14 ? 'marker' : 'kind',x,y]);},
    fillText(id,x,y){calls.push(['label',id,x,y,this.fillStyle]);},
    translate(...args){calls.push(['pose', ...args]);},
    rotate(angle){calls.push(['yaw', angle]);},
    lineTo(...args){calls.push(['line', ...args]);},
    beginPath(){}, closePath(){}, save(){}, restore(){}, moveTo(){}, stroke(){}, fill(){}, strokeRect(){}
  };
  canvas.getContext = () => drawing;
  panel.open = false;
  demo.navigation = {active:false, phase:'Ожидание', pose:[0,0,Math.PI/2], coverage:4.25,
    width:4, height:3, origin:[-1,-1], resolution:1, path:[[1,1]], target:[2,.5],
    grid:[0,-1,-1,-1, -1,-1,-1,-1, -1,-1,-1,100]};
  stream.onmessage({data:JSON.stringify(demo)});
  assert.equal(getElementById('explore').disabled,false);
  getElementById('explore').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'explore',scene:snapshot.scene});
  demo.navigation.active = true;
  demo.navigation.phase = 'Обследование';
  stream.onmessage({data:JSON.stringify(demo)});
  assert.equal(getElementById('explore').disabled,true);
  assert.equal(getElementById('explore-stop').disabled,false);
  assert.equal(getElementById('nav-phase').textContent,'Обследование');
  assert.equal(getElementById('t-mode').textContent,'Автопоиск');
  assert.equal(calls.length,0);
  panel.open = true;
  panel.ontoggle();
  assert.equal(getElementById('nav-coverage').textContent,'Изучено 4,25 м²');
  const cell = canvas.width/4;
  assert.equal(canvas.height,3*cell);
  assert.deepEqual(calls[1],['#fff',0,2*cell,cell,cell]);
  assert.deepEqual(calls[2],['#254859',3*cell,0,cell,cell]);
  assert.deepEqual(calls.find(c => c[0]==='pose'),['pose',cell,2*cell]);
  assert.deepEqual(calls.find(c => c[0]==='yaw'),['yaw',-Math.PI/2]);
  assert.deepEqual(calls.find(c => c[0]==='#f5ad17'),['#f5ad17',3*cell-7,1.5*cell-7,14,14]);
  getElementById('explore-stop').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'stop',scene:snapshot.scene});
  const mission = structuredClone(demo);
  const nav = mission.navigation;
  Object.assign(nav, {active:false, mission:false, memory:[], queue:[], collected:[]});
  stream.onmessage({data:JSON.stringify(mission)});
  const gather = getElementById('gather');
  assert.equal(gather.disabled,false);
  assert.equal(getElementById('nav-queue').textContent,'—');
  assert.equal(getElementById('nav-count').textContent,'Собрано 0');
  getElementById('gather-start').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'gather',restart:true,scene:snapshot.scene});
  vm.runInContext("keys.add('a')",ctx);
  gather.onclick();
  assert.deepEqual(commands.at(-1),{cmd:'gather',scene:snapshot.scene});
  assert.equal(vm.runInContext('keys.size',ctx),0);
  Object.assign(nav, {active:true, mission:true, phase:'Подход к ЦО', queue:[7,10], collected:[4,1],
    memory:[
      {id:4,x:-.99,y:-.9,state:'collected',kind:'cube',hits:9},
      {id:7,x:2,y:.5,state:'selected',kind:'flex',hits:5},
      {id:10,x:2.1,y:.55,state:'seen',kind:'oval',hits:2},
      {id:1,x:0,y:0,state:'collected',hits:6},
      {id:5,x:1,y:1,state:'deferred',kind:'ring',hits:3}
    ]});
  calls.length = 0;
  stream.onmessage({data:JSON.stringify(mission)});
  assert.equal(gather.disabled,true);
  assert.equal(getElementById('explore').disabled,true);
  assert.equal(getElementById('explore-stop').disabled,false);
  assert.equal(getElementById('t-mode').textContent,'Сбор ЦО');
  assert.equal(getElementById('nav-current').textContent,'№7 · Гофра');
  assert.equal(getElementById('nav-phase').textContent,nav.phase);
  assert.equal(getElementById('nav-known').textContent,'В памяти 5');
  assert.match(getElementById('nav-known').title,/№5 · Кольцо · отложен · наблюдений 3/);
  assert.equal(calls.filter(c => c[0]==='kind').length,4);
  assert.equal(getElementById('nav-count').textContent,'Собрано 2');
  assert.equal(getElementById('nav-queue').textContent,'№7 → №10');
  assert.equal(getElementById('nav-history').textContent,'№4 → №1');
  const labels = calls.filter(c => c[0]==='label');
  assert.equal(labels.length,5);
  assert.deepEqual(labels[0].slice(1,4),['7',3*cell,1.5*cell+1]);
  assert.equal(labels.find(c => c[1]==='4')[4],'#fff');
  assert.ok(!calls.some(c => c[0]==='#f5ad17'), 'target should have only one marker');
  const markers = calls.filter(c => c[0]==='marker');
  for (const [i,[,x,y]] of markers.entries()) {
    assert.ok(x>=14 && x<=canvas.width-14 && y>=14 && y<=canvas.height-14);
    assert.ok(Math.hypot(x-cell,y-2*cell)>=28, 'number covers the robot');
    for (const [,u,v] of markers.slice(0,i)) assert.ok(Math.hypot(x-u,y-v)>=28, 'numbers overlap');
  }
  getElementById('explore-stop').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'stop',scene:snapshot.scene});
  nav.active = false;
  nav.phase = 'Пауза';
  stream.onmessage({data:JSON.stringify(mission)});
  assert.equal(gather.disabled,false);
  assert.equal(getElementById('nav-history').textContent,'№4 → №1');
  gather.onclick();
  assert.deepEqual(commands.at(-1),{cmd:'gather',scene:snapshot.scene});
  nav.active = true;
  nav.memory[1].state = 'pickup';
  stream.onmessage({data:JSON.stringify(mission)});
  assert.match(getElementById('nav-known').title,/№7 · Гофра · съём/);
  vm.runInContext("keys.add('s'); drive(); resetKeys()",ctx);
  assert.deepEqual(commands.at(-1),{cmd:'drive',scene:snapshot.scene,vl:-40,vr:-40});
  panel.open = false;
  calls.length = 0;
  nav.memory[1].state = 'collected';
  nav.collected.push(nav.queue.shift());
  stream.onmessage({data:JSON.stringify(mission)});
  assert.equal(calls.length,0);
  assert.equal(getElementById('nav-history').textContent,'№4 → №1 → №7');
  assert.equal(getElementById('nav-count').textContent,'Собрано 3');
  assert.equal(getElementById('nav-queue').textContent,'№10');
  stream.onmessage({data:JSON.stringify(snapshot)});
  assert.equal(getElementById('nav-current').hidden,!snapshot.navigation?.memory?.some(
    o => o.state === 'selected' || o.state === 'pickup'));
  if (snapshot.tyres === 'tread') {
    // Use the generated wheel geometry on both sides. A two-sector change
    // in spin should not shift the contact patch in the interpolated frame.
    ctx.selectCamera('iso');
    const group = vm.runInContext('bodyGroups',ctx);
    const geometry = name => group.find(g => name.startsWith(g.name+'_'))
      .children.find(m => m.name === name).geometry;
    const depths = name => {
      const z = geometry(name).attributes.position;
      let lo = Infinity, hi = -Infinity;
      for (let i=0; i<z.count; i++) {
        lo = Math.min(lo,z.getZ(i));
        hi = Math.max(hi,z.getZ(i));
      }
      return [lo,hi];
    };
    const snap = structuredClone(snapshot);
    const n = snap.tel.tyres.lf.radial_mm.length;
    const bottom = 3*n/4;
    function setCompression(spin, mm, halfWidth=3) {
      for (const tag of ['lf','rf','lr','rr']) {
        const wheel = snap.tel.tyres[tag];
        const amount = tag === 'lf' ? mm : tag === 'rf' ? mm/2 : 0;
        wheel.radial_mm.fill(0);
        wheel.radial_mm.fill(amount,bottom+spin-halfWidth,bottom+spin+halfWidth+1);
        wheel.compression_mm = amount;
        wheel.load_n = 2*amount;
        wheel.slip_m_s = .0123;
        const pose = snap.bodies[model.bodies.findIndex(b => b.name === 'wheel_'+tag)];
        pose.splice(3,4,Math.cos(spin*Math.PI/n),0,Math.sin(spin*Math.PI/n),0);
      }
      stream.onmessage({data:JSON.stringify(snap)});
    }
    setCompression(0,0);
    next(performance.now()+200);
    const lf = depths('wheel_lf_tread'), rf = depths('wheel_rf_tread');
    const side = depths('wheel_lf_tyre'), rim = depths('wheel_lf_rim');
    setCompression(0,2);
    next(performance.now()+200);
    const close = (a,b) => assert.ok(Math.abs(a-b)<1e-6, a+' vs '+b);
    close(depths('wheel_lf_tread')[0], lf[0]+.002);
    close(depths('wheel_rf_tread')[0], rf[0]+.001);
    close(depths('wheel_lf_tyre')[0], side[0]+.002);
    close(depths('wheel_lf_tread')[1], lf[1]);
    close(depths('wheel_lr_tread')[0], lf[0]);
    assert.deepEqual(depths('wheel_lf_rim'),rim);
    assert.equal(getElementById('def-lf').textContent,'2,00');
    assert.equal(getElementById('load-rf').textContent,'2,00');
    assert.equal(getElementById('slip-lf').textContent,'12,3');
    assert.equal(getElementById('slip-rr').textContent,'—');
    setCompression(0,2,0);
    setCompression(2,2,0);
    ctx.updateTyres(.5);
    close(vm.runInContext("deformableWheels.find(w=>w.tag==='lf').profile",ctx)[bottom+1],2);
    setCompression(0,0);
    next(performance.now()+200);
    assert.deepEqual(depths('wheel_lf_tread'),lf);
  }
  const tyres = getElementById('tyres'), lane = getElementById('lane');
  lane.value = 'curbs';
  tyres.value = 'rigid';
  tyres.onchange({target:tyres});
  assert.deepEqual(commands.at(-1),{cmd:'stand',stand:snapshot.stand,lane:'curbs',tyres:'rigid',surface:surface.value});
  for (const value of ['dry','smooth','slick']) {
    surface.value = value;
    surface.onchange({target:surface});
    assert.deepEqual(commands.at(-1),{cmd:'stand',stand:snapshot.stand,lane:'curbs',tyres:'rigid',surface:value});
  }
  const stand = getElementById('stand');
  stand.value = 'terrain';
  stand.onchange({target:stand});
  assert.deepEqual(commands.at(-1),{cmd:'stand',stand:'terrain',lane:'curbs',tyres:'rigid',surface:'slick'});
  lane.value = 'hill';
  lane.onchange({target:lane});
  assert.deepEqual(commands.at(-1),{cmd:'stand',stand:'terrain',lane:'hill',tyres:'rigid',surface:'slick'});

  // Project real 3D points into the canvas and use the browser's pointer handlers.
  ctx.selectCamera('map');
  next(performance.now()+200);
  const view = getElementById('view'), camera = vm.runInContext('camera',ctx);
  function project(x,y,z=0) {
    const p = new three.Vector3(x,z,-y).project(camera);
    return {clientX:(p.x+1)*view.clientWidth/2,clientY:(1-p.y)*view.clientHeight/2,button:0,pointerId:1};
  }
  function click(p,end=p) {
    view.onpointerdown(p);
    if (p!==end) view.onpointermove(end);
    view.onpointerup(end);
  }
  const list = getElementById('object-list');
  const obstacles = getElementById('obstacle-list');
  const preview = vm.runInContext('obstaclePreview',ctx);
  function rejectEdit(state) {
    stream.onmessage({data:JSON.stringify({...state,command_error:'Препятствия пересекаются'})});
    assert.match(getElementById('obstacle-help').textContent,/пересекаются/);
    stream.onmessage({data:JSON.stringify(state)});
    next(performance.now()+200);
  }
  const cam = vm.runInContext('cam',ctx);
  if (snapshot.stand === 'blocks') {
    const item = snapshot.objects?.find(o => o.kind === 'flex');
    if (item) {
      click(project(item.x,item.y,item.z)); // the opening in a real ring
      assert.equal(list.value,String(item.index));

      // Transfer every real corrugation into the open CAD shell, keeping its
      // body ID. A command in progress must not move a newly loaded ring.
      const loaded = structuredClone(snapshot);
      loaded.objects = loaded.objects.filter(o => o.index !== item.index);
      loaded.cargo = [{index:item.index,kind:'flex'}];
      loaded.navigation.phase = 'Укладка кольца';
      loaded.navigation.active = true;
      const groups = vm.runInContext('bodyGroups',ctx);
      const folds = groups.filter(g => g.userData.targetIndex === item.index);
      assert.ok(folds.length > 1);
      const old = project(item.x,item.y,item.z), n = commands.length;
      view.onpointerdown(old);
      view.onpointermove({...old,clientX:old.clientX+20});
      const bin = new three.Vector3(...model.reservoir);
      const shell = groups[0].getObjectByName('bin_shell');
      assert.ok(shell.material.transparent && shell.material.opacity < 1);
      for (const tilt of [0,.19]) {
        const turn = new three.Quaternion().setFromEuler(new three.Euler(tilt,-tilt,4*tilt));
        const offset = new three.Vector3(tilt,2*tilt,tilt*.3);
        loaded.bodies[0] = [...offset.toArray(),turn.w,turn.x,turn.y,turn.z];
        for (const fold of folds) {
          const i = groups.indexOf(fold);
          const [x,y,z,w,qx,qy,qz] = snapshot.bodies[i];
          const pos = new three.Vector3(x-item.x,y-item.y,z-item.z-.011).add(bin).applyQuaternion(turn).add(offset);
          const q = new three.Quaternion(qx,qy,qz,w).premultiply(turn);
          loaded.bodies[i] = [...pos.toArray(),q.w,q.x,q.y,q.z];
        }
        stream.onmessage({data:JSON.stringify(loaded)});
        if (!tilt) {
          view.onpointerup({...old,clientX:old.clientX+20});
          binView.onclick();
        }
        next(performance.now()+200);
        assert.equal(cam.follow,'res');
        const centre = groups[0].localToWorld(bin.clone()).project(camera);
        assert.ok(Math.hypot(centre.x,centre.y)<1e-6,'camera should follow the tilted reservoir');
        for (const fold of folds) {
          assert.ok(fold.visible);
          const p = fold.getWorldPosition(new three.Vector3()).project(camera);
          assert.ok(Math.max(Math.abs(p.x),Math.abs(p.y),Math.abs(p.z)) < 1);
        }
      }
      assert.equal(binView.textContent,'Резервуар · 1');
      assert.equal(getElementById('nav-cargo').textContent,'1');
      assert.equal(getElementById('step1').textContent,loaded.navigation.phase);
      assert.equal(getElementById('nav-phase').textContent,loaded.navigation.phase);
      assert.equal(list.value,'');
      assert.equal(getElementById('object-remove').disabled,true);
      assert.ok(cam.el>1);
      binView.onclick();
      next(performance.now()+200);
      assert.ok(cam.el<.3,'a second click reveals the stack through the side wall');
      for (const fold of folds) {
        const p = fold.getWorldPosition(new three.Vector3()).project(camera);
        assert.ok(Math.max(Math.abs(p.x),Math.abs(p.y),Math.abs(p.z))<1);
      }
      binView.onclick();
      next(performance.now()+200);
      assert.ok(cam.el>1);
      getElementById('object-add').onclick();
      const rib = folds[1].getWorldPosition(new three.Vector3());
      click(project(rib.x,-rib.z,rib.y));
      click({clientX:view.clientWidth/2,clientY:view.clientHeight/2,button:0,pointerId:1});
      assert.equal(commands.length,n,'clicks on board must not edit floor objects');
      assert.equal(list.value,'');
      ctx.window.onkeydown({code:'Escape'});
      stream.onmessage({data:JSON.stringify(snapshot)});
      ctx.selectCamera('map');
      next(performance.now()+200);
    }
    // Both the mocap blocks and the static coloured caps on the partitions
    // must be selectable, even if an editable target has the same ID.
    for (const kind of ['cube','wall_x','wall_y']) {
      const obstacle = snapshot.obstacles.find(o => o.kind === kind);
      if (!obstacle) continue;
      const {x,y,z,index,name} = obstacle;
      const origin = project(x,y,z);
      click(origin);
      assert.equal(obstacles.value,String(index));
      const mesh = vm.runInContext('obstacleMeshes',ctx).find(m => m.name === name);
      assert.ok(mesh.material.emissive.getHex() !== 0);
      click(origin,project(x+.14,y,z));
      const move = commands.at(-1);
      assert.deepEqual([move.cmd,move.action,move.index,move.scene],['obstacle','move',index,snapshot.scene]);
      assert.ok(Math.abs(move.x-x-.14)<.003);
      rejectEdit(snapshot);
      getElementById('obstacle-remove').onclick();
      assert.deepEqual(commands.at(-1),{cmd:'obstacle',scene:snapshot.scene,action:'remove',index});
      rejectEdit(snapshot);
    }
    getElementById('obstacle-reset').onclick();
    assert.deepEqual(commands.at(-1),{cmd:'obstacle',scene:snapshot.scene,action:'reset'});
    rejectEdit(snapshot);
  }
  // Repeated placement preserves the camera and commands are serialized
  // across both editors until the server has supplied the replacement model.
  for (const [kind,dimensions] of [['cube',[.072,.072,.072]],['wall_x',[.45,.05,.145]],['wall_y',[.05,.45,.145]]]) {
    getElementById('obstacle-'+kind).onclick();
    assert.equal(getElementById('obstacle-add').textContent,'Готово');
    assert.equal(getElementById('object-add').textContent,'Добавить');
    const z = snapshot.stand === 'terrain' ? .075 : 0;
    const point = project(1.005,0,z);
    view.onpointermove(point);
    assert.ok(preview.visible);
    assert.deepEqual(preview.scale.toArray(),dimensions);
    assert.ok(Math.abs(preview.position.z-z-dimensions[2]/2)<.0001);
    if (kind === 'wall_x' && snapshot.stand === 'terrain') {
      // Only the right-hand end of the wall reaches the top of the hill.
      view.onpointermove(project(.64,0,.045));
      assert.ok(Math.abs(preview.position.z-.075-.145/2)<.0001);
    }
    click(point);
    const added = commands.at(-1);
    assert.deepEqual([added.cmd,added.action,added.kind,added.scene],['obstacle','add',kind,snapshot.scene]);
    assert.ok(Math.hypot(added.x-1.005,added.y)<.0001);
    assert.ok(!preview.visible);
    getElementById('kind-flex').onclick();
    click(point);
    assert.equal(commands.at(-1),added);
    rejectEdit(snapshot);
  }
  ctx.window.onkeydown({code:'Escape'});
  cam.el = 1.05; cam.az = 1.26; cam.pan[0] = .17;
  next(performance.now()+200);
  const beforeEdit = JSON.stringify(cam);
  const terrain = snapshot.stand === 'terrain';
  const x = 1.005, y = terrain ? 0 : .23, z = terrain ? .075 : 0;
  const p = project(x,y,z);
  getElementById('object-add').onclick();
  view.onpointermove(p);
  const marker = vm.runInContext('marker',ctx);
  assert.ok(marker.visible && Math.abs(marker.position.z-z-.004)<.0001);
  click(p);
  const add = commands.at(-1);
  assert.deepEqual([add.cmd,add.action,add.kind,add.scene],['object','add','flex',snapshot.scene]);
  assert.ok(Math.hypot(add.x-x,add.y-y)<.0001,'wrong road surface');
  click(p);
  assert.equal(commands.at(-1),add,'a second edit used a stale scene');
  stream.onmessage({data:JSON.stringify({...snapshot,command_error:'Целевые объекты пересекаются'})});
  assert.match(getElementById('cmd-error').textContent,/пересекаются/);
  click(p);
  assert.notEqual(commands.at(-1),add);
  assert.deepEqual(commands.at(-1),add);

  // Rebuild with a non-contiguous ID and a separate physical fold.
  const state = structuredClone(snapshot);
  const item = {index:9,kind:'flex',x,y,z:z+.011};
  const fold = {name:'target_9_fold_2',geoms:[{type:6,name:'target_9_rib',pos:[0,0,0],
    size:[.008,.008,.01],quat:[1,0,0,0],rgba:[1,0,0,1]}]};
  let desc;
  ctx.fetch = async (url,options) => url === '/model' ? {ok:true,json:async()=>desc} :
    commands.push(JSON.parse(options.body));
  async function rebuild(objects) {
    state.scene++;
    state.objects = objects;
    state.bodies = [...snapshot.bodies,[item.x+.045,item.y,item.z,1,0,0,0]];
    desc = {...model,scene:state.scene,bodies:[...model.bodies,fold]};
    stream.onmessage({data:JSON.stringify(state)});
    await new Promise(resolve=>setImmediate(resolve));
    next(performance.now()+200);
    assert.equal(JSON.stringify(cam),beforeEdit);
  }
  await rebuild([item]);
  assert.equal(list.value,'9');
  assert.equal(getElementById('object-add').textContent,'Готово');
  list.value = '';
  list.onchange({target:list});
  click(project(item.x+.045,item.y,item.z),project(item.x+.155,item.y,item.z));
  const move = commands.at(-1);
  assert.deepEqual([move.cmd,move.action,move.index,move.scene],['object','move',9,state.scene]);
  assert.ok(Math.abs(move.x-x-.11)<.003);
  item.x = move.x;
  await rebuild([item]);
  assert.equal(list.value,'9');
  stream.onmessage({data:JSON.stringify({...state,objects:[]})});
  next(performance.now()+200);
  const foldGroup = vm.runInContext("bodyGroups.find(g=>g.name==='target_9_fold_2')",ctx);
  assert.equal(foldGroup.visible,false);
  assert.equal(getElementById('object-remove').disabled,true);
  stream.onmessage({data:JSON.stringify(state)});
  next(performance.now()+200);
  assert.equal(foldGroup.visible,true);
  click(project(item.x,item.y,item.z));
  getElementById('object-remove').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'object',scene:state.scene,action:'remove',index:9});
  await rebuild([]);
  assert.equal(getElementById('object-remove').disabled,true);
  assert.equal(list.hidden,true);
  state.cargo = [{index:9,kind:'flex'}];
  [item.x,item.y,item.z] = model.reservoir.map((v,i) => v+snapshot.bodies[0][i]);
  item.x -= .045;
  item.z -= .011;
  await rebuild([]);
  assert.equal(binView.textContent,'Резервуар · 1');
  assert.equal(getElementById('object-clear').disabled,true);
  assert.equal(list.hidden,true);
  for (const [index,kind] of ['oval','ring','cube'].entries()) {
    const px = -.85+.14*index;
    getElementById('kind-'+kind).onclick();
    click(project(px,.47));
    assert.equal(commands.at(-1).kind,kind);
    await rebuild([{kind,x:px,y:.47,z:.02,index}]);
    assert.equal(getElementById('nav-cargo').textContent,'1');
    assert.equal(getElementById('object-count').textContent,'1');
    assert.equal(vm.runInContext("bodyGroups.find(g=>g.name==='target_9_fold_2').visible",ctx),true);
    assert.equal(getElementById('kind-'+kind)['aria-pressed'],'true');
  }
  ctx.window.onkeydown({code:'Escape'});
  assert.equal(getElementById('object-add').textContent,'Добавить');
  getElementById('object-clear').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'object',scene:state.scene,action:'clear'});
  await rebuild([]);
  assert.equal(getElementById('object-clear').disabled,true);
  assert.equal(binView.textContent,'Резервуар · 1');
  // Confirm an accepted edit without disturbing the cargo or ground targets.
  getElementById('obstacle-add').onclick();
  const placementCam = JSON.stringify(cam);
  next(performance.now()+200);
  click(project(-.75,.65));
  const obstacleCmd = commands.at(-1);
  assert.equal(obstacleCmd.kind,'wall_y');
  const wall = {kind:'wall_y',index:63,name:'partition_15',x:-.75,y:.65,z:.0725,dx:.05,dy:.45,dz:.145};
  state.obstacles = [...snapshot.obstacles,wall];
  state.scene++;
  desc = {...desc,scene:state.scene};
  stream.onmessage({data:JSON.stringify(state)});
  await new Promise(resolve=>setImmediate(resolve));
  next(performance.now()+200);
  assert.equal(obstacles.value,'63');
  assert.equal(JSON.stringify(cam),placementCam);
  assert.equal(getElementById('obstacle-add').textContent,'Готово');
  assert.equal(getElementById('nav-cargo').textContent,'1');
  getElementById('obstacle-clear').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'obstacle',scene:state.scene,action:'clear'});
  assert.equal(getElementById('obstacle-add').textContent,'Добавить');
  getElementById('stand-reset').onclick();
  assert.deepEqual(commands.at(-1),{cmd:'reset',scene:state.scene});
  process.exit(0);
}
// The compact status bar stays visible when the controls drawer is closed.
assert.equal(getElementById('tyre-state').hidden, true);
assert.equal(getElementById('braking').hidden, true);
assert.equal(getElementById('navigation').hidden, true);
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
