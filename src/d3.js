/* 3D vehicle viewer (three.js r128, global THREE + THREE.GLTFLoader, loaded by shell.html).
   K.drone3d(parentEl, opts) -> controller, or null when WebGL / three.js is unavailable (a text fallback is shown).

   Vehicle models (opts.model):
     'x500'      (default) the PX4 SITL x500 model (PX4-gazebo-models x500_base: NXP HoverGames carbon frame, 5010 motors),
                 converted to assets/x500_frame.glb, motor.glb, prop_cw.glb, prop_ccw.glb (tests_basics/assets/convert.py).
                 The PX4 mesh carries 13-inch props; they are rescaled to 10 inch (0.254 m) to match the course's
                 Holybro X500 V2 numbers (motor positions are unchanged: PX4 CA_ROTORn_PX/PY = ±0.174 m).
     'x500arm'   the same X500 + the SO-101 arm (assets/so101.glb) mounted upside-down under the body in the stowed pose
                 (mount and pose as in our repo's aerial_manipulator_so101.xml: z -0.0516 m, Rx(π); lift -1, elbow +1 rad).
     'ingenuity' NASA/JPL-Caltech Ingenuity (assets/ingenuity.glb), a coaxial helicopter shown at 1/2 scale (rotor Ø 1.21 m).
   A simple procedural model is shown at once and replaced by the GLB when it has loaded; if loading fails (no
   GLTFLoader, a file:// page, a missing file) the procedural model stays.  Loaded files are cached across viewers.
   Asset URLs are relative to the page: K.drone3d.base ('assets/') + file name.

   Geometry: Holybro X500 V2 class quad X — motor centres ±0.174 m forward/right (0.246 m from the centre, ~500 mm wheelbase), 10-inch props.
   Body frame shown to the learner = FRD (x forward, y right, z down, as PX4 uses).  Internally three.js is Y-up:
   forward = +X, up = +Y, right = +Z.  The body origin is PX4's base_link (rotor plane 0.06 m above it).
   Attitude: set({roll, pitch, yaw}) in degrees, PX4/aerospace sense: roll + = right side down, pitch + = nose up,
   yaw + = nose turns right (clockwise seen from above).  Rotation order yaw -> pitch -> roll (Z-Y-X intrinsic).
   Motors (PX4 quad X numbering): 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW (seen from above).
   set({thrust:[t1,t2,t3,t4]}) each 0..1 of max: arrow length and prop spin rate follow it.  For 'ingenuity' (two
   coaxial rotors) one arrow on the mast shows the mean thrust and the motor numbers are not shown.

   opts: { model: 'x500', axes: true (body FRD axes), world: true (world NED axes on the floor), arrows: true,
           numbers: false (motor numbers), bob: false (gentle hover motion), spin: 0 (auto yaw deg/s),
           hud: fn(state) -> html for the corner readout, hint: text, ratio: '16 / 9',
           view: { az: -0.75, el: 0.42, dist: 1.3 } (initial camera orbit: azimuth / elevation in rad, distance in m) }
   controller: { set(partial state), state, model, real (true once the GLB is shown), ready (Promise -> real),
                 highlight(part), explode(t), resize(), dispose() }
     highlight(part): part = 'frame' | 'motors' | 'props' | 'fc' (flight-controller board + case on the top plate) |
                 'battery' | 'gps' | 'arm' (x500arm) | null — the part glows in the accent colour, everything else is dimmed
                 to a ghost; null restores.  Battery and GPS are procedural stand-ins (the PX4 mesh has neither).
     explode(t): t 0..1 exploded view — props rise and move out with the motors, motors move slightly out, FC and GPS
                 rise, battery drops; 0 = assembled.  Both are no-ops for 'ingenuity'.
     arrow(id, {dir: [x, y, z], frame: 'body' | 'world', origin: [x, y, z], length: 0.3, color: 'acc' | 'warn' | 'b' | 'bad', label})
                 adds or replaces an extra arrow (e.g. a quaternion's rotation axis n).  dir / origin are in body FRD
                 (frame 'body', default: the arrow turns with the vehicle) or world NED (frame 'world'), metres; the
                 colour is a theme token (recoloured on theme change); label is drawn just past the tip.
                 arrow(id, null) removes it. — the render loop is a K.loop, stopped on page change. */
(function () {
  const MOTORS = [ // [forward, right] in metres, spin +1 = CCW seen from above
    { n: 1, f: 0.174, r: 0.174, spin: 1 }, { n: 2, f: -0.174, r: -0.174, spin: 1 },
    { n: 3, f: 0.174, r: -0.174, spin: -1 }, { n: 4, f: -0.174, r: 0.174, spin: -1 }];   // PX4 x500 CA_ROTORn_PX/PY = ±0.174
  K.X500 = { motors: MOTORS, wheelbase: 0.5, prop: 0.254 };

  /* GLB loading, cached across viewers: file name -> Promise<THREE.Object3D> (the template; viewers clone it) */
  const cache = {};
  const loadGLB = file => {
    if (!cache[file]) cache[file] = new Promise((res, rej) => {
      if (typeof THREE === 'undefined' || !THREE.GLTFLoader || location.protocol === 'file:') { rej(new Error('no GLTF loading here')); return; }
      /* published as self-contained glTF JSON (.gltf.json: artifacts do not serve .glb); tests_basics/assets/glb2json.py */
      new THREE.GLTFLoader().load(K.drone3d.base + file.replace(/\.glb$/, '.gltf.json'), g => res(g.scene), undefined, rej);
    });
    return cache[file];
  };
  const FILES = { x500: ['x500_frame.glb', 'motor.glb', 'prop_cw.glb', 'prop_ccw.glb'], x500arm: ['x500_frame.glb', 'motor.glb', 'prop_cw.glb', 'prop_ccw.glb', 'so101.glb'], ingenuity: ['ingenuity.glb'] };

  /* a text label that always faces the camera; colour from a theme token, redrawn on theme change */
  function label(text, colorFn, size) {
    const cv = document.createElement('canvas'), dpr = 2, fs = 30;
    const ctx = cv.getContext('2d'); ctx.font = `600 ${fs}px "JetBrains Mono", "Noto Sans SC", monospace`;
    const w = Math.ceil(ctx.measureText(text).width) + 16; cv.width = w * dpr; cv.height = (fs + 14) * dpr;
    const tex = new THREE.CanvasTexture(cv);
    const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false }));
    const h = size || 0.05; spr.scale.set(h * w / (fs + 14), h, 1); spr.renderOrder = 10;
    spr.redraw = () => { ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, w, fs + 14); ctx.font = `600 ${fs}px "JetBrains Mono", "Noto Sans SC", monospace`; ctx.fillStyle = colorFn(); ctx.textBaseline = 'middle'; ctx.fillText(text, 8, (fs + 14) / 2); tex.needsUpdate = true; };
    spr.redraw(); return spr;
  }

  K.drone3d = function (parent, opts) {
    opts = Object.assign({ model: 'x500', axes: true, world: false, arrows: true, numbers: false, bob: false, spin: 0, hud: null, hint: '拖动旋转视角', ratio: '16 / 9' }, opts || {});
    const model = FILES[opts.model] ? opts.model : 'x500', heli = model === 'ingenuity';
    const hint = opts.hint + (heli ? '（Ingenuity 按 1/2 比例显示）' : '');
    const box = K.h(`<div class="v3d" style="aspect-ratio:${opts.ratio}"><div class="hud"></div><div class="hint">${hint}</div></div>`);
    parent.appendChild(box);
    const hud = box.querySelector('.hud');
    let ok = typeof THREE !== 'undefined';
    let renderer;
    if (ok) { try { renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true }); } catch (e) { ok = false; } }
    if (!ok) { box.appendChild(K.h('<div class="fallback">这个浏览器没能加载 3D 视图（需要 WebGL）。其余内容不受影响。</div>')); return null; }
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    box.insertBefore(renderer.domElement, hud);

    const scene = new THREE.Scene();
    const cam = new THREE.PerspectiveCamera(38, 16 / 9, 0.02, 50);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 0.85));
    const sun = new THREE.DirectionalLight(0xffffff, 0.75); sun.position.set(2, 4, 3); scene.add(sun);
    const fill = new THREE.DirectionalLight(0xffffff, 0.3); fill.position.set(-2, 1, -3); scene.add(fill);

    const C = () => { const c = K.col(); return { acc: new THREE.Color(c.acc), warn: new THREE.Color(c.warn), b: new THREE.Color(c.b), bad: new THREE.Color(c.bad), ink: new THREE.Color(c.ink), soft: new THREE.Color(c.soft), line: new THREE.Color(c.line), panel: new THREE.Color(c.panel) }; };
    let col = C();
    const isDark = () => { const c = col.ink; return 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b > 0.5; };   // light ink = dark theme

    /* floor grid (world) */
    const grid = new THREE.GridHelper(4, 16, col.line, col.line); grid.position.y = -0.45; grid.material.transparent = true; grid.material.opacity = 0.7; scene.add(grid);

    /* themed materials, shared by the procedural and the GLB parts of this viewer.
       carbon / props: dark, lifted a little in the dark theme; the accents take theme tokens. */
    const std = (o) => new THREE.MeshStandardMaterial(Object.assign({ roughness: 0.55, metalness: 0.2, side: THREE.DoubleSide, flatShading: true }, o));
    const M = {
      carbon: std({ roughness: 0.5 }), metal: std({ metalness: 0.5, roughness: 0.4 }), plastic: std({ color: 0x858585, roughness: 0.7 }),
      rubber: std({ roughness: 0.9 }), fmu: std({ color: 0xe6e6e6, roughness: 0.6 }), fmuCase: std({ roughness: 0.6 }), accent: std({ roughness: 0.6 }),
      motor: std({ metalness: 0.5, roughness: 0.45 }), bell: std({ color: 0x9a9aa0, metalness: 0.5, roughness: 0.4 }),
      prop: std({ roughness: 0.6, transparent: true, opacity: 0.92 }), printed: std({ color: 0xdadde0, roughness: 0.6 }), servo: std({ roughness: 0.5 }),
      nose: std({ roughness: 0.5 }), batt: std({ roughness: 0.75 }), gps: std({ color: 0xd9dcdf, roughness: 0.5 }), gpsMast: std({ roughness: 0.5 })
    };
    /* parts for highlight(): which materials make up each part (the GLB meshes are skinned with these materials) */
    const PARTS = { frame: ['carbon', 'metal', 'plastic', 'rubber', 'accent', 'nose'], motors: ['motor', 'bell'], props: ['prop'], fc: ['fmu', 'fmuCase'],
      battery: ['batt'], gps: ['gps', 'gpsMast'], arm: ['printed', 'servo'] };
    const BASE = {}; Object.keys(M).forEach(k => { BASE[k] = { tr: M[k].transparent, op: M[k].opacity }; });
    let hl = null;
    const applyHL = () => {
      const on = hl && PARTS[hl] ? PARTS[hl] : null;
      Object.keys(M).forEach(k => {
        const m = M[k], sel = on && on.includes(k), dim = on && !sel;
        m.emissive.copy(sel ? col.acc : new THREE.Color(0)).multiplyScalar(sel ? 0.45 : 0);
        const tr = dim ? true : BASE[k].tr;
        if (m.transparent !== tr) m.needsUpdate = true;
        m.transparent = tr; m.opacity = dim ? 0.12 : BASE[k].op; m.depthWrite = !dim;
      });
    };
    const tintMats = () => {
      const d = isDark();
      M.carbon.color.set(d ? 0x3c434b : 0x23272b); M.rubber.color.set(d ? 0x2a2e33 : 0x141618); M.motor.color.set(d ? 0x50555c : 0x3a3d42);
      M.prop.color.set(d ? 0x5a616a : 0x2c3036); M.servo.color.set(d ? 0x33373c : 0x1b1d20); M.metal.color.set(d ? 0x8a9098 : 0x6f757b);
      M.batt.color.set(d ? 0x4a5058 : 0x30353b); M.gpsMast.color.copy(M.carbon.color);
      M.fmuCase.color.copy(col.acc); M.accent.color.copy(col.warn); M.nose.color.copy(col.warn);
    };
    const GLB_MAT = { carbon: 'carbon', metal: 'metal', plastic: 'plastic', fmu: 'fmu', fmu_case: 'fmuCase', accent: 'accent', rubber: 'rubber', foam: 'rubber',
      motor_base: 'motor', motor_bell_body1: 'motor', motor_bell: 'bell', prop: 'prop', so101_printed: 'printed', so101_servo: 'servo' };
    const skin = obj => { obj.traverse(o => { if (!o.isMesh) return; const k = Object.keys(GLB_MAT).filter(p => o.name.startsWith(p)).sort((a, b) => b.length - a.length)[0]; if (k) o.material = M[GLB_MAT[k]]; }); return obj; };

    /* the vehicle: body (attitude) > proc (procedural stand-in) + real (GLB); props spin in their own groups */
    const body = new THREE.Group(); scene.add(body);
    const proc = new THREE.Group(), real = new THREE.Group(); body.add(proc); body.add(real);
    const props = [], arrows = [], numLabels = [], labels = [];
    const geo = { propY: 0.042, arrowY: 0.05, battX: model === 'x500arm' ? -0.1 : 0, battY: -0.05 };
    const motorObjs = [], fcObjs = [], battery = new THREE.Mesh(undefined, M.batt), gpsG = new THREE.Group();
    let ex = 0;   // explode amount 0..1
    /* place the parts that move in the exploded view (explode(t)); t = 0 is the assembled vehicle */
    const layout = () => {
      if (heli) return;
      const out = 1 + 0.25 * ex;
      props.forEach((p, i) => { p.g.position.set(p.m.f * out, geo.propY + 0.14 * ex, p.m.r * out); arrows[i].position.set(p.m.f * out, geo.arrowY + 0.14 * ex, p.m.r * out); });
      motorObjs.forEach(q => q.o.position.set(q.m.f * out, q.y0 + 0.04 * ex, q.m.r * out));
      numLabels.forEach((l, i) => l.position.set(MOTORS[i].f * 1.45 * out, 0, MOTORS[i].r * 1.45 * out));
      fcObjs.forEach(q => { q.o.position.y = q.y0 + 0.1 * ex; });
      battery.position.set(geo.battX, geo.battY - 0.12 * ex, 0);
      gpsG.position.y = 0.135 + 0.17 * ex;
    };
    const PM = M.prop;
    if (!heli) {
      const hub = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.05, 0.12), M.metal); proc.add(hub);
      const top = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.035, 0.08), M.fmuCase); top.position.y = 0.04; proc.add(top);  // flight-controller stack
      [-1, 1].forEach(s => {   // landing gear
        const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.2, 8), M.carbon); leg.position.set(0, -0.12, s * 0.09); leg.rotation.x = s * 0.25; proc.add(leg);
        const skid = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.24, 8), M.carbon); skid.rotation.z = Math.PI / 2; skid.position.set(0, -0.215, s * 0.115); proc.add(skid);
      });
      fcObjs.push({ o: top, y0: 0.04 });
      // battery and GPS are not in the PX4 mesh: simple stand-ins, shown with both the procedural and the GLB frame
      battery.geometry = new THREE.BoxGeometry(model === 'x500arm' ? 0.12 : 0.15, 0.04, 0.06); battery.position.set(geo.battX, geo.battY, 0); body.add(battery);
      const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.08, 8), M.gpsMast); mast.position.y = -0.04; gpsG.add(mast);
      const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.012, 24), M.gps); gpsG.add(puck);
      gpsG.position.set(-0.07, 0.135, 0); body.add(gpsG);
      if (model === 'x500arm') {   // stand-in arm: two links folded under the body, reaching forward
        const a1 = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.12, 0.03), M.printed); a1.position.set(0.04, -0.12, 0); a1.rotation.z = 0.5; proc.add(a1);
        const a2 = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.025, 0.025), M.printed); a2.position.set(0.12, -0.2, 0); a2.rotation.z = -0.25; proc.add(a2);
      }
      MOTORS.forEach(m => {
        const len = Math.hypot(m.f, m.r);
        const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, len, 10), M.carbon);
        arm.position.set(m.f / 2, 0, m.r / 2); arm.rotation.z = Math.PI / 2; arm.rotation.y = -Math.atan2(m.r, m.f); proc.add(arm);
        const mot = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.03, 16), M.motor); mot.position.set(m.f, 0.02, m.r); proc.add(mot); motorObjs.push({ o: mot, m, y0: 0.02 });
        const p = new THREE.Group(); p.position.set(m.f, geo.propY, m.r);
        const blade = new THREE.Mesh(new THREE.BoxGeometry(K.X500.prop, 0.003, 0.018), PM); p.add(blade);
        const disc = new THREE.Mesh(new THREE.CircleGeometry(K.X500.prop / 2, 32), new THREE.MeshBasicMaterial({ color: col.acc, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false }));
        disc.rotation.x = -Math.PI / 2; p.add(disc);
        body.add(p); props.push({ g: p, m, disc, blade, spin: m.spin });
        const a = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(m.f, geo.arrowY, m.r), 0.2, col.acc, 0.05, 0.03); body.add(a); arrows.push(a);
        const lb = label(String(m.n), () => K.col().warn, 0.05); lb.position.set(m.f * 1.45, 0.0, m.r * 1.45); body.add(lb); numLabels.push(lb);
      });
    } else {   // Ingenuity stand-in (1/2 scale): body box, mast, two coaxial two-blade rotors, four legs
      const bus = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.07, 0.1), M.fmu); bus.position.y = -0.02; proc.add(bus);
      const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.2, 8), M.metal); mast.position.y = 0.09; proc.add(mast);
      [0, 1, 2, 3].forEach(i => { const a = Math.PI / 4 + i * Math.PI / 2, leg = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.17, 6), M.carbon);
        leg.position.set(0.06 * Math.cos(a), -0.1, 0.06 * Math.sin(a)); leg.rotation.set(0.45 * Math.sin(a), 0, -0.45 * Math.cos(a)); proc.add(leg); });
      [[0.13, 1], [0.08, -1]].forEach(([y, s]) => {
        const p = new THREE.Group(); p.position.y = y;
        const blade = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.004, 0.05), PM); p.add(blade);
        const disc = new THREE.Mesh(new THREE.CircleGeometry(0.3, 40), new THREE.MeshBasicMaterial({ color: col.acc, transparent: true, opacity: 0.06, side: THREE.DoubleSide, depthWrite: false }));
        disc.rotation.x = -Math.PI / 2; p.add(disc);
        body.add(p); props.push({ g: p, m: null, disc, blade, spin: s });
      });
      const a = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0.2, 0), 0.2, col.acc, 0.05, 0.03); body.add(a); arrows.push(a);
    }
    // front marker (nose): an orange cone on the forward side
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.018, 0.05, 12), M.nose); nose.rotation.z = -Math.PI / 2; nose.position.set(heli ? 0.08 : 0.105, heli ? -0.02 : 0.0, 0); body.add(nose);

    /* swap in the GLB model once loaded (cached); keep the procedural one if anything fails */
    let disposed = false;
    const ready = Promise.all(FILES[model].map(loadGLB)).then(T => {
      if (disposed) return false;
      if (!heli) {
        const [frame, motor, pcw, pccw, arm] = T;
        real.add(skin(frame.clone(true)));
        if (arm) real.add(skin(arm.clone(true)));
        geo.propY = 0.06; geo.arrowY = 0.07;   // PX4 SDF: rotor links at z = 0.06 m above base_link
        motorObjs.length = 0; fcObjs.length = 0;
        props.forEach(p => {
          const mo = skin(motor.clone(true)); real.add(mo); motorObjs.push({ o: mo, m: p.m, y0: 0 });
          p.blade.visible = false;
          p.g.add(skin((p.m.spin > 0 ? pccw : pcw).clone(true)));   // PX4: CCW motors carry prop_ccw
        });
        real.children[0].traverse(o => { if (o.isMesh && /^fmu/.test(o.name)) fcObjs.push({ o, y0: o.position.y }); });   // FMUK66 board + case
        geo.battY = -0.072;   // under the battery rails (rail pads end at z = -0.051 m)
        layout();
        nose.position.set(0.09, 0.03, 0);
      } else {
        const g = T[0].clone(true), w = new THREE.Group(); w.add(g);
        w.scale.setScalar(0.5); w.position.y = -0.5 * 0.19;   // 1/2 scale; mast base near the body origin
        real.add(w);
        props.forEach(p => { p.blade.visible = false; });
        // the two rotor nodes spin about the mast (= the X axis of their parent 'bus' node)
        ['rotors_01', 'rotors_02'].forEach((n, i) => { const o = g.getObjectByName(n); if (o) props[i].node = { o, q0: o.quaternion.clone(), ang: 0 }; });
        nose.visible = false;
      }
      proc.visible = false; ctl.real = true;
      return true;
    }).catch(() => false);

    const tint = () => {
      col = C(); tintMats(); applyHL();
      grid.material.color && grid.material.color.set(col.line);
      arrows.forEach(a => a.setColor(col.acc)); props.forEach(p => p.disc.material.color.set(col.acc));
      ax.forEach((a, i) => a.setColor([col.bad, col.b, col.acc][i])); waxA.forEach((a, i) => a.setColor([col.bad, col.b, col.acc][i]));
      labels.concat(numLabels).forEach(l => l.redraw());
      Object.values(extra).forEach(e => { e.a.setColor(col[e.tok] || col.acc); if (e.lb) e.lb.redraw(); });
    };
    /* extra labelled arrows (ctl.arrow): FRD / NED vector [x, y, z] -> three.js (x, -z, y) */
    const extra = {};
    const toT = v => new THREE.Vector3(+v[0] || 0, -(+v[2] || 0), +v[1] || 0);
    const setArrow = (id, o) => {
      const old = extra[id];
      if (old) { old.par.remove(old.a); if (old.lb) old.par.remove(old.lb); delete extra[id]; }
      if (!o || !o.dir) return;
      const d = toT(o.dir); if (d.lengthSq() < 1e-12) return; d.normalize();
      const org = toT(o.origin || [0, 0, 0]), L = o.length || 0.3, tok = ['acc', 'warn', 'b', 'bad'].includes(o.color) ? o.color : 'acc';
      const par = o.frame === 'world' ? scene : body;
      const a = new THREE.ArrowHelper(d, org, L, col[tok], Math.min(0.05, L * 0.3), Math.min(0.03, L * 0.18)); par.add(a);
      let lb = null;
      if (o.label) { lb = label(String(o.label), () => K.col()[tok], 0.05); lb.position.copy(org.clone().add(d.clone().multiplyScalar(L + 0.05))); par.add(lb); }
      extra[id] = { a, lb, par, tok };
    };
    // body axes FRD: x forward (+X), y right (+Z), z down (-Y)
    const axes = new THREE.Group(); body.add(axes);
    const AXC = [() => K.col().bad, () => K.col().b, () => K.col().acc];
    const ax = [[new THREE.Vector3(1, 0, 0), 'x 前'], [new THREE.Vector3(0, 0, 1), 'y 右'], [new THREE.Vector3(0, -1, 0), 'z 下']].map(([d, t], i) => {
      const a = new THREE.ArrowHelper(d, new THREE.Vector3(0, 0, 0), 0.34, col.bad, 0.04, 0.025); axes.add(a);
      const lb = label(t, AXC[i], 0.05); lb.position.copy(d.clone().multiplyScalar(0.4)); axes.add(lb); labels.push(lb); return a; });
    // world NED axes on the floor: north = +X, east = +Z, down = -Y
    const wax = new THREE.Group(); wax.position.set(-0.55, -0.449, -0.35); scene.add(wax);
    const WXC = [() => K.col().bad, () => K.col().b, () => K.col().acc];
    const waxA = [[[1, 0, 0], '北 N'], [[0, 0, 1], '东 E'], [[0, -1, 0], '下 D']].map(([d, t], i) => {
      const v = new THREE.Vector3(...d), len = i === 2 ? 0.0 : 0.3;
      const a = new THREE.ArrowHelper(v, new THREE.Vector3(0, 0, 0), Math.max(len, 0.001), col.soft, 0.04, 0.025); a.visible = i !== 2; wax.add(a);
      const lb = label(t, WXC[i], 0.045); lb.position.copy(i === 2 ? new THREE.Vector3(0, 0.03, 0) : v.clone().multiplyScalar(0.37)); if (i === 2) lb.visible = false; wax.add(lb); labels.push(lb); return a; });

    tint();
    const mq = window.matchMedia ? window.matchMedia('(prefers-color-scheme: dark)') : null;
    const onTheme = () => tint();
    if (mq && mq.addEventListener) mq.addEventListener('change', onTheme);
    const mo = new MutationObserver(onTheme); mo.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });

    /* state */
    const st = { roll: 0, pitch: 0, yaw: 0, thrust: [0.51, 0.51, 0.51, 0.51], x: 0, y: 0, z: 0 };
    const thr = i => heli ? K.clamp(st.thrust.reduce((s, v) => s + v, 0) / st.thrust.length, 0, 1) : K.clamp(st.thrust[i], 0, 1);
    const apply = () => {
      const r = K.rad;
      body.rotation.set(r(st.roll), -r(st.yaw), r(st.pitch), 'YZX');
      body.position.set(st.x, -st.z, st.y);
      arrows.forEach((a, i) => { const t = thr(i); a.visible = opts.arrows && t > 0.01; a.setLength(0.04 + 0.32 * t, 0.05, 0.03); });
      axes.visible = !!opts.axes; wax.visible = !!opts.world; numLabels.forEach(l => { l.visible = !!opts.numbers; });
      if (opts.hud) hud.innerHTML = opts.hud(st); else hud.innerHTML = '';
    };

    /* camera orbit by drag */
    const V = Object.assign({ az: -0.75, el: 0.42, dist: 1.3 }, opts.view || {});
    let az = V.az, el = V.el, dist = V.dist, drag = null;
    const placeCam = () => { cam.position.set(dist * Math.cos(el) * Math.cos(az), dist * Math.sin(el), dist * Math.cos(el) * Math.sin(az)); cam.lookAt(0, -0.02, 0); };
    const dom = renderer.domElement;
    dom.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY, az, el }; dom.setPointerCapture(e.pointerId); });
    dom.addEventListener('pointermove', e => { if (!drag) return; az = drag.az + (e.clientX - drag.x) * 0.008; el = K.clamp(drag.el + (e.clientY - drag.y) * 0.006, -0.2, 1.35); });
    dom.addEventListener('pointerup', () => { drag = null; });
    dom.addEventListener('pointercancel', () => { drag = null; });

    const resize = () => { const w = box.clientWidth || 640, h = box.clientHeight || 360; renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); };
    const ro = new ResizeObserver(resize); ro.observe(box); resize();
    const reduce = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    const qa = new THREE.Quaternion(), XA = new THREE.Vector3(1, 0, 0);
    let t = 0;
    const loop = K.loop(dt => {
      t += dt;
      if (!box.offsetParent) return;   // hidden page: skip rendering
      if (opts.spin && !drag && !reduce) az += K.rad(opts.spin) * dt;
      props.forEach((p, i) => {
        if (reduce) return;
        const w = p.spin * (8 + 60 * Math.sqrt(thr(i))) * dt;
        if (p.node) { p.node.ang += w; p.node.o.quaternion.copy(qa.setFromAxisAngle(XA, p.node.ang)).multiply(p.node.q0); }
        else p.g.rotation.y += w;
      });
      const bobY = opts.bob && !reduce ? 0.02 * Math.sin(t * 1.6) : 0;
      apply(); body.position.y += bobY;
      placeCam(); renderer.render(scene, cam);
    });
    layout(); placeCam(); apply(); renderer.render(scene, cam);
    ready.then(r => { if (r && !disposed) renderer.render(scene, cam); });
    const ctl = {
      state: st, model, real: false, ready,
      set(p) { Object.assign(st, p); apply(); },
      highlight(part) { hl = part || null; applyHL(); },
      explode(t) { ex = K.clamp(+t || 0, 0, 1); layout(); },
      arrow(id, o) { setArrow(id, o); },
      resize,
      dispose() { disposed = true; loop.stop(); ro.disconnect(); mo.disconnect(); if (mq && mq.removeEventListener) mq.removeEventListener('change', onTheme); renderer.dispose(); }
    };
    return ctl;
  };
  K.drone3d.base = 'assets/';
  K.drone3d.preload = (model) => Promise.all((FILES[model || 'x500'] || []).map(f => loadGLB(f).catch(() => null)));
  /* shared with the film stage (src/stage3d.js): the same cached GLB loader and the per-model file lists */
  K.drone3d.load = loadGLB;
  K.drone3d.FILES = FILES;
})();
