/* Shared 3D stage for the film tours (src/film.js) and the home hero (src/app.js).  three.js r128 (global THREE,
   THREE.GLTFLoader, optional THREE.RoomEnvironment — all loaded by shell.html).

   K.stage3d(host, o) -> stage | null (null = no three.js / no WebGL: use K.stage2d, same interface)
     o = { model: 'x500' | 'x500arm' | 'ingenuity',
           phys: { m: 2.74, twr: 1.95 },        mass (kg) and thrust-to-weight ratio of the vehicle (rotor arrows, 'fs' labels)
           kf: 0.028,                           force scale for EVERY force arrow: metres of arrow per newton
           overlays: { arrows: [], arcs: [], lines: [], labels: [] },   chapter overlays, see FILM_GUIDE.md
           legends: { rot: '每个桨的推力', … },  texts of the built-in overlays in the colour legend
           offset: true }                       shift the vehicle out from under the text column (film layout)
     stage = { draw(dt, st), project(target) -> {x, y, w, h} | null, legend(st) -> [[colourKey, text]], setModel(name),
               canvas, dispose() }

   The state st (author frame, metres / degrees / newtons; every numeric key can be tweened by the film):
     x forward, y right, h height (0 = hover point, ground at -1.25 m; h: 'land' = standing on the ground)
     roll (+ right side down), pitch (+ nose up), yaw (+ nose right, clockwise from above)  — PX4 / aerospace sense
     f1…f4 rotor thrusts (N), spin 0..1 prop spin, rot rotor-arrow opacity, ghost max-thrust ghost arrows,
     h1…h4 rotor highlight rings, arcS spin arcs, arcR reaction-torque arcs, flow downwash particles, lab motor labels,
     lt label text mode 'num' | 'name' | 'spin' | 'fs' (string, not tweened),
     camera: caz (azimuth, rad; π = behind the vehicle), cel (elevation, rad), cdist (m), cty (look-at height offset),
             cfol 0..1 (1 = camera follows the vehicle, 0 = camera stays on the hover point).
   Motors (PX4 quad X): 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW.
   three.js frame: forward +X, up +Y, right +Z; author vector [f, r, u] -> THREE (f, u, r). */
(function () {
  const PI = Math.PI;
  const RMQ = window.matchMedia ? window.matchMedia('(prefers-reduced-motion: reduce)') : { matches: false };
  const RM = () => RMQ.matches;
  const GROUND = -1.25;
  K.STAGE_GROUND = GROUND;
  const T3 = v => new THREE.Vector3(+v[0] || 0, +v[2] || 0, +v[1] || 0);          // author [f, r, u] -> three
  const opOf = (op, s) => op == null ? 1 : typeof op === 'function' ? +op(s) || 0 : typeof op === 'string' ? +s[op] || 0 : +op;
  const valOf = (v, s, d) => v == null ? d : typeof v === 'function' ? v(s) : v;
  K.stageOp = opOf; K.stageVal = valOf;

  /* default texts of the built-in overlays in the colour legend */
  K.STAGE_LEGENDS = { rot: '每个桨的推力', ghost: '半透明 = 开到最大', arcS: ['逆时针转的桨', '顺时针转的桨'], arcR: '对机身的拧（反扭矩）', flow: '被推下去的空气' };

  K.stage3d = function (host, o) {
    o = Object.assign({ model: 'x500', phys: {}, kf: 0.028, overlays: {}, legends: {}, offset: true }, o || {});
    if (typeof THREE === 'undefined') return null;
    const P = Object.assign({ m: 2.74, twr: 1.95 }, o.phys), W = P.m * K.g, F1 = P.twr * W / 4, HOV = W / 4, KF = o.kf;
    const LEG = Object.assign({}, K.STAGE_LEGENDS, o.legends);
    let renderer;
    try { renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }); } catch (e) { return null; }
    if (!renderer || !renderer.getContext()) return null;
    const baseDPR = Math.min(2, window.devicePixelRatio || 1); let dprK = 1;
    renderer.setPixelRatio(baseDPR);
    renderer.outputEncoding = THREE.sRGBEncoding; renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;
    const cv = renderer.domElement; cv.className = 'stg-cv'; host.appendChild(cv);
    const scene = new THREE.Scene();
    const cam = new THREE.PerspectiveCamera(35, 16 / 9, 0.03, 80);
    const lin = hex => new THREE.Color(hex).convertSRGBToLinear();
    const tok = () => K.col();
    const dark = () => (K.isDark ? K.isDark() : true);
    const colTok = k => ({ acc: 'acc', accent: 'acc', b: 'b', warn: 'warn', bad: 'bad', ink: 'ink', ok: 'ok', soft: 'soft' }[k] || 'acc');

    /* studio light for the materials: a PMREM'd RoomEnvironment when the add-on is there (shell.html loads it) */
    let envTex = null;
    try { if (THREE.RoomEnvironment && THREE.PMREMGenerator) { const pm = new THREE.PMREMGenerator(renderer); envTex = pm.fromScene(new THREE.RoomEnvironment(), 0.04).texture; pm.dispose(); scene.environment = envTex; } } catch (e) { envTex = null; }

    /* sky dome: gradient + sun glow (colours in sRGB; the shader writes them unchanged) */
    const skyU = { top: { value: new THREE.Color() }, hor: { value: new THREE.Color() }, sunC: { value: new THREE.Color() }, sun: { value: new THREE.Vector3(-0.6, 0.12, 0.5).normalize() }, gnd: { value: new THREE.Color() } };
    const sky = new THREE.Mesh(new THREE.SphereGeometry(60, 32, 16), new THREE.ShaderMaterial({ uniforms: skyU, side: THREE.BackSide, depthWrite: false, toneMapped: false,
      vertexShader: 'varying vec3 vD; void main(){ vD = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }',
      fragmentShader: `uniform vec3 top, hor, sunC, sun, gnd; varying vec3 vD;
        void main(){ vec3 d = normalize(vD); float h = d.y;
          vec3 c = mix(hor, top, pow(clamp(h,0.0,1.0), 0.55));
          c = mix(c, gnd, smoothstep(0.0, -0.08, h));
          float s = max(dot(d, normalize(sun)), 0.0);
          c += sunC * (0.55 * pow(s, 6.0) + 0.35 * pow(s, 40.0)) * smoothstep(-0.1, 0.05, h);
          gl_FragColor = vec4(c, 1.0); }` }));
    sky.frustumCulled = false; scene.add(sky);

    /* ground: large plane with a 1 m grid texture, fading into the fog; contact-shadow blob under the vehicle */
    const gcv = document.createElement('canvas'); gcv.width = gcv.height = 256; const gctx = gcv.getContext('2d');
    const gtex = new THREE.CanvasTexture(gcv); gtex.wrapS = gtex.wrapT = THREE.RepeatWrapping; gtex.repeat.set(80, 80); gtex.anisotropy = 4; gtex.encoding = THREE.sRGBEncoding;
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.MeshStandardMaterial({ map: gtex, roughness: 0.95, metalness: 0, envMapIntensity: 0.2 }));
    ground.rotation.x = -PI / 2; ground.position.y = GROUND; scene.add(ground);
    const scv = document.createElement('canvas'); scv.width = scv.height = 128; const sctx = scv.getContext('2d');
    const sg = sctx.createRadialGradient(64, 64, 4, 64, 64, 62); sg.addColorStop(0, 'rgba(0,0,0,.55)'); sg.addColorStop(1, 'rgba(0,0,0,0)'); sctx.fillStyle = sg; sctx.fillRect(0, 0, 128, 128);
    const shadow = new THREE.Mesh(new THREE.PlaneGeometry(0.9, 0.9), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(scv), transparent: true, depthWrite: false }));
    shadow.rotation.x = -PI / 2; shadow.position.y = GROUND + 0.002; scene.add(shadow);

    const hemi = new THREE.HemisphereLight(0xffffff, 0x223344, 0.6); scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 1.6); key.position.set(-3, 4, 2.5); scene.add(key);
    const rim = new THREE.DirectionalLight(0xffffff, 0.9); rim.position.set(3, 1.5, -3); scene.add(rim);

    /* materials (as d3.js: carbon / metal / plastic / motor / props / arm; accent parts take theme tokens).
       The converted meshes carry no normals, so flat shading. */
    const std = x => new THREE.MeshStandardMaterial(Object.assign({ roughness: 0.55, metalness: 0.2, side: THREE.DoubleSide, flatShading: true, envMapIntensity: 0.9 }, x));
    const MT = { carbon: std({ roughness: 0.42, metalness: 0.15 }), metal: std({ metalness: 0.65, roughness: 0.32 }), plastic: std({ roughness: 0.7 }), rubber: std({ roughness: 0.9 }),
      fmu: std({ roughness: 0.6 }), fmuCase: std({ roughness: 0.5 }), accent: std({ roughness: 0.5 }), motor: std({ metalness: 0.6, roughness: 0.38 }), bell: std({ metalness: 0.75, roughness: 0.3 }),
      prop: std({ roughness: 0.45, transparent: true, opacity: 0.95 }), batt: std({ roughness: 0.7 }), printed: std({ roughness: 0.6 }), servo: std({ roughness: 0.5 }), gold: std({ metalness: 0.8, roughness: 0.35 }), gps: std({ roughness: 0.5 }), gpsMast: std({ roughness: 0.5 }) };
    /* st.part: which materials make up each part (as K.drone3d.highlight); the lit part glows in the accent colour, the rest turns to a ghost */
    const PARTS = { frame: ['carbon', 'metal', 'plastic', 'rubber', 'accent'], motors: ['motor', 'bell'], props: ['prop'], fc: ['fmu', 'fmuCase'], battery: ['batt'], gps: ['gps', 'gpsMast'], arm: ['printed', 'servo'] };
    const MBASE = {}; Object.keys(MT).forEach(k => { MBASE[k] = { tr: MT[k].transparent, op: MT[k].opacity }; });
    let partCur = '';
    function applyPart() {
      const on = PARTS[partCur] || null, acc = lin(tok().acc);
      Object.keys(MT).forEach(k => {
        const m = MT[k], sel = !!on && on.includes(k), dim = !!on && !sel, tr = dim ? true : MBASE[k].tr;
        m.emissive.copy(sel ? acc : new THREE.Color(0)).multiplyScalar(sel ? 0.45 : 0);
        if (m.transparent !== tr) m.needsUpdate = true;
        m.transparent = tr; m.opacity = dim ? 0.12 : MBASE[k].op; m.depthWrite = !dim;
      });
    }
    const GLB = { carbon: 'carbon', metal: 'metal', plastic: 'plastic', fmu_case: 'fmuCase', fmu: 'fmu', accent: 'accent', rubber: 'rubber', foam: 'rubber',
      motor_base: 'motor', motor_bell_body1: 'motor', motor_bell: 'bell', prop: 'prop', so101_printed: 'printed', so101_servo: 'servo' };
    const skin = x => { x.traverse(m => { if (!m.isMesh) return; const k = Object.keys(GLB).filter(p => m.name.startsWith(p)).sort((a, b) => b.length - a.length)[0]; if (k) m.material = MT[GLB[k]]; }); return x; };

    /* ---- vehicles: the quad X (x500, x500arm) and Ingenuity, each a procedural stand-in replaced by the GLB when loaded ---- */
    const MOT = K.X500.motors, tmp3 = new THREE.Vector3();
    const body = new THREE.Group(); scene.add(body);
    const quad = new THREE.Group(), heli = new THREE.Group(); body.add(quad); body.add(heli);
    const qProc = new THREE.Group(), qReal = new THREE.Group(), armG = new THREE.Group(); quad.add(qProc); quad.add(qReal); quad.add(armG);
    const PROPY = { v: 0.045 };
    qProc.add(new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.05, 0.12), MT.metal));
    const props = [], motObjs = [], fcObjs = [];
    MOT.forEach(m => {
      const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, Math.hypot(m.f, m.r), 10), MT.carbon);
      arm.position.set(m.f / 2, 0, m.r / 2); arm.rotation.z = PI / 2; arm.rotation.y = -Math.atan2(m.r, m.f); qProc.add(arm);
      const mot = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.03, 16), MT.motor); mot.position.set(m.f, 0.02, m.r); qProc.add(mot); motObjs.push({ o: mot, m, y0: 0.02 });
      const g = new THREE.Group(); g.position.set(m.f, PROPY.v, m.r); quad.add(g);
      const blade = new THREE.Mesh(new THREE.BoxGeometry(0.254, 0.003, 0.02), MT.prop); g.add(blade);
      props.push({ g, m, blade, ang: Math.random() * 6 });
    });
    const batt = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.04, 0.06), MT.batt); batt.position.set(0, -0.072, 0); quad.add(batt);
    /* GPS stand-in (the PX4 mesh has none): mast + puck behind the flight controller; shown only in the parts views (st.part / st.explode) */
    const gpsG = new THREE.Group(); gpsG.position.set(-0.07, 0.135, 0); gpsG.visible = false; quad.add(gpsG);
    { const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.08, 8), MT.gpsMast); mast.position.y = -0.04; gpsG.add(mast); gpsG.add(new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.012, 24), MT.gps)); }
    let exK = 0;   // st.explode 0..1: props rise and move out with the motors, flight controller and GPS rise, battery drops
    const hub = (m, dy) => tmp3.set(m.f * (1 + 0.25 * exK), PROPY.v + 0.14 * exK + (dy || 0), m.r * (1 + 0.25 * exK));
    function layoutParts() {
      props.forEach(p => { p.g.position.copy(hub(p.m)); });
      motObjs.forEach(q => { q.o.position.set(q.m.f * (1 + 0.25 * exK), q.y0 + 0.04 * exK, q.m.r * (1 + 0.25 * exK)); });
      fcObjs.forEach(q => { q.o.position.y = q.y0 + 0.1 * exK; });
      batt.position.y = -0.072 - 0.12 * exK; gpsG.position.y = 0.135 + 0.17 * exK;
      placeOverlays();
    }
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.018, 0.05, 12), MT.accent); nose.rotation.z = -PI / 2; nose.position.set(0.105, 0, 0); quad.add(nose);
    /* Ingenuity stand-in (1/2 scale): body box, mast, two coaxial rotors */
    const hProc = new THREE.Group(), hReal = new THREE.Group(); heli.add(hProc); heli.add(hReal);
    const hBus = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.07, 0.1), MT.fmu); hBus.position.y = -0.02; hProc.add(hBus);
    const hRot = [[0.13, 1], [0.08, -1]].map(([y, s]) => { const g = new THREE.Group(); g.position.y = y; g.add(new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.004, 0.05), MT.prop)); hProc.add(g); return { g, s, ang: 0, node: null }; });
    const bottomOf = { x500: -0.22, x500arm: -0.22, ingenuity: -0.2 };
    let model = null, landY = {};
    const loaded = {};
    function load(name) {
      if (loaded[name] || !K.drone3d || !K.drone3d.load || location.protocol === 'file:') return;
      loaded[name] = true;
      const files = K.drone3d.FILES[name] || [];
      Promise.all(files.map(K.drone3d.load)).then(T => {
        if (disposed) return;
        if (name === 'ingenuity') {
          const g = T[0].clone(true), w = new THREE.Group(); w.add(g); w.scale.setScalar(0.5); w.position.y = -0.5 * 0.19; hReal.add(w);
          ['rotors_01', 'rotors_02'].forEach((n, i) => { const x = g.getObjectByName(n); if (x) hRot[i].node = { o: x, q0: x.quaternion.clone() }; });
          hProc.visible = false;
        } else {
          if (!qReal.children.length) {
            const [frame, motor, pcw, pccw] = T;
            qReal.add(skin(frame.clone(true)));
            PROPY.v = 0.06;
            motObjs.length = 0;
            props.forEach(p => { const mo = skin(motor.clone(true)); mo.position.set(p.m.f, 0, p.m.r); qReal.add(mo); motObjs.push({ o: mo, m: p.m, y0: 0 }); p.blade.visible = false; p.g.position.y = PROPY.v; p.g.add(skin((p.m.spin > 0 ? pccw : pcw).clone(true))); });
            qReal.children[0].traverse(x => { if (x.isMesh && /^fmu/.test(x.name)) fcObjs.push({ o: x, y0: x.position.y }); });
            qProc.visible = false; nose.position.set(0.09, 0.03, 0);
            layoutParts();
          }
          if (name === 'x500arm' && T[4] && !armG.children.length) { armG.add(skin(T[4].clone(true))); }
        }
        const bb = new THREE.Box3().setFromObject(name === 'ingenuity' ? heli : quad);
        if (isFinite(bb.min.y)) bottomOf[name] = Math.min(bb.min.y - body.position.y, -0.09);
      }).catch(() => {});
    }
    function setModel(name) {
      name = K.drone3d && K.drone3d.FILES && K.drone3d.FILES[name] ? name : 'x500';
      if (name === model) return; model = name;
      quad.visible = name !== 'ingenuity'; heli.visible = name === 'ingenuity'; armG.visible = name === 'x500arm';
      batt.position.x = name === 'x500arm' ? -0.1 : 0;
      load(name);
    }
    /* body origin height when standing on the ground ('land') */
    const landH = () => GROUND - (bottomOf[model] || -0.22) + 0.003;

    /* ---- arrows: cylinder shaft + cone head, unlit, on one force scale ---- */
    const arrowMat = () => new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 1, depthWrite: false, toneMapped: false, fog: false });
    const UPV = new THREE.Vector3(0, 1, 0);
    function Arrow(r, colKey, par) {
      const g = new THREE.Group(), mat = arrowMat();
      const sh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, 12), mat), hd = new THREE.Mesh(new THREE.ConeGeometry(r * 2.6, 1, 16), mat);
      g.add(sh); g.add(hd); g.renderOrder = 5; (par || scene).add(g);
      return { g, mat, colKey, set(len, dir, op) {
        const H = Math.min(0.07, Math.max(0.025, len * 0.3)), L = Math.max(0.001, len - H);
        sh.scale.set(1, L, 1); sh.position.y = L / 2; hd.scale.set(1, H, 1); hd.position.y = L + H / 2;
        if (dir) g.quaternion.setFromUnitVectors(UPV, dir);
        mat.opacity = Math.min(1, op); g.visible = op > 0.01 && len > 0.005; this.L = len; this.H = H;
      } };
    }
    const rotA = MOT.map(() => Arrow(0.006, 'acc', quad)), ghostA = MOT.map(() => Arrow(0.012, 'acc', quad));
    const heliA = Arrow(0.008, 'acc', heli);

    /* labels: camera-facing sprites of fixed screen size */
    function Label(colKey, par) {
      const c = document.createElement('canvas'), ctx = c.getContext('2d'), tex = new THREE.CanvasTexture(c); tex.encoding = THREE.sRGBEncoding;
      const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false, sizeAttenuation: false, toneMapped: false, fog: false }));
      spr.renderOrder = 20; let kk = '';
      spr.colKey = colKey;
      spr.text = (t, force) => {
        const k2 = t + '|' + tok()[spr.colKey] + dark(); if (k2 === kk && !force) return; kk = k2; spr.cur = t;
        const fs = 34, pad = 10; ctx.font = `700 ${fs}px "Noto Sans SC", "JetBrains Mono", sans-serif`;
        const w = Math.ceil(ctx.measureText(t).width) + 2 * pad, H = fs + 16; c.width = w * 2; c.height = H * 2;
        ctx.setTransform(2, 0, 0, 2, 0, 0); ctx.font = `700 ${fs}px "Noto Sans SC", "JetBrains Mono", sans-serif`; ctx.textBaseline = 'middle';
        ctx.fillStyle = dark() ? 'rgba(6,10,16,.74)' : 'rgba(255,255,255,.86)';
        const rr = 8; ctx.beginPath(); ctx.moveTo(rr, 0); ctx.arcTo(w, 0, w, H, rr); ctx.arcTo(w, H, 0, H, rr); ctx.arcTo(0, H, 0, 0, rr); ctx.arcTo(0, 0, w, 0, rr); ctx.fill();
        ctx.fillStyle = tok()[spr.colKey] || tok().ink; ctx.fillText(t, pad, H / 2 + 1);
        tex.needsUpdate = true; spr.scale.set(spr.hh * w / H, spr.hh, 1);
      };
      spr.hh = 0.03; spr.center.set(0.5, 0.5); (par || scene).add(spr);
      return spr;
    }
    const mLab = MOT.map(() => Label('warn', quad));

    /* rings, spin arcs, reaction arcs */
    const ringMat = () => new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, depthWrite: false, toneMapped: false, fog: false });
    const rings = MOT.map(() => { const r = new THREE.Mesh(new THREE.TorusGeometry(0.14, 0.005, 8, 64), ringMat()); r.rotation.x = -PI / 2; quad.add(r); return r; });
    function Arc(rad, tube, arc, ccw, colKey, par) {
      const g = new THREE.Group(), mat = ringMat();
      g.add(new THREE.Mesh(new THREE.TorusGeometry(rad, tube, 8, 48, arc), mat));
      const hd = new THREE.Mesh(new THREE.ConeGeometry(tube * 3.2, tube * 9, 12), mat);
      hd.position.set(rad * Math.cos(arc), rad * Math.sin(arc), 0); hd.rotation.z = arc; g.add(hd);
      const w = new THREE.Group(); w.add(g); g.rotation.x = -PI / 2; if (!ccw) w.scale.z = -1;   // torus plane -> horizontal; CCW seen from above
      (par || scene).add(w);
      return { w, mat, colKey };
    }
    const arcS = MOT.map(m => Arc(0.105, 0.005, 4.2, m.spin > 0, m.spin > 0 ? 'acc' : 'b', quad));
    const arcR = MOT.map(m => Arc(0.155, 0.006, 3.4, m.spin < 0, 'warn', quad));

    /* downwash particles (body frame: out of the rotor discs along -up) */
    const NP = 46, pPos = new Float32Array(MOT.length * NP * 3), pSeed = [];
    for (let i = 0; i < MOT.length * NP; i++) pSeed.push([Math.random(), Math.random() * 2 * PI, Math.sqrt(Math.random())]);
    const pGeo = new THREE.BufferGeometry(); pGeo.setAttribute('position', new THREE.BufferAttribute(pPos, 3));
    const pMat = new THREE.PointsMaterial({ size: 0.011, transparent: true, opacity: 0, depthWrite: false, toneMapped: false, fog: false });
    const pts = new THREE.Points(pGeo, pMat); pts.frustumCulled = false; quad.add(pts);

    /* ---- chapter overlays (o.overlays): arrows, arcs, dashed / solid lines, labels; all evaluated from the state each frame ---- */
    const OV = o.overlays || {};
    const cArrows = (OV.arrows || []).map(a => { const A = Arrow(a.w || 0.009, colTok(a.color), scene); A.spec = a; A.lab = a.label ? Label(colTok(a.color)) : null; return A; });
    const cArcs = (OV.arcs || []).map(a => { const A = Arc(a.r || 0.36, a.tube || 0.009, a.arc || 4.6, !!a.ccw, colTok(a.color), scene); A.spec = a; return A; });
    const cLines = (OV.lines || []).map(a => {
      const mat = a.dash ? new THREE.LineDashedMaterial({ color: 0xffffff, dashSize: 0.025, gapSize: 0.018, transparent: true, opacity: 0, toneMapped: false, fog: false })
        : new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, toneMapped: false, fog: false });
      const ln = new THREE.Line(new THREE.BufferGeometry().setFromPoints(a.pts.map(T3)), mat); if (a.dash) ln.computeLineDistances();
      (a.frame === 'body' ? body : scene).add(ln); ln.renderOrder = 6; return { ln, mat, colKey: colTok(a.color), spec: a };
    });
    const cLabels = (OV.labels || []).map(a => { const L = Label(colTok(a.color), scene); L.spec = a; return L; });

    function placeOverlays() {
      MOT.forEach((m, i) => {
        rings[i].position.copy(hub(m, 0.005));
        arcS[i].w.position.copy(hub(m, 0.03)); arcR[i].w.position.copy(hub(m, 0.012));
        rotA[i].g.position.copy(hub(m, 0.02)); ghostA[i].g.position.copy(hub(m, 0.02));
        mLab[i].position.set(m.f * 1.7 * (1 + 0.25 * exK), 0.02 + 0.14 * exK, m.r * 1.7 * (1 + 0.25 * exK));
      });
      heliA.g.position.set(0, 0.2, 0);
    }
    layoutParts();

    /* ---- theme ---- */
    let themeKey = '';
    function tint() {
      const c = tok(), d = dark(); themeKey = c.acc + d;
      if (d) { skyU.top.value.set('#03070d'); skyU.hor.value.set('#1a2b3b'); skyU.sunC.value.set('#d9824a'); skyU.gnd.value.set('#0b1219'); skyU.sun.value.set(-0.7, 0.06, 0.55).normalize(); }
      else { skyU.top.value.set('#6f9cc6'); skyU.hor.value.set('#e4ebf0'); skyU.sunC.value.set('#fff1d6'); skyU.gnd.value.set('#c9d2da'); skyU.sun.value.set(-0.5, 0.5, 0.5).normalize(); }
      scene.fog = new THREE.Fog(0, 5, 26); scene.fog.color = lin(d ? '#1a2b3b' : '#e4ebf0');
      gctx.fillStyle = d ? '#0e171f' : '#cdd5dc'; gctx.fillRect(0, 0, 256, 256);
      gctx.strokeStyle = d ? 'rgba(80,130,160,.45)' : 'rgba(90,110,130,.40)'; gctx.lineWidth = 3; gctx.strokeRect(0, 0, 256, 256);
      gctx.strokeStyle = d ? 'rgba(80,130,160,.16)' : 'rgba(90,110,130,.16)'; gctx.lineWidth = 1.5; gctx.beginPath(); gctx.moveTo(128, 0); gctx.lineTo(128, 256); gctx.moveTo(0, 128); gctx.lineTo(256, 128); gctx.stroke();
      gtex.needsUpdate = true;
      const env = envTex ? 0.55 : 1;
      hemi.color.set(d ? 0x9fb8d0 : 0xffffff); hemi.groundColor.set(d ? 0x101820 : 0x8a96a2); hemi.intensity = (d ? 0.9 : 0.75) * env;
      key.color.set(d ? 0xffc49a : 0xfff4e6); key.intensity = d ? 1.7 : 1.9; rim.color.set(d ? lin(c.acc).getHex() : 0xdfeeff); rim.intensity = d ? 2.0 : 0.6;
      MT.carbon.color = lin(d ? '#5d6873' : '#2a2f35'); MT.rubber.color = lin('#1a1c1f'); MT.metal.color = lin(d ? '#9aa1a9' : '#7d848c'); MT.plastic.color = lin('#8a8a8a');
      MT.motor.color = lin(d ? '#7a828c' : '#40444a'); MT.bell.color = lin('#b4b8bd'); MT.prop.color = lin(d ? '#7d8792' : '#30353b'); MT.fmu.color = lin('#e6e6e6');
      MT.fmuCase.color = lin(c.acc); MT.accent.color = lin(c.warn); MT.batt.color = lin(d ? '#4a5058' : '#353a40');
      MT.printed.color = lin('#dadde0'); MT.servo.color = lin(d ? '#33373c' : '#1b1d20');
      const col = k => lin(c[k] || c.acc);
      rotA.concat(ghostA, [heliA], cArrows).forEach(a => { a.mat.color = col(a.colKey); });
      rings.forEach(r => { r.material.color = col('acc'); });
      arcS.concat(arcR, cArcs).forEach(a => { a.mat.color = col(a.colKey); });
      cLines.forEach(l => { l.mat.color = col(l.colKey); });
      pMat.color = col('acc'); pMat.blending = d ? THREE.AdditiveBlending : THREE.NormalBlending; pMat.needsUpdate = true;
      mLab.concat(cLabels, cArrows.map(a => a.lab).filter(Boolean)).forEach(l => l.text(l.cur || ' ', true));
      applyPart();
    }
    tint();
    const mo = new MutationObserver(tint); mo.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
    const mq = window.matchMedia ? window.matchMedia('(prefers-color-scheme: dark)') : null; if (mq && mq.addEventListener) mq.addEventListener('change', tint);

    /* ---- layout: frame the vehicle in the part of the screen the text column leaves free (view offset).  Landscape: the
       vehicle sits at 70 % of the width, or further right when the column reaches past 40 %; portrait: at 30 % of the height,
       or higher when the text panel reaches up, and the camera backs off when the free band gets short.  o.avoid() gives the
       column's box (host px) or null (default framing). ---- */
    let W0 = 0, H0 = 0, distK = 1, offX = null, offY = null, zK = 1;
    const frameTarget = () => {
      const w = W0, h = H0, portrait = w <= 760 || w / h <= 1, r = o.avoid && o.avoid();
      if (portrait) {
        const top = 56, bot = r ? K.clamp(r.y - 8, top + 60, h) : h * 0.6 + 4, free = bot - top;
        return { x: 0, y: h / 2 - Math.min(0.3 * h, top + free / 2), k: K.clamp(0.34 * h / free, 1, 1.7) };
      }
      const L = r ? K.clamp(r.x + r.w + 12, 0, w * 0.8) : 0, free = w - L;
      return { x: -(Math.max(0.7 * w, L + free / 2) - w / 2), y: 0, k: K.clamp(0.62 * h / Math.max(1, free), 1, 1.6) };
    };
    function resize() {
      const w = host.clientWidth || innerWidth, h = host.clientHeight || innerHeight; if (w === W0 && h === H0) return; W0 = w; H0 = h;
      renderer.setSize(w, h, false); cam.aspect = w / h;
      const portrait = w <= 760 || w / h <= 1;
      if (!o.offset) cam.clearViewOffset();
      cam.fov = portrait ? 46 : 35; cam.updateProjectionMatrix(); distK = portrait ? 1.4 : 1; offX = null;
    }
    function frameCam(dt) {
      if (!o.offset) return;
      const t = frameTarget();
      if (offX == null || RM()) { offX = t.x; offY = t.y; zK = t.k; }
      else { const a = 1 - Math.exp(-dt * 5); offX += (t.x - offX) * a; offY += (t.y - offY) * a; zK += (t.k - zK) * a; }
      cam.setViewOffset(W0, H0, offX, offY, W0, H0); cam.updateProjectionMatrix();
    }

    /* ---- labels keep clear of each other, of the text column and of every visible arrow (shaft and head, its own
       included): each visible label takes the first free slot among small screen-space shifts (kept while still free,
       eased in), applied through the sprite's centre ---- */
    const LV = new THREE.Vector3(), AV = new THREE.Vector3(), BV = new THREE.Vector3();
    /* screen boxes along the visible arrows: small squares every ~10 px on the shaft, larger ones on the head */
    function arrowBoxes(out) {
      rotA.concat([heliA], cArrows).forEach(A => {
        if (!A.g.visible || !(A.L > 0) || A.mat.opacity < 0.3) return;
        let p = A.g, vis = true; while (p) { if (!p.visible) { vis = false; break; } p = p.parent; } if (!vis) return;
        A.g.updateMatrixWorld(true);
        A.g.localToWorld(AV.set(0, 0, 0)).project(cam); A.g.localToWorld(BV.set(0, A.L, 0)).project(cam);
        if (AV.z > 1 || BV.z > 1) return;
        const x0 = (AV.x + 1) / 2 * W0, y0 = (1 - AV.y) / 2 * H0, x1 = (BV.x + 1) / 2 * W0, y1 = (1 - BV.y) / 2 * H0;
        const len = Math.hypot(x1 - x0, y1 - y0), n = Math.max(1, Math.ceil(len / 10)), hf = 1 - (A.H || 0) / A.L;
        for (let k = 0; k <= n; k++) { const u = k / n, x = x0 + (x1 - x0) * u, y = y0 + (y1 - y0) * u, hw = u >= hf ? 8 : 4; out.push([x - hw, y - hw, x + hw, y + hw, 3]); }
      });
    }
    const SLOTS = [[0, 0], [0, -1.15], [0, 1.15], [1, 0], [-1, 0], [0, -2.3], [0, 2.3], [1, -1.15], [-1, -1.15], [1, 1.15], [-1, 1.15], [1, 2.3], [-1, 2.3], [1, -2.3], [-1, -2.3]];
    function placeLabels(dt) {
      const P = cam.projectionMatrix.elements, r = o.offset && o.avoid && o.avoid(), boxes = [];
      if (r) boxes.push([r.x - 6, r.y - 6, r.x + r.w + 6, r.y + r.h + 6]);
      arrowBoxes(boxes);
      const ov = (a, b) => Math.max(0, Math.min(a[2], b[2]) - Math.max(a[0], b[0])) * Math.max(0, Math.min(a[3], b[3]) - Math.max(a[1], b[1])) * (b[4] || 1);   // arrow boxes weigh 3x
      const a = RM() ? 1 : 1 - Math.exp(-dt * 10);
      cArrows.map(x => x.lab).filter(Boolean).concat(cLabels, mLab).forEach(l => {
        if (!l.visible || !l.cur || !l.cur.trim()) { l.seen = false; return; }
        l.getWorldPosition(LV).project(cam); if (LV.z > 1) return;
        const x = (LV.x + 1) / 2 * W0, y = (1 - LV.y) / 2 * H0, hp = l.scale.y * P[5] * H0 / 2, wp = l.scale.x * P[0] * W0 / 2;
        if (!(hp > 0 && wp > 0)) return;
        const box = (dx, dy) => [x + dx - wp / 2 - 3, y + dy - hp / 2 - 2, x + dx + wp / 2 + 3, y + dy + hp / 2 + 2];
        const slot = k => k === 'col' && r ? [r.x + r.w + 10 - (x - wp / 2), 0] : SLOTS[k] ? [SLOTS[k][0] * (wp * 0.55 + 6), SLOTS[k][1] * hp] : [0, 0];
        const cost = b => boxes.reduce((s, q) => s + ov(b, q), 0) + (b[0] < 0 ? -b[0] * hp : 0) + (b[2] > W0 ? (b[2] - W0) * hp : 0) + (b[1] < 54 ? (54 - b[1]) * wp : 0);
        const order = [l.slot == null ? 0 : l.slot].concat(r && x - wp / 2 < r.x + r.w + 6 && x + wp / 2 > r.x ? ['col'] : [], SLOTS.map((q, k) => k));
        let best = null, bc = Infinity;
        for (const k of order) { const d = slot(k), c = cost(box(d[0], d[1])); if (c < bc - 1e-6) { bc = c; best = k; } if (c <= 0) break; }
        l.slot = best; const d = slot(best);
        if (!l.seen) { l.dx = d[0]; l.dy = d[1]; l.seen = true; } else { l.dx += (d[0] - l.dx) * a; l.dy += (d[1] - l.dy) * a; }
        l.center.set(0.5 - l.dx / wp, 0.5 + l.dy / hp);
        boxes.push(box(l.dx, l.dy));
      });
    }

    let disposed = false, ema = 16, slowT = 0, fastT = 0;
    const upB = new THREE.Vector3(), look = new THREE.Vector3(), camP = new THREE.Vector3(), tmp = new THREE.Vector3(), tmp2 = new THREE.Vector3();
    const toWorldDir = (v, frame) => { const d = T3(v); if (frame === 'body') d.applyQuaternion(body.quaternion); return d; };
    const com = new THREE.Vector3();
    function originOf(a, s) {
      const at = valOf(a.at, s, 'com');
      if (typeof at === 'string' && /^m[1-4]$/.test(at)) { const m = MOT[+at[1] - 1]; return tmp2.copy(hub(m, 0.02)).applyQuaternion(body.quaternion).add(com).clone(); }
      if (Array.isArray(at)) return toWorldDir(at, a.frame).add(com);
      return com.clone();
    }
    let lastSt = null;
    const stage = {
      canvas: cv, kind: '3d',
      setModel,
      draw(dt, st) {
        lastSt = st;
        resize();
        if (themeKey !== tok().acc + dark()) tint();
        setModel(st.model || o.model);
        const pk = model === 'ingenuity' ? '' : String(st.part || ''); if (pk !== partCur) { partCur = pk; applyPart(); }
        const ek = model === 'ingenuity' ? 0 : K.clamp(+st.explode || 0, 0, 1); if (Math.abs(ek - exK) > 1e-4) { exK = ek; layoutParts(); }
        gpsG.visible = !!(partCur || exK > 0.01);
        const r = K.rad, h = st.h === 'land' ? landH() : st.h;
        body.rotation.set(r(st.roll), -r(st.yaw), r(st.pitch), 'YZX');
        body.position.set(st.x, h, st.y);
        body.updateMatrixWorld(true); com.copy(body.position);
        const f = [st.f1, st.f2, st.f3, st.f4];
        const rm = RM();
        props.forEach((p, i) => { if (!rm) p.ang += p.m.spin * st.spin * (6 + 70 * Math.sqrt(Math.max(0, f[i]) / F1)) * dt; p.g.rotation.y = p.ang; });
        const ft = (f[0] + f[1] + f[2] + f[3]) / 4;
        hRot.forEach(q => { if (!rm) q.ang += q.s * st.spin * (6 + 70 * Math.sqrt(Math.max(0, ft) / F1)) * dt; if (q.node) q.node.o.quaternion.copy(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), q.ang)).multiply(q.node.q0); else q.g.rotation.y = q.ang; });
        rotA.forEach((a, i) => a.set(f[i] * KF, null, st.rot));
        ghostA.forEach(a => a.set(F1 * KF, null, st.ghost * 0.22));
        heliA.set(4 * ft * KF * 0.5, null, st.rot);
        upB.set(0, 1, 0).applyQuaternion(body.quaternion);
        const lt = st.lt || 'num';
        mLab.forEach((l, i) => {
          l.visible = st.lab > 0.5 && model !== 'ingenuity'; if (!l.visible) return; const m = MOT[i];
          const pos = m.f > 0 ? (m.r > 0 ? '右前' : '左前') : (m.r > 0 ? '右后' : '左后');
          const fs = f[i] > HOV + 0.1 ? ' 快' : f[i] < HOV - 0.1 ? ' 慢' : '';
          l.text(lt === 'name' ? `${m.n} ${pos}` : lt === 'spin' ? `${m.n} ${m.spin > 0 ? '逆' : '顺'}` : lt === 'fs' ? `${m.n}${fs}` : String(m.n));
        });
        const pulse = rm ? 1 : 0.75 + 0.25 * Math.sin(performance.now() / 260);
        rings.forEach((g, i) => { const hh = st['h' + (i + 1)] || 0; g.material.opacity = hh * pulse; g.visible = hh > 0.01; });
        arcS.forEach(a => { a.mat.opacity = st.arcS; a.w.visible = st.arcS > 0.01; });
        arcR.forEach(a => { a.mat.opacity = st.arcR; a.w.visible = st.arcR > 0.01; });
        /* chapter overlays */
        cArrows.forEach(A => {
          const a = A.spec, op = opOf(a.op, st), org = originOf(a, st);
          const d = toWorldDir(valOf(a.dir, st, [0, 0, 1]), a.frame);
          const len = a.N != null ? Math.abs(valOf(a.N, st, 0)) * KF : valOf(a.len, st, 0.3);
          const ok = d.lengthSq() > 1e-9; if (ok) d.normalize();
          A.g.position.copy(org); A.set(len, ok ? d : null, ok ? op : 0);
          if (A.lab) {
            A.lab.visible = op > 0.5 && len > 0.02 && ok;
            if (A.lab.visible) { A.lab.text(String(valOf(a.label, st, ''))); A.lab.position.copy(org).add(d.clone().multiplyScalar(len + (a.lpad || 0.08))).add(T3(valOf(a.loff, st, [0, 0, 0]))); }
          }
        });
        cArcs.forEach(A => { const a = A.spec, op = opOf(a.op, st); A.mat.opacity = op; A.w.visible = op > 0.01; A.w.position.copy(originOf(a, st)).add(T3(a.off || [0, 0, 0.2])); });
        cLines.forEach(L => { const op = opOf(L.spec.op, st); L.mat.opacity = op * 0.9; L.ln.visible = op > 0.01; if (L.spec.frame !== 'body') L.ln.position.copy(com); });
        cLabels.forEach(L => { const a = L.spec, op = opOf(a.op, st); L.visible = op > 0.5; if (!L.visible) return; L.text(String(valOf(a.text, st, ''))); L.position.copy(com).add(toWorldDir(valOf(a.at, st, [0, 0, 0]), a.frame)); });
        /* downwash */
        pMat.opacity = (st.flow || 0) * 0.75 * st.spin; pts.visible = pMat.opacity > 0.02 && model !== 'ingenuity';
        if (pts.visible) {
          const tt = performance.now() / 1000;
          for (let i = 0; i < MOT.length; i++) {
            const m = MOT[i], sp = rm ? 0 : 0.55 * Math.sqrt(Math.max(0, f[i]) / HOV);
            for (let j = 0; j < NP; j++) {
              const sd = pSeed[i * NP + j], k = (i * NP + j) * 3, u = (sd[0] + (rm ? 0 : tt * sp)) % 1;
              const rad = 0.125 * sd[2] * (1 - 0.22 * Math.min(1, u * 3)), an = sd[1] + m.spin * u * 5;
              pPos[k] = m.f + rad * Math.cos(an); pPos[k + 1] = PROPY.v - 0.01 - u * 0.55; pPos[k + 2] = m.r + rad * Math.sin(an);
            }
          }
          pGeo.attributes.position.needsUpdate = true;
        }
        const hgt = Math.max(0, h - GROUND - 0.2);
        shadow.position.x = st.x; shadow.position.z = st.y; shadow.material.opacity = K.clamp(1.1 - hgt * 0.45, 0.15, 0.95); shadow.scale.setScalar(0.8 + hgt * 0.25);
        /* camera: orbit around the (followed) vehicle */
        const fol = st.cfol == null ? 1 : st.cfol;
        look.set(st.x * fol, h * fol + st.cty, st.y * fol);
        frameCam(dt);
        camP.set(Math.cos(st.cel) * Math.cos(st.caz), Math.sin(st.cel), Math.cos(st.cel) * Math.sin(st.caz)).multiplyScalar(st.cdist * distK * zK).add(look);
        if (camP.y < GROUND + 0.05) camP.y = GROUND + 0.05;
        cam.position.copy(camP); cam.lookAt(look); cam.updateMatrixWorld(true);
        sky.position.copy(cam.position);
        placeLabels(dt);
        renderer.render(scene, cam);
        /* adaptive resolution: drop the pixel ratio while frames are slow, recover when fast */
        ema = ema * 0.94 + dt * 1000 * 0.06;
        if (ema > 24) { slowT += dt; fastT = 0; if (slowT > 1.2 && dprK > 0.58) { dprK = Math.max(0.58, dprK - 0.14); renderer.setPixelRatio(baseDPR * dprK); W0 = 0; slowT = 0; } }
        else if (ema < 17) { fastT += dt; slowT = 0; if (fastT > 5 && dprK < 1) { dprK = Math.min(1, dprK + 0.14); renderer.setPixelRatio(baseDPR * dprK); W0 = 0; fastT = 0; } }
      },
      /* screen rectangle (CSS px, relative to host) of a target: 'm1'..'m4' (rotor), 'body', 'com', 'arrow:<id>' (tip),
         {at: [f, r, u] (offset from the vehicle centre, world), r: radius m} */
      project(t) {
        if (!lastSt || !W0) return null;
        let c = null, rad = 0.12;
        if (t === 'body') { c = com.clone(); rad = model === 'ingenuity' ? 0.3 : 0.34; }
        else if (t === 'com') { c = com.clone(); rad = 0.06; }
        else if (typeof t === 'string' && /^m[1-4]$/.test(t)) { const m = MOT[+t[1] - 1]; c = tmp.copy(hub(m)).applyQuaternion(body.quaternion).add(com).clone(); rad = 0.14; }
        else if (typeof t === 'string' && t.startsWith('arrow:')) {
          const A = cArrows.find(x => x.spec.id === t.slice(6)); if (!A || !A.g.visible) return null;
          const a = A.spec, org = originOf(a, lastSt), len = a.N != null ? Math.abs(valOf(a.N, lastSt, 0)) * KF : valOf(a.len, lastSt, 0.3);
          const d = T3(valOf(a.dir, lastSt, [0, 0, 1])); if (a.frame === 'body') d.applyQuaternion(body.quaternion); d.normalize();
          c = org.clone().add(d.clone().multiplyScalar(len * 0.5)); rad = Math.max(0.06, len * 0.55);
        } else if (t && t.at) { c = com.clone().add(T3(t.at)); rad = t.r || 0.12; }
        if (!c) return null;
        const p = c.clone().project(cam);
        const right = new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld, 0).multiplyScalar(rad);
        const q = c.clone().add(right).project(cam);
        const x = (p.x + 1) / 2 * W0, y = (1 - p.y) / 2 * H0, rr = Math.abs((q.x - p.x) / 2 * W0);
        if (p.z > 1) return null;
        return { x: x - rr, y: y - rr, w: 2 * rr, h: 2 * rr };
      },
      legend(st) {
        const L = [];
        if (st.rot > 0.5 && LEG.rot) L.push(['acc', LEG.rot]);
        if (st.ghost > 0.5 && LEG.ghost) L.push(['acc', LEG.ghost]);
        (o.overlays.arrows || []).concat(o.overlays.arcs || [], o.overlays.lines || []).forEach(a => { if (a.legend && opOf(a.op, st) > 0.5) L.push([colTok(a.color), a.legend]); });
        if (st.arcS > 0.5 && LEG.arcS) L.push(['acc', LEG.arcS[0]], ['b', LEG.arcS[1]]);
        if (st.arcR > 0.5 && LEG.arcR) L.push(['warn', LEG.arcR]);
        if (st.flow > 0.6 && LEG.flow && model !== 'ingenuity') L.push(['acc', LEG.flow]);
        return L;
      },
      landH,
      dispose() { disposed = true; mo.disconnect(); if (mq && mq.removeEventListener) mq.removeEventListener('change', tint); if (envTex) envTex.dispose(); renderer.dispose(); try { renderer.forceContextLoss(); } catch (e) { /* ignore */ } cv.remove(); }
    };
    setModel(o.model);
    return stage;
  };
})();
