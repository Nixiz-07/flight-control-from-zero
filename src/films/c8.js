/* 第 8 章 · 级联控制：一环套一环 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c8film.md).
   Content source: src/c8.js (readability-reviewed text, fact-checked numbers, demos, quiz, K.more), storyboards/c8.md, tests_basics/c8/numbers.js.

   Numbers (course demo aircraft = K.Quad: m 2.74 kg, Tmax 52.4 N, I 0.03 kg·m², L 0.25 m, motor lag 30 ms; cascade gains position 1.2, velocity 3,
   attitude 8, rate 25, all 1/s; recomputed in node, see storyboards/c8film.md):
   walkthrough (target 2 m ahead, v 0.5 m/s, tilted 5° forward): v_sp 2.4 m/s, a_sp 5.7 m/s², tilt 30.2°, T 31.1 N, w_sp 3.51 rad/s, torque 2.63 N·m,
   rear / front side 20.8 / 10.3 N; braking snapshot (0.4 m to go, 1.5 m/s, tilted 20°): v_sp 0.48, a_sp -3.06 m/s², tilt -17.3°, front / rear 21.9 / 6.3 N;
   one PD flips after 5.4 / 4.0 / 2.6 s; Kp = 1.2 x 3 = 3.6, Kd = 3; ladders 1.2 -> 3 -> 8 -> 25 (x2.5, 2.7, 3.1) and PX4 0.95 -> 1.8 -> 4 (x1.9, 2.2);
   PX4 defaults on the same example: 1.9 m/s, 2.52 m/s², 14.4°, 0.656 rad/s, 0.098. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up, rad = K.rad, deg = K.deg;
  const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, I = 0.03, L = 0.25;
  const KP = 1.2, KV = 3, KA = 8, KR = 25;                      /* position, velocity, attitude (K.att), rate (K.att), 1/s */
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const TX = s => K.tex(s, { display: true });
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const wide = (svg, px) => svg.replace('<svg ', `<svg style="width:min(${px}px,calc(100vw - 48px))" `);
  const mono = t => `<span class="mono" style="overflow-wrap:anywhere">${t}</span>`;
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:6px"><figcaption>${credit}</figcaption></figure>`;

  /* ---------- walkthrough numbers: target 2 m ahead, x = 0, v = 0.5 m/s, already tilted 5 deg forward, rate 0 ---------- */
  const VSP = KP * 2, VERR = VSP - 0.5, ASP = KV * VERR, TH = Math.atan2(ASP, G), TT = W / Math.cos(TH);
  const AERR = TH - rad(5), WSP = KA * AERR, ALPHA = KR * WSP, TQ = I * ALPHA, DF = TQ / (2 * L), REAR = TT / 2 + DF, FRONT = TT / 2 - DF;
  /* braking snapshot: 0.4 m to go, 1.5 m/s, still tilted +20 deg */
  const VSP2 = KP * 0.4, ASP2 = KV * (VSP2 - 1.5), TH2 = Math.atan2(ASP2, G), TT2 = W / Math.cos(TH2);
  const WSP2 = K.clamp(KA * (TH2 - rad(20)), -7, 7), TQ2 = I * KR * WSP2, DF2 = TQ2 / (2 * L), REAR2 = TT2 / 2 + DF2, FRONT2 = TT2 / 2 - DF2;
  /* the same example with PX4 v1.18 defaults (I and D terms are zero at this instant) */
  const PV = 0.95 * 2, PA = 1.8 * (PV - 0.5), PTH = Math.atan2(PA, G), PW = 4 * 2 * Math.sin((PTH - rad(5)) / 2), PTQ = 0.15 * PW;
  const F1 = TMAX / 4;
  const SIDE = N => K.clamp(N / 2, 0, F1);                       /* one side of the side-view model = two rotors */

  /* ---------- shared simulation: the course cascade on K.Quad (same as the demo) ---------- */
  function cascStep(q, h, xt, so, si, zt) {
    const vdx = K.clamp(KP * so * (xt - q.x), -3, 3), vdz = K.clamp(1.5 * ((zt == null ? 2 : zt) - q.z), -2, 2);
    const ax = KV * so * (vdx - q.vx), az = 3 * (vdz - q.vz);
    const thd = K.clamp(Math.atan2(ax, G), -rad(35), rad(35));
    q.step(h, q.m * (G + az) / Math.max(0.5, Math.cos(q.th)), K.att(q, thd, si));
    return { vdx, ax, thd };
  }
  /* one PD from position error straight to torque */
  function runSingle(kp, kd) {
    const q = new K.Quad({ x: 0, z: 2 }), pts = [[0, 0]]; let flip = null;
    for (let n = 1; n <= 3000; n++) {
      q.step(0.002, q.m * G / Math.max(0.5, Math.cos(q.th)), q.I * (kp * (2 - q.x) - kd * q.vx));
      if (Math.abs(q.th) > rad(90)) { flip = [n * 0.002, q.x]; pts.push([n * 0.002, q.x]); break; }
      if (n % 20 === 0) pts.push([n * 0.002, q.x]);
    }
    return { pts, flip };
  }
  function runCasc(t1) { const q = new K.Quad({ x: 0, z: 2 }), pts = [[0, 0]];
    for (let n = 1; n <= t1 / 0.002; n++) { cascStep(q, 0.002, 2, 1, 1); if (n % 20 === 0) pts.push([n * 0.002, q.x]); } return pts; }
  const GS = [[0.05, 0.1, 'A 温和', 'bad'], [0.1, 1, 'B 刹车大', 'ink'], [0.3, 1, 'C 激进', 'b']];
  const singles = GS.map(([a, b]) => runSingle(a, b)), cascPts = runCasc(6);
  function runFS(si) { const q = new K.Quad({ x: -2, z: 2 }), out = []; for (let n = 0; n < 3000; n++) { const r = cascStep(q, 0.002, 2, 1, si); if (n % 20 === 0) out.push([n * 0.002, deg(r.thd), deg(q.th)]); } return out; }

  /* ---------- figures (K.S, all <= 540 units wide so text stays readable on a 400 px phone) ---------- */
  /* the integrator chain from torque to position, with one PD wrapped round both ends (2 rows) */
  const CQ = [['力矩 τ', 'N·m'], ['角速度 ω', 'rad/s'], ['倾角 θ', 'rad'], ['加速度 a', 'm/s²'], ['速度 v', 'm/s'], ['位置 x', 'm']];
  const CXs = [20, 205, 390], CYs = [24, 124];
  const figChain = wide(S.svg(540, 246,
    CQ.map((c, i) => g('q' + i, S.box(CXs[i % 3], CYs[i < 3 ? 0 : 1], 130, 50, c[0], c[1], i === 0 || i === 5 ? 'hl' : ''))).join('') +
    g('o0', S.arrow(152, 49, 203, 49, { c: 'warn', label: '积分' })) + g('o1', S.arrow(337, 49, 388, 49, { c: 'warn', label: '积分' })) +
    g('o2', S.path([[455, 76], [455, 102], [85, 102], [85, 122]], { c: 'soft', label: '× g（小角度）', lx: 270, ly: 96 })) +
    g('o3', S.arrow(152, 149, 203, 149, { c: 'warn', label: '积分' })) + g('o4', S.arrow(337, 149, 388, 149, { c: 'warn', label: '积分' })) +
    g('pd', S.path([[455, 176], [455, 212], [8, 212], [8, 49], [18, 49]], { c: 'bad', dash: 1 }) + S.text(240, 234, '一个 PD：只看位置 x 和速度 v，直接算力矩 τ', 'sv-s bad')),
    '从力矩到位置要积分四次'), 520);

  /* one PD with three gain sets; the cascade curve is added by a click beat (class .cas) */
  const figSingle = (() => {
    const Wd = 540, Hd = 280, x = [0, 6], y = [-4, 8], pl = 44, pr = Wd - 8, pt = 26, pb = Hd - 26;
    const sx = v => pl + (v - x[0]) / (x[1] - x[0]) * (pr - pl), sy = v => pb - (K.clamp(v, y[0], y[1]) - y[0]) / (y[1] - y[0]) * (pb - pt);
    let b = S.plot(0, 0, Wd, Hd, { title: '前后位置 x（m）', x, y, xu: 's', yt: [-4, 0, 2, 4, 8], hl: [{ v: 2, c: 'warn', label: '目标 2 m' }],
      series: singles.map((s, k) => ({ pts: s.pts, c: GS[k][3], label: GS[k][2] })) });
    singles.forEach((s, k) => { if (!s.flip) return; const cx = sx(s.flip[0]), cy = sy(s.flip[1]);
      b += `<circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(1)}" r="6" class="sv-fill-${GS[k][3]}"/>` + S.text(cx + (k === 0 ? -9 : 9), cy + (k === 0 ? 4 : 18), s.flip[0].toFixed(1) + ' s 翻', 'sv-s ' + GS[k][3], k === 0 ? 'end' : 'start'); });
    b += `<g class="cas" style="opacity:0;transition:opacity .6s"><polyline points="${cascPts.map(p => sx(p[0]).toFixed(1) + ',' + sy(p[1]).toFixed(1)).join(' ')}" class="sv-l-acc" style="stroke-width:3"/>` +
      S.text(sx(6) - 6, sy(2) + 18, '级联：平稳到达', 'sv-s acc', 'end') + '</g>';
    return wide(S.svg(Wd, Hd, b, '一个 PD 直接输出力矩：越摆越大；级联：平稳到达'), 520);
  })();

  /* the cascade, vertical: every arrow with its quantity and unit; dashed feedback from the estimator on the right */
  const BXc = 70, BWc = 190, BHc = 44, BYc = i => 36 + i * 66, MXc = BXc + BWc / 2;
  const BN = [['位置环', 'P 控制器'], ['速度环', 'PID 控制器'], ['换算', '加速度 → 倾角 + 推力'], ['姿态环', 'P 控制器'], ['角速度环', 'PID 控制器'], ['混控 → 4 个电机', '第 3 章']];
  const QL = ['想要的速度 v_sp（m/s）', '想要的加速度 a_sp（m/s²）', '想要的倾角（rad）', '想要的角速度 ω_sp（rad/s）', '想要的力矩 τ（N·m）'];
  const FBn = [[0, '测到 x'], [1, '测到 v'], [3, '测到 姿态'], [4, '测到 ω']];
  const figCasc = wide(S.svg(540, 430,
    BN.map((n, i) => g('n' + i, S.box(BXc, BYc(i), BWc, BHc, n[0], n[1], i === 5 ? 'px' : 'hl'))).join('') +
    g('aIn', `<line x1="${MXc}" y1="12" x2="${MXc}" y2="${BYc(0) - 2}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text(MXc + 10, 28, '目标位置 x_sp（m）', 'sv-s warn', 'start')) +
    QL.map((q, i) => g('a' + i, `<line x1="${MXc}" y1="${BYc(i) + BHc}" x2="${MXc}" y2="${BYc(i + 1) - 2}" class="sv-l-acc" marker-end="url(#AH-acc)"/>` + S.text(MXc + 10, BYc(i) + BHc + 17, q, 'sv-s', 'start'))).join('') +
    g('aT', S.path([[BXc, BYc(2) + 22], [34, BYc(2) + 22], [34, BYc(5) + 22], [BXc - 2, BYc(5) + 22]], { c: 'b' }) +
      `<text transform="rotate(-90 22 ${(BYc(2) + BYc(5)) / 2 + 22})" x="22" y="${(BYc(2) + BYc(5)) / 2 + 22}" text-anchor="middle" class="sv-s">总推力 T（N）直接给混控</text>`) +
    g('nE', S.box(400, 36, 130, BYc(5) + BHc - 36, '状态估计', '第 5 章', 'px')) +
    g('fb', FBn.map(([r, t], k) => g('fb' + k, `<line x1="398" y1="${BYc(r) + 22}" x2="${BXc + BWc + 2}" y2="${BYc(r) + 22}" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(330, BYc(r) + 16, t, 'sv-s', 'middle'))).join('')),
    '级联：每一环的输出是里面一环的目标；每一环都拿自己的测量值来比'), 520);

  /* acceleration -> tilt triangle (the demo widget) */
  const OX = 170, OY = 205, SC = 13;
  function figTri(a) {
    const th = Math.atan2(a, G), T = M * Math.hypot(a, G), over = Math.abs(th) > rad(45);
    const ax = OX + a * SC, gy = OY - G * SC, c = over ? 'bad' : 'acc';
    const lim = sgn => `<line x1="${OX}" y1="${OY}" x2="${OX + sgn * 140}" y2="${OY - 140}" class="sv-l-bad" stroke-dasharray="3 4" style="stroke-width:1"/>`;
    return wide(S.svg(540, 240,
      lim(1) + lim(-1) + S.text(OX + 146, OY - 146, '45°', 'sv-s bad', 'start') + S.text(OX - 146, OY - 146, '45°', 'sv-s bad', 'end') +
      `<line x1="${OX}" y1="${OY}" x2="${OX}" y2="${gy}" class="sv-l-b" marker-end="url(#AH-b)"/>` + S.text(OX + (a >= 0 ? -8 : 8), OY - 66, 'g = 9.81', 'sv-nb', a >= 0 ? 'end' : 'start') +
      (Math.abs(a) > 0.05 ? `<line x1="${OX}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${OY}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text((OX + ax) / 2, OY + 20, 'a = ' + f1(a), 'sv-nw') : '') +
      `<line x1="${OX}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-${c}" style="stroke-width:3.5" marker-end="url(#AH-${c})"/>` +
      `<line x1="${ax.toFixed(1)}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-grid"/>` +
      S.quad(OX, OY + 14, deg(th), 36, {}) +
      S.text(350, 56, '倾角 θ = ' + f1(deg(th)) + '°', 'sv-big', 'start') + S.text(350, 88, '推力 T = ' + f1(T) + ' N', 'sv-n', 'start') +
      S.text(350, 110, '= 最大推力的 ' + (T / TMAX * 100).toFixed(0) + '%', 'sv-s', 'start') +
      S.text(350, 142, over ? '超过 45°：PX4 会限到 45°' : '推力方向 = 机身朝上的方向', over ? 'sv-s bad' : 'sv-s', 'start') + S.text(350, 162, '（参数 MPC_TILTMAX_AIR）', 'sv-s', 'start'),
      '想要的加速度换算成倾角和总推力'), 520);
  }
  const texTri = TX('\\tan\\theta = \\frac{\\cwarn{a}}{\\cb{g}},\\qquad \\cacc{T} = m\\sqrt{\\cwarn{a}^2 + \\cb{g}^2}');

  /* two P loops = one PD (540 wide) */
  const figPD = wide(S.svg(540, 150,
    g('pdb', S.box(6, 30, 120, 70, '第 7 章的 PD', 'Kp 3.6 · Kd 3', 'b') + S.text(146, 72, '=', 'sv-big')) +
    g('pos', S.box(172, 30, 104, 70, '位置环', '× 1.2', 'hl') + S.arrow(276, 65, 330, 65, { c: 'acc' }) + S.text(303, 124, '想要的速度', 'sv-s')) +
    g('vel', S.box(332, 30, 104, 70, '速度环', '× 3', 'hl') + S.arrow(436, 65, 534, 65, { c: 'acc' }) + S.text(484, 124, '想要的加速度', 'sv-s')),
    '位置环和速度环都只有 P 时，合起来就是 PD'), 520);

  /* bandwidth ladder (log axis, 1/s) */
  const LX = v => 40 + (Math.log10(v) - Math.log10(0.5)) / (Math.log10(60) - Math.log10(0.5)) * 470;
  const rung = (y, vals, names, c) => vals.map((v, i) => `<circle cx="${LX(v).toFixed(1)}" cy="${y}" r="9" class="sv-fill-${c}"/>` + S.text(LX(v), y - 17, names[i], 'sv-s') + S.text(LX(v), y + 26, String(v), c === 'acc' ? 'sv-n' : 'sv-nw')).join('') +
    vals.slice(1).map((v, i) => S.text((LX(v) + LX(vals[i])) / 2, y + 4, '×' + (v / vals[i]).toFixed(1), 'sv-s ' + c)).join('');
  const figLadder = wide(S.svg(540, 250,
    `<line x1="40" y1="210" x2="510" y2="210" class="sv-l-ink"/>` + [0.5, 1, 2, 5, 10, 20, 50].map(v => `<line x1="${LX(v)}" y1="205" x2="${LX(v)}" y2="215" class="sv-l-ink"/>` + S.text(LX(v), 230, v, 'sv-s')).join('') +
    S.text(510, 247, '增益（1/s），对数刻度，越往右越快', 'sv-s', 'end') +
    g('rc', S.text(8, 52, '本课模型', 'sv-t', 'start') + `<line x1="${LX(1.2)}" y1="80" x2="${LX(25)}" y2="80" class="sv-l-grid"/>` + rung(80, [1.2, 3, 8, 25], ['位置', '速度', '姿态', '角速度'], 'acc')) +
    g('rp', S.text(8, 132, 'PX4 出厂', 'sv-t', 'start') + `<line x1="${LX(0.95)}" y1="160" x2="${LX(4)}" y2="160" class="sv-l-grid"/>` + rung(160, [0.95, 1.8, 4], ['位置', '速度', '姿态'], 'warn') +
      S.text(LX(4) + 22, 164, '角速度环不能直接比', 'sv-s', 'start')),
    '每一环的增益：从外到里一级比一级大'), 520);

  /* offline: fast vs slow inner loop, two stacked panels */
  const panelFS = (y0, data, title) => S.plot(0, y0, 540, 190, { title: title + '：倾角（°）', x: [0, 6], y: [-40, 40], xu: 's', yt: [-30, 0, 30],
    series: [{ pts: data.map(p => [p[0], p[1]]), c: 'warn', dash: 1, label: '想要' }, { pts: data.map(p => [p[0], p[2]]), c: 'acc', label: '实际' }] });
  const figFS = wide(S.svg(540, 392, panelFS(0, runFS(1), '内环 × 1（比速度环快 2.7 倍）') + panelFS(198, runFS(0.2), '内环 × 0.2（比速度环慢，只有 0.53 倍）'), '内环快时倾角紧跟；内环慢时追不上，来回摆'), 520);

  /* ---------- PX4 diagrams, one per click ---------- */
  const PXI = [['px4_mc_control_arch.jpg', 'PX4 多旋翼级联控制总览'], ['px4_mc_position_diagram.png', 'PX4 位置环：P 控制器 + 限幅'],
    ['px4_mc_velocity_diagram.png', 'PX4 速度环：PID，D 作用在测量值上'], ['px4_mc_angle_diagram.jpg', 'PX4 姿态环：四元数误差 × P'], ['px4_mc_angular_rate_diagram.jpg', 'PX4 角速度环：PID + 前馈']];
  const swapImg = k => c => { const im = c.root.querySelector('.flm-plate img'); if (im) { im.src = IMG + PXI[k][0]; im.alt = PXI[k][1]; } };
  const texLaws = TX('\\cacc{v_{sp}} = K_{p}\\,(\\cwarn{x_{sp}} - x)') +
    TX('\\cacc{a_{sp}} = K_{vp}\\,(\\cwarn{v_{sp}} - v) + K_{vi}\\!\\int(\\cwarn{v_{sp}} - v)\\,dt - K_{vd}\\,\\dot v') +
    TX('\\cacc{\\omega_{sp}} = 2P\\,\\mathrm{sgn}(q_{e,0})\\,\\mathbf q_{e,1:3},\\qquad \\mathbf q_e = \\mathbf q^{-1}\\otimes\\cwarn{\\mathbf q_{sp}}') +
    TX('\\cacc{\\tau} = K\\big[P(\\cwarn{\\omega_{sp}} - \\omega) + I\\!\\int(\\cwarn{\\omega_{sp}} - \\omega)\\,dt - D\\,\\dot\\omega\\big] + FF\\,\\cwarn{\\omega_{sp}}');

  /* ---------- helpers: travelling dot (one message hops along arrows) and a fade-in for plate parts ---------- */
  function fly(root, sels, inst) {
    const svg = root.querySelector('.flm-plate svg'); if (!svg) return;
    svg.querySelectorAll('.dotm').forEach(e => e.remove());
    const paths = [].concat(sels).map(q => { const e = svg.querySelector(q); return e && (e.getTotalLength ? e : e.querySelector('line,polyline,path')); }).filter(Boolean); if (!paths.length) return;
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'g'); dot.setAttribute('class', 'dotm');
    dot.innerHTML = '<circle r="11" class="sv-fill-warn" opacity=".25"/><circle r="6" class="sv-fill-warn"/>';
    svg.appendChild(dot);
    const lens = paths.map(p => p.getTotalLength()), tot = lens.reduce((a, b) => a + b, 0);
    const place = Ld => { let k = 0; while (k < paths.length - 1 && Ld > lens[k]) { Ld -= lens[k]; k++; } const p = paths[k].getPointAtLength(Math.min(Ld, lens[k])); dot.setAttribute('transform', `translate(${p.x} ${p.y})`); };
    if (inst || /[?&]rm\b/.test(location.search) || (window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches)) { place(tot); return; }
    const dur = Math.min(2.6, 0.5 + tot / 360) * 1000, t0 = performance.now();
    place(0);
    const step = now => { if (!svg.isConnected) return; const u = Math.min(1, (now - t0) / dur), e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2; place(tot * e); if (u < 1) requestAnimationFrame(step); };
    requestAnimationFrame(step);
  }
  const fadeIn = sel => c => { const e = c.root.querySelector('.flm-plate ' + sel); if (e) e.style.opacity = 1; };

  /* ---------- stage helpers ---------- */
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => s.tot * Math.hypot(up(s)[0], up(s)[1]);

  /* ---------------- demos ---------------- */
  /* slider-driven triangle: wanted horizontal acceleration -> tilt + thrust (plate) */
  function triDemo(box, api) {
    const d = K.demo(box, '动手', '想要的加速度 → 倾角和推力', '');
    const fig = K.box(d, 'tri-fig'); fig.innerHTML = K.fig(figTri(ASP), '');
    const ctl = K.box(d, 'controls');
    K.slider(ctl, { id: 'c8-acc', label: '想要的水平加速度 a（向前为正）', min: -12, max: 12, step: 0.1, value: +ASP.toFixed(1), fmt: v => v.toFixed(1) + ' m/s²',
      on: v => { fig.innerHTML = K.fig(figTri(v), ''); if (Math.abs(Math.atan2(v, G)) > rad(45)) api.done('看到了：超过 45° 线变红。PX4 把倾角限制在 45°，所以水平加速度最大 9.81 m/s²。'); } });
    K.box(d, 'legend', '箭头：蓝 = 重力那份（竖直，g = 9.81 m/s²），橙 = 想要的水平加速度 a，粗线 = 推力方向（也是机身朝上的方向，由这两份合成）。红色虚线 = 45° 倾角。');
    K.box(d, 'assume', '<b>简化：</b>只看前后方向，高度不变，推力按 T = m√(a² + g²) 换算，m = 2.74 kg。真机还会受空气阻力、电机延迟影响。');
  }

  /* the course cascade flying on the shared stage; the inner / outer speed are sliders (stage) */
  function slowDemo(box, api) {
    const d = K.demo(box, '动手', '调内环和外环的快慢', '');
    const tl = K.telemetry(d, [
      { key: 'ratio', label: '内环 ÷ 外环', unit: '倍', fmt: v => v.toFixed(1), warn: v => v >= 2.5 ? 'ok' : v >= 1 ? 'warn' : 'bad' },
      { key: 'err', label: '位置误差', unit: 'm', fmt: v => v.toFixed(2) },
      { key: 'thd', label: '想要的倾角', unit: '°', fmt: v => v.toFixed(0) },
      { key: 'th', label: '实际倾角', unit: '°', fmt: v => v.toFixed(0), warn: v => Math.abs(v) > 34 ? 'warn' : '' }]);
    const cB = K.canvas(d, 0.2, 120); if (K.glow) K.glow(cB.cv);
    const ctl = K.box(d, 'controls');
    const sI = K.slider(ctl, { id: 'c8-si', label: '内环（姿态 + 角速度）快慢', min: 0.15, max: 2, step: 0.05, value: 1, fmt: v => '× ' + v.toFixed(2) });
    const sO = K.slider(ctl, { id: 'c8-so', label: '外环（位置 + 速度）快慢', min: 0.3, max: 3, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1) });
    const q = new K.Quad({ x: -2, z: 2 }), hb = K.buf(10);
    let tx = 2, t = 0, at = 0, last = { thd: 0 }, bad = 0;
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '重来', () => { q.reset(-2, 2); tx = 2; t = 0; at = 0; bad = 0; hb.clear(); }, 'primary');
    K.btn(br, '恢复默认', () => { sO.set(1); sI.set(1); });
    K.btn(br, '内环 × 0.2', () => { sI.set(0.2); });
    K.box(d, 'legend', '右边三维图里的飞机由这套级联实时驱动，目标位置每 5 秒左右在 +2 m 和 −2 m 之间切换（读数栏“位置误差”是离目标还差几米）。读数栏“内环 ÷ 外环”= 姿态环增益 ÷ 速度环增益：绿色 ≥ 2.5，黄色 1～2.5，红色 &lt; 1。下面的曲线：橙色虚线 = 速度环想要的倾角，青色 = 实际倾角（横轴秒，纵轴度）。');
    K.box(d, 'assume', '<b>简化：</b>侧视二维模型（第 4 章：2.74 kg，转动惯量 0.03 kg·m²，电机延迟 30 ms）；四环都只用 P（位置 1.2、速度 3、姿态 8、角速度 25，单位 1/s），没有积分和前馈；“快慢”把对应环的增益整体乘一个系数；“倍数”只是带宽之比的粗略量；想要的速度限 ±3 m/s，倾角限 ±35°；控制器读真实状态，没有噪声和计算延迟；不计空气阻力。离线核对（外环 × 1）：内环 × 1 / 0.6 / 0.4 / 0.3 / 0.2 时，越过目标 0.02 / 0.00 / 0.13 / 0.70 / 3.16 m。');
    api.loop(dt => {
      K.sub(dt, 0.002, h => {
        t += h; at += h; if (at > 5) { at = 0; tx = -tx; }
        last = cascStep(q, h, tx, sO.v, sI.v, 2);
        if (Math.abs(q.th) > rad(120) || Math.abs(q.x) > 12) { q.reset(-2, 2); bad = 0; }
      });
      hb.push(t, deg(last.thd), deg(q.th));
      const Tr = q.T / 2 + q.M / (2 * L), Tf = q.T / 2 - q.M / (2 * L);
      api.set({ x: K.clamp(q.x, -6, 6), h: q.z - 2, pitch: -deg(q.th), tx, tgA: 1, f1: SIDE(Tf), f3: SIDE(Tf), f2: SIDE(Tr), f4: SIDE(Tr) });
      const c = K.col(), b = cB.fit();
      K.plot(b.ctx, 0, 0, b.w, b.h, { title: '倾角', unit: '°', x: K.win(t, 10), y: [-40, 40], series: [{ buf: hb, i: 1, color: c.warn, dash: [6, 4], label: '速度环想要' }, { buf: hb, i: 2, color: c.acc, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
      const ratio = (KA * sI.v) / (KV * sO.v);
      tl.set({ ratio, err: Math.abs(tx - q.x), thd: deg(last.thd), th: deg(q.th) });
      if (ratio < 1 && (q.x - tx) * Math.sign(tx) > 0.5) { bad += dt; if (bad > 0.3) api.done('看到了：内环太慢（倍数 < 1），位置越过目标，来回摆。'); } else bad = Math.max(0, bad - dt * 0.5);
    });
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c8', num: 8, part: 2, title: '级联控制：一环套一环', sub: '为什么一个 PID 不够、每一环管什么、内环为什么要快、PX4 每一环用什么控制器', minutes: 24,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c9', num: 9, title: '稳定性与带宽' },
    state: { tot: W, totA: 0, wt: 0, comp: 0, desA: 0, thd: 0, tx: 2, tgA: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 },
      side: { caz: PI / 2, cel: 0.14, cdist: 2.6, cty: 0, cfol: 1 },
      sideW: { caz: PI / 2, cel: 0.1, cdist: 5.0, cty: 0.1, cfol: 0 },
      demo: { caz: PI / 2, cel: 0.1, cdist: 4.4, cty: 0.1, cfol: 0.6 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, lpad: 0.08, legend: '总推力（现在的方向）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (Math.abs(s.pitch) > 3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `竖直 ${f1(vertN(s))} N`, lpad: -0.3, loff: [0, -0.2, 0], legend: '竖直分量' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `水平 ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '水平分量' },
        { id: 'des', dir: s => [Math.sin(rad(s.thd)), 0, Math.cos(rad(s.thd))], N: s => s.tot, op: 'desA', color: 'warn', w: 0.008, label: s => `想要 ${f1(Math.abs(s.thd))}°`, lpad: 0.06, loff: [0.12, 0, 0.1], legend: '想要的推力方向（橙）' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 8 章', say: '飞到 2 m 外，要一环套一环。', toc: '开场：一环套一环', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 为什么不能用一个 PID 直接把位置误差变成电机指令？② 位置、速度、姿态、角速度四环，各吃什么、吐什么、单位是什么？③ 内环为什么要比外环快几倍？PX4 每一环用的是什么控制器？',
        note: '先修：第 3 章（欠驱动，先歪再走）· 第 6 章（各环的频率）· 第 7 章（PID：P、I、D 三项和前馈）。点击任意处进入下一幕。',
        st: { cam: 'side', cdist: 3.4, x: -0.9, spin: 1, rot: 0.4 },
        beats: [{ at: 0.3, set: { x: 0.9, pitch: -10 }, dur: 2.6, e: 'io', amb: 1 }, { at: 3.0, set: { pitch: 8 }, dur: 1.4, e: 'io', amb: 1 }, { at: 4.6, set: { pitch: 0 }, dur: 1.0, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '封面上的飞机在做什么', html: `<p>封面上的动作是<b>示意</b>，不是仿真：飞机前倾加速、后仰刹车，因为想前后移动只能先歪（第 3 章）。真正由本章级联控制器实时驱动的飞机，在“动手：把内环调慢”那一幕（@{slowdemo}）。那里的控制器：位置环 × 1.2、速度环 × 3、姿态环 × 8、角速度环 × 25。</p><p>800 次/秒是 Pixhawk 上 PX4 角速度环的上限（参数 ${mono('IMU_GYRO_RATEMAX')}，第 6 章）；“内环比外环快 3～10 倍”是经验法则，不是定理（@{ratio}，第 9 章会算出来）。</p><p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause），桨按 10 英寸缩放。${K.ours('', '')}</p>` }] },
      { id: 'inout', kick: '两个词先说清', say: '外环管得慢，内环管得快。',
        sub: '<b>外环</b>：离“目标位置”近、管得慢的环（位置环、速度环）。<b>内环</b>：离电机近、管得快的环（姿态环、角速度环）。<b>外环的输出，就是内环的目标。</b>这种一环套一环的结构叫<b>级联</b>（cascade）。下面四格依次亮起。',
        chips: [{ t: '位置环', s: '外环' }, { t: '速度环', s: '外环' }, { t: '姿态环', s: '内环' }, { t: '角速度环', s: '内环' }],
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.4 },
        beats: [{ at: 0.8, chip: [0, 1] }, { at: 2.4, chip: [2, 3] }, { at: 4.0, chip: [0, 1, 2, 3] }] },

      /* ---------- 一个 PID 飞不了 ---------- */
      { sec: '一个 PID 飞不了', id: 'rw1', kick: '第一个直觉', rw: { from: '一个 PID 直接管位置，调好增益就能飞到 2 m 外？', to: '不行：位置和力矩之间隔着四次积分，要一环套一环。' }, toc: '一个 PID 直接管位置？',
        sub: '<b>PID</b> 是第 7 章讲的控制器：看误差（P）、误差的累积（I）和变化快慢（D），算出一个修正量。先别急着下结论，接下来三幕看它到底卡在哪。',
        st: { cam: 'sideW', spin: 1, rot: 0.3, tx: 2, tgA: 0 },
        beats: [{ at: 0.4, set: { tgA: 1 }, dur: 0.5 }, { at: 1.0, set: { x: 0.9, pitch: -22 }, dur: 1.4, e: 'in' }, { at: 2.4, set: { x: 1.6, pitch: -55 }, dur: 0.8, e: 'in' }, { at: 2.8, strike: 1 }, { at: 3.6, type: 1 }, { at: 4.4, set: { x: 0, pitch: 0, tgA: 0 }, dur: 0.8 }] },
      { id: 'chain', kick: '为什么不行', say: '力矩要经过四次积分，才变成位置。', small: 1, toc: '力矩到位置：四次积分',
        fig: figChain, figCap: '从左往右读（第二行接着第一行）。橙色箭头 = 一次积分（一直累加）。红色虚线 = 一个 PD：它只拿位置和速度去算力矩，中间的 ω、θ、a 都用不上。',
        cap: '<b>积分</b>就是第 7 章的“一直累加”。<b>点一下</b>，看力矩怎样一步步变成位置。',
        beats: [
          { click: true, on: ['.q0', '.q1', '.o0'], cap: '<b>力矩 τ</b>（读“套”，让机身转起来的扭劲，N·m）一直作用，<b>角速度 ω</b>（读“欧米伽”，转得多快，rad/s）就越攒越大。第 1 次积分（先除以转动惯量 I：机身转起来有多难，第 4 章）。' },
          { click: true, on: ['.q1', '.q2', '.o1'], cap: '转得一直有，<b>倾角 θ</b>（读“西塔”，单位 rad，弧度）就越攒越大。第 2 次积分。' },
          { click: true, on: ['.q2', '.q3', '.o2'], cap: '机身一倾，推力就有水平的一截（第 3 章）：<b>加速度 a</b> ≈ g × θ（倾角小时）。这一步只是乘一个数，不是积分。' },
          { click: true, on: ['.q3', '.q4', '.o3'], cap: '加速度一直有，<b>速度 v</b> 就越攒越大。第 3 次积分。' },
          { click: true, on: ['.q4', '.q5', '.o4'], cap: '有了速度，<b>位置 x</b> 就一直在变。第 4 次积分。' },
          { click: true, on: null, cap: '<b>一个 PD</b>（红色虚线）只看位置和速度，直接去算力矩。等位置开始变化时，机身早已歪了很多、还在转，它才去纠正，已经晚了：越纠越过头。第 7 章的高度只隔两道（推力 → 速度 → 高度），一个 PD 够用；水平位置隔了四道。' }],
        more: [{ t: '为什么怎么调都不行（用数学说）', html: `<p>从力矩到位置是一条积分链：力矩 ÷ 转动惯量 = 角加速度 → 积分得角速度 → 积分得倾角 → 倾角 × g ≈ 水平加速度（小角度，第 3 章）→ 积分得速度 → 积分得位置。</p>
${TX('x^{(4)} = \\frac{g}{I}\\,\\tau,\\qquad \\tau = I\\,(k_p e - k_d \\dot x)\\ \\Rightarrow\\ s^4 + g k_d\\, s + g k_p = 0')}
<p>（s 是控制课本里表示“变化快慢”的记号；稳定性第 9 章讲。）特征多项式缺了 s³ 和 s² 两项。一个多项式的根全在左半平面（稳定）的必要条件是所有系数同号且不为零，所以不管 k<sub>p</sub>、k<sub>d</sub> 取多少都不稳定；加上积分 I 变成 s⁵ + g k<sub>d</sub> s² + g k<sub>p</sub> s + g k<sub>i</sub>，还是缺项。要稳定，就得把倾角、角速度这些“中间量”也反馈回来，这正是级联做的事。</p>` }] },
      { id: 'single', kick: '停一下，想一想', type: 'pause', say: '把位置误差直接喂给一个 PD，输出机身力矩。增益调好，能稳稳飞到 2 m 吗？', small: 1, toc: '一个 PD 能飞到 2 m 吗？',
        sub: '用上一幕的结论想一想：这个 PD 看得到倾角和转速吗？',
        think: { a: '不能：怎么调都会越摆越大，最后翻过去。', why: '力矩要积分四次才变成位置，PD 看不到中间的倾角和角速度，总是纠正得太晚。下一幕看试了三组增益的结果。' },
        st: { cam: 'sideW', spin: 1, rot: 0.3, tx: 2, tgA: 1 } },
      { id: 'singlefig', kick: '试了三组增益', say: '三组增益，全都翻了。', toc: '三组增益全翻了',
        sub: '一个 PD 直接输出力矩：力矩 = I × (k<sub>p</sub> × 位置误差 − k<sub>d</sub> × 速度)。k<sub>p</sub> 是“位置差放大多少倍”，k<sub>d</sub> 是“速度放大多少倍用来刹车”（第 7 章的 P 和 D）。A（k<sub>p</sub> 0.05，k<sub>d</sub> 0.1）温和，B（0.1，1）刹车大，C（0.3，1）激进。',
        fig: figSingle, figCap: '横轴：时间（秒）；纵轴：前后位置 x（米）；橙色虚线 = 目标 2 m。三条线 = 三组增益，圆点 = 飞机翻过去的时刻（倾角超过 90°）。点一下，看级联（青色粗线）。', glow: 1,
        beats: [{ click: true, on: null, fn: fadeIn('.cas'), cap: '青色粗线 = <b>级联</b>（下面几幕讲）：平稳到达 2 m，没有翻。' }],
        more: [{ t: '数字核对', html: '<p>同一个侧视模型（第 4 章），高度用推力托住。三组增益（k<sub>p</sub>, k<sub>d</sub>）= (0.05, 0.1)、(0.1, 1)、(0.3, 1)，分别在 5.4 s、4.0 s、2.6 s 翻过去（倾角超过 90°）。</p>' }] },

      /* ---------- 拆成六块 ---------- */
      { sec: '拆成六块，一环套一环', id: 'notation', kick: '先认几个记号', say: '下标 sp = “想要的值”。', toc: '记号：sp、ω、τ',
        sub: '下一幕的图里会反复出现这些符号。',
        list: ['<b>sp</b> = setpoint，“想要的值”（目标）。v<sub>sp</sub> = 想要的速度。', '<b>x、v、a</b>：位置（m）、速度（m/s）、加速度（m/s²）。', '<b>ω</b>（读“欧米伽”）：角速度，转得多快，单位 rad/s。<b>rad</b> 是弧度，1 rad ≈ 57.3°。', '<b>τ</b>（读“套”）：力矩，让机身转动的“扭劲”，单位 N·m。', '<b>混控</b>（第 3 章）：把总推力和三个力矩分配成四个电机各自的推力。'],
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.4 },
        beats: [{ at: 0.4, show: '.k0' }, { at: 1.2, show: '.k1' }, { at: 2.0, show: '.k2' }, { at: 2.8, show: '.k3' }, { at: 3.6, show: '.k4' }] },
      { id: 'casc', kick: '级联', say: '每一环只管一件事：把外面给的“想要的”，变成里面一环“想要的”。', small: 1, toc: '六块，一环套一环',
        fig: figCasc, figCap: '从上往下读。每个方框是一个环（一个小控制器），每根青色箭头上写着传的量和单位。虚线 = 每一环拿自己那一层的测量值来比。橙色圆点 = 正在传的信号。',
        cap: '上面是“目标”，下面是电机。<b>点一下</b>，让一个信号从上往下走一圈。',
        beats: [
          { click: true, on: ['.n0', '.aIn', '.a0'], fn: c => fly(c.root, ['.aIn', '.a0']), cap: '<b>位置环</b>（P 控制器）：目标位置 x<sub>sp</sub> 减去测到的位置 x，差几米，乘一个增益，得到“想要的速度”（m/s）。' },
          { click: true, on: ['.n1', '.a0', '.a1'], fn: c => fly(c.root, '.a1'), cap: '<b>速度环</b>（PID）：想要的速度减去现在的速度，差几 m/s，得到“想要的加速度”（m/s²）。' },
          { click: true, on: ['.n2', '.a1', '.a2'], fn: c => fly(c.root, '.a2'), cap: '<b>换算</b>：想要的加速度，换成机身该歪多少（倾角）。第 3 章讲过：想水平加速，只能先歪。下一节细讲。' },
          { click: true, on: ['.n2', '.aT', '.n5'], fn: c => fly(c.root, '.aT'), cap: '换算还算出<b>总推力 T</b>（N）。它不经过后面的环，直接交给混控。' },
          { click: true, on: ['.n3', '.a2', '.a3'], fn: c => fly(c.root, '.a3'), cap: '<b>姿态环</b>（P 控制器）：想要的倾角减去现在的倾角，差几 rad，得到“想要的角速度”（rad/s）。' },
          { click: true, on: ['.n4', '.a3', '.a4'], fn: c => fly(c.root, '.a4'), cap: '<b>角速度环</b>（PID）：想要的角速度减去陀螺仪测到的角速度，得到三个“想要的力矩”（N·m）。' },
          { click: true, on: ['.n5', '.a4', '.aT'], fn: c => fly(c.root, ['.a4']), cap: '<b>混控</b>（第 3 章）：总推力 + 三个力矩 → 四个电机各自的推力（N）。电机转起来，飞机就动了。' },
          { click: true, on: ['.nE', '.fb'], fn: c => fly(c.root, ['.fb0', '.fb1', '.fb2', '.fb3']), cap: '<b>反馈</b>：<b>状态估计</b>（第 5 章）把测到的位置、速度、姿态送到每一环；角速度直接用陀螺仪。每一环都拿自己那一层的测量值来比。' },
          { click: true, on: null, fn: c => fly(c.root, ['.aIn', '.a0', '.a1', '.a2', '.a3', '.a4']), cap: '把整条链连起来：每一环的输出是里面一环的目标。<b>这一圈每秒要重复几百次。</b>' }],
        more: [{ t: '每一环的输入、输出和单位', html: `<div class="tblwrap"><table class="tbl">
<tr><th>环</th><th>输入（想要的 − 测到的）</th><th>输出</th><th>单位</th></tr>
<tr><td>位置环</td><td>位置 x<sub>sp</sub> − x</td><td>想要的速度 v<sub>sp</sub></td><td>m → m/s</td></tr>
<tr><td>速度环</td><td>速度 v<sub>sp</sub> − v</td><td>想要的加速度 a<sub>sp</sub></td><td>m/s → m/s²</td></tr>
<tr><td>加速度 → 姿态</td><td>a<sub>sp</sub> 和想要的机头朝向（偏航）</td><td>想要的姿态 + 总推力</td><td>m/s² → 四元数（第 2 章）+ N</td></tr>
<tr><td>姿态环</td><td>姿态误差</td><td>想要的角速度 ω<sub>sp</sub></td><td>rad → rad/s</td></tr>
<tr><td>角速度环</td><td>ω<sub>sp</sub> − ω（陀螺仪）</td><td>三个力矩</td><td>rad/s → N·m（PX4 里是 −1～1 的归一化值）</td></tr>
<tr><td>混控</td><td>三个力矩 + 总推力</td><td>四个电机的推力</td><td>N·m、N → N（第 3 章）</td></tr>
</table></div><p>前两环在世界坐标系里算（PX4 用 NED），后两环在机身坐标系里算（FRD，第 2 章）；中间的“换算”就是两个坐标系的交接处。各环多快见第 6 章。</p>` }] },

      /* ---------- 加速度换成倾角 ---------- */
      { sec: '加速度换成倾角', id: 'tiltq', kick: '停一下，想一想', type: 'pause', say: '速度环说：想向前加速 5.7 m/s²，高度不变。机身大约要前倾多少？', small: 1, toc: '要前倾多少度？',
        sub: '提示：竖直要托住重力（加速度 9.81 m/s²），水平要 5.7 m/s²。推力方向是这两个的合成。',
        think: { a: '约 30°。', why: 'tan θ = 5.7 ÷ 9.81，θ ≈ 30.2°，总推力 26.88 ÷ cos 30.2° ≈ 31.1 N。容易想到的“5.7°”是把加速度的数值直接当成了角度。' },
        st: { cam: 'side', cdist: 2.8, spin: 1, rot: 0.3 },
        beats: [{ click: true, reveal: 1, set: { pitch: -deg(TH), totA: 1, tot: TT, comp: 1 }, dur: 1.6, e: 'io' }] },
      { id: 'tri', kick: '拆成两份', say: '推力拆成两份：竖直一份托住重力，水平一份产生加速度。', small: 1, toc: '推力拆成竖直 + 水平',
        sub: '两份是直角三角形的两条直角边，推力是斜边。竖直那份 = 重量 26.9 N；水平那份 = 质量 × 想要的加速度 = 2.74 × 5.7。',
        read: [ro('竖直（托住重量）', W, 1, 'N', 'b', '2.74 × 9.81 =', s => vertN(s)), ro('水平（产生加速度）', M * ASP, 1, 'N', 'warn', '2.74 × 5.7 =', s => horzN(s)),
          ro('总推力', TT, 1, 'N', 'acc', '', s => s.tot), ro('倾角 θ', deg(TH), 1, '°', 'ink', 'tan θ = 5.7 ÷ 9.81，θ =', s => -s.pitch)],
        st: { cam: 'side', cdist: 3.4, spin: 1, rot: 0.3, totA: 1, comp: 1, tot: W },
        beats: [{ at: 0.3, show: '.r0, .r1, .r2, .r3' }, { at: 0.6, set: { pitch: -deg(TH), tot: TT }, dur: 3.5, e: 'io' }] },
      { id: 'tri-f', kick: '换算的式子', type: 'formula', say: '倾角的正切 = a ÷ g；推力 = 质量 × 合成加速度。', small: 1, toc: '式子：tan θ = a ÷ g',
        tex: ['\\tan\\theta = \\frac{\\cwarn{a}}{\\cb{g}}', '\\cacc{T} = m\\sqrt{\\cwarn{a}^2 + \\cb{g}^2}'],
        sym: [['\\theta', '机身倾角（读“西塔”）；tan θ = 对边 ÷ 邻边 = 水平那份 ÷ 竖直那份'], ['a', '想要的水平加速度（m/s²）'], ['g', '重力加速度 9.81 m/s²'], ['m,\\ T', '质量 2.74 kg，总推力（N）']],
        sub: '第二个式子是勾股定理（斜边² = 两直角边²）。代入 a = 5.7、g = 9.81：θ = 30.2°，T = 31.1 N。',
        st: { cam: 'side', cdist: 3.2, spin: 1, rot: 0.3, pitch: -deg(TH), totA: 1, comp: 1, tot: TT },
        more: [{ t: '上下也要加速时；偏航；倾角上限', html: `<ul>
<li>如果还要向上加速 a<sub>z</sub>，竖直那一边从 g 换成 g + a<sub>z</sub>。PX4 默认（参数 ${mono('MPC_ACC_DECOUPLE')} = 1）算倾角时竖直方向只用 g，让水平和竖直互不干扰；推力仍按 a<sub>z</sub> 加减。</li>
<li>这一步只定“机身 z 轴朝哪”；机头朝哪（偏航）是另给的目标，两者合起来才是完整的姿态。第 12 章用旋转矩阵把这一步写严谨。</li>
<li>PX4 把倾角限制在 ${mono('MPC_TILTMAX_AIR')}（v1.18 出厂 45°），对应最大水平加速度 g·tan 45° = 9.81 m/s²；示例飞机倾 45° 保持高度要 38.0 N，约最大推力的 73%。</li>
<li>PX4 里推力按悬停推力 ${mono('MPC_THR_HOVER')} 换算成 0～1：T = 悬停推力 ÷ cos θ（无竖直加速度时）。</li></ul>` }] },
      { id: 'tri-demo', kick: '动手', type: 'demo', place: 'plate', say: '拖动想要的加速度，看倾角和推力怎么变。', toc: '动手：加速度 → 倾角',
        task: '<ol><li>先看初始值：a = 5.7 m/s²，倾角 30.2°，推力 31.1 N（最大推力的 59%）。</li><li>把 a 拖到 9.81 m/s²：倾角正好 45°，推力 38.0 N。再往右拖，线变红：超过 PX4 默认的 45° 上限。</li><li>拖到负值：往后加速，机身后仰。</li></ol>',
        st: { cam: 'side', cdist: 3.2, spin: 1, rot: 0.3 }, mount: triDemo },

      /* ---------- 两个 P 环 = 一个 PD ---------- */
      { sec: '两个 P 环 = 一个 PD', id: 'pd', kick: '位置环 + 速度环', say: '位置环和速度环都只有 P 时，合起来正是第 7 章的 PD。', small: 1, toc: '两个 P 环 = 一个 PD',
        fig: figPD, figCap: '位置环 × 1.2、速度环 × 3，合起来 K<sub>p</sub> = 1.2 × 3 = 3.6，K<sub>d</sub> = 3。',
        cap: '第 7 章的 <b>PD</b>：P 看位置误差，D 看速度。<b>点一下</b>，看它怎么拆成两环。',
        beats: [
          { click: true, on: ['.pdb'], cap: '这是第 7 章的 PD：想要的加速度 = K<sub>p</sub> × 位置误差 − K<sub>d</sub> × 速度。本课的数：K<sub>p</sub> = 3.6，K<sub>d</sub> = 3。' },
          { click: true, on: ['.pos'], cap: '<b>位置环</b>（只有 P）：想要的速度 = 1.2 × 位置误差。' },
          { click: true, on: ['.vel'], cap: '<b>速度环</b>（只有 P）：想要的加速度 = 3 × (想要的速度 − 现在的速度)。' },
          { click: true, on: null, cap: '把第一句代进第二句、乘开：3 × (1.2 × e − v) = 3.6 × e − 3 × v。正是 PD。' }] },
      { id: 'pd-f', kick: '乘开看看', type: 'formula', say: '3 ×（1.2 × 误差 − 速度）= 3.6 × 误差 − 3 × 速度。', toc: '式子：两环乘开 = PD',
        tex: '\\cacc{a_{sp}} = \\cacc{3}\\,(\\,\\cwarn{1.2}\\,e - v\\,) = \\underbrace{3.6}_{K_p}\\,e\\; - \\underbrace{3}_{K_d}\\,v',
        sym: [['a_{sp}', '想要的加速度（m/s²）'], ['e,\\ v', '位置误差 = 目标 − 现在（m）；现在的速度（m/s）'], ['K_p,\\ K_d', '3.6、3：位置误差、速度各放大多少倍（P 和 D）']],
        sub: '把位置环“想要的速度 = 1.2 × e”代进速度环。两个增益是<b>相乘</b>，所以 K<sub>p</sub> 是 3.6，不是 4.2。',
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.3 } },
      { id: 'split', kick: '那为什么要拆开', say: '既然一样，为什么还要拆成两环？', toc: '为什么拆成两环',
        sub: '拆开以后，中间多出一个“想要的速度”，可以在这里动手脚：',
        list: ['<b>可以单独限速</b>：想要的速度最多多少，在两环之间夹一下就行（PX4：参数 ' + mono('MPC_XY_VEL_MAX') + '，出厂 12 m/s）。', '<b>可以从中间接进来</b>：遥控器的位置模式，推杆代表“想要的速度”，直接从速度环开始。'],
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.3 },
        beats: [{ at: 0.5, show: '.k0' }, { at: 1.6, show: '.k1' }],
        more: [{ t: '拆开的其他好处', html: `<ul>
<li><b>可以从中间接进来</b>：offboard（机外电脑发指令）也能只发速度（第 6 章）。</li>
<li><b>积分放在速度环</b>：PX4 的积分（${mono('MPC_XY_VEL_I_ACC')}）在速度环里，风一直吹、挂了东西时慢慢补上偏差（第 14 章细讲）。</li>
<li><b>水平方向必须先歪</b>：所以加速度下面还接着姿态环、角速度环；第 7 章只管高度，直接改推力就行。</li>
<li>细节：上式的 D 作用在测到的速度上，不是误差的导数；目标固定时两者一样，目标跳变时前者不会“踢”一下（叫微分冲击，第 7 章）。</li></ul>` }] },

      /* ---------- 内环要快几倍 ---------- */
      { sec: '内环要快几倍', id: 'ladder', kick: '每一环有多快', say: '每一环的增益，从外到里一级比一级大。', toc: '增益从外到里变大',
        sub: '“快”指<b>带宽</b>：这个环能跟上多快变化的目标，单位 rad/s，数越大越快。只有 P 时，带宽约等于<b>增益</b>（第 7 章讲过：误差放大多少倍），所以直接比增益。带宽的准确定义在第 9 章。',
        fig: figLadder, figCap: '横轴：增益（1/s），对数刻度，越往右越快。每个圆点是一个环，点之间的“×2.5”等是相邻两环的比。本课模型每级约 2.5～3 倍，PX4 出厂约 2 倍。',
        beats: [{ at: 0.3, on: ['.rc'] }, { click: true, on: ['.rc', '.rp'], cap: '再看 PX4 出厂值：位置 0.95、速度 1.8、姿态 4。同样是一级比一级大，约 2 倍。' }] },
      { id: 'ratio', kick: '经验法则', type: 'formula', say: '内环的带宽，是外环的 3～10 倍。', toc: '经验：内环快 3～10 倍',
        tex: '\\cacc{\\text{内环带宽}} \\approx (3\\sim10)\\times\\cwarn{\\text{外环带宽}}',
        sym: [['\\text{内环带宽}', '姿态环、角速度环能跟上多快的变化（rad/s）'], ['\\text{外环带宽}', '位置环、速度环能跟上多快的变化（rad/s）'], ['3\\sim10', '经验倍数，不是定理']],
        sub: '为什么要快：外环发出新目标时，假设内环“说到就到”。内环如果慢，外环的新指令还没执行完又改了，于是来回摆（下面“动手”可以看到）。差多少倍才够，取决于阻尼、延迟和限幅，所以本课模型 2.5 倍、PX4 约 2 倍也能飞；第 9 章会算出下限。',
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.3 },
        more: [{ t: '“快”指什么；这是定理吗', html: `<ul>
<li>这里的“快”指闭环带宽：这一环能跟上多快变化的目标。只有 P 时，一阶系统的带宽约等于增益（单位 1/s，也就是 rad/s），所以图上直接用增益比较；有积分、微分或下面一环拖后腿时只是粗略的量。</li>
<li>级联设计时，外环把里面一环当成“立刻做到”的执行器。里面一环慢，外环的新指令还没执行完又改了，于是来回摆。这就是<b>带宽分离</b>（又叫时间尺度分离）。</li>
<li>3～10 倍是经验法则，不是定理：差多少才够取决于阻尼、延迟和限幅。本课的模型里约 2.5 倍以上就很平稳。PX4 出厂的 P 增益之间只差约 2 倍（0.95 → 1.8 → 4），因为速度环的 I、D 和姿态环的参考模型也在起作用。</li>
<li>环的计算频率（第 6 章：约 100 / 200 / 800 次每秒）也要比带宽高得多，一般高 10 倍以上，否则离散化本身就会带来滞后。</li></ul>` }] },
      { id: 'slowq', kick: '停一下，想一想', type: 'pause', say: '把姿态环调慢到只有速度环的一半快，飞机去 2 m 外会怎样？', small: 1, toc: '内环调慢会怎样？',
        sub: '提示：速度环以为倾角“说到就到”。倾角追不上时，速度环会怎样加码？',
        think: { a: '来回摆，越摆越大。', why: '速度环看到速度不够，就要求更大的倾角；倾角慢吞吞地追，等终于到位已经过头，速度环又反方向要求……下一幕看对比。' },
        st: { cam: 'sideW', spin: 1, rot: 0.3, tx: 2, tgA: 1, x: -2 } },
      { id: 'fs', kick: '离线算一遍', say: '内环快时倾角紧跟；内环慢时追不上，来回摆。', small: 1, toc: '内环快 vs 内环慢',
        fig: figFS, figCap: '同一个模型离线算，从 −2 m 飞到目标 2 m。橙色虚线 = 速度环想要的倾角，青色 = 实际倾角（横轴：秒；纵轴：度）。上图内环 × 1，下图内环 × 0.2。', glow: 1,
        cap: '上图：实际倾角紧跟想要的倾角，平稳到达。下图：倾角总是慢半拍，越摆越大。' },
      { id: 'slowdemo', kick: '动手', type: 'demo', say: '把内环调慢，看飞机怎么摆。', toc: '动手：把内环调慢',
        task: '<ol><li>默认（倍数 2.7，绿色）：倾角紧跟，平稳到达，右边的飞机前后往返。</li><li>把<b>内环</b>拉到 × 0.3（倍数 0.8，红色）：来回摆，越过目标很多，曲线上实际倾角总是落后。</li><li>再把<b>外环</b>也调慢到 × 0.3：倍数回到 2.7，又稳了，只是走得慢。</li></ol>',
        st: { cam: 'demo', spin: 1, rot: 0.3, x: -2, tx: 2, tgA: 1 }, mount: slowDemo },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'w1', kick: '例子：第 1 步', say: '目标在前方 2 m：位置环 + 速度环，算出想要的加速度。', small: 1, toc: '走一遍：位置环 + 速度环',
        sub: '现在的情况：目标在前方 2 m，飞机在原点，速度 0.5 m/s，已经前倾 5°。一环一环往里算（本课模型的增益：位置 1.2，速度 3）。',
        read: [ro('位置误差', 2, 1, 'm', 'ink', '目标 2 − 现在 0 ='), ro('想要的速度', VSP, 1, 'm/s', 'acc', '1.2 × 2 ='), ro('速度差', VERR, 1, 'm/s', 'ink', '2.4 − 0.5 ='), ro('想要的加速度', ASP, 1, 'm/s²', 'acc', '3 × 1.9 =')],
        st: { cam: 'sideW', spin: 1, rot: 0.3, pitch: -5, tx: 2, tgA: 1 },
        beats: [{ at: 0.5, show: '.r0' }, { click: true, show: '.r1' }, { click: true, show: '.r2' }, { click: true, show: '.r3' }] },
      { id: 'w2', kick: '例子：第 2 步', say: '换算：水平要 5.7，竖直要托住 9.81，所以前倾 30.2°。', small: 1, toc: '走一遍：换算成倾角',
        sub: '青色箭头 = 现在的推力方向（才倾 5°）；橙色箭头 = 想要的推力方向。atan 是“反正切”：知道 tan θ，反过来求 θ。推力 = 重量 ÷ cos θ（第 3 章讲过：竖直那份只占推力的 cos θ）。<b>想要的</b> 30.2° 和<b>现在的</b> 5° 之间的差，是下面姿态环的输入。',
        read: [ro('想要的倾角', deg(TH), 1, '°', 'warn', 'atan(5.7 ÷ 9.81) ='), ro('总推力', TT, 1, 'N', 'acc', '26.88 ÷ cos 30.2° =')],
        st: { cam: 'side', cdist: 3.4, spin: 1, rot: 0.3, pitch: -5, totA: 1, tot: TT, desA: 0, thd: deg(TH) },
        beats: [{ at: 0.5, show: '.r0', set: { desA: 1 }, dur: 0.6 }, { click: true, show: '.r1' }] },
      { id: 'w3', kick: '例子：第 3 步', say: '姿态环 + 角速度环：差 25.2°，先算想要的转速，再算力矩。', small: 1, toc: '走一遍：姿态环 + 角速度环',
        sub: '姿态环（增益 8）和角速度环（增益 25）。力矩 = 转动惯量 × 想要的角加速度，是转动版的“力 = 质量 × 加速度”（第 4 章，I = 0.03 kg·m²）。',
        read: [ro('角度差', deg(AERR), 1, '°', 'ink', '30.2° − 5° ='), ro('想要的角速度', WSP, 2, 'rad/s', 'acc', '8 × ' + f2(AERR) + ' rad ='), ro('想要的角加速度', ALPHA, 1, 'rad/s²', 'ink', '25 × 3.51 ='), ro('力矩', TQ, 2, 'N·m', 'acc', '0.03 × 87.8 =')],
        note: '25.2° = 0.44 rad（1 rad ≈ 57.3°）；3.51 rad/s 约 201°/s。现在的角速度是 0，所以“差”就是 3.51。',
        st: { cam: 'side', cdist: 3.4, spin: 1, rot: 0.3, pitch: -5, totA: 1, tot: TT, desA: 1, thd: deg(TH) },
        beats: [{ at: 0.5, show: '.r0' }, { click: true, show: '.r1' }, { click: true, show: '.r2' }, { click: true, show: '.r3, .flm-note' }] },
      { id: 'w4', kick: '例子：第 4 步', say: '混控：力矩靠前后桨的推力差产生。', toc: '走一遍：混控',
        sub: '从侧面看，前后各有两个桨，一侧的两个桨合起来算。总推力 31.1 N 先平分；力矩 = 推力差 × 力臂（桨到中心 0.25 m）。后面推得多，机身就低头。',
        read: [ro('各分一半', TT / 2, 1, 'N', 'ink', '31.1 ÷ 2 ='), ro('推力差', DF, 1, 'N', 'warn', '2.63 ÷ (2 × 0.25) ='), ro('后侧两个桨', REAR, 1, 'N', 'acc', '15.5 + 5.3 ='), ro('前侧两个桨', FRONT, 1, 'N', 'acc', '15.5 − 5.3 =')],
        st: { cam: 'side', cdist: 3.4, spin: 1, rot: 0.8, pitch: -5, totA: 0, f1: SIDE(TT / 2), f3: SIDE(TT / 2), f2: SIDE(TT / 2), f4: SIDE(TT / 2) },
        beats: [{ at: 0.4, show: '.r0' }, { click: true, show: '.r1', set: { f1: SIDE(FRONT), f3: SIDE(FRONT), f2: SIDE(REAR), f4: SIDE(REAR) }, dur: 0.8 }, { click: true, show: '.r2, .r3' }, { click: true, set: { pitch: -20, x: 0.5 }, dur: 3, e: 'in' }] },
      { id: 'w5', kick: '例子：快到了', say: '快到了：想要的加速度变成负的，机身往回仰。', toc: '走一遍：快到了，自己刹车',
        sub: '换一个瞬间：还差 0.4 m，速度 1.5 m/s，机身还保持前倾 20°。没有哪一环专门写“刹车”：同样的计算，结果自然变成负的。',
        read: [ro('想要的速度', VSP2, 2, 'm/s', 'ink', '1.2 × 0.4 ='), ro('想要的加速度', ASP2, 2, 'm/s²', 'acc', '3 × (0.48 − 1.5) ='), ro('想要的倾角', deg(TH2), 1, '°', 'warn', 'atan(−3.06 ÷ 9.81) ='), ro('前侧两个桨', FRONT2, 1, 'N', 'acc', '前面推得多 → 抬头 =')],
        st: { cam: 'side', cdist: 3.4, spin: 1, rot: 0.8, x: 1.5, pitch: -20, totA: 1, tot: TT2, desA: 0, thd: deg(TH2), f1: SIDE(FRONT2), f3: SIDE(FRONT2), f2: SIDE(REAR2), f4: SIDE(REAR2) },
        beats: [{ at: 0.4, show: '.r0' }, { click: true, show: '.r1', set: { desA: 1 }, dur: 0.6 }, { click: true, show: '.r2' }, { click: true, show: '.r3' }],
        more: [{ t: '用 PX4 出厂增益算同一个例子', html: `<p>同样“目标前方 2 m、速度 0.5 m/s、已前倾 5°”，换成 PX4 v1.18 出厂增益（这一瞬间积分、微分项为 0）：</p><ul>
<li>位置环：0.95 × 2 = <b>${f1(PV)} m/s</b>（${mono('MPC_XY_P')}）。</li>
<li>速度环：1.8 × (1.9 − 0.5) = <b>${f2(PA)} m/s²</b>（${mono('MPC_XY_VEL_P_ACC')}）。</li>
<li>换算：atan(2.52 / 9.81) = <b>${f1(deg(PTH))}°</b>；若悬停推力是 0.51，归一化推力 0.51 ÷ cos 14.4° ≈ 0.53。</li>
<li>姿态环：误差 9.4°，2 × sin(4.7°) × 4 = <b>${PW.toFixed(3)} rad/s</b>（约 ${f1(deg(PW))}°/s，${mono('MC_PITCH_P')}；小角度时约等于 4 × 0.164 rad），远低于上限 220°/s。</li>
<li>角速度环：0.15 × 0.656 = <b>${PTQ.toFixed(3)}</b>（${mono('MC_PITCHRATE_P')}；归一化力矩，满量程 ±1）。</li></ul><p>PX4 出厂增益比本课模型温和，所以同一个例子只倾 14° 左右。</p>` }] },

      /* ---------- PX4 每一环用什么 ---------- */
      { sec: 'PX4 每一环用什么', id: 'names', kick: '先学会读参数名', say: '参数名里藏着它是哪一环。', toc: 'PX4 参数名怎么读',
        sub: '<b>PX4</b> 是最常用的开源飞控软件（第 6 章）。它的参数名有规律：<b>MPC_</b> = 多旋翼位置控制（位置环、速度环）；<b>MC_</b> = 多旋翼姿态和角速度控制，名字里带 <b>RATE</b> 的是角速度环；结尾 <b>_P / _I / _D</b> 是 PID 的三个增益，<b>_FF</b> 是前馈（第 7 章）。姿态用<b>四元数</b>（第 2 章：表示姿态的四个数）算误差。',
        chips: [{ t: 'MPC_*', s: '位置环、速度环' }, { t: 'MC_*_P', s: '姿态环' }, { t: 'MC_*RATE_*', s: '角速度环' }, { t: '_P _I _D _FF', s: '三个增益 + 前馈' }],
        st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.3 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.8, chip: 1 }, { at: 3.0, chip: 2 }, { at: 4.2, chip: 3 }] },
      { id: 'px4', kick: 'PX4 的四个控制器', say: '外面两环 P + PID，里面两环 P + PID。', toc: 'PX4 的四环（官方原理图）',
        fig: img(PXI[0][0], PXI[0][1], '图：PX4 User Guide，CC BY 4.0（英文原图）', 540), figCap: 'PX4 官方文档的原理图（英文原图，Position = 位置，Velocity = 速度，Attitude = 姿态，Angular Rate = 角速度，Mixer = 混控）。每点一下换一张图。',
        cap: '<b>总览</b>：位置 P → 速度 PID → 换算 → 姿态 P → 角速度 PID → 混控。<b>点一下</b>，逐个看。',
        beats: [
          { click: true, fn: swapImg(1), cap: '<b>位置环 · P</b>：' + mono('MPC_XY_P') + ' 0.95，' + mono('MPC_Z_P') + ' 1.0；速度限 12 m/s。' },
          { click: true, fn: swapImg(2), cap: '<b>速度环 · PID</b>：' + mono('MPC_XY_VEL_P/I/D_ACC') + ' 1.8 / 0.4 / 0.2。D 项（第 7 章）只看测到的速度。' },
          { click: true, fn: swapImg(3), cap: '<b>姿态环 · P</b>：误差用四元数算，乘 2P；' + mono('MC_ROLL_P') + '、' + mono('MC_PITCH_P') + ' 4.0。' },
          { click: true, fn: swapImg(4), cap: '<b>角速度环 · PID + 前馈</b>：' + mono('MC_ROLLRATE_P/I/D') + ' 0.15 / 0.2 / 0.003，' + mono('_FF') + ' 出厂 0。输出是 −1～1 的“归一化”力矩（按满量程折算成 −1～1 的数）。' }],
        more: [{ t: '四个控制律和 v1.18 出厂参数', html: `<div class="formula">${texLaws}</div>
<div class="tblwrap"><table class="tbl">
<tr><th>环</th><th>控制器</th><th>参数（v1.18 出厂值）</th><th>源码</th></tr>
<tr><td>位置</td><td>P</td><td>MPC_XY_P 0.95，MPC_Z_P 1.0；限幅 MPC_XY_VEL_MAX 12 m/s</td><td>mc_pos_control/PositionControl</td></tr>
<tr><td>速度</td><td>PID</td><td>水平 MPC_XY_VEL_P/I/D_ACC 1.8 / 0.4 / 0.2；竖直 MPC_Z_VEL_P/I/D_ACC 4.0 / 2.0 / 0</td><td>同上</td></tr>
<tr><td>姿态</td><td>P（四元数误差）</td><td>MC_ROLL_P 4.0，MC_PITCH_P 4.0，MC_YAW_P 2.8；限幅 MC_ROLLRATE_MAX / MC_PITCHRATE_MAX 220°/s</td><td>mc_att_control/AttitudeControl</td></tr>
<tr><td>角速度</td><td>PID + 前馈</td><td>MC_ROLLRATE_P / I / D 0.15 / 0.2 / 0.003，MC_ROLLRATE_FF 0，MC_ROLLRATE_K 1.0（俯仰同；偏航 MC_YAWRATE_P / I / D 0.2 / 0.1 / 0）</td><td>lib/rate_control</td></tr>
</table></div><ul>
<li>速度环和角速度环的 D 都作用在测量值的导数上（速度环用加速度估计，角速度环用滤波后的角加速度），不是误差的导数。</li>
<li>姿态环先算误差四元数 q<sub>e</sub>，取它的矢量部分乘 2P 得到想要的角速度；滚转、俯仰优先，偏航按 MC_YAW_WEIGHT（0.4）打折。前面还有一个参考模型（MC_REF_W_N 50 rad/s）把姿态目标抹平，它的前馈增益 MC_REF_FF 出厂为 0。</li>
<li>角速度环的输出是 −1～1 的归一化力矩，所以 0.15 这样的数看起来很小；MC_*RATE_K 同时放大 P、I、D。</li>
<li>位置环、速度环还会把轨迹给的速度、加速度当作前馈直接加进去（第 13 章）。</li>
<li>总览图里标的 50 Hz / 250 Hz / 1 kHz 是示意；实际频率见第 6 章。</li>
<li>核对自本地 PX4 v1.18 源码（PositionControl.cpp、AttitudeControl.cpp、rate_control.cpp 和各模块的 *_params.yaml）。</li></ul>` }] },

      /* ---------- 真机上 ---------- */
      { sec: '前后章与真实系统', id: 'real', kick: '真机上', say: '真机调参，从最里面一环开始。', toc: '真机调参：从里往外',
        sub: '里面一环没调好，外面一环怎么调都不对：外环把内环当成“说到就到”（带宽分离）。所以先调角速度环，再姿态环，最后速度环、位置环。后面的章节：第 9 章讲“快”和“稳”怎么量；第 12 章把“换算”那一步写成严格的几何控制；第 13 章讲轨迹前馈；第 14、15 章讲抗干扰。',
        st: { cam: 'hero', spin: 1, rot: 0.3 },
        more: [{ t: '真机上调参的顺序；发 CTBR 时哪些参数还起作用', html: `<ul>
<li>调参从里往外：先角速度环（${mono('MC_*RATE_*')}），再姿态环（${mono('MC_*_P')}），最后速度环、位置环（${mono('MPC_*')}）。里面一环没调好，外面一环怎么调都不对，原因正是带宽分离。</li>
<li>offboard 发 CTBR（总推力 + 角速度，第 6 章）时，位置、速度、姿态三环由外部控制器负责：MPC_* 和 MC_ROLL_P 这类增益不起作用，只剩角速度环的 MC_*RATE_* 和混控。</li>
<li>真机上 PX4 的 Autotune（自动调参）能自动辨识并整定角速度环和姿态环（官方文档 Multicopter PID Tuning）。</li></ul>` },
          { t: '下一章和相关章节', html: '<ul><li><a href="#c9">第 9 章 · 稳定性与带宽</a>：“快”和“稳”怎么量；为什么内环至少要快约 3 倍。</li><li><a href="#c12">第 12 章 · 几何控制 SE(3)</a>：用旋转矩阵把“加速度 → 姿态 → 姿态误差”写成一个整体。</li><li><a href="#c13">第 13 章 · 轨迹</a>：轨迹给出速度、加速度前馈，外环只修残差。</li><li><a href="#c14">第 14、15 章 · 抗干扰</a>：速度环的积分之外，还有观测器、ESO（第 14 章）和 INDI、L1（第 15 章）。</li></ul>' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '为什么不能用一个 PID 直接把位置误差变成机身力矩？',
        o: ['PID 算得太慢', '力矩要积分四次才到位置，一个 PID 看不到中间的倾角和角速度，怎么调都不稳', '因为 PX4 不允许', '因为位置测不准'], a: 1,
        e: 'PD 只看位置和速度，等位置变了，机身早已歪了很多、还在转，纠正总是晚，于是越摆越大（@{singlefig}：三组增益都会翻）。级联把倾角、角速度也反馈回来。容易选的“PID 算得太慢”不对：PID 算一次只要几微秒，问题在结构，不在速度。',
        w: { 0: 'PID 算一次只要几微秒，不慢。问题在结构：它看不到中间的倾角和角速度。', 2: '不是规定不允许：是怎么调增益都会翻（@{singlefig}）。', 3: '位置测得准不准是另一回事；就算测得完全准，一个 PD 也会越摆越大。' },
        h: '数一数从力矩到位置要经过几次积分（@{chain}）。', st: { cam: 'side', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '速度环要“向前加速 5.7 m/s²、高度不变”，机身大约要前倾多少？',
        o: ['5.7°', '约 30°', '约 60°', '45°'], a: 1,
        e: 'tan θ = 5.7 ÷ 9.81，θ ≈ 30.2°；总推力 = mg ÷ cos θ ≈ 31.1 N。容易选的“5.7°”是把加速度的数值直接当成角度了；45° 是 PX4 的倾角上限，对应 9.81 m/s²。',
        w: { 0: '加速度的数值不是角度：要用 tan θ = a ÷ g 换算。', 2: '60° 对应水平加速度 g × tan 60° ≈ 17 m/s²，比 5.7 大得多。', 3: '45° 是 PX4 的倾角上限，对应水平加速度 9.81 m/s²，不是 5.7。' },
        h: '水平要 a、竖直要托住 g，推力方向是两者的合成（@{tri}）。', st: { cam: 'side', cdist: 3.0, spin: 1, rot: 0.3, pitch: -deg(TH), totA: 1, tot: TT, comp: 1 } },
      { type: 'quiz', q: '位置环增益 1.2、速度环增益 3（都只有 P），合起来相当于哪种控制器？',
        o: ['K<sub>p</sub> = 4.2 的纯 P', 'K<sub>p</sub> = 3.6、K<sub>d</sub> = 3 的 PD', 'K<sub>i</sub> = 3.6 的积分控制', '和 PID 无关'], a: 1,
        e: 'a<sub>sp</sub> = 3 × (1.2 e − v) = 3.6 e − 3 v。有一项乘的是速度 v，那就是 D。容易选的“4.2”是把两个增益相加了：它们是相乘，不是相加。拆开的好处是中间的速度可以限幅，也能从中间接入（@{split}）。',
        w: { 0: '两个增益是相乘（1.2 × 3 = 3.6），不是相加；而且还多出一项乘速度的，那是 D。', 2: '这里没有对误差的累积（积分）。', 3: '正相反：位置 + 速度两环合起来就是第 7 章的 PD。' },
        h: '把位置环的式子代进速度环的式子，乘开（@{pd-f}）。', st: { cam: 'side', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '姿态环比速度环还慢时，最可能出现什么？',
        o: ['到得慢一点，但很平稳', '来回摆，越摆越大', '高度掉下来', '没有影响'], a: 1,
        e: '速度环以为倾角马上到位，追不上时它继续加码，等倾角终于到了又已经过头，于是反向；这就是为什么内环要快几倍（经验上 3～10 倍）。容易选的“只是慢一点但平稳”是直觉，但“动手”那一幕里，内环 × 0.2（倍数约 0.5）时越摆越大。',
        w: { 0: '直觉如此，但实验不是这样：内环 × 0.2 时越摆越大（@{fs}）。', 2: '这个例子里高度由推力托住，不是问题所在。', 3: '外环假设内环“说到就到”，这个假设不成立时影响很大。' },
        h: '外环在设计时假设了内环“说到就到”（@{ratio}）。', st: { cam: 'sideW', spin: 1, rot: 0.3, tx: 2, tgA: 1 } },
      { type: 'quiz', q: 'PX4 的姿态环用的是什么控制器？',
        o: ['PID，输入是欧拉角误差', 'P，误差用四元数计算', 'PID + 前馈，输出力矩', 'MPC'], a: 1,
        e: '误差四元数的矢量部分乘 2P（' + 'MC_ROLL_P / MC_PITCH_P 出厂 4.0）得到想要的角速度；PID + 前馈是角速度环。容易选的“欧拉角误差”不对：PX4 用四元数算误差，避免大角度时出问题。',
        w: { 0: '姿态环只有 P，没有 I、D；误差也不是用欧拉角算的。', 2: 'PID + 前馈是角速度环（再里面一环）。', 3: 'MPC（模型预测控制）不是 PX4 多旋翼默认的四个环（@{px4}）。' },
        h: '翻回@{px4}看姿态环那张图。', st: { cam: 'side', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '参数 MC_PITCHRATE_P 属于哪一环？',
        o: ['位置环', '速度环', '姿态环', '角速度环'], a: 3,
        e: 'MC_*RATE_* 是角速度环（PID + 前馈，出厂 P 0.15）；MC_PITCH_P 是姿态环；MPC_* 是位置、速度环。容易选的“姿态环”是因为两个名字很像：看有没有 RATE。',
        w: { 0: '位置环的参数是 MPC_XY_P 这一类（MPC_ 开头）。', 1: '速度环的参数是 MPC_XY_VEL_P_ACC 这一类（MPC_ 开头）。', 2: '姿态环是 MC_PITCH_P（没有 RATE）；名字里有 RATE 的是更里面的角速度环。' },
        h: '名字里的 RATE 指什么？（@{names}）', st: { cam: 'side', spin: 1, rot: 0.3 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 8 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>欠驱动逼出级联</b>：力矩到位置隔着四次积分，一个 PID 怎么调都不稳；位置 P → 速度 PID → 换算（tan θ = a ÷ g）→ 姿态 P → 角速度 PID → 混控，一环套一环。', '位置环 × 速度环 = 一个 PD：拆开是为了在中间限速、插手。', '<b>内环要比外环快</b>（经验 3～10 倍），外环才能把内环当成“说到就到”。PX4：MPC_* 管外两环，MC_* 管里两环。'],
        st: { cam: 'hero', spin: 1, rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3)。级联结构和时间尺度分离。</li>
<li>K. J. Åström, R. M. Murray, 2008/2021. <i>Feedback Systems</i>, Princeton University Press（在线免费）。带宽、稳定性判据。</li>
<li>D. Brescianini, M. Hehn, R. D'Andrea, 2013. Nonlinear Quadrocopter Attitude Control. ETH Zürich 技术报告。PX4 姿态环四元数控制律的出处。</li>
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric Tracking Control of a Quadrotor UAV on SE(3). <i>IEEE CDC</i>。第 12 章。</li>
<li>PX4 官方文档：Controller Diagrams；Multicopter PID Tuning Guide。<span class="mono" style="overflow-wrap:anywhere">docs.px4.io/main/en/flight_stack/controller_diagrams.html</span>，<span class="mono" style="overflow-wrap:anywhere">docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html</span></li></ul>
<p><b>图片与模型来源：</b>多旋翼控制总览图、位置环、速度环、姿态环、角速度环结构图：PX4 User Guide，CC BY 4.0，未修改。X500 三维模型：PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}</p>` }] },
    ],
  });
})();
