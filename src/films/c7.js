/* 第 7 章 · 反馈控制与 PID — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c7film.md).
   Content source: src/c7.js (readability-reviewed text, numbers, demos, quiz, K.more) and tests_basics/c7/numbers.js.

   Model (altitude only, the course's demo aircraft): m = 2.74 kg, W = 26.88 N, Tmax = 1.95 W = 52.41 N, motor lag 30 ms, thrust clamped 0..Tmax,
   T = m g (feed-forward) + m (Kp e + Ki ∫e dt - Kd v), integral limited to |Ki ∫e| <= 3 m/s², 0.5 kg payload the controller does not know.
   Step 2 ms in the figures and the demos.  Walk-through: e 0.3 m, v 0.4 m/s, ∫e 0.05 m·s, Kp 6, Ki 4, Kd 4:
   P +1.8, I +0.2, D -1.6, sum +0.4 m/s² x 2.74 = 1.10 N, + 26.88 = 27.98 N (53.4 %), I 0.05 -> 0.053.  All curves are run offline at load with the same model. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const G = K.g, M = 2.74, W = M * G, TMAX = 1.95 * W, LOAD = 0.5, H = 0.002, IMAX = 3, KPX = 6;
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w, card) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto${card ? ';background:#fff;border-radius:6px;padding:6px' : ''}"><figcaption>${credit}</figcaption></figure>`;
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const OKS = 'style="stroke:var(--ok)"', OKF = 'style="fill:var(--ok)"';

  /* ---------------- the model: one step of the altitude-only loop (o: load, ff, aw = integral limit, hold = tied to the ground) ---------------- */
  function pidStep(st, h, kp, kd, ki, zr, o) {
    const mt = M + (o.load ? LOAD : 0), e = zr - st.z;
    if (ki > 0) { st.I += e * h; if (o.aw !== false) st.I = K.clamp(st.I, -IMAX / ki, IMAX / ki); } else st.I = 0;
    const u = (o.ff === false ? 0 : W) + M * (kp * e + ki * st.I - kd * st.vz);
    st.T += (K.clamp(u, 0, TMAX) - st.T) * Math.min(1, h / 0.03);
    st.vz += (st.T / mt - G) * h; st.z += st.vz * h;
    if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; }
    if (o.hold) { st.z = 0; st.vz = 0; }
    return u;
  }
  /* offline run, [t, z] every 20 ms; o.loadAt: payload attached after this time; o.hold: tied to the ground until this time */
  function sim(kp, kd, ki, z0, zr, dur, o) {
    o = o || {}; const st = { z: z0, vz: 0, T: W, I: 0 }, out = [[0, z0]];
    for (let n = 1; n <= Math.round(dur / H); n++) {
      const t = n * H;
      pidStep(st, H, kp, kd, ki, zr, { load: t > (o.loadAt == null ? 1e9 : o.loadAt), aw: o.aw, ff: o.ff, hold: t <= (o.hold || 0) });
      if (n % 10 === 0) out.push([t, st.z]);
    }
    return out;
  }
  const peak = s => s.reduce((a, p) => p[1] > a[1] ? p : a, s[0]);
  const settle = (s, zr, tol, from) => { let last = from || 0; s.forEach(p => { if (p[0] >= (from || 0) && Math.abs(p[1] - zr) > tol) last = p[0]; }); return last - (from || 0); };

  /* response plot, 540 x 250 (≤ 560 units wide so phone text stays readable); `ann(X, Y)` adds drawing in plot coordinates */
  function respSvg(o) {
    const X0 = 44, X1 = 532, Y0 = 26, Y1 = 224;
    const X = t => X0 + (t - o.x[0]) / (o.x[1] - o.x[0]) * (X1 - X0), Y = v => Y1 - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (Y1 - Y0);
    const b = S.plot(0, 0, 540, 250, { title: o.title, x: o.x, y: o.y, xu: 's', xt: o.xt, yt: o.yt, series: o.series || [], hl: [{ v: o.zr, c: 'warn', label: '目标' }] })
      .replace(/class="sv-l-ok"/g, 'class="sv-l-acc" ' + OKS);
    return S.svg(540, 250, b + (o.ann ? o.ann(X, Y) : ''), o.label || o.title);
  }
  const curve = (pts, X, Y, c, cls, dash) => g(cls, `<polyline points="${pts.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" class="sv-l-${c === 'ok' ? 'acc' : c}" ${c === 'ok' ? OKS + ' ' : ''}style="fill:none${c === 'ok' ? ';stroke:var(--ok)' : ''}"${dash ? ' stroke-dasharray="6 4"' : ''}/>`);
  const tag = (x, y, t, c, anchor) => S.text(x, y, t, 'sv-s ' + c, anchor || 'start');

  /* ---------------- travelling dot (the signal of the feedback loop) ---------------- */
  function fly(root, sels, inst) {
    const svg = root.querySelector('.flm-plate svg'); if (!svg) return;
    svg.querySelectorAll('.dotm').forEach(e => e.remove());
    const paths = [].concat(sels).map(q => svg.querySelector(q)).filter(Boolean); if (!paths.length) return;
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'g'); dot.setAttribute('class', 'dotm');
    dot.innerHTML = '<circle r="11" class="sv-fill-warn" opacity=".25"/><circle r="6" class="sv-fill-warn"/>';
    svg.appendChild(dot);
    const lens = paths.map(p => p.getTotalLength()), tot = lens.reduce((a, b) => a + b, 0);
    const place = L => { let k = 0; while (k < paths.length - 1 && L > lens[k]) { L -= lens[k]; k++; } const p = paths[k].getPointAtLength(Math.min(L, lens[k])); dot.setAttribute('transform', `translate(${p.x} ${p.y})`); };
    if (inst || /[?&]rm\b/.test(location.search) || (window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches)) { place(tot); return; }
    const dur = Math.min(2.6, 0.5 + tot / 360) * 1000, t0 = performance.now();
    place(0);
    const step = now => { if (!svg.isConnected) return; const u = Math.min(1, (now - t0) / dur), e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2; place(tot * e); if (u < 1) requestAnimationFrame(step); };
    requestAnimationFrame(step);
  }
  const hop = (id, d) => `<path class="${id}" d="${d}" fill="none" stroke="none"/>`;

  /* ---------------- numbers ---------------- */
  const E = 0.3, V = 0.4, I0 = 0.05, DT = 0.01;
  const PT = 6 * E, IT = 4 * I0, DTm = -4 * V, SUMA = PT + IT + DTm, SUMN = M * SUMA, TCMD = W + SUMN, I1 = I0 + E * DT;
  const ePD = LOAD * G / (M * 6), iPID = LOAD * G / (M * 4), eNoFF = G / 6;
  const rP6 = sim(6, 0, 0, 1.0, 1.5, 8), rP0 = sim(6, 0, 0, 1.0, 1.5, 6);
  const KDS = [[0, 'bad'], [2, 'warn'], [4, 'acc'], [8, 'b']].map(([kd, c]) => { const s = sim(6, kd, 0, 1.0, 1.5, 6), pk = peak(s); return { kd, c, s, os: (pk[1] - 1.5) * 100, ts: settle(s, 1.5, 0.02) }; });
  const rPD = sim(6, 4, 0, 1.5, 1.5, 10, { loadAt: 2 }), rPID = sim(6, 4, 4, 1.5, 1.5, 10, { loadAt: 2 });
  const pidMin = rPID.reduce((a, p) => Math.min(a, p[1]), 9), pidT2 = settle(rPID, 1.5, 0.02, 2);
  const pdEnd = rPD[rPD.length - 1][1];
  const rMild = sim(6, 4, 0, 1.0, 1.5, 4), rHot = sim(40, 1, 0, 1.0, 1.5, 4);
  const hotLo = rHot.filter(p => p[0] >= 2).reduce((a, p) => Math.min(a, p[1]), 9), hotHi = peak(rHot.filter(p => p[0] >= 2))[1];
  const rWn = sim(6, 4, 4, 0, 1.5, 10, { hold: 3, aw: false }), rWc = sim(6, 4, 4, 0, 1.5, 10, { hold: 3 });
  const rNoFF = sim(6, 4, 0, 1.5, 1.5, 6, { ff: false });

  /* ---------------- figures (all ≤ 560 units wide) ---------------- */
  /* the feedback loop (540 wide) */
  const figLoop = S.svg(540, 262,
    g('n-sp', S.box(4, 38, 102, 54, '目标', '1.5 m', 'px')) + g('a-sp', S.arrow(106, 65, 140, 65, { c: 'warn' })) +
    g('n-sum', `<circle cx="158" cy="65" r="17" class="sv-box"/>` + S.text(134, 56, '+', 'sv-t') + S.text(172, 100, '−', 'sv-t')) +
    g('a-e', S.arrow(175, 65, 226, 65, { c: 'acc' }) + S.text(200, 54, '误差', 'sv-s acc') + S.text(200, 112, '0.3 m', 'sv-n')) +
    g('n-ctl', S.box(228, 36, 108, 58, '控制器', 'PID', 'hl')) +
    g('a-u', S.arrow(336, 65, 376, 65, { c: 'acc' }) + S.text(356, 54, '推力', 'sv-s acc') + S.text(356, 112, '27.98 N', 'sv-n')) +
    g('n-plant', S.box(378, 36, 158, 58, '飞机', '推力 − 重力 → 动起来')) +
    g('a-y', S.arrow(457, 94, 457, 158, { c: 'soft' }) + S.text(465, 132, '真实高度', 'sv-s', 'start')) +
    g('n-sen', S.box(366, 162, 170, 54, '传感器 + 估计', '第 5 章', 'b')) +
    g('a-fb', S.path([[366, 189], [158, 189], [158, 84]], { c: 'b' }) + S.text(262, 181, '测到 1.2 m', 'sv-s b')) +
    hop('hp0', 'M106 65 H141') + hop('hp1', 'M366 189 H158 V84') + hop('hp2', 'M175 65 H226') + hop('hp3', 'M336 65 H376') + hop('hp4', 'M457 94 V160') + hop('hp5', 'M457 189 H366 H158 V84') +
    S.text(270, 250, '一直重复：测 → 比 → 算 → 推（PX4 位置环约每秒 100 次）', 'sv-s acc'),
    '反馈回路：目标减测量得到误差，控制器把误差变成推力，飞机动了再测');

  /* four blocks of the formula, 2 x 2 (500 x 480) */
  const zig = (x, y0, y1) => { let d = `M${x} ${y0}`; const n = 7, dy = (y1 - y0) / n; for (let i = 1; i <= n; i++) d += ` L${x + (i % 2 ? 9 : -9)} ${(y0 + dy * i - dy / 2).toFixed(1)} L${x} ${(y0 + dy * i).toFixed(1)}`; return `<path d="${d}" class="sv-l-acc" style="stroke-width:1.8;fill:none"/>`; };
  const at = (x, y, body) => `<g transform="translate(${x} ${y})">${body}</g>`;
  const figTerms = S.svg(500, 480,
    g('t-ff', at(0, 0, S.quad(110, 118, 0, 44, {}) + S.arrow(110, 124, 110, 180, { c: 'ink' }) + S.text(120, 176, 'm·g', 'sv-s', 'start') +
      S.arrow(110, 104, 110, 50, { c: 'warn' }) + S.text(120, 58, 'm·g', 'sv-nw', 'start') +
      S.text(110, 208, '前馈：先托住重量', 'sv-t') + S.text(110, 228, '重力事先知道，直接给', 'sv-s'))) +
    g('t-p', at(250, 0, `<line x1="30" y1="40" x2="200" y2="40" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(34, 32, '目标', 'sv-s warn', 'start') +
      zig(105, 42, 118) + S.quad(105, 132, 0, 40, {}) + `<line x1="170" y1="44" x2="170" y2="126" class="sv-l-soft"/>` + S.text(176, 90, '误差 e', 'sv-n', 'start') +
      S.text(110, 208, 'P 比例：像弹簧', 'sv-t') + S.text(110, 228, '离得越远，拉得越猛', 'sv-s'))) +
    g('t-i', at(0, 240, `<line x1="30" y1="150" x2="200" y2="150" class="sv-l-ink" style="stroke-width:1"/><line x1="30" y1="150" x2="30" y2="40" class="sv-l-ink" style="stroke-width:1"/>` +
      `<path d="M30 150 L30 84 C65 86 85 104 120 110 S180 114 200 114 L200 150 Z" ${OKF} opacity=".28"/>` +
      `<path d="M30 84 C65 86 85 104 120 110 S180 114 200 114" class="sv-l-acc" ${OKS} style="stroke:var(--ok);fill:none"/>` +
      S.text(36, 50, '误差 e', 'sv-s', 'start') + `<text x="115" y="138" text-anchor="middle" class="sv-n" ${OKF}>面积 = ∫e dt</text>` +
      S.text(110, 208, 'I 积分：像记账', 'sv-t') + S.text(110, 228, '差了多久、差多少都记下', 'sv-s'))) +
    g('t-d', at(250, 240, S.quad(110, 112, 0, 40, {}) + S.arrow(180, 150, 180, 70, { c: 'soft' }) + S.text(186, 100, 'v', 'sv-t', 'start') +
      S.arrow(40, 70, 40, 150, { c: 'b' }) + S.text(34, 116, '−Kd·v', 'sv-nb', 'end') +
      S.text(110, 208, 'D 微分：像刹车', 'sv-t') + S.text(110, 228, '动得越快，反着推越多', 'sv-s'))),
    '前馈托住重量；P 看误差，I 看误差的累计，D 看速度');

  /* walk-through bars (540 wide): the small scene on the left, the four terms on the right */
  const Z0 = 410, SC = 50;
  const TERMS = [['P 项', '6 × 0.3', PT, 'acc', 'w-p'], ['I 项', '4 × 0.05', IT, 'ok', 'w-i'], ['D 项', '−4 × 0.4', DTm, 'b', 'w-d'], ['合计', `× 2.74 kg = ${f2(SUMN)} N`, SUMA, 'warn', 'w-s']];
  const yS = z => 200 - z * 110;
  const walkSc = g('w-sc', `<line x1="8" y1="${yS(0)}" x2="176" y2="${yS(0)}" class="sv-l-grid"/><line x1="8" y1="${yS(1.5)}" x2="176" y2="${yS(1.5)}" class="sv-l-warn" stroke-dasharray="6 5"/>` +
    S.text(10, yS(1.5) - 6, '目标 1.5 m', 'sv-s warn', 'start') + S.quad(105, yS(1.2), 0, 26, {}) + S.text(105, yS(1.2) + 28, '现在 1.2 m', 'sv-n') +
    S.arrow(20, yS(1.2) - 4, 20, yS(1.5) + 3, { c: 'acc' }) + S.text(28, (yS(1.2) + yS(1.5)) / 2 + 4, '误差 0.3 m', 'sv-s acc', 'start') +
    S.arrow(152, yS(1.2) - 2, 152, yS(1.2) - 36, { c: 'b' }) + S.text(152, yS(1.2) + 48, 'v 0.4 m/s', 'sv-s b'));
  const figWalk = S.svg(540, 236, walkSc +
    `<line x1="${Z0}" y1="20" x2="${Z0}" y2="196" class="sv-l-ink" style="stroke-width:1"/>` + S.text(Z0, 214, '0', 'sv-s') + S.text(536, 228, '想要的加速度 m/s²', 'sv-s', 'end') +
    TERMS.map((r, i) => { const yy = 30 + i * 44, x0 = Math.min(Z0, Z0 + r[2] * SC), w = Math.abs(r[2] * SC);
      return g(r[4], S.text(196, yy + 17, r[0], 'sv-t', 'start') +
        `<rect x="${x0}" y="${yy}" width="${w}" height="24" rx="3" ${r[3] === 'ok' ? OKF : `class="sv-fill-${r[3]}"`} opacity=".85"/>` +
        S.text(r[2] > 0 ? Z0 + r[2] * SC + 6 : Z0 + r[2] * SC - 6, yy + 17, (r[2] > 0 ? '+' : '') + r[2].toFixed(1), 'sv-n', r[2] > 0 ? 'start' : 'end') +
        S.text(r[2] > 0 ? Z0 - 8 : Z0 + 8, yy + 17, r[1], 'sv-s', r[2] > 0 ? 'end' : 'start')); }).join(''),
    '一步计算：P、I、D 三项相加');

  /* PX4's altitude loop (540 wide) */
  const figPX4 = S.svg(540, 290,
    g('x-sp', S.box(0, 30, 92, 54, '高度目标', 'z_sp', 'px')) + g('x-a1', S.arrow(92, 57, 116, 57, { c: 'warn' })) +
    g('x-s1', `<circle cx="130" cy="57" r="13" class="sv-box"/>` + S.text(130, 62, '−', 'sv-t')) +
    g('x-a2', S.arrow(143, 57, 166, 57, { c: 'acc' })) +
    g('x-pp', S.box(168, 26, 140, 62, '位置环：只有 P', 'MPC_Z_P = 1.0', 'hl')) +
    g('x-a3', S.arrow(308, 57, 336, 57, { c: 'acc' })) +
    g('x-vsp', S.box(338, 30, 200, 54, '速度目标', '= 1.0 × 高度误差')) +
    g('x-a4', S.path([[438, 84], [438, 118], [30, 118], [30, 167]], { c: 'acc' })) +
    g('x-s2', `<circle cx="30" cy="183" r="13" class="sv-box"/>` + S.text(30, 188, '−', 'sv-t')) +
    g('x-a5', S.arrow(43, 183, 70, 183, { c: 'acc' })) +
    g('x-vp', S.box(72, 148, 196, 70, '速度环：PID', 'P 4.0 · I 2.0 · D 0', 'hl') + S.text(170, 210, 'MPC_Z_VEL_*_ACC', 'sv-s acc')) +
    g('x-a6', S.arrow(268, 183, 304, 183, { c: 'acc' }) + S.text(286, 172, 'a', 'sv-n')) +
    g('x-ff', S.box(306, 152, 140, 62, '+ 悬停推力', 'MPC_THR_HOVER', 'px')) +
    g('x-a7', S.arrow(446, 183, 484, 183, { c: 'warn' })) + S.text(512, 178, '推力', 'sv-t') + S.text(512, 196, '指令', 'sv-t') +
    g('x-est', S.box(140, 248, 280, 36, 'EKF2 测到的高度 z、速度 v（第 5 章）', '', 'b') +
      S.path([[140, 274], [8, 274], [8, 100], [130, 100], [130, 71]], { c: 'b', dash: 1 }) + S.path([[140, 258], [30, 258], [30, 197]], { c: 'b', dash: 1 })) +
    hop('px1', 'M92 57 H116 M143 57 H166 M308 57 H336') + hop('px2', 'M438 84 V118 H30 V167') + hop('px3', 'M43 183 H70 M268 183 H304') + hop('px4', 'M446 183 H484') +
    hop('px5', 'M140 274 H8 V100 H130 V71') + hop('px6', 'M140 258 H30 V197'),
    'PX4 的高度控制：位置环 P 给出速度目标，速度环 PID 给出加速度，再加上悬停推力');

  /* this chapter: one loop; chapter 8: nested loops (540 wide) */
  const figNext = S.svg(540, 190,
    S.text(120, 22, '这一章：一个环', 'sv-s acc') + S.text(400, 22, '第 8 章：环套环', 'sv-s') +
    S.box(10, 44, 220, 110, '', '') + S.text(120, 78, '高度误差', 'sv-t') + S.text(120, 104, '→ PID →', 'sv-n') + S.text(120, 130, '总推力', 'sv-t') +
    S.arrow(236, 100, 276, 100, { c: 'acc' }) +
    `<rect x="284" y="34" width="254" height="150" rx="10" class="sv-box"/>` + S.text(411, 54, '位置环', 'sv-t') +
    `<rect x="302" y="64" width="218" height="108" rx="9" class="sv-box"/>` + S.text(411, 84, '姿态环', 'sv-t') +
    `<rect x="320" y="96" width="182" height="64" rx="8" class="sv-box hl"/>` + S.text(411, 124, '角速度环', 'sv-t') + S.text(411, 146, '每个环都是 P 或 PID', 'sv-s'),
    '一个 PID 管高度；水平运动要先倾斜，于是环套环');

  /* ---------------- stage helpers ---------------- */
  const TX_PID = '\\cacc{T} = \\cwarn{m g} + m\\Big(\\cacc{K_p\\, e} + \\cok{K_i \\textstyle\\int e\\,dt} - \\cb{K_d\\, v}\\Big)';
  const TX_PX4 = 'a = \\cacc{K_P}\\,\\Delta v + \\cok{K_I}\\textstyle\\int \\Delta v\\,dt - \\cb{K_D}\\,\\dot v';

  /* ---------------- demos ---------------- */
  /* one slider drives one live response plot (P, D and I pages) */
  function liveDemo(c) {
    return (box, api) => {
      const d = K.demo(box, '动手', c.title, '');
      const view = K.box(d, 'lview'), ctl = K.box(d, 'controls');
      const seen = new Set();
      const draw = v => { const r = c.draw(v); view.innerHTML = K.fig(r.svg, r.cap); if (K.glow) K.glow(view); seen.add(v); const m = c.done(seen, v); if (m) api.done(m); };
      const s = K.slider(ctl, { id: c.id, label: c.label, min: c.min, max: c.max, step: c.step, value: c.value, fmt: c.fmt, on: draw });
      draw(s.value != null ? s.value : c.value);
      K.box(d, 'legend', c.legend);
      K.box(d, 'assume', c.assume);
    };
  }
  const ASSUME = '<b>简化：</b>只有竖直一个方向，机身保持水平；控制器直接读真实高度和速度，没有噪声和测量延迟（真实飞机要靠第 5 章的状态估计）；电机用 30 ms 的一阶延迟近似，推力限制在 0 到 52.4 N；不计空气阻力。曲线是用这个模型离线算的。';
  const demoP = liveDemo({ id: 'c7-kp', title: '只用 P：拖动 Kp', label: 'Kp 比例增益（Ki = Kd = 0）', min: 1, max: 20, step: 1, value: 6, fmt: v => v.toFixed(0),
    draw: kp => { const s = sim(kp, 0, 0, 1.0, 1.5, 8), pk = peak(s);
      return { svg: respSvg({ title: '只用 P：从 1.0 m 飞到 1.5 m', x: [0, 8], y: [0, 3.2], xt: [0, 2, 4, 6, 8], yt: [0, 1, 1.5, 2, 3], zr: 1.5, series: [{ pts: s, c: 'acc', label: `Kp ${kp}` }],
        ann: (X, Y) => `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + (pk[0] > 6 ? -8 : 8), Y(pk[1]) + 4, `最高 ${pk[1].toFixed(2)} m`, 'sv-s bad', pk[0] > 6 ? 'end' : 'start') }),
        cap: `横轴：时间（s）；纵轴：高度（m）。橙色虚线 = 目标 1.5 m，红点 = 最高点。Kp ${kp}：最高冲到 <b>${pk[1].toFixed(2)} m</b>；Kp 越大冲得越快、晃得越凶，任何 Kp 都停不下来。` }; },
    done: (seen, v) => seen.has(2) && seen.has(15) ? '看到了：Kp 小，晃得慢；Kp 大，冲得快、晃得凶；哪个值都停不下来。只用 P 不够。' : '',
    legend: '青色曲线 = 飞机的高度，橙色虚线 = 目标，红点 = 最高点（冲过头最多的地方）。拖动滑块，曲线马上重新算。', assume: ASSUME });
  const demoD = liveDemo({ id: 'c7-kd', title: 'P + D：拖动 Kd', label: 'Kd 微分增益（Kp = 6）', min: 0, max: 8, step: 0.5, value: 2, fmt: v => v.toFixed(1),
    draw: kd => { const s = sim(6, kd, 0, 1.0, 1.5, 6), pk = peak(s), os = (pk[1] - 1.5) * 100, ts = settle(s, 1.5, 0.02);
      return { svg: respSvg({ title: 'P + D：从 1.0 m 飞到 1.5 m', x: [0, 6], y: [0.6, 2.4], xt: [0, 1, 2, 3, 4, 5, 6], yt: [1, 1.5, 2], zr: 1.5,
        series: [{ pts: rP0, c: 'soft', dash: 1, label: '只用 P' }, { pts: s, c: 'b', label: `Kd ${kd}` }],
        ann: (X, Y) => os > 1 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-b"/>` + S.text(X(pk[0]) + 8, Y(pk[1]) - 16, `过冲 ${os.toFixed(0)} cm`, 'sv-nb', 'start') : '' }),
        cap: (ts < 5.9 ? `Kd ${kd}：过冲 <b>${Math.max(0, os).toFixed(0)} cm</b>，<b>${ts.toFixed(1)} s</b> 后稳在 2 cm 以内。` : `Kd ${kd}：过冲 <b>${Math.max(0, os).toFixed(0)} cm</b>，6 秒内还没稳住。`) + '灰色虚线 = 上一页只用 P 的曲线。' }; },
    done: (seen, v) => seen.has(0) && seen.has(4) && seen.has(8) ? '看到了：Kd = 0 一直晃；Kd = 4 左右几乎不冲过头、最快稳住；Kd = 8 不冲过头，但慢吞吞。' : '',
    legend: '蓝色曲线 = P + D 的高度，灰色虚线 = 只用 P，橙色虚线 = 目标。“过冲”= 冲过目标的距离；“稳在 2 cm 以内”= 之后再也不离开目标 2 cm 的时刻。', assume: ASSUME });
  const demoI = liveDemo({ id: 'c7-ki', title: '加上 I：拖动 Ki', label: 'Ki 积分增益（Kp = 6，Kd = 4）', min: 0, max: 8, step: 0.5, value: 4, fmt: v => v.toFixed(1),
    draw: ki => { const s = sim(6, 4, ki, 1.5, 1.5, 10, { loadAt: 2 }), end = s[s.length - 1][1];
      return { svg: respSvg({ title: '第 2 秒挂上 0.5 kg', x: [0, 10], y: [1.1, 1.6], xt: [0, 2, 4, 6, 8], yt: [1.2, 1.3, 1.4, 1.5], zr: 1.5,
        series: [{ pts: rPD, c: 'soft', dash: 1, label: 'P + D' }, { pts: s, c: 'ok', label: `Ki ${ki}` }],
        ann: (X, Y) => `<line x1="${X(2)}" y1="26" x2="${X(2)}" y2="224" class="sv-l-soft" stroke-dasharray="2 3" style="stroke-width:1"/>` + S.text(X(2) + 4, 216, '挂 0.5 kg', 'sv-s', 'start') }),
        cap: `第 10 秒还差 <b>${Math.abs((1.5 - end) * 100).toFixed(1)} cm</b>。Ki = 0 就是 P + D（一直差约 30 cm）；Ki 太大又会晃。` }; },
    done: (seen, v) => seen.has(0) && seen.has(4) && seen.has(8) ? '看到了：Ki = 0 一直差约 30 cm；Ki = 4 约 3 秒补回；Ki = 8 补得快，但会晃几下。' : '',
    legend: '绿色曲线 = P + D + I 的高度，灰色虚线 = 只用 P + D，竖虚线 = 挂上 0.5 kg 的时刻。纵轴只画 1.1–1.6 m 一小段，所以 1 cm 的差也看得见。', assume: ASSUME });

  /* the PID tuning bench (old chapter's demo, same model, controller every 2 ms) */
  function bench(box, api) {
    const d = K.demo(box, '动手', 'PID 调参台：只管高度', '');
    const cv = K.canvas(d, 0.4, 260);
    if (K.glow) K.glow(cv);
    const tl = K.telemetry(d, [
      { key: 'e', label: '高度误差', unit: 'cm', fmt: v => v.toFixed(0), warn: v => Math.abs(v) > 20 ? 'bad' : Math.abs(v) > 5 ? 'warn' : 'ok' },
      { key: 'ff', label: '前馈', unit: 'N', fmt: v => v.toFixed(1) }, { key: 'p', label: 'P 项', unit: 'N', fmt: v => v.toFixed(1) },
      { key: 'i', label: 'I 项', unit: 'N', fmt: v => v.toFixed(1) }, { key: 'd', label: 'D 项', unit: 'N', fmt: v => v.toFixed(1) },
      { key: 'T', label: '推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 100], warn: v => v > 99 ? 'bad' : v > 85 ? 'warn' : 'ok' }]);
    const ctl = K.box(d, 'controls');
    const st = { z: 1.5, vz: 0, T: W, I: 0 };
    let t = 0, load = false, holdUntil = -1, okT = 0, doneWind = false;
    const hb = K.buf(10);
    const sKp = K.slider(ctl, { id: 'c7-dkp', label: 'Kp 比例（看误差）', min: 0, max: 40, step: 0.5, value: 6 });
    const sKd = K.slider(ctl, { id: 'c7-dkd', label: 'Kd 微分（看速度，刹车）', min: 0, max: 12, step: 0.25, value: 0 });
    const sKi = K.slider(ctl, { id: 'c7-dki', label: 'Ki 积分（看累计误差）', min: 0, max: 12, step: 0.5, value: 0 });
    const sZ = K.slider(ctl, { id: 'c7-dz', label: '目标高度', min: 0.5, max: 3, step: 0.1, value: 1.5, fmt: v => v.toFixed(1) + ' m' });
    const ff = K.seg(ctl, { label: '悬停前馈 m·g', options: [['1', '开'], ['0', '关']], value: '1' });
    const aw = K.seg(ctl, { label: '积分限幅 ±3 m/s²', options: [['1', '开'], ['0', '关']], value: '1' });
    const pr = K.box(ctl, 'btnrow');
    [['只用 P', 6, 0, 0], ['P + D', 6, 4, 0], ['PID', 6, 4, 4], ['调太猛', 40, 1, 0]].forEach(([n, p, dd, i]) => K.btn(pr, n, () => { sKp.set(p); sKd.set(dd); sKi.set(i); st.I = 0; }));
    const br = K.box(ctl, 'btnrow');
    const bl = K.btn(br, '挂上 0.5 kg', () => { load = !load; bl.textContent = load ? '取下物体' : '挂上 0.5 kg'; okT = 0; }, 'primary');
    K.btn(br, '拴在地上 3 秒', () => { holdUntil = t + 3; doneWind = false; });
    K.btn(br, '重来', () => { Object.assign(st, { z: 1.5, vz: 0, T: W, I: 0 }); t = 0; holdUntil = -1; hb.clear(); okT = 0; });
    K.box(d, 'legend', '左边：飞机和橙色虚线（目标）；右上：高度曲线（橙色虚线 = 目标，青色 = 实际）；右下：推力占最大值的百分比。读数栏里前馈、P、I、D 四项加起来就是推力（N）。');
    K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只有竖直一个方向，机身保持水平；控制器直接读真实高度和速度，没有噪声和测量延迟（真实飞机要靠第 5 章的状态估计）；电机用 30 ms 的一阶延迟近似，推力限制在 0 到 52.4 N；不计空气阻力和地面效应；控制器不知道挂上的 0.5 kg；积分限幅把 Ki·∫e 限制在 ±3 m/s²；“拴在地上”时高度被强制为 0；为了画面平滑，控制器每 2 ms 算一次（PX4 位置环约 10 ms 一次）。');
    api.loop(dt => {
      K.sub(Math.min(dt, 0.05), H, h => { pidStep(st, h, sKp.v, sKd.v, sKi.v, sZ.v, { ff: ff.v === '1', load, aw: aw.v === '1', hold: t < holdUntil }); t += h; });
      hb.push(t, st.z, sZ.v, st.T / TMAX * 100);
      const c = K.col(), o = cv.fit(), ctx = o.ctx, wS = Math.round(o.w * 0.3);
      const v = K.view(wS, o.h, -1.1, 1.1, -0.1, 3.6, 10);
      K.grid(ctx, v, c, 1);
      ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-1.1), v.Y(sZ.v)); ctx.lineTo(v.X(1.1), v.Y(sZ.v)); ctx.stroke(); ctx.setLineDash([]);
      K.text(ctx, '目标', v.X(-1.05), v.Y(sZ.v) - 5, c.warn);
      const zz = Math.min(st.z, 3.5), f = st.T / TMAX;
      if (t < holdUntil) { ctx.strokeStyle = c.bad; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(zz)); ctx.lineTo(v.X(0), v.Y(-0.1)); ctx.stroke(); K.text(ctx, '拴住', v.X(0.15), v.Y(0.25), c.bad); }
      K.drawQuad(ctx, v.X(0), v.Y(zz), 0, v.s * 1.4, { thrust: [f, f] });
      if (load) { ctx.strokeStyle = c.soft; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(zz) + 6); ctx.lineTo(v.X(0), v.Y(zz) + 30); ctx.stroke(); ctx.fillStyle = c.warn; ctx.fillRect(v.X(0) - 8, v.Y(zz) + 30, 16, 14); }
      const w = K.win(t, 10), pw = o.w - wS;
      K.plot(ctx, wS, 0, pw, o.h * 0.6, { title: '高度', unit: 'm', x: w, y: [0, 3.5], series: [{ buf: hb, i: 2, color: c.warn, dash: [6, 4], label: '目标' }, { buf: hb, i: 1, color: c.acc, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
      K.plot(ctx, wS, o.h * 0.6, pw, o.h * 0.4, { title: '推力', unit: '占最大值 %', x: w, y: [0, 100], series: [{ buf: hb, i: 3, color: c.b, label: '推力' }], hl: [{ v: 51, color: c.soft, label: '悬停 51%' }], xfmt: x => x.toFixed(0) + 's' });
      const e = sZ.v - st.z, F = ff.v === '1' ? W : 0, P = M * sKp.v * e, I = M * sKi.v * st.I, D = -M * sKd.v * st.vz;
      tl.set({ e: e * 100, ff: F, p: P, i: I, d: D, T: st.T / TMAX * 100 });
      if (load && ff.v === '1' && sKd.v > 0 && sKi.v > 0 && t > holdUntil + 0.1 && Math.abs(e) < 0.02 && st.vz * st.vz < 0.01) okT += dt; else okT = 0;
      if (okT > 2) api.done('PID 把挂上 0.5 kg 后的高度补回来了：P、D 管快慢，I 慢慢攒出多出来的 4.9 N。');
      if (!doneWind && aw.v === '0' && t > holdUntil && holdUntil > 0 && st.z > 3.5) { doneWind = true; api.done('积分饱和：限幅关掉后，被拴住时攒的积分让它松开就冲到 3.5 m 以上。打开“积分限幅”再试一次。'); }
    });
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c7', num: 7, part: 2, title: '反馈控制与 PID', sub: '看误差、算动作：比例、积分、微分各管什么', minutes: 25,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c8', num: 8, title: '级联控制' },
    state: { tot: W, totA: 0, wt: 0, tgtA: 0, erA: 0, ldA: 0, vA: 0, vl: 0, bl: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      side: { caz: PI + 0.5, cel: 0.12, cdist: 2.5, cty: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'ld', at: [0.3, 0, 0], dir: [0, 0, -1], N: LOAD * G, op: 'ldA', color: 'bad', w: 0.011, label: `多出 ${f1(LOAD * G)} N`, lpad: 0.05, legend: '挂上 0.5 kg 多出的重量' },
        { id: 'err', at: [0.34, 0, 0], dir: [0, 0, 1], len: s => Math.max(0.01, -s.h), op: 'erA', color: 'warn', w: 0.008, label: s => `误差 ${f2(Math.max(0, -s.h))} m`, lpad: 0.04, loff: [0, 0.3, 0], legend: '误差 = 目标 − 测量' },
        { id: 'vel', at: [0, -0.34, 0], dir: [0, 0, 1], len: s => Math.max(0.01, s.vl), op: 'vA', color: 'soft', w: 0.008, label: 'v 向上', lpad: 0.03, loff: [0, -0.1, 0], legend: '速度 v' },
        { id: 'brk', at: [0, 0.34, 0], dir: [0, 0, -1], len: s => Math.max(0.01, s.bl), op: 'vA', color: 'b', w: 0.008, label: 'D 刹车', lpad: 0.03, loff: [0, 0.1, 0], legend: 'D 项：反着推' },
      ],
      lines: [{ id: 'tgt', pts: [[-0.6, 0, 0], [0.6, 0, 0]], dash: true, op: 'tgtA', color: 'warn', legend: '目标高度（虚线）' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 7 章', say: '看一眼差多少，改一点，再看一眼。', toc: '看一眼差多少，改一点，再看一眼',
        sub: '这一章回答三个问题：① “反馈”是什么？飞控为什么每秒要算上百次？② P、I、D 三项各看什么、各管什么？前馈又是什么？③ 为什么调参难？PX4 里这些增益叫什么名字？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 3 章（推力）、第 4 章（电机延迟）、第 5 章（测量从哪来）、第 6 章（PX4 的几个环）。',
        model: K.ours('', 'x500'),
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.2, cdist: 1.75 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}画面里的高度、箭头只是示意，不是仿真；本章的曲线和数字用的是只管高度的简化模型（后面每个实验都会说明简化了什么）。</p>` }] },

      /* ---------- 反馈 ---------- */
      { sec: '反馈：测、比、算、推', id: 'drive', kick: '反馈', say: '不靠事先算准，靠一直盯着误差改。', toc: '不靠事先算准，靠一直盯着误差改',
        sub: '像开车：不是出发前算好方向盘转多少，而是一路看着车偏了多少、随时修正。这种“测量 → 和目标比 → 修正”的做法叫<b>反馈</b>（也叫闭环）。画面里橙色虚线是目标高度，飞机一次改一点，越来越近。',
        note: '示意：只表示“离目标越来越近”，不是仿真。',
        st: { cam: 'side', cfol: 0, h: -0.5, tgtA: 1, rot: 0.3, spin: 1 },
        beats: [{ at: 0.6, set: { h: -0.32 }, dur: 0.8 }, { at: 1.8, set: { h: -0.18 }, dur: 0.8 }, { at: 3.0, set: { h: -0.07 }, dur: 0.8 }, { at: 4.2, set: { h: 0 }, dur: 0.8 }, { at: 4.4, show: '.flm-note' }] },
      { id: 'loop', kick: '一圈反馈', say: '测 → 比 → 算 → 推，一圈一圈转。', toc: '反馈回路：测、比、算、推',
        fig: figLoop, figCap: '方框 = 做事的部分，箭头 = 信号（数字）流动的方向，橙色圆点是一个信号在走。从左往右：目标 → 比 → 控制器 → 飞机；下面蓝色的线是“测到的高度”绕回来。',
        cap: '点一下，跟着信号走一圈。', glow: 1,
        beats: [
          { click: true, on: ['.n-sp', '.a-sp'], focus: { t: '.n-sp', label: '目标' }, fn: (c, inst) => fly(c.root, '.hp0', inst), cap: '<b>目标</b>：想停在 1.5 m 高。' },
          { click: true, on: ['.n-sen', '.a-fb'], focus: { t: '.n-sen', label: '测' }, fn: (c, inst) => fly(c.root, '.hp1', inst), cap: '<b>测</b>：传感器加状态估计（第 5 章）说，现在在 1.2 m。' },
          { click: true, on: ['.n-sum', '.a-e'], focus: { t: '.n-sum', label: '比' }, fn: (c, inst) => fly(c.root, '.hp2', inst), cap: '<b>比</b>：误差 = 目标 − 测量 = 1.5 − 1.2 = 0.3 m。' },
          { click: true, on: ['.n-ctl', '.a-u'], focus: { t: '.n-ctl', label: '算' }, fn: (c, inst) => fly(c.root, '.hp3', inst), cap: `<b>算</b>：控制器按一条规则把误差变成推力指令 ${f2(TCMD)} N。这条规则叫 PID，后面拆开讲。` },
          { click: true, on: ['.n-plant', '.a-y', '.n-sen', '.a-fb'], focus: { t: '.n-plant', label: '推，再测' }, fn: (c, inst) => fly(c.root, ['.hp4', '.hp5'], inst), cap: '<b>推，再测</b>：飞机动了，高度变了，马上再来一圈。' }],
        more: [{ t: '开环和闭环；多快重复一次', html: `<p><b>开环</b>：事先算好一个油门就不管了，像蒙着眼睛开车，风一吹、电池一掉电就偏。<b>闭环</b>（反馈）：每一刻都拿<b>目标 − 测量 = 误差</b>，按误差改动作，所以不需要模型完全准确。代价是要能测（第 5 章的传感器和状态估计），而且测和改都有延迟。</p>
<p>PX4 里每个环都是一个反馈回路：位置环约每秒 100 次、姿态环约 200 次、角速度环几百到上千次（第 6 章）。这一章只看<b>高度</b>一个量，控制器直接输出总推力。</p>` }] },
      { id: 'err', kick: '一圈里的数字', say: '误差 = 目标 − 测量 = 1.5 − 1.2 = 0.3 m。', small: 1, toc: '误差：目标 − 测量',
        sub: '<b>误差</b>：目标和测量差多少。飞机低于目标时，误差为正，控制器就该多推一点。橙色箭头 = 误差，从飞机指向目标。',
        read: [ro('目标', 1.5, 1, 'm', 'warn'), ro('测到', 1.2, 1, 'm', 'ink'), ro('误差', 0.3, 1, 'm', 'warn', '1.5 − 1.2 =', s => Math.max(0, -s.h))],
        note: '画面只表示“差 0.3 m”，不是真实 1.5 m 的高度。',
        st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, rot: 0.3, spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, set: { erA: 1 }, dur: 0.6, show: '.r2' }, { at: 2.6, show: '.flm-note' }] },

      /* ---------- 一个公式，四块 ---------- */
      { sec: '一个公式，四块', id: 'fx', kick: 'PID 的式子', type: 'formula', say: '推力 = 托住重量的前馈 + 质量 ×（P、I、D 三项修正）。', small: 1, toc: '式子：前馈 + P + I + D',
        tex: TX_PID,
        sym: [['T', '电机总推力（N）'], ['m g', '前馈：2.74 kg × 9.81 m/s² = 26.88 N，飞机的重量'], ['e', '高度误差（m）= 目标 − 测量'], ['v', '上下速度（m/s），向上为正'],
          ['\\int e\\,dt', '误差曲线下的面积（m·s）：把每小段时间的误差 × 时间加起来，差得越久越大'], ['K_p,\\ K_i,\\ K_d', '三个可调的系数，叫增益：越大，这一项出力越猛']],
        sub: '括号里算的是“想要的加速度”，乘质量 m 才是力。P、I、D = 比例、积分、微分的英文首字母。',
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        more: [{ t: '增益的单位和对照表', html: `<p>三个增益的单位分别是 1/s²、1/s³、1/s，这样乘上 e（m）、∫e dt（m·s）、v（m/s）以后都是加速度 m/s²。</p>
<div class="tblwrap"><table class="tbl">
<tr><th>项</th><th>它看什么</th><th>类比</th><th>只有它会怎样</th></tr>
<tr><td><b>P</b> 比例</td><td>现在差多少</td><td>弹簧</td><td>来回晃，停不下来（没有东西让它减速；真实飞机的空气阻力会让晃动小一些，但通常代替不了 D）</td></tr>
<tr><td><b>I</b> 积分</td><td>过去一共差了多少</td><td>记账</td><td>反应慢又容易晃，一般和 P、D 一起用</td></tr>
<tr><td><b>D</b> 微分</td><td>现在变得多快</td><td>减震器、刹车</td><td>只会让它慢下来，不会拉回目标</td></tr>
</table></div>
<ul><li>D 本来是“误差变化有多快”。目标高度不动时，误差的变化率正好是 −v，所以写成 −Kd·v。直接用测量的速度、而不是对误差求导，目标突然跳变时不会产生一下猛冲（PX4 也是这样做的）。</li></ul>` }] },
      { id: 'terms', kick: '四块各管一件事', say: '前馈、P、I、D，四块各看不同的东西。', toc: '四块：前馈、P、I、D',
        fig: figTerms, figCap: '2 × 2 四个小图，对应式子里的四块。橙色 = 前馈，青色 = P，绿色 = I，蓝色 = D。',
        cap: '点一下，一块一块看。', glow: 1,
        beats: [
          { click: true, on: ['.t-ff'], focus: { t: '.t-ff', label: '前馈' }, cap: '<b>前馈</b>：重力事先知道，直接给 m·g，不用等出现误差再补。' },
          { click: true, on: ['.t-p'], focus: { t: '.t-p', label: 'P' }, cap: '<b>P 比例</b>：像弹簧，看“现在差多少”，离得越远拉得越猛。' },
          { click: true, on: ['.t-i'], focus: { t: '.t-i', label: 'I' }, cap: '<b>I 积分</b>：像记账，看“过去一共差了多少”（绿色面积），差得越久补得越多。' },
          { click: true, on: ['.t-d'], focus: { t: '.t-d', label: 'D' }, cap: '<b>D 微分</b>：像刹车，看“现在动得多快”，往上冲得越快，往下推得越多。' },
          { click: true, on: null, focus: null, cap: '四块加起来，就是推力指令。' }] },
      { id: 'ffp', kick: '前馈', say: '已经知道的力，直接给；反馈只管不知道的。', toc: '前馈：已知的力直接给',
        sub: '<b>m·g 不属于 PID</b>，叫<b>前馈</b>：事先知道、能算准的力，不用等出现误差再补。反馈只管不知道的部分（比如突然挂上的东西、一阵风）。后面每一章都会用到这个原则。',
        read: [ro('前馈', W, 1, 'N', 'bad', '2.74 × 9.81 =')],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1, wt: 0, totA: 0, tot: W },
        beats: [{ at: 0.5, set: { wt: 1 }, dur: 0.6, show: '.r0' }, { at: 1.6, set: { totA: 1 }, dur: 0.8 }] },

      /* ---------- P ---------- */
      { sec: 'P：离得越远推得越猛', id: 'P', kick: 'P 比例', say: 'P：离得越远，推得越猛，像一根弹簧。', toc: 'P：像弹簧',
        sub: 'P 项 = Kp × 误差 e。这里取 Kp = 6：误差 0.5 m 时，想要的加速度 6 × 0.5 = 3 m/s²，乘质量 2.74 kg，就是在前馈之外多推 8.2 N；离目标近了，多推的就少了。青色粗箭头 = 总推力，下面的读数跟着飞机变。',
        read: [ro('误差 e', 0.5, 2, 'm', 'warn', '', s => Math.max(0, -s.h)), ro('P 项多推', M * KPX * 0.5, 1, 'N', 'acc', '2.74 × 6 × e =', s => M * KPX * Math.max(0, -s.h))],
        link: s => { s.tot = W + M * KPX * Math.max(0, -s.h); },
        st: { cam: 'side', cfol: 0, h: -0.5, tgtA: 1, erA: 1, totA: 1, tot: W + M * KPX * 0.5, rot: 0.3, spin: 1 },
        beats: [{ at: 0.4, show: '.r0, .r1' }, { at: 1.2, set: { h: -0.12 }, dur: 4, e: 'out' }] },
      { id: 'pq', kick: '停一下，想一想', type: 'pause', say: '只用 P（Kp = 6），从 1.0 m 飞向 1.5 m，会怎样？', small: 1,
        sub: '四个选项：A 正好停在 1.5 m；B 慢慢靠近、不会冲过头；C 冲过头，上下晃停不下来；D 一直掉到地上。提示：弹簧把它拉回目标，可到目标时速度还很大，谁来让它减速？',
        think: { a: 'C：冲过头，上下晃停不下来。', why: `一路冲到 ${peak(rP6)[1].toFixed(2)} m，还越晃越大（第 4 章：电机有延迟，每次都推晚一点）。下一幕拖 Kp 看看。` },
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { id: 'pdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 Kp，看只用 P 会怎样晃。', toc: '动手：只用 P',
        task: '<ol><li>先把 Kp 拖到 2：曲线冲到约 2.10 m 再回头，一直来回。</li><li>再拖到 15：最高冲到约 3.16 m，更快、更凶。</li><li>看红点（最高点）和晃的快慢：Kp 越大冲得越快、晃得越密，但没有哪个值能让它停下来。</li></ol>',
        st: { cam: 'hero' }, mount: demoP },
      { id: 'rwP', kick: '第一个直觉', rw: { from: '只用 P，调大就行？', to: 'P 调大，只会冲得更快、晃得更凶；还是停不下来。' }, toc: '只用 P，调大就行？',
        sub: '到目标时速度还很大，没有东西让它减速；电机又要约 30 ms 才把指令变成真推力，每次都推晚了一点。要让它停稳，得有一项专门“看速度”的：下一幕的 D。',
        st: { cam: 'side', cfol: 0, h: -0.5, tgtA: 1, rot: 0.3, spin: 1 },
        beats: [{ at: 0.3, set: { h: 0.55 }, dur: 0.9, e: 'io' }, { at: 1.3, set: { h: -0.45 }, dur: 0.9, e: 'io' }, { at: 1.6, strike: 1 }, { at: 2.3, set: { h: 0.45 }, dur: 0.9, e: 'io' }, { at: 2.6, type: 1 }, { at: 3.3, set: { h: -0.35 }, dur: 0.9, e: 'io' }] },

      /* ---------- D ---------- */
      { sec: 'D：快了就踩刹车', id: 'D', kick: 'D 微分', say: 'D 看速度：冲得越快，反着推得越多。', toc: 'D：像刹车',
        sub: 'D 项 = −Kd × 速度 v，速度向上为正：往上冲得越快，往下的力越大，像踩刹车。例：Kd = 4，正以 0.4 m/s 上升，D 项就是 −4 × 0.4 = −1.6 m/s²。',
        read: [ro('速度 v', V, 1, 'm/s', 'ink'), ro('D 项', DTm, 1, 'm/s²', 'b', '−4 × 0.4 =')],
        note: '蓝色箭头 = D 的刹车力；灰色箭头 = 速度。画面只是示意，不是仿真。',
        st: { cam: 'side', cfol: 0, h: -0.45, tgtA: 1, rot: 0.3, spin: 1, vA: 0, vl: 0.3, bl: 0.24 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 0.6, set: { vA: 1 }, dur: 0.5 }, { at: 0.8, set: { h: -0.1 }, dur: 2.4, e: 'in', show: '.r1' }, { at: 3.2, set: { vl: 0.1, bl: 0.08 }, dur: 0.6 }, { at: 3.4, show: '.flm-note' }] },
      { id: 'dfig', kick: 'Kd 取多大', say: 'Kd 从 0 加到 4，冲过头越来越少；再加，只会变慢。', small: 1, toc: 'Kd 取多大',
        sub: '<b>过冲</b> = 冲过目标的距离；“稳在 2 cm 以内”= 之后再也不离开目标 2 cm 的时刻。四条曲线：Kp 都是 6，Kd 分别是 0、2、4、8。',
        fig: respSvg({ title: 'P + D：1.0 m → 1.5 m', x: [0, 6], y: [0.6, 2.4], xt: [0, 1, 2, 3, 4, 5, 6], yt: [1, 1.5, 2], zr: 1.5,
          ann: (X, Y) => KDS.map(k => curve(k.s, X, Y, k.c, 'kd' + k.kd)).join('') }),
        figCap: '横轴：时间（s）；纵轴：高度（m）。橙色虚线 = 目标 1.5 m。红 = Kd 0，橙 = Kd 2，青 = Kd 4，蓝 = Kd 8。点一下，一条一条看。',
        cap: '点一下，一条一条看。', glow: 1,
        beats: [
          { click: true, on: ['.kd0'], focus: { t: '.kd0', label: 'Kd 0' }, cap: `<b>Kd = 0</b>（只用 P）：冲过头 ${KDS[0].os.toFixed(0)} cm，一直晃。` },
          { click: true, on: ['.kd2'], focus: { t: '.kd2', label: 'Kd 2' }, cap: `<b>Kd = 2</b>：过冲 ${KDS[1].os.toFixed(0)} cm，约 ${KDS[1].ts.toFixed(1)} s 稳在 2 cm 以内。` },
          { click: true, on: ['.kd4'], focus: { t: '.kd4', label: 'Kd 4' }, cap: `<b>Kd = 4</b>：几乎不冲过头（约 ${KDS[2].os.toFixed(1)} cm），最快稳住，约 ${KDS[2].ts.toFixed(1)} s。` },
          { click: true, on: ['.kd8'], focus: { t: '.kd8', label: 'Kd 8' }, cap: `<b>Kd = 8</b>：不冲过头，但慢吞吞，要约 ${KDS[3].ts.toFixed(1)} s。` }],
        more: [{ t: 'D 太大也不好', html: `<p>Kd 太大时飞机像泡在糖浆里，走得很慢（Kd = 8 时没有过冲，但回到 2 cm 以内要约 ${KDS[3].ts.toFixed(0)} 秒，比 Kd = 4 的约 ${KDS[2].ts.toFixed(1)} 秒慢）。真实飞机上速度是估计出来的、带噪声，D 越大，噪声也被放大得越多，电机会“沙沙”地抖，所以 D 前面通常要加<b>低通滤波</b>（把快速的抖动平滑掉、只留下慢变化的处理）。</p>` }] },
      { id: 'ddemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 Kd，看过冲和稳定时间怎么变。', toc: '动手：加上 D',
        task: '<ol><li>把 Kd 拖到 0：和只用 P 一样，一直晃。</li><li>拖到 4：几乎不冲过头，约 1.4 s 稳住。</li><li>拖到 8：不冲过头，但要约 4 s 才稳住，慢吞吞。</li></ol>',
        st: { cam: 'hero' }, mount: demoD },

      /* ---------- I ---------- */
      { sec: 'I：一直差就一直补', id: 'ld', kick: '新麻烦', say: '挂上 0.5 kg：多出 4.9 N 的重量，前馈不知道。', small: 1, toc: '挂上 0.5 kg',
        sub: '第 2 秒，飞机悬停在 1.5 m 时挂上 0.5 kg 的东西，多了 0.5 × 9.81 ≈ 4.9 N 的重量。控制器不知道这件事，前馈还是只给 26.88 N。',
        read: [ro('多出的重量', LOAD * G, 1, 'N', 'bad', '0.5 × 9.81 =')],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1, wt: 1, totA: 1, tot: W, tgtA: 0 },
        beats: [{ at: 0.6, set: { ldA: 1 }, dur: 0.6, show: '.r0' }] },
      { id: 'pq2', kick: '停一下，想一想', type: 'pause', say: '只用 P + D（Kp 6、Kd 4），挂上 0.5 kg 以后，高度最后会停在哪？', small: 1,
        sub: '四个选项：A 回到 1.5 m；B 低一截，一直低着；C 一直掉到地面；D 上下晃停不下来。提示：稳定以后速度为 0，D 不出力；多出的 4.9 N 只能靠 P，而 P 要有误差才出力。',
        think: { a: `B：低约 ${(ePD * 100).toFixed(0)} cm，一直低着。`, why: `P 要靠 ${(ePD * 100).toFixed(0)} cm 的误差“挣”出 4.9 N：e = 4.9 ÷ (2.74 × 6) ≈ ${ePD.toFixed(2)} m。下一幕看曲线。` },
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1, wt: 1, totA: 1, tot: W, ldA: 1 } },
      { id: 'ss', kick: '稳态误差', say: `P + D 稳在 ${pdEnd.toFixed(2)} m：永远低一截。`, small: 1, toc: '稳态误差：永远低一截',
        sub: '<b>稳态误差</b>：稳下来以后仍然一直差一截的误差。P 要“有误差才出力”，所以只要还需要多出的那 4.9 N，误差就消不掉。',
        fig: respSvg({ title: '第 2 秒挂上 0.5 kg（P + D）', x: [0, 10], y: [1.1, 1.6], xt: [0, 2, 4, 6, 8], yt: [1.2, 1.3, 1.4, 1.5], zr: 1.5, series: [{ pts: rPD, c: 'bad', label: 'P + D' }],
          ann: (X, Y) => `<line x1="${X(2)}" y1="26" x2="${X(2)}" y2="224" class="sv-l-soft" stroke-dasharray="2 3" style="stroke-width:1"/>` + S.text(X(2) + 4, 216, '挂 0.5 kg', 'sv-s', 'start') +
            g('ss-gap', S.arrow(X(9), Y(1.5) + 2, X(9), Y(pdEnd) - 2, { c: 'bad' })) }),
        figCap: '横轴：时间（s）；纵轴：高度（m），只画 1.1–1.6 m 一小段。红线 = 只用 P + D，橙色虚线 = 目标。',
        beats: [{ at: 0.8, on: ['.ss-gap'], focus: { t: '.ss-gap', label: '低 30 cm' } }], glow: 1 },
      { id: 'Ifig', kick: 'I 积分', say: 'I 像记账：只要还低着，账就越记越多。', toc: 'I：像记账，补回 1.5 m',
        sub: '<b>I 项</b>把误差随时间加起来：只要还低着，账就越记越多，推力越补越大，直到误差回到 0 才停止增长。所以它能消掉 P 消不掉的“一直差一截”，代价是要花时间攒。',
        fig: respSvg({ title: '第 2 秒挂上 0.5 kg', x: [0, 10], y: [1.1, 1.6], xt: [0, 2, 4, 6, 8], yt: [1.2, 1.3, 1.4, 1.5], zr: 1.5,
          ann: (X, Y) => curve(rPD, X, Y, 'bad', 'iA') + curve(rPID, X, Y, 'ok', 'iB') + tag(X(9.9), Y(pdEnd) + 16, 'P + D', 'bad', 'end') + tag(X(9.9), Y(1.5) + 16, 'PID', 'ok', 'end') +
            `<line x1="${X(2)}" y1="26" x2="${X(2)}" y2="224" class="sv-l-soft" stroke-dasharray="2 3" style="stroke-width:1"/>` + S.text(X(2) + 4, 216, '挂 0.5 kg', 'sv-s', 'start') }),
        figCap: '横轴：时间（s）；纵轴：高度（m）。红 = P + D，绿 = 再加 I（Ki = 4）。点一下，看绿线怎么补回来。',
        cap: '点一下，加上 I。', glow: 1,
        beats: [
          { click: true, on: ['.iA'], cap: '只用 P + D：一直低着。' },
          { click: true, on: ['.iB'], focus: { t: '.iB', label: 'PID' }, cap: `加上 I：积分攒到约 ${iPID.toFixed(2)} m·s（4.9 ÷ (2.74 × 4)）时，I 单独补足 4.9 N，误差回到 0。最低约 ${pidMin.toFixed(2)} m，约 ${pidT2.toFixed(0)} s 回到 2 cm 以内。` }] },
      { id: 'idemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 Ki，看多久能补回目标高度。', toc: '动手：加上 I',
        task: '<ol><li>把 Ki 拖到 0：就是 P + D，第 10 秒一直差约 30 cm。</li><li>拖到 4：约 3 s 补回，几乎没有晃。</li><li>拖到 8：补得更快，但会上下晃几下。</li></ol>',
        st: { cam: 'hero' }, mount: demoI },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'walk', kick: '用数字走一遍', say: '一次计算，用真实数字走一遍。', toc: '一次计算：P + I + D',
        sub: '目标 1.5 m，现在 1.2 m，正以 0.4 m/s 上升，累加值 0.05 m·s（之前攒下的 ∫e dt）。取 Kp 6、Ki 4、Kd 4，每 0.01 s 算一次。',
        fig: figWalk, figCap: '左：飞机在 1.2 m，目标 1.5 m，正以 0.4 m/s 上升。右：三项各自想要的加速度（m/s²），向右 = 往上推，向左 = 往下推。',
        cap: '点一下，一步一步算。', glow: 1,
        beats: [
          { click: true, on: ['.w-sc'], focus: { t: '.w-sc', label: '误差 0.3 m' }, cap: '先算<b>误差</b>：1.5 − 1.2 = <b>0.3 m</b>。' },
          { click: true, on: ['.w-p'], focus: { t: '.w-p', label: 'P' }, cap: '<b>P 项</b>：6 × 0.3 = <b>+1.8 m/s²</b>。离目标还远，往上推。' },
          { click: true, on: ['.w-i'], focus: { t: '.w-i', label: 'I' }, cap: '<b>I 项</b>：4 × 0.05 = <b>+0.2 m/s²</b>。过去一直偏低，多补一点。' },
          { click: true, on: ['.w-d'], focus: { t: '.w-d', label: 'D' }, cap: '<b>D 项</b>：−4 × 0.4 = <b>−1.6 m/s²</b>。已经在快速上升，提前刹车。' },
          { click: true, on: ['.w-p', '.w-i', '.w-d', '.w-s'], focus: { t: '.w-s', label: '合计' }, cap: `<b>相加</b>：1.8 + 0.2 − 1.6 = <b>+0.4 m/s²</b>，乘质量 2.74 kg（力 = 质量 × 加速度）得 <b>+${f2(SUMN)} N</b>。D 抵消了 P 的大部分。` }] },
      { id: 'tcmd', kick: '加上前馈', say: `加上前馈：${f2(W)} + ${f2(SUMN)} = ${f2(TCMD)} N。`, small: 1, toc: '加上前馈：推力指令',
        sub: `前馈 m·g 托住重量，再加上三项修正，就是这一刻给电机的<b>推力指令</b>，约占最大推力 52.4 N 的 <b>${(TCMD / TMAX * 100).toFixed(0)}%</b>（悬停是 51%）。`,
        read: [ro('前馈', W, 2, 'N', 'warn', 'm·g ='), ro('三项修正', SUMN, 2, 'N', 'acc', '0.4 × 2.74 ='), ro('推力指令', TCMD, 2, 'N', 'ink', '26.88 + 1.10 =')],
        bar: { v: TCMD / TMAX * 100, labels: [[0, '0'], [TCMD / TMAX * 100, `${f2(TCMD)} N`], [100, '最大 52.4 N']] },
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1, wt: 1, totA: 1, tot: W },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, set: { tot: TCMD }, dur: 0.8, show: '.r2' }, { at: 2.4, show: '.flm-barw' }] },
      { kick: '最后一步', say: `更新累加值：0.05 + 0.3 × 0.01 = ${I1.toFixed(3)} m·s。`, small: 1, toc: '更新积分',
        sub: '“累加值”就是 ∫e dt：每一步把“误差 × 这一步的时间”加上去。0.01 s 后，用新测量再算一遍，如此一圈一圈循环。',
        read: [ro('已有', I0, 2, 'm·s', 'ok'), ro('这一步加上', E * DT, 3, 'm·s', 'ok', '0.3 × 0.01 ='), ro('新累加值', I1, 3, 'm·s', 'ok', '0.05 + 0.003 =')],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2' }] },
      { id: 'ffq', kick: '停一下，想一想', type: 'pause', say: '用 P + D（Kp 6、Kd 4），把“悬停前馈 m·g”关掉，飞机会怎样？', small: 1,
        sub: '四个选项：A 照样停在 1.5 m；B 低 30 cm 左右；C 一直落到地面；D 冲上天。提示：没有前馈，26.88 N 全要靠 P 项，需要多大的误差？',
        think: { a: 'C：一直落到地面。', why: `需要 9.81 ÷ 6 ≈ ${eNoFF.toFixed(1)} m 的误差，可目标离地只有 1.5 m。下一幕看曲线。` },
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { id: 'noff', kick: '关掉前馈', say: '没有前馈，全靠 P：推力永远不够，一直落到地上。', small: 1, toc: '关掉前馈：落到地上',
        sub: `没有前馈，${f2(W)} N 全靠 P 项：2.74 × 6 × e = ${f2(W)} N，要 e = 9.81 ÷ 6 ≈ ${eNoFF.toFixed(1)} m。可目标离地面只有 1.5 m，误差到不了 ${eNoFF.toFixed(1)} m，所以推力永远不够。`,
        fig: respSvg({ title: '关掉前馈（P + D）', x: [0, 6], y: [0, 1.8], xt: [0, 2, 4, 6], yt: [0, 0.5, 1, 1.5], zr: 1.5, series: [{ pts: rNoFF, c: 'bad', label: '没有前馈' }],
          ann: (X, Y) => tag(X(5.9), Y(0) - 8, '落在地面上', 'bad', 'end') }),
        figCap: '横轴：时间（s）；纵轴：高度（m）。红线 = 关掉前馈后的高度，橙色虚线 = 目标。', glow: 1 },

      /* ---------- 为什么难调 ---------- */
      { sec: '为什么难调', id: 'hot', kick: '毛病一：调太猛', say: '增益调大，反而一直晃。', toc: '调太猛：一直晃',
        sub: `Kp 40、Kd 1：在 ${hotLo.toFixed(2)}–${hotHi.toFixed(2)} m 之间一直晃。电机要约 30 ms 才把指令变成真推力（第 4 章）：增益越大修正越猛，推力到位时已冲过头。`,
        fig: respSvg({ title: '从 1.0 m 飞到 1.5 m', x: [0, 4], y: [0.6, 2.4], xt: [0, 1, 2, 3, 4], yt: [1, 1.5, 2], zr: 1.5, series: [{ pts: rMild, c: 'acc', label: '温和 Kp 6 Kd 4' }, { pts: rHot, c: 'bad', label: '调太猛' }] }),
        figCap: '横轴：时间（s）；纵轴：高度（m）。青 = Kp 6、Kd 4，稳稳停在 1.5 m；红 = Kp 40、Kd 1，一直小幅快速地晃。', glow: 1 },
      { id: 'wind', kick: '毛病二：积分饱和', say: '被卡住时，积分越攒越多；一松开就冲过头。', small: 1, toc: '积分饱和：攒过头',
        sub: `<b>积分饱和</b>：飞机动不了时误差一直在，积分越攒越多，能动以后要很久才“还”完。办法：<b>积分限幅</b>，即给积分项设一个上限（这里 ±3 m/s²）。下面飞机被拴在地上 3 秒，目标 1.5 m。`,
        fig: respSvg({ title: '前 3 秒被拴在地上（PID）', x: [0, 10], y: [0, 4.6], xt: [0, 3, 6, 9], yt: [0, 1.5, 3, 4.5], zr: 1.5,
          ann: (X, Y) => `<rect x="${X(0)}" y="26" width="${X(3) - X(0)}" height="198" class="sv-fill-warnbg" opacity=".6"/>` + S.text((X(0) + X(3)) / 2, 44, '拴住', 'sv-s warn') +
            curve(rWn, X, Y, 'bad', 'wA') + curve(rWc, X, Y, 'acc', 'wB') }),
        figCap: '横轴：时间（s）；纵轴：高度（m）。橙色底 = 被拴在地上的 3 秒。红 = 积分不设上限，青 = 积分限幅。点一下，一条一条看。',
        cap: '点一下，一条一条看。', glow: 1,
        beats: [
          { click: true, on: ['.wA'], focus: { t: '.wA', label: '不设上限' }, cap: `积分不设上限：松开后冲到 <b>${peak(rWn)[1].toFixed(1)} m</b>，目标只有 1.5 m。` },
          { click: true, on: ['.wA', '.wB'], focus: { t: '.wB', label: '限幅' }, cap: `积分限幅 ±3 m/s²：只冲到 <b>${peak(rWc)[1].toFixed(2)} m</b>。` }],
        more: [{ t: '延迟、噪声和积分饱和', html: `<p><b>延迟</b>：指令要过约 30 ms（第 4 章的电机时间常数）才变成真推力，测量也有延迟。增益越大，每次修正越猛，延迟造成的过冲越大，最后变成持续振荡。<b>噪声</b>：增益越大，传感器噪声被放大得越多。这两样共同限制了增益能调多大。</p>
<p><b>稳态误差</b>：挂上东西、一直有风时，前馈给的推力不够，P 项要靠误差来补，于是稳稳地差一截。I 能消掉它，但要时间（这里约 3 秒）；第 14 章讲更快的办法。</p>
<p><b>积分饱和</b>（windup）：飞机被卡住、推力已经顶到最大时，误差还在，积分照样累加；一旦能动，积攒的量要“还”很久，造成大过冲。这里拴住 3 秒，积分攒到 4 × 4.5 = 18 m/s²，快两倍重力。常见办法：给积分限幅；推力饱和时停止累加；在地上不累加、起飞前清零。PX4 三样都做了（见@{px4par}）。</p>` }] },
      { id: 'bench', kick: '动手', type: 'demo', place: 'plate', say: 'PID 调参台：把前面见过的毛病，自己再做一遍。', small: 1, toc: '动手：PID 调参台',
        task: '<ol><li>依次点“只用 P”“P + D”“PID”，每次都点“挂上 0.5 kg”：只用 P 一直上下晃；P + D 很快停稳，但挂上后低约 30 cm；PID 约 3 秒补回。</li><li>点“调太猛”：一直小幅快速地抖。把悬停前馈点“关”：飞机落到地上。</li><li>把“积分限幅”点“关”，点 PID，再点“拴在地上 3 秒”：松开后猛冲到 4 m 多。打开限幅再试，只冲到约 2 m。</li></ol>',
        st: { cam: 'hero' }, mount: bench },

      /* ---------- PX4 ---------- */
      { sec: 'PX4 里的 PID', id: 'px4a', kick: '真实的飞控', say: 'PX4 把高度拆成两个环：位置只用 P，速度用 PID。', small: 1, toc: 'PX4：位置 P + 速度 PID',
        sub: '真实的飞控 PX4 不是用一个 PID 直接从高度误差算推力，而是分两步：先由高度差算“想要的速度”，再由速度差算“想要的加速度”。这种一环套一环的做法叫<b>级联</b>，下一章专门讲。',
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { id: 'px4', kick: 'PX4 的高度控制', say: '位置环 P → 速度环 PID → 加上悬停推力。', toc: 'PX4 高度控制一圈',
        fig: figPX4, figCap: '从左往右：高度目标 → 位置环 → 速度目标 → 速度环 → 加速度 → 加悬停推力 → 推力指令。蓝色虚线 = 测量（来自 EKF2）。MPC_Z_P 这类是 PX4 的参数名（MPC = 多旋翼位置控制）。',
        cap: '点一下，一步一步看。', glow: 1,
        beats: [
          { click: true, on: ['.x-sp', '.x-s1', '.x-pp', '.x-vsp'], focus: { t: '.x-pp', label: '位置环' }, fn: (c, inst) => fly(c.root, '.px1', inst), cap: '<b>位置环只有 P</b>：高度差 1 m → 要 1 m/s 的速度（MPC_Z_P = 1.0）。' },
          { click: true, on: ['.x-s2', '.x-vp'], focus: { t: '.x-vp', label: '速度环' }, fn: (c, inst) => fly(c.root, ['.px2', '.px3'], inst), cap: '<b>速度环是 PID</b>：P 4.0、I 2.0、D 出厂为 0，输出想要的加速度。' },
          { click: true, on: ['.x-ff'], focus: { t: '.x-ff', label: '悬停推力' }, fn: (c, inst) => fly(c.root, '.px4', inst), cap: '<b>悬停推力是前馈</b>：和本章的 m·g 一样，飞行中还会自动估计修正。' },
          { click: true, on: ['.x-est'], focus: { t: '.x-est', label: 'EKF2' }, fn: (c, inst) => fly(c.root, ['.px5', '.px6'], inst), cap: '<b>测量来自 EKF2</b>（PX4 的状态估计模块，把各传感器融合成位置、速度，第 5 章）：高度进位置环，速度进速度环。' }] },
      { id: 'px4par', kick: '出厂参数', say: 'PX4 的出厂值，和本章的 Kp 6、Kd 4 是同一个量级。', small: 1, toc: 'PX4 出厂参数',
        sub: '<b>参数</b>就是飞控里可以改的数，在地面站软件里直接改。竖直方向出厂：高度差 1 m → 要 1 m/s（MPC_Z_P）；速度差 1 m/s → 要 4 m/s² 的加速度（_P_ACC）；再加 I 和 D。折合成本章的写法：1.0 × 4.0 = 4 /s² 乘高度误差、4 /s 乘速度。',
        read: [ro('MPC_Z_P', 1, 1, '', 'acc'), ro('MPC_Z_VEL_P_ACC', 4, 1, '', 'acc'), ro('MPC_Z_VEL_I_ACC', 2, 1, '', 'ok'), ro('MPC_Z_VEL_D_ACC', 0, 1, '', 'b')],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, show: '.r2' }, { at: 2.2, show: '.r3' }],
        more: [{ t: 'PX4 速度环原理图和出厂参数（v1.18）', html: img('px4_mc_velocity_diagram.png', 'PX4 速度环 PID 原理图', 'PX4 官方的速度环原理图：P、I 作用在速度误差 Δv 上，D 作用在低通滤波后的速度测量上。Image: PX4 User Guide, CC BY 4.0', 571, 1) +
          K.tex(TX_PX4, { display: true }) + `<p>Δv 是速度误差（想要的速度 − 测到的速度），v̇ 是速度的变化率（加速度）。</p>
<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>出厂值</th><th>意思</th></tr>
<tr><td><span class="mono">MPC_Z_P</span></td><td>1.0</td><td>高度差 1 m → 要 1 m/s 的速度</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_P_ACC</span></td><td>4.0</td><td>速度差 1 m/s → 要 4 m/s² 的加速度</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_I_ACC</span></td><td>2.0</td><td>速度误差的积分</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_D_ACC</span></td><td>0.0</td><td>竖直方向默认不用 D</td></tr>
<tr><td><span class="mono">MPC_XY_P</span> / <span class="mono">MPC_XY_VEL_P_ACC</span> / <span class="mono">_I_ACC</span> / <span class="mono">_D_ACC</span></td><td>0.95 / 1.8 / 0.4 / 0.2</td><td>水平方向的同一套</td></tr>
<tr><td><span class="mono">MPC_THR_HOVER</span></td><td>0.5</td><td>悬停油门的初值（前馈），飞行中由悬停推力估计器修正</td></tr>
</table></div>
<p>同一个时刻（误差 0.3 m，正以 0.4 m/s 上升）：速度目标 0.3 m/s，速度误差 −0.1 m/s，P 部分给 −0.4 m/s²；按悬停油门 0.51 换算成油门约 0.51 × (1 − 0.4/9.81) ≈ 0.489（近似，忽略油门和推力的非线性）。</p>` },
        { t: 'PX4 怎么防积分饱和', html: `<p><b>防积分饱和</b>（PositionControl.cpp）：竖直速度积分限制在 ±g 以内；推力顶到上下限时竖直积分停止累加；水平方向用“跟踪式”抗饱和；飞机还没起飞时积分清零（MulticopterPositionControl.cpp）。角速度环（mc_rate_control，第 8 章细讲）也是 PID：<span class="mono">MC_ROLLRATE_P / I / D</span> 出厂 0.15 / 0.2 / 0.003，积分上限 <span class="mono">MC_RR_INT_LIM</span> 0.3，在地上不积分，电机饱和时不往饱和的方向积分。</p>
<p>以上核对自 PX4 v1.18 源码：mc_pos_control 的参数文件和 PositionControl.cpp，lib/rate_control/rate_control.cpp，mc_rate_control_params.yaml。</p>` }] },

      /* ---------- 下一章 ---------- */
      { sec: '下一章：一环套一环', id: 'next', kick: '往后看', say: '高度用一个 PID 就够；水平要先倾斜，于是环套环。', small: 1, toc: '下一章：环套环',
        fig: figNext, figCap: '左：这一章，一个 PID 从高度误差直接算总推力。右：第 8 章，水平运动要先倾斜（第 3 章），所以位置环、姿态环、角速度环一层套一层，每个环都是 P 或 PID。',
        sub: '这一章的 P、I、D 是所有环的共同“零件”。第 8 章回答：为什么要级联、每个环多快、PX4 每个环用 P 还是 PID。' },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '只用 P 的时候，无人机上下一直晃，停不下来。最该加的是哪一项？',
        o: ['把 P 再调大', 'D：负责刹车', 'I：负责记账', '把目标调低'], a: 1,
        e: 'P 只会把它往目标拉，到了目标附近速度还很大，于是冲过头。D 看速度，冲得快时反着推，相当于刹车。容易选的“把 P 调大”只会拉得更猛、晃得更凶（@{rwP}）。',
        w: { 0: '把 P 调大，拉得更猛、晃得更凶，还是停不下来。', 2: 'I 管的是“一直差一截”，不管刹车。', 3: '目标低一点，飞机照样到了目标就冲过头。' },
        h: '到目标时速度还很大，谁来让它减速？看@{D}。', st: { cam: 'hero' } },
      { type: 'quiz', q: '用 Kp = 6、Kd = 4（不用 I）：误差 0.3 m，正以 0.4 m/s 上升。括号里算出的加速度是多少？',
        o: ['+3.4 m/s²', '+1.8 m/s²', '+0.2 m/s²', '−1.6 m/s²'], a: 2,
        e: 'P 项 6 × 0.3 = 1.8，D 项 −4 × 0.4 = −1.6，相加 +0.2 m/s²。容易选的 +3.4 是把 D 的符号弄反了：D 是反着速度推的，正在上升时它往下。再乘质量、加上前馈 m·g，才是推力指令。',
        w: { 0: '+3.4 是把 D 的符号弄反了（1.8 + 1.6）：正在上升时，D 往下推。', 1: '+1.8 只有 P 项，漏了 D 项。', 3: '−1.6 只有 D 项，漏了 P 项。' },
        h: 'P 项和 D 项分别算出来，注意 D 的符号（@{walk}）。', st: { cam: 'hero' } },
      { type: 'quiz', q: '挂上物体以后，高度一直比目标低一截。靠哪一项把它消掉？',
        o: ['P', 'D', 'I', '把目标设低一点'], a: 2,
        e: '误差一直在，积分就一直累加，推力越补越多，直到误差归零。代价是需要时间（这里约 3 秒）。容易选的 P 不行：P 要有误差才出力，所以总留一截。',
        w: { 0: 'P 要有误差才出力，所以总留一截（低约 30 cm）。', 1: 'D 只看速度，稳住后速度为 0，D 不出力。', 3: '这只是把“目标”改了，飞机还是比新目标低一截，问题没解决。' },
        h: '哪一项会“越攒越多”？看@{Ifig}。', st: { cam: 'hero', ldA: 1, wt: 1, totA: 1, tot: W } },
      { type: 'quiz', q: '为什么要单独加一个“悬停推力 m·g”的前馈？',
        o: ['重力事先就知道，没必要等出现误差再去补', '为了让电机少发热', '为了让 D 项更大', '没什么用，P 会自己补上'], a: 0,
        e: '关掉前馈，P 要靠 9.81 ÷ 6 ≈ 1.6 m 的误差来“挣”这份推力，飞机会一直落到地上（@{noff}）。事先知道又能算准的力，用前馈直接给。容易选的“P 会自己补上”：P 要有误差才出力，而 1.5 m 高的目标给不出 1.6 m 的误差。',
        w: { 1: '前馈和电机发热没有关系。', 2: '前馈是加在推力上的一项，和 D 项没有关系。', 3: 'P 要有误差才出力，而 1.5 m 高的目标给不出 1.6 m 的误差，补不上。' },
        h: '没有前馈，26.88 N 全要靠 P 项：需要多大的误差？', st: { cam: 'hero' } },
      { type: 'quiz', q: '把 Kp 调到 40，反而晃得更厉害。根本原因是什么？',
        o: ['传感器坏了', '电机有延迟，推力上来时已经冲过头', '重力变大了', '积分太大'], a: 1,
        e: '指令要过约 30 ms 才变成真推力。增益越大，每次修正越猛，延迟造成的过冲越大，于是一直晃。延迟和噪声是限制增益的主要原因。容易选的“积分太大”不对：这一题没有用 I（Ki = 0）。',
        w: { 0: '这个模型里传感器是准的，没有噪声。', 2: '重力不会变。', 3: '这一题没有用 I（Ki = 0）。' },
        h: '看@{hot}：Kp 40 的曲线为什么停不下来？', st: { cam: 'hero' } },
      { type: 'quiz', q: '飞机被拴在地上 3 秒，松开后猛冲到 4 米多。这叫什么？怎么防？',
        o: ['D 太小；把 D 调大', '积分饱和；给积分限幅、推力顶到头或在地上时停止积分', '前馈太大；关掉前馈', 'P 太小；把 P 调大'], a: 1,
        e: '被卡住时误差一直在，积分照样累加（这里攒到 18 m/s²），松开后要很久才“还”完。PX4 的做法：竖直积分限在 ±g，推力饱和时停止积分，起飞前清零。容易选的“D 太小”只会让它冲过头一点，不会冲到 4 米多。',
        w: { 0: 'D 太小只会让它冲过头一点，不会冲到 4 米多。', 2: '前馈是 m·g，关掉它飞机反而会落到地上。', 3: 'P 调大只会晃得更凶，和“拴住时攒的积分”无关。' },
        h: '看@{wind}：被拴住的 3 秒里，哪一项一直在变大？', st: { cam: 'hero' } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 7 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>反馈 = 测 → 比 → 算 → 推</b>，每秒上百次地盯着误差改。', '<b>P 拉，D 刹，I 补</b>：P 看误差，D 看速度，I 看误差的累计。', '<b>已知的力用前馈给</b>；延迟和噪声限制增益，积分要防饱和。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems: An Introduction for Scientists and Engineers</i>. Princeton University Press. 第 1 章和 PID 一章。作者主页可免费下载。</li>
<li>K. J. Åström, T. Hägglund, 2006. <i>Advanced PID Control</i>. ISA. 积分饱和、微分滤波、调参方法。</li>
<li>PX4 User Guide: Controller Diagrams。<span class="mono">docs.px4.io/main/en/flight_stack/controller_diagrams.html</span>（PX4 每个环的原理图）。</li>
<li>PX4 User Guide: Multicopter PID Tuning Guide。<span class="mono">docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html</span>（真机上怎么一步步调）。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼上的 PID 和级联。</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}速度环原理图：PX4 User Guide，CC BY 4.0，未修改。公式排版：KaTeX（MIT）。</p>` }] },
    ],
  });
})();
