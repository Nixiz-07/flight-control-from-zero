/* 第 11 章 · 反馈线性化与 NDI — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c11film.md).
   Content source: src/c11.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c11.md,
   tests_basics/c11b/numbers.js.  Every number on screen is recomputed in tests_visual/films/c11/numbers.mjs with the same models.

   Numbers: W = 2.74 × 9.81 = 26.88 N, T_max = 1.95 W = 52.41 N (13.10 N per rotor), hover 51 %.
   Altitude inversion T = m (g + a) / (cos φ cos θ): 0° 26.88 N, 30° 31.04 N (59 %), 40° 35.09 N (67 %), 45° 38.01 N (73 %),
   60° 53.76 N (103 % > max); max tilt arccos(1 / 1.95) = 59.1°; 30° + 2 m/s² up 37.37 N (71 %); roll 20° + pitch 20° 30.44 N.
   Hop 4 m (side-view model below): linear (hover-designed) controller tilts 44° and drops 24 cm, inversion 1 cm.
   Altitude step 1.0 -> 1.5 m at held tilt 0 / 30 / 45°: inversion all 1.50 m; without: 1.50 / 1.25 / 0.82 m.
   Walkthrough: a_des = 6 × 0.3 − 4 × 0.4 = 0.2 m/s²; m (g + a) = 27.43 N; ÷ cos 30° = 31.67 N (60 %); linear: 23.75 N up ->
   −1.14 m/s²; rotation 0.03 × 16.7 = 0.50 N·m -> 2.0 N per side (arm 0.25 m); gyro p 1, r 2 rad/s -> 0.037 N·m, 1.69 rad/s².
   Mass error +20 % (3.29 kg): −1.64 m/s² at first, settles 9.81 × 0.2 ÷ 6 = 0.33 m low; wind 3 N -> 27 cm sideways. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const G = K.g, M = 2.74, W = M * G, TMAX = 1.95 * W, F1 = TMAX / 4, IY = 0.03, ARM = 0.25, TAU = 0.03, H = 0.002;
  const JX = 0.0217, JZ = 0.040;
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), D = r => r * 180 / PI, R = d => d * PI / 180, cosd = d => Math.cos(R(d));
  const pc = v => (v / TMAX * 100).toFixed(0);
  const Tinv = (a, th) => M * (G + a) / cosd(th);            /* altitude inversion, one tilt angle */
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const MAXTILT = D(Math.acos(W / TMAX));

  /* ---------------- the side-view model (the same as src/c11.js and the demo) ----------------
     outer PD -> wanted acceleration; inversion: F = m (a + g e_z) -> tilt atan2(Fx, Fz), thrust Fz / cos(current tilt);
     linear (designed at hover, like an LQR): tilt = a_x / g, thrust = m (g + a_z).
     attitude: wanted angular acceleration 25 (w_des − w), w_des = 8 (th_des − th) (limit 7 rad/s), torque = J_model × that. */
  function makeSim(o) {
    const s = {};
    s.reset = () => { Object.assign(s, { x: -2, z: 2, vx: 0, vz: 0, th: 0, w: 0, Mo: 0, t: 0, thd: 0 }); s.T = M * (1 + (o.dm || 0)) * G; };
    s.reset();
    s.step = (xr, zr) => {
      const mt = M * (1 + (o.dm || 0)), Ihat = IY * (o.jf || 1);
      const ax = K.clamp(4 * (xr - s.x) - 3.2 * s.vx, -8, 8), az = 6 * (zr - s.z) - 4 * s.vz;
      let thd, Tc;
      if (o.inv) { thd = K.clamp(Math.atan2(M * ax, M * (G + az)), -R(45), R(45)); Tc = M * (G + az) / Math.cos(s.th); }
      else { thd = K.clamp(ax / G, -R(45), R(45)); Tc = M * (G + az); }
      const wd = K.clamp(8 * (thd - s.th), -7, 7), Mc = Ihat * 25 * (wd - s.w);
      const a = Math.min(1, H / TAU); s.T += (K.clamp(Tc, 0, TMAX) - s.T) * a;
      const Mm = ARM * Math.max(0.3, Math.min(s.T, TMAX - s.T)); s.Mo += (K.clamp(Mc, -Mm, Mm) - s.Mo) * a;
      s.vx += (s.T * Math.sin(s.th) + (o.wind || 0)) / mt * H; s.vz += (s.T * Math.cos(s.th) / mt - G) * H; s.w += s.Mo / IY * H;
      s.x += s.vx * H; s.z += s.vz * H; s.th += s.w * H; s.t += H; s.thd = thd;
    };
    return s;
  }
  /* offline: one 4 m hop (x −2 -> +2) at 2 m height */
  function hop(o, dur) {
    const s = makeSim(o), pts = [[0, s.z]]; let zmin = 9, thmax = 0;
    for (let n = 1; n <= Math.round(dur / H); n++) { s.step(2, 2); zmin = Math.min(zmin, s.z); thmax = Math.max(thmax, Math.abs(s.th)); if (n % 10 === 0) pts.push([n * H, s.z]); }
    return { pts, zmin, thmax: D(thmax) };
  }
  const HOPL = hop({ inv: 0 }, 5), HOPI = hop({ inv: 1 }, 5);
  const DROPL = (2 - HOPL.zmin) * 100, DROPI = (2 - HOPI.zmin) * 100, THL = HOPL.thmax;
  /* altitude step 1.0 -> 1.5 m at a held tilt, inversion or not */
  function vstep(th, inv, dur) {
    let z = 1.0, v = 0, T = W / cosd(th); const c = cosd(th), pts = [[0, z]];
    for (let n = 1; n <= Math.round(dur / H); n++) {
      const a = 6 * (1.5 - z) - 4 * v, Tc = K.clamp(inv ? M * (G + a) / c : M * (G + a), 0, TMAX);
      T += (Tc - T) * Math.min(1, H / TAU); v += (T * c / M - G) * H; z += v * H;
      if (n % 10 === 0) pts.push([n * H, z]);
    }
    return pts;
  }
  const VS = {}; [0, 30, 45].forEach(th => { VS['i' + th] = vstep(th, 1, 6); VS['l' + th] = vstep(th, 0, 6); });
  const endZ = p => p[p.length - 1][1];
  const LOW30 = (1.5 - endZ(VS.l30)) * 100, LOW45 = (1.5 - endZ(VS.l45)) * 100;

  /* walkthrough numbers (chapter 7's state: 0.3 m below the target, rising at 0.4 m/s; tilt 30°) */
  const ADES = 6 * 0.3 - 4 * 0.4, TLIN = M * (G + ADES), TWALK = TLIN / cosd(30), ALIN = TLIN * cosd(30) / M - G;
  const TAUW = IY * 16.7, DF = TAUW / ARM;
  const GY = r => r * (JZ - JX);                                 /* pitch part of ω × Jω for roll rate 1 rad/s, yaw rate r */
  const MBIG = 1.2 * M, AMASS = W / MBIG - G, EMASS = G * 0.2 / 6, EWIND = 3 / (M * 4);
  const EMC = Math.round(EMASS * 100);

  /* ---------------- figures (≤ 560 units wide, text ≥ 12 px) ---------------- */
  /* response plot 540 × 250 */
  function resp(o) {
    const PW = o.w || 540, X0 = 44, X1 = PW - 8, Y0 = 26, Y1 = 224;
    const X = t => X0 + (t - o.x[0]) / (o.x[1] - o.x[0]) * (X1 - X0), Y = v => Y1 - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (Y1 - Y0);
    const b = S.plot(0, 0, PW, 250, { title: o.title, x: o.x, y: o.y, xu: 's', xt: o.xt, yt: o.yt, series: o.series, hl: o.hl || [] });
    return S.svg(PW, 250, b + (o.ann ? o.ann(X, Y) : ''), o.label || o.title);
  }

  /* three places where "double in, double out" fails (540 × 300) */
  const figNL = (() => {
    const px = 26, py = 40, pw = 170, ph = 120;
    const X = n => px + n * pw, Y = v => py + ph - v * ph;
    const axes = `<line x1="${X(0)}" y1="${Y(0)}" x2="${X(1.06)}" y2="${Y(0)}" class="sv-l-ink" style="stroke-width:1"/><line x1="${X(0)}" y1="${Y(0)}" x2="${X(0)}" y2="${Y(1.1)}" class="sv-l-ink" style="stroke-width:1"/>` +
      S.text(X(0.5), Y(0) + 20, '输入（如电机转速 n）', 'sv-s') + S.text(X(0) + 4, Y(1.1) - 6, '输出（推力）', 'sv-s', 'start');
    const lin = `<line x1="${X(0)}" y1="${Y(0)}" x2="${X(1)}" y2="${Y(0.62)}" class="sv-l-b" style="stroke-width:2.5"/>` + S.text(X(1) + 4, Y(0.62) + 4, '线性', 'sv-nb', 'start');
    const sq = `<polyline points="${Array.from({ length: 21 }, (_, i) => { const n = i / 20; return X(n).toFixed(1) + ',' + Y(n * n).toFixed(1); }).join(' ')}" class="sv-l-acc" style="fill:none;stroke-width:2.5"/>` + S.text(X(1) + 4, Y(1) + 10, 'T ∝ n²', 'sv-n', 'start');
    const cx = 360, cy = 175, th = 32, Lt = 125, ex = cx + Lt * Math.sin(R(th)), ey = cy - Lt * Math.cos(R(th));
    const rr = 74, rx = cx + rr * Math.cos(R(th)), ry = cy + rr * Math.sin(R(th));
    const quad = S.quad(cx, cy, th, rr, {});
    const tilt = `<line x1="${cx}" y1="${cy - 6}" x2="${ex.toFixed(1)}" y2="${ey.toFixed(1)}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` + S.text(ex + 8, ey + 6, '推力 T', 'sv-n', 'start') +
      `<line x1="${cx}" y1="${cy - 6}" x2="${cx}" y2="${ey.toFixed(1)}" class="sv-l-warn" stroke-dasharray="5 4" style="stroke-width:2.2" marker-end="url(#AH-warn)"/>` +
      S.text(cx - 10, ey + 14, '向上只剩', 'sv-s warn', 'end') + S.text(cx - 10, ey + 32, 'T·cosθ', 'sv-nw', 'end');
    const rot = `<circle cx="${rx.toFixed(1)}" cy="${(ry - 16).toFixed(1)}" r="10" class="sv-l-acc" style="fill:none;stroke-width:2"/>` +
      S.text(rx + 16, ry - 30, '转速 n 加倍', 'sv-s acc', 'start') + S.text(rx + 16, ry - 12, '→ 推力 ×4', 'sv-n', 'start');
    const gyro = `<path d="M${cx - 110} ${cy + 58} A 105 30 0 0 0 ${cx + 50} ${cy + 80}" class="sv-l-bad" style="fill:none;stroke-width:2.2" marker-end="url(#AH-bad)"/>` +
      S.text(cx - 125, cy + 112, 'ω × Jω：同时绕两根轴转，会互相“拐”', 'sv-s bad', 'start');
    return S.svg(540, 300, g('p-axes', axes) + g('p-lin', lin) + g('p-sq', sq) + g('q-body', quad) + g('q-tilt', tilt) + g('q-rot', rot) + g('q-gyro', gyro),
      '线性与非线性：推力倾斜、推力与转速平方、陀螺项');
  })();

  /* the inversion block diagram (540 × 262) */
  const figInv = S.svg(540, 262,
    g('n-out', S.box(4, 40, 100, 60, '外环', 'PD / LQR', 'px')) +
    g('a-ad', S.arrow(104, 70, 146, 70, { c: 'warn' }) + S.text(125, 28, 'a 想要', 'sv-s warn')) +
    g('n-inv', S.box(148, 34, 124, 72, '用模型反算', 'm、J、倾角', 'hl')) +
    g('a-u', S.arrow(272, 70, 306, 70, { c: 'acc' }) + S.text(289, 28, 'T、τ', 'sv-n')) +
    g('n-pl', S.box(308, 34, 124, 72, '真实飞机', '第 4 章的方程')) +
    g('a-a', S.arrow(432, 70, 474, 70, { c: 'acc' }) + S.text(484, 74, 'a 实际', 'sv-n', 'start')) +
    g('a-fb', S.path([[370, 106], [370, 146], [210, 146], [210, 110]], { c: 'b', dash: 1 }) + S.text(290, 164, '测到的倾角、角速度送回反算', 'sv-s b')) +
    g('n-eq', `<rect x="138" y="20" width="304" height="160" rx="12" fill="none" stroke-dasharray="7 5" style="stroke:var(--ok);fill:none;stroke-width:1.6"/>` +
      S.text(290, 202, '模型准时，这两块合起来：想要多少加速度，就来多少', 'sv-t')) +
    S.text(270, 244, '外环眼里只剩一个最简单的系统，于是一组固定增益处处好用', 'sv-s acc'),
    '动态逆：外环给想要的加速度，反算块用模型算出推力和力矩，真实飞机产生的加速度正好等于想要的');

  /* hop: height during a 4 m sideways flight, linear vs inversion */
  const figHop = resp({ title: '横飞 4 m 时的高度（m），目标一直是 2 m', x: [0, 5], y: [1.7, 2.06], xt: [0, 1, 2, 3, 4, 5], yt: [1.7, 1.8, 1.9, 2],
    hl: [{ v: 2, c: 'warn', label: '目标 2 m' }],
    series: [{ pts: HOPL.pts, c: 'b', label: '线性版' }, { pts: HOPI.pts, c: 'acc', label: '动态逆' }],
    ann: (X, Y) => { const p = HOPL.pts.reduce((a, q) => q[1] < a[1] ? q : a);
      return g('h-min', `<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[1]).toFixed(1)}" r="5" class="sv-fill-b"/>` + S.text(X(p[0]) + 10, Y(p[1]) + 4, `掉了 ${DROPL.toFixed(0)} cm`, 'sv-nb', 'start')) +
        g('h-inv', S.text(X(3.2), Y(1.985) + 18, `动态逆：只差 ${DROPI.toFixed(0)} cm`, 'sv-s acc', 'start')); } });

  /* feedback linearization: altitude step at held tilts, with / without inversion */
  const figFL = inv => resp({ w: 380, title: inv ? '反算：÷ cosθ' : '不反算', x: [0, 6], y: [0.7, 1.6],
    xt: [0, 2, 4, 6], yt: [0.8, 1, 1.2, 1.5], hl: [{ v: 1.5, c: 'warn' }],
    series: [{ pts: VS[(inv ? 'i' : 'l') + 0], c: 'acc', label: '0°' }, { pts: VS[(inv ? 'i' : 'l') + 30], c: 'b', label: '30°' }, { pts: VS[(inv ? 'i' : 'l') + 45], c: 'bad', dash: inv ? 1 : 0, label: '45°' }],
    ann: (X, Y) => inv ? S.text(X(1.6), Y(1.12), '三条线叠在一起', 'sv-s acc', 'start')
      : S.text(X(5.9), Y(endZ(VS.l30)) + 18, `停在 ${f2(endZ(VS.l30))} m`, 'sv-s b', 'end') + S.text(X(5.9), Y(endZ(VS.l45)) - 8, `停在 ${f2(endZ(VS.l45))} m`, 'sv-s bad', 'end') });

  /* what to do about model error (540 × 290) */
  const figFix = S.svg(540, 290,
    g('x-top', S.box(150, 6, 240, 54, '模型不准 → 留下误差', '质量、惯量、风……', 'dim')) +
    S.arrow(200, 60, 92, 104, {}) + S.arrow(270, 60, 270, 104, {}) + S.arrow(340, 60, 448, 104, {}) +
    g('x-int', S.box(4, 106, 172, 96, '① 积分\n（第 7 章）', '攒着误差慢慢补')) +
    g('x-est', S.box(184, 106, 172, 96, '② 估计看不见的力\n（第 14 章）', '算出来再减掉', 'b')) +
    g('x-indi', S.box(364, 106, 172, 96, '③ INDI\n（第 15 章）', '用测到的加速度', 'hl')) +
    S.text(270, 232, '三条路都保留本章的反算骨架，', 'sv-s acc') + S.text(270, 252, '只把“模型里不准的那部分”换成测量或估计', 'sv-s acc'),
    '模型不准时的三种补救');

  /* walkthrough drawer (820 × 230 steps, the same as src/c11.js) */
  const sceneW = (th, note) => `<line x1="20" y1="200" x2="300" y2="200" class="sv-l-grid"/>` +
    `<line x1="20" y1="60" x2="300" y2="60" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(24, 52, '目标 1.5 m', 'sv-s warn', 'start') +
    S.quad(150, 93, th, 44, {}) + S.text(100, 98, '1.2 m', 'sv-n', 'end') + (note || '');
  const eq = lines => lines.map((l, i) => S.text(360, 50 + i * 34, l[0], l[1] || 'sv-t', 'start')).join('');
  const barW = (T, c, lab) => { const w = 380 * Math.min(1, T / TMAX); return `<rect x="360" y="176" width="380" height="22" rx="4" class="sv-box"/><rect x="360" y="176" width="${w.toFixed(1)}" height="22" rx="4" class="sv-fill-${c}" opacity=".6"/>` +
    `<line x1="${(360 + 380 * W / TMAX).toFixed(1)}" y1="170" x2="${(360 + 380 * W / TMAX).toFixed(1)}" y2="204" class="sv-l-soft" stroke-dasharray="3 3"/>` + S.text(750, 192, lab, 'sv-s', 'start'); };
  /* each step: the side view on top, the numbers below (480 wide, readable in the drawer and on phones) */
  const st2 = (a, b, label) => S.svg(480, 420, a + `<g transform="translate(-340 214)">${b}</g>`, label);
  const vUp = S.arrow(230, 110, 230, 70, { c: 'b', label: '0.4 m/s', side: 'right' });
  const walk = [
    { svg: st2(sceneW(30, vUp), eq([['想要的加速度 = Kp × 误差 − Kd × 速度'], [`= 6 × 0.3 − 4 × 0.4 = +${f1(ADES)} m/s²`, 'sv-nw'], ['（第 7 章的 PD，这里只决定“要多少加速度”）', 'sv-s']]), '想要的加速度'),
      t: `<b>外环</b>：PD（K<sub>p</sub> 6、K<sub>d</sub> 4）只算想要的加速度：6 × 0.3 − 4 × 0.4 = <b>+${f1(ADES)} m/s²</b>。` },
    { svg: st2(sceneW(30, vUp), eq([[`m(g + a) = 2.74 × ${f2(G + ADES)} = ${f2(TLIN)} N`], [`÷ cos30° (0.866) = ${f2(TWALK)} N`, 'sv-n'], ['倾斜时只有 cosθ 那部分向上，所以先除掉', 'sv-s']]) + barW(TWALK, 'acc', `${pc(TWALK)}%`), '反算推力'),
      t: `<b>反算推力</b>：m(g + a) = <b>${f2(TLIN)} N</b>，除以 cos30° 得 <b>${f2(TWALK)} N</b>，约占最大推力 ${pc(TWALK)}%。` },
    { svg: st2(sceneW(30, S.arrow(230, 70, 230, 120, { c: 'bad', label: '往下', side: 'right' })), eq([[`不除 cos：推力 ${f2(TLIN)} N`, 'sv-nb'], [`向上 ${f2(TLIN)} × 0.866 = ${f2(TLIN * cosd(30))} N < 重力 ${f2(W)} N`, 'sv-t'], [`实际加速度 ${f2(ALIN)} m/s²：想升，反而在掉`, 'sv-s bad']]) + barW(TLIN, 'b', `${pc(TLIN)}%`), '线性版'),
      t: `<b>对比线性版</b>：只给 <b>${f2(TLIN)} N</b>，向上只有 ${f2(TLIN * cosd(30))} N，实际加速度 <b>${f2(ALIN)} m/s²</b>：想升反而掉。` },
    { svg: st2(S.quad(150, 120, 0, 70, { fl: 30, fr: 50 }) + S.text(80, 60, '−1.0 N', 'sv-nb') + S.text(220, 40, '+1.0 N', 'sv-n') +
        `<path d="M95 165 A 60 30 0 0 0 205 165" class="sv-l-warn" style="fill:none;stroke-width:2.2" marker-end="url(#AH-warn)"/>`, eq([['转动也一样：假设姿态环想要角加速度 16.7 rad/s²'], [`力矩 = J × 角加速度 = 0.03 × 16.7 = ${f2(TAUW)} N·m`, 'sv-n'], [`两侧推力差 = ${f2(TAUW)} ÷ 0.25 m = ${f1(DF)} N`, 'sv-n'], ['（侧视简化模型，J = 0.03 kg·m²，第 4 章）', 'sv-s']]), '转动反算'),
      t: `<b>转动反算</b>：假设姿态环想要角加速度 16.7 rad/s²，力矩 0.03 × 16.7 = <b>${f2(TAUW)} N·m</b>，两侧推力差 <b>${f1(DF)} N</b>。` },
    { svg: st2(S.quad(150, 120, 0, 70, {}) + `<ellipse cx="150" cy="120" rx="110" ry="26" class="sv-l-b" style="fill:none;stroke-width:1.8" stroke-dasharray="5 4"/>` +
        S.text(150, 172, '同时：滚转 1 rad/s + 偏航 2 rad/s', 'sv-s b'), eq([['三维时还多一项陀螺项 ω × Jω'], [`(0.040 − 0.0217) × 1 × 2 = ${GY(2).toFixed(3)} N·m（俯仰）`, 'sv-n'], [`不补：俯仰角加速度多 ${f2(GY(2) / JX)} rad/s²`, 'sv-s bad'], ['反算时把它加进力矩，正好抵消', 'sv-s acc']]), '陀螺项'),
      t: `<b>陀螺项</b>：滚转 1、偏航 2 rad/s 时多出 <b>${GY(2).toFixed(3)} N·m</b>；不补，俯仰角加速度多出 <b>${f2(GY(2) / JX)} rad/s²</b>（机头越抬越快）。` },
    { svg: st2(sceneW(0, S.text(150, 150, '实际 3.29 kg', 'sv-s bad')), eq([['模型说 2.74 kg，实际 3.29 kg（+20%）'], [`悬停给 ${f2(W)} N ÷ 3.29 kg − 9.81 = ${f2(AMASS)} m/s²`, 'sv-s bad'], ['反算“以为”的和真实发生的不一样了', 'sv-s']]), '模型错了'),
      t: `<b>模型错了</b>：其实是 3.29 kg。悬停给 ${f2(W)} N，实际加速度 <b>${f2(AMASS)} m/s²</b>，往下掉。` },
    { svg: st2(`<line x1="20" y1="200" x2="300" y2="200" class="sv-l-grid"/><line x1="20" y1="60" x2="300" y2="60" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(24, 52, '目标', 'sv-s warn', 'start') +
        S.quad(150, 60 + EMASS * 300, 0, 44, {}) + S.arrow(250, 62, 250, 60 + EMASS * 300 - 2, { c: 'bad', label: `低 ${EMC} cm`, side: 'right' }), eq([['多出的重量只能靠 PD 的 P 项“挣”出来'], [`2.74 × 6 × 误差 = 3.29 × 9.81 − ${f2(W)}`, 'sv-t'], [`误差 = 9.81 × 0.2 ÷ 6 ≈ ${f2(EMASS)} m`, 'sv-s bad'], ['模型不准 → 留下误差（第 14、15 章来补）', 'sv-s']]), '稳态误差'),
      t: `<b>留下误差</b>：多出的 ${f2(MBIG * G - W)} N 只能靠 P 项，误差 = 9.81 × 0.2 ÷ 6 ≈ <b>${f2(EMASS)} m</b>，一直低一截（第 7 章的稳态误差）。` },
  ];

  /* ---------------- demos ---------------- */
  /* 1 · tilt slider on the shared 3D stage: thrust = m (g + a) / cos θ, thrust bar, red beyond 52.4 N */
  function tiltDemo(box, api) {
    const d = K.demo(box, '动手', '倾斜越多，推力越大', '');
    const tl = K.telemetry(d, [{ key: 'T', label: '要的推力', unit: 'N', fmt: v => v.toFixed(2) },
      { key: 'P', label: '占最大推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 110], warn: v => v > 100 ? 'bad' : v > 85 ? 'warn' : 'ok' },
      { key: 'U', label: '其中向上的', unit: 'N', fmt: v => v.toFixed(2) }]);
    const ctl = K.box(d, 'controls'), seen = new Set();
    let th = 0, a = 0;
    const upd = () => {
      const T = Tinv(a, th), over = T > TMAX + 1e-9;
      api.set({ roll: th, ad: a, tot: T, f1: T / 4, f2: T / 4, f3: T / 4, f4: T / 4 });
      tl.set({ T, P: T / TMAX * 100, U: T * cosd(th) });
      if (over) seen.add('over'); if (a === 2 && th === 30) seen.add('a2');
      if (seen.has('over')) api.done(`看到了：倾角超过约 ${f1(MAXTILT)}°，要的推力比最大 52.4 N 还多（箭头变红，比半透明的“开满”箭头还长）。反算算得出来，电机给不了。`);
    };
    K.slider(ctl, { id: 'f11-tilt', label: '倾角 θ', min: 0, max: 65, step: 1, value: 0, fmt: v => v + '°', on: v => { th = v; upd(); } });
    K.seg(ctl, { label: '想要的竖直加速度', options: [['0', '0（悬停）'], ['2', '+2 m/s²（上升）']], value: '0', on: v => { a = +v; upd(); } });
    K.box(d, 'legend', '三维图：粗箭头 = 总推力（青色；超过最大推力时变红），蓝箭头 = 它向上的部分，红色向下 = 重量 26.9 N。四根细箭头 = 每个桨的推力，半透明的长箭头 = 每个桨开满（13.1 N）。');
    K.box(d, 'assume', '<b>简化：</b>只看力，飞机不会真的动；推力 = m(g + a) ÷ cosθ，示例飞机 2.74 kg、最大推力 52.4 N。');
    upd();
  }

  /* 2 · gyro term on the shared 3D stage: roll rate 1 rad/s, yaw rate slider */
  function gyroDemo(box, api) {
    const d = K.demo(box, '动手', '陀螺项有多大', '');
    const tl = K.telemetry(d, [{ key: 'p', label: '滚转 p', unit: 'rad/s', fmt: v => v.toFixed(1) }, { key: 'r', label: '偏航 r', unit: 'rad/s', fmt: v => v.toFixed(1) },
      { key: 'gy', label: '陀螺项（俯仰）', unit: 'N·m', fmt: v => v.toFixed(3) }, { key: 'qd', label: '不补：机头多抬', unit: 'rad/s²', fmt: v => v.toFixed(2) }]);
    const ctl = K.box(d, 'controls'), seen = new Set();
    const upd = r => { const gy = GY(r); api.set({ rr: r, gyA: 1 }); tl.set({ p: 1, r, gy, qd: gy / JX }); seen.add(Math.round(r * 10));
      if (seen.has(0) && seen.has(30)) api.done(`看到了：r = 0 时没有陀螺项；r = 3 rad/s 时 ${GY(3).toFixed(3)} N·m，不补会让机头每秒多抬 ${f2(GY(3) / JX)} rad/s。`); };
    K.slider(ctl, { id: 'f11-r', label: '偏航角速度 r（滚转 p 固定 1 rad/s）', min: 0, max: 3, step: 0.1, value: 2, fmt: v => v.toFixed(1) + ' rad/s', on: upd });
    K.box(d, 'legend', '三维图：两根蓝箭头 = 正在转的两根轴（滚转轴 p 朝机头，偏航轴 r 朝上，长短表示转得多快）；红箭头 = 陀螺项，它想让机头抬起来。');
    K.box(d, 'assume', '<b>简化：</b>只算这一项力矩，飞机不会真的转。惯量取 PX4 x500 仿真模型 J = diag(0.0217, 0.0217, 0.040) kg·m²（第 4 章）。');
    upd(2);
  }

  /* 3 · feedback linearization toggle (plate) */
  function flDemo(box, api) {
    const d = K.demo(box, '动手', '反算前后：同一个 PD，三个倾角', '');
    const ctl = K.box(d, 'controls'), view = K.box(d, 'lview'), cap = K.box(d, 'legend'), seen = new Set();
    view.style.cssText = 'width:100%;max-width:460px;margin:0 auto';
    const set = v => { const inv = v === '1'; view.innerHTML = figFL(inv); if (K.glow) K.glow(view.querySelector('svg')); seen.add(v);
      cap.innerHTML = '横轴：时间（s）；纵轴：高度（m），从 1.0 m 升到 1.5 m。橙色虚线 = 目标 1.5 m；青 / 蓝 / 红 = 机身倾角 0° / 30° / 45°。' + (inv ? '同一个 PD、同一组增益，三个倾角的曲线完全一样。'
        : `倾角越大，推力越不够，最后停得越低（30° 低 ${LOW30.toFixed(0)} cm，45° 低 ${LOW45.toFixed(0)} cm）。`);
      if (seen.has('0') && seen.has('1')) api.done('看到了：不反算时三条线分开，倾角越大停得越低；反算后三条线叠成一条。'); };
    K.seg(ctl, { label: '推力怎么算', options: [['0', '不反算'], ['1', '反算：÷ cosθ']], value: '0', on: set });
    K.box(d, 'assume', '<b>简化：</b>姿态环把机身固定在 0°、30°、45°，只看高度；外环是第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4），电机约 30 ms 跟上指令，没有积分。');
    set('0');
  }

  /* 4 · model mismatch: side-view hops ±2 m (plate), the same model as src/c11.js */
  function massDemo(box, api) {
    const d = K.demo(box, '动手', '模型不准会怎样：横飞 ±2 m', '');
    const cv = K.canvas(d, 0.3, 140); if (K.glow) K.glow(cv);
    const tl = K.telemetry(d, [
      { key: 'ez', label: '高度误差', unit: 'cm', fmt: v => (Math.abs(v) < 0.5 ? 0 : v).toFixed(0), warn: v => Math.abs(v) > 15 ? 'bad' : Math.abs(v) > 5 ? 'warn' : 'ok' },
      { key: 'ex', label: '水平误差', unit: 'cm', fmt: v => v.toFixed(0) },
      { key: 'th', label: '倾角', unit: '°', fmt: v => (Math.abs(v) < 0.5 ? 0 : v).toFixed(0) },
      { key: 'T', label: '推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 100], warn: v => v > 99 ? 'bad' : v > 85 ? 'warn' : 'ok' }]);
    const cP = K.canvas(d, 0.24, 110);
    const ctl = K.box(d, 'controls');
    const P = { inv: 1, dm: 0, jf: 1, wind: 0 }, sim = makeSim(P), hb = K.buf(10);
    let xr = 2, tSw = 0, okT = 0;
    K.seg(ctl, { label: '控制器', options: [['0', '线性版'], ['1', '动态逆']], value: '1', on: v => { P.inv = +v; okT = 0; } });
    const sM = K.slider(ctl, { id: 'f11-dm', label: '真实质量比模型多（模型以为 2.74 kg）', min: -20, max: 20, step: 5, value: 0, fmt: v => (v > 0 ? '+' : '') + v + ' %', on: v => { P.dm = v / 100; okT = 0; } });
    const sJ = K.slider(ctl, { id: 'f11-jf', label: '模型里的惯量 ÷ 真实惯量', min: 0.3, max: 2, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1), on: v => { P.jf = v; } });
    const sW = K.slider(ctl, { id: 'f11-w', label: '看不见的侧风力（向右）', min: 0, max: 5, step: 0.5, value: 0, fmt: v => v.toFixed(1) + ' N', on: v => { P.wind = v; } });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '模型全对', () => { sM.set(0); sJ.set(1); sW.set(0); });
    K.btn(br, '质量 +20 %', () => { sM.set(20); }, 'primary');
    K.btn(br, '侧风 3 N', () => { sW.set(3); });
    K.btn(br, '重来', () => { sim.reset(); xr = 2; tSw = 0; hb.clear(); okT = 0; });
    K.box(d, 'legend', '上图：从侧面看，橙色虚线 = 高度目标 2 m，橙点 = 水平目标（每 5 秒在 −2 m 和 +2 m 之间换一次），格子每格 1 m。下图：高度随时间（青 = 实际，橙虚线 = 目标）。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（二维），示例飞机（推重比 1.95，电机延迟 30 ms，侧视惯量 0.03 kg·m²）；控制器直接读真实的位置、速度、倾角，没有噪声；外环是 PD（水平 4 /s²、3.2 /s，竖直 6 /s²、4 /s），没有积分；倾角限 45°；“动态逆”= 用 m(a + g) 定倾角、推力 = 竖直部分 ÷ cos(当前倾角)，“线性版”= 倾角 a/g、推力 m(g + a)；姿态用“模型惯量 × 想要的角加速度”算力矩；侧风是恒定的水平力，不计空气阻力。前面“掉了 24 cm”和“低 33 cm”都是用这个模型算的。');
    api.loop(dt => {
      K.sub(Math.min(dt, 0.05), H, () => { sim.step(xr, 2); tSw += H; if (tSw >= 5) { tSw = 0; xr = -xr; } });
      hb.push(sim.t, sim.z);
      const c = K.col(), o = cv.fit(), ctx = o.ctx, v = K.view(o.w, o.h, -3, 3, 0.9, 3.0, 10);
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
      for (let x = -3; x <= 3; x++) { ctx.beginPath(); ctx.moveTo(v.X(x), v.Y(0.9)); ctx.lineTo(v.X(x), v.Y(3)); ctx.stroke(); }
      ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-3), v.Y(2)); ctx.lineTo(v.X(3), v.Y(2)); ctx.stroke(); ctx.setLineDash([]);
      K.text(ctx, '高度目标 2 m', v.X(-2.9), v.Y(2) - 6, c.warn);
      ctx.fillStyle = c.warn; ctx.beginPath(); ctx.arc(v.X(xr), v.Y(2), 5, 0, 7); ctx.fill();
      const f = sim.T / TMAX;
      K.drawQuad(ctx, v.X(sim.x), v.Y(sim.z), sim.th, v.s * 1.6, { thrust: [f, f] });
      if (P.wind > 0) { K.arrow(ctx, v.X(-2.9), v.Y(1.1), v.X(-2.9) + 18 + P.wind * 10, v.Y(1.1), c.bad, 2.5); K.text(ctx, `风 ${f1(P.wind)} N`, v.X(-2.9), v.Y(1.1) - 8, c.bad); }
      const p = cP.fit();
      K.plot(p.ctx, 0, 0, p.w, p.h, { title: '高度', unit: 'm', x: K.win(sim.t, 10), y: [1.5, 2.5], series: [{ buf: hb, i: 1, color: c.acc, label: '实际' }], hl: [{ v: 2, color: c.warn, label: '目标' }], xfmt: x => x.toFixed(0) + 's' });
      const ez = (2 - sim.z) * 100, ex = (xr - sim.x) * 100;
      tl.set({ ez, ex, th: D(sim.th), T: f * 100 });
      /* task: dynamic inversion with +20 % mass sits ≈ 33 cm low for 2 s, on the way between hops too */
      if (P.inv === 1 && Math.abs(P.dm - 0.2) < 1e-9 && Math.abs(ez - EMASS * 100) < 4) { okT += dt; if (okT > 1.2) api.done(`看到了：质量 +20 % 时，动态逆也一直低约 ${EMC} cm。多出的 0.55 kg 只能靠 P 项“挣”出来，反算不会自动纠正它不知道的东西。`); } else okT = 0;
    });
  }

  /* ---------------- stage helpers ---------------- */
  const vertN = s => s.tot * K.film.up(s)[2];
  const holdT = s => { s.tot = M * (G + s.ad) / cosd(s.roll); s.f1 = s.f2 = s.f3 = s.f4 = s.tot / 4; };   /* the inversion, every frame */
  const TILTS = [0, 30, 40, 45, 60];

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c11', num: 11, part: 2, title: '反馈线性化与 NDI', sub: '先定想要的加速度，再用模型反算推力和力矩', minutes: 18,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c12', num: 12, title: '几何控制 SE(3)' },
    state: { tot: W, totA: 0, wt: 0, comp: 0, ad: 0, gyA: 0, rr: 2, zA: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      rear: { caz: PI, cel: 0.16, cdist: 1.9, cty: 0 }, rearW: { caz: PI, cel: 0.14, cdist: 3.6, cty: 0.1 },
      side: { caz: PI / 2, cel: 0.16, cdist: 1.7, cty: 0 }, gyro: { caz: PI + 0.75, cel: 0.42, cdist: 1.5, cty: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力', ghost: '每个桨开满（13.1 N）' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: s => s.totA * (s.tot <= TMAX + 1e-6 ? 1 : 0), color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（粗）' },
        { id: 'totX', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: s => s.totA * (s.tot > TMAX + 1e-6 ? 1 : 0), color: 'bad', w: 0.011, label: s => `要 ${f1(s.tot)} N`, legend: '要的推力超过最大 52.4 N' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (Math.abs(s.roll) > 3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `向上 ${f1(vertN(s))} N`, lpad: -0.3, loff: [0, -0.2, 0], legend: '推力向上的部分' },
        { id: 'gp', frame: 'body', dir: [1, 0, 0], len: 0.34, op: 'gyA', color: 'b', w: 0.008, label: '滚转 p', lpad: 0.04, legend: '正在转的轴（长短 = 转得多快）' },
        { id: 'gr', frame: 'body', at: [0, 0, 0.06], dir: [0, 0, 1], len: s => 0.06 + 0.1 * s.rr, op: s => s.gyA * (s.rr > 0.05 ? 1 : 0), color: 'b', w: 0.008, label: '偏航 r', lpad: 0.04 },
        { id: 'gy', frame: 'body', dir: [0, 1, 0], len: s => 0.04 + GY(s.rr) * 8, op: s => s.gyA * (s.rr > 0.05 ? 1 : 0), color: 'bad', w: 0.009, label: s => `陀螺项 ${GY(s.rr).toFixed(3)} N·m`, lpad: 0.04, legend: '陀螺项（想让机头抬起）' },
      ],
      lines: [{ id: 'zt', pts: [[0.35, -0.9, 0], [0.35, 0.9, 0]], dash: true, op: 'zA', color: 'warn', legend: '高度目标（虚线）' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 11 章', say: '先定加速度，再反算推力。', toc: '先定加速度，再反算推力', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 为什么按悬停点设计的线性控制器（如第 10 章的 LQR）一到大角度就不准？② “动态逆”（NDI）怎么从想要的加速度反算出推力和力矩？倾斜时推力要加多少？③ 模型不准会怎样？后面几章怎么补救？',
        read: [ro('倾角', 40, 0, '°', 'ink', '', s => s.roll), ro('保持高度要的推力', Tinv(0, 40), 1, 'N', 'acc', '', s => s.tot), ro('占最大推力 52.4 N', Tinv(0, 40) / TMAX * 100, 0, '%', 'acc', '', s => s.tot / TMAX * 100)],
        note: '画面：飞机倾斜 0° → 40°，四根细箭头（每个桨的推力）跟着变长，总推力 = 26.9 N ÷ cos(倾角)。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 3 章（推力垂直于机身）、第 4 章（牛顿–欧拉方程）、第 7 章（PD 与前馈）、第 10 章（LQR）。',
        st: { cam: 'rear', caz: PI + 0.5, cel: 0.2, cdist: 2.2, spin: 1, rot: 1, ghost: 0.6, totA: 0 },
        link: holdT,
        beats: [{ at: 0.3, show: '.r0, .r1, .r2' }, { at: 0.6, set: { roll: 40 }, dur: 4, e: 'io' }, { at: 1.0, set: { caz: PI + 0.2 }, dur: 8, e: 'io', amb: 1 }, { at: 4.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。机身的动作是示意，不是仿真。</p>` }] },

      /* ---------- 三处不成正比 ---------- */
      { sec: '三处不成正比', id: 'nl', kick: '线性与非线性', say: '线性 = 输入加倍，输出也加倍。飞机有三处不是这样。', small: 1, toc: '三处“不成正比”',
        fig: figNL, figCap: '左：输入和输出的关系（蓝 = 直线，青 = 平方曲线）。右：一架倾斜的飞机（侧视）。下：红色弧线 = 陀螺项。',
        cap: '像弹簧秤：挂 2 倍重，伸长 2 倍，画出来是一条过原点的直线。这叫<b>线性</b>。<b>点一下</b>，看飞机哪里不是这样。',
        beats: [
          { click: true, on: ['.p-axes', '.p-lin'], focus: { t: '.p-lin', label: '直线' }, cap: '<b>线性</b>：输入加倍，输出也加倍（蓝线）。' },
          { click: true, on: ['.q-body', '.q-tilt'], focus: { t: '.q-tilt', label: 'T·cosθ' }, cap: '<b>① 推力歪了</b>：推力只沿机身（第 3 章）。倾斜 θ 后，向上的只剩 T·cosθ（cos 读“余弦”，第 3 章讲过：竖直那截占的比例）。' },
          { click: true, on: ['.p-axes', '.p-sq', '.q-body', '.q-rot'], focus: { t: '.p-sq', label: 'n²' }, cap: '<b>② 推力 ∝ 转速²</b>（∝ 读“正比于”）：转速加倍，推力变 4 倍（青色曲线，第 3 章）。' },
          { click: true, on: ['.q-body', '.q-gyro'], focus: { t: '.q-gyro', label: '陀螺项' }, cap: '<b>③ 陀螺项 ω × Jω</b>（ω 读“欧米伽”，角速度；J 转动惯量，第 4 章）：同时绕两根轴转，会在第三根轴上“拐”一下。后面“转动”一节细讲。' },
          { click: true, on: null, focus: null, cap: '这种不成正比的关系叫<b>非线性</b>。第 10 章的做法是在悬停点附近把弯曲线当成直线（<b>线性化</b>）再设计增益；这一章换个思路：用模型把弯曲的部分“算回去”。' }],
        more: [{ t: '线性的严格说法；三处非线性的来历', html: `<p><b>线性</b>：输出和输入成正比，而且几个输入的效果可以直接相加，像弹簧秤：挂 2 倍重，伸长 2 倍。画出来是一条过原点的直线。</p>
<p>第 4 章的牛顿–欧拉方程里有三处非线性：① 推力只沿机身 z 轴（第 3 章），倾斜 θ 后向上的部分是 T·cosθ，cos 是一条弯曲线；② 推力和电机转速的平方成正比（T = k·n²，第 3、4 章），转速加倍推力变 4 倍；③ 欧拉方程里的陀螺项 ω × (J·ω)：两个角速度相乘。</p>
<p>第 10 章的 LQR 先在悬停点附近把弯曲线“拉直”（只看悬停点附近一小段，把曲线当成它在这一点的切线），再在直线模型上设计增益。离悬停越远（倾角越大、转得越快），直线和真实曲线差得越多，设计时算好的性能就不再成立。</p>` }] },
      { id: 'linhover', kick: '线性版控制器', say: '按悬停点设计的控制器，把推力全当成向上的。', small: 1, toc: '线性版：把推力全当成向上',
        sub: '悬停点附近 cosθ ≈ 1、sinθ ≈ θ（θ 用弧度，第 10 章）。于是这种“线性版”控制器认为：<b>倾角 = 水平加速度 ÷ g</b>，<b>推力 = m·(g + 竖直加速度)</b>（m 质量，g 重力加速度 9.81 m/s²）。可倾斜以后，向上的只有 T·cosθ（蓝箭头）。',
        read: [ro('推力（线性版）', W, 1, 'N', 'acc'), ro('向上的部分', W * cosd(30), 1, 'N', 'b', '26.9 × cos30° =', s => vertN(s)), ro('重量', W, 1, 'N', 'bad')],
        st: { cam: 'rearW', rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1 },
        beats: [{ at: 0.3, show: '.r0' }, { at: 0.6, set: { roll: 30 }, dur: 2.4, e: 'io' }, { at: 2.0, show: '.r1, .r2' }],
        more: [{ t: '这个“线性版”和第 10 章的关系', html: '<p>第 10 章的 LQR 在悬停点线性化后，算出的控制律也是这个形状（只是增益由 LQR 算出）。后面的实验里两种控制器用同一组外环增益（水平 4 /s²、3.2 /s，竖直 6 /s²、4 /s），倾角都限制在 45°（PX4 的 MPC_TILTMAX_AIR 出厂值），区别只在推力和倾角怎么算。第 12 章会用一个更激进的例子再看这个问题，并把解决办法推广到三维。</p>' }] },
      { id: 'hopq', kick: '停一下，想一想', type: 'pause', say: `线性版让飞机横飞 4 m，最多倾约 ${THL.toFixed(0)}°。高度会怎样？`, small: 1,
        sub: '四个选项：A 保持 2 m 不变；B 往下掉一截；C 往上升一截；D 来回晃停不下来。提示：它给的推力是 m·g，可倾斜后向上的只剩 T·cosθ。',
        think: { a: `B：往下掉一截，最多掉约 ${DROPL.toFixed(0)} cm。`, why: '倾斜时推力没加够，向上的部分托不住重量。下一幕看高度曲线。画面里虚线是高度目标。' },
        st: { cam: 'rearW', cdist: 4.2, cfol: 0, rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1, zA: 1 },
        beats: [{ click: true, reveal: 1, set: { roll: THL }, dur: 0.8 }, { at: 0.5, set: { h: -DROPL / 100 }, dur: 1.6, e: 'out' }] },
      { id: 'hopfig', kick: '高度曲线', say: `线性版掉了 ${DROPL.toFixed(0)} cm，反算后只差 ${DROPI.toFixed(0)} cm。`, toc: `横飞 4 m：掉 ${DROPL.toFixed(0)} cm 对 ${DROPI.toFixed(0)} cm`,
        fig: figHop, figCap: `横轴：时间（s）；纵轴：高度（m）。橙色虚线 = 目标 2 m。蓝 = 线性版（最大倾角 ${THL.toFixed(0)}°），青 = 动态逆（这一章的方法）。`, glow: 1,
        sub: '同一个侧视模型、同一组外环增益，只差在推力怎么算。动态逆剩下的 1 cm 来自电机延迟（电机约 30 ms 才跟上指令，第 4 章）。',
        beats: [{ at: 0.8, on: ['.h-min'], focus: { t: '.h-min', label: `掉 ${DROPL.toFixed(0)} cm` } }, { at: 2.6, on: ['.h-inv'], focus: { t: '.h-inv', label: '几乎不掉' } }, { at: 4.2, on: null, focus: null }] },

      /* ---------- 动态逆 ---------- */
      { sec: '动态逆：先定加速度，再反算', id: 'ndi', kick: '换个思路', say: '像开车：知道车多重、油门多灵，就能算出该踩多深。', small: 1, toc: '动态逆：像开车',
        sub: '<b>模型</b>就是第 4 章那套方程加上参数（质量 m、转动惯量 J……），它回答“给这么大的推力，会产生多大的加速度”。<b>动态逆</b>（NDI，Nonlinear Dynamic Inversion，非线性动态逆）把问题倒过来：“想要这么大的加速度，该给多大的推力？”',
        st: { cam: 'hero', spin: 1, rot: 0.6 },
        beats: [{ at: 0.2, set: { caz: PI + 1.2 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'ndifig', kick: '动态逆走一圈', say: '外环只管“要多少加速度”，反算块负责其余。', small: 1, toc: '动态逆的框图',
        fig: figInv, figCap: '从左往右读：外环 → 想要的加速度（橙）→ 反算 → 推力 T 和力矩 τ（τ 读“套”）→ 真实飞机 → 实际加速度。蓝色虚线 = 测量送回反算。',
        cap: '<b>点一下</b>，一块一块看。',
        beats: [
          { click: true, on: ['.n-out', '.a-ad'], focus: { t: '.n-out', label: '想要' }, cap: '<b>想要</b>：外环（第 7 章的 PD，或第 10 章的 LQR）只说“我要 +0.2 m/s² 的加速度”。' },
          { click: true, on: ['.n-inv', '.a-u', '.a-fb'], focus: { t: '.n-inv', label: '反算' }, cap: '<b>反算</b>：用模型和测到的倾角，算出该给的推力和力矩。这就是<b>动态逆</b>（NDI）。' },
          { click: true, on: ['.n-pl', '.a-a'], focus: { t: '.n-pl', label: '飞机' }, cap: '<b>飞机</b>：真实飞机按物理规律动。模型准的话，产生的加速度正好是 +0.2 m/s²。' },
          { click: true, on: ['.n-inv', '.n-pl', '.n-eq'], focus: { t: '.n-eq', label: '合起来' }, cap: '<b>抵消</b>：反算要用飞机<b>现在</b>测到的倾角、角速度（第 5 章的状态估计），每一拍重新抵消一次非线性，所以是一种反馈。抵消后剩下“要多少就来多少”的直线关系，这叫<b>反馈线性化</b>。' }],
        more: [{ t: '为什么叫“反馈”线性化；和前馈的关系', html: '<p>反算要用到飞机<b>现在</b>的状态（倾角、角速度），它们来自测量（第 5 章的状态估计）。所以这是一种反馈：每一拍都用新的测量把非线性重新抵消一次。抵消之后剩下的系统是线性的，这就叫<b>反馈线性化</b>（feedback linearization）。</p><p>和第 7 章的<b>前馈</b>（不等误差出现、提前按模型给的那一份）比：前馈 m·g 是反算的最简单特例（想要的加速度为 0、机身水平时）。动态逆把它推广到任意倾角、任意想要的加速度。</p>' }] },

      /* ---------- 高度：推力除以倾斜 ---------- */
      { sec: '高度：推力除以倾斜', id: 'rwcos', kick: '一个常见的直觉', rw: { from: '倾斜时推力不用变？', to: '倾斜后向上的只剩 T·cosθ：推力要除以 cosθ。' }, toc: '倾斜了：推力要除以 cosθ',
        sub: `倾斜 30° 时，26.9 N 的推力向上只剩 ${f1(W * cosd(30))} N（蓝），托不住 26.9 N 的重量（红）。把推力加到 26.9 ÷ cos30° = ${f1(Tinv(0, 30))} N，向上的部分又等于重量。`,
        read: [ro('推力', Tinv(0, 30), 1, 'N', 'acc', '', s => s.tot), ro('向上的部分', W, 1, 'N', 'b', '', s => vertN(s))],
        st: { cam: 'rearW', rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1, roll: 30 },
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 1.2, strike: 1 }, { at: 1.9, type: 1 }, { at: 2.6, set: { tot: Tinv(0, 30) }, dur: 1.6 }] },
      { id: 'altf', type: 'formula', kick: '高度的反算', say: '向上的那份推力 − 重力 = 质量 × 加速度；把推力解出来。', small: 1, toc: '式子：T = m(g + a) ÷ cosφcosθ',
        tex: ['\\cacc{T}\\,\\cb{\\cos\\phi\\cos\\theta} - \\cbad{m g} = m\\,a', '\\Rightarrow\\quad \\cacc{T} = \\dfrac{m\\,(g + \\cwarn{a_{\\text{想要}}})}{\\cb{\\cos\\phi\\,\\cos\\theta}}'],
        sym: [['T', '总推力（N）'], ['\\phi,\\ \\theta', '滚转角、俯仰角（读“斐”“西塔”，第 2 章）'], ['\\cos\\phi\\cos\\theta', '机身 z 轴有多“朝上”：水平时为 1，越歪越小'], ['m g', '重量：2.74 kg × 9.81 m/s² = 26.9 N'], ['a_{\\text{想要}}', '外环要的竖直加速度（m/s²）']],
        sub: '第一行是竖直方向的牛顿第二定律（力 = 质量 × 加速度）。第二行把想要的加速度代进去、解出 T：先算“要多少向上的力”，再除以“推力有几成朝上”。水平悬停时 cos = 1、a = 0，就是第 7 章的前馈 m·g。',
        st: { cam: 'rearW', roll: 30, totA: 1, tot: Tinv(0, 30), comp: 1, wt: 1, rot: 0.3 },
        more: [{ t: '推导和几个数', html: `<p>竖直方向的牛顿第二定律：向上的力（推力的竖直部分 T·cosφ·cosθ）减去重力 m·g，等于质量乘竖直加速度。把想要的加速度代进去，解出 T，就是上面的式子。</p>
<p>示例飞机（只倾一个方向，想要的加速度 0）：0° → ${f2(W)} N（51%）；20° → ${f2(Tinv(0, 20))} N；30° → ${f2(Tinv(0, 30))} N（${pc(Tinv(0, 30))}%）；40° → ${f2(Tinv(0, 40))} N；45° → ${f2(Tinv(0, 45))} N（${pc(Tinv(0, 45))}%）。最大推力 52.4 N 时 cosθ = 26.88 ÷ 52.41，θ ≈ ${f1(MAXTILT)}°，再歪就托不住重量。倾斜 30° 还想向上 2 m/s²：${f2(Tinv(2, 30))} N（${pc(Tinv(2, 30))}%）。横滚和俯仰各 20°：cos20° × cos20° = ${(cosd(20) ** 2).toFixed(3)}，要 ${f2(W / cosd(20) ** 2)} N。</p>
<p>第 3 章“歪了就要加推力”讲的就是这件事；这一章把它看成“反算”的一个例子。推力和电机转速的平方关系（T ∝ n²）也要反算：想要的推力开平方，才得到该给的转速。</p>` }] },
      { id: 'tilts', type: 'count', kick: '算几个数', say: '倾斜越多，要的推力越多，而且越来越快。', small: 1, toc: '0° → 60°：推力怎么涨',
        cap: '保持高度（想要的加速度 = 0）：推力 = 26.9 N ÷ cosθ。<b>点一下</b>，再歪一点。',
        read: [ro('倾角 θ', 0, 0, '°', 'ink', '', s => s.roll), ro('要的推力', W, 2, 'N', 'acc', '26.88 ÷ cos θ =', s => s.tot), ro('占最大 52.4 N', W / TMAX * 100, 0, '%', 'acc', '', s => s.tot / TMAX * 100)],
        st: { cam: 'rearW', caz: PI - 0.25, cdist: 6.2, cty: 0.35, rot: 1, ghost: 0.6, totA: 1, wt: 1, comp: 1 },
        link: holdT,
        beats: [{ at: 0.3, show: '.r0, .r1, .r2' },
          { click: true, set: { roll: 30 }, dur: 1.2, cap: `<b>30°</b>：${f2(Tinv(0, 30))} N（${pc(Tinv(0, 30))}%）。` },
          { click: true, set: { roll: 40 }, dur: 1.0, cap: `<b>40°</b>：${f2(Tinv(0, 40))} N（${pc(Tinv(0, 40))}%）。` },
          { click: true, set: { roll: 45 }, dur: 0.8, cap: `<b>45°</b>：${f2(Tinv(0, 45))} N（${pc(Tinv(0, 45))}%）：从 30° 到 45° 多了 7 N，从 0° 到 30° 才多 4 N。` },
          { click: true, set: { roll: 60 }, dur: 1.4, cap: `<b>60°</b>：要 ${f2(Tinv(0, 60))} N，比最大 52.4 N 还多（箭头变红；细箭头比半透明的“开满”还长）。` }] },
      { id: 'tilt60', kick: '停一下，想一想', type: 'pause', say: '倾斜 60° 还想保持高度，示例飞机做得到吗？', small: 1,
        sub: `四个选项：A 做得到，只要 26.9 N；B 做得到，要 31.0 N；C 做不到：要 ${f1(Tinv(0, 60))} N > 52.4 N；D 做不到：倾斜后推力会变成 0。提示：cos60° = 0.5，推力要变成水平悬停的几倍？`,
        think: { a: `C：做不到。26.88 ÷ 0.5 = ${f2(Tinv(0, 60))} N，比最大推力 52.4 N 还多。`, why: `反算算得出来，但电机给不了：反算不能突破物理极限。示例飞机最多能歪约 ${f1(MAXTILT)}°（cos θ = 26.88 ÷ 52.41）。` },
        st: { cam: 'rearW', caz: PI - 0.25, cdist: 6.2, cty: 0.35, rot: 1, ghost: 0.6, totA: 1, wt: 1, comp: 1, roll: 60 },
        link: holdT },
      { id: 'tiltdemo', kick: '动手', type: 'demo', say: '拖动倾角，看推力怎么涨。', toc: '动手：倾角和推力',
        task: `<ol><li>把倾角拖到 30°：要 ${f2(Tinv(0, 30))} N（${pc(Tinv(0, 30))}%），其中向上的部分正好 26.88 N。</li><li>拖过约 59°：读数超过 100%，粗箭头变红。</li><li>回到 30°，把想要的竖直加速度选成 +2 m/s²：要 ${f2(Tinv(2, 30))} N（${pc(Tinv(2, 30))}%）。</li></ol>`,
        st: { cam: 'rearW', caz: PI - 0.25, cdist: 6.2, cty: 0.35, rot: 1, ghost: 0.6, totA: 1, wt: 1, comp: 1 }, mount: tiltDemo },

      /* ---------- 转动 ---------- */
      { sec: '转动：力矩也能反算', id: 'rotf', type: 'formula', kick: '转动的反算', say: '力矩 = 惯量 × 想要的角加速度，再加上陀螺项。', small: 1, toc: '式子：τ = Jω̇ + ω × Jω',
        tex: '\\boldsymbol\\tau = J\\,\\cwarn{\\dot{\\boldsymbol\\omega}_{\\text{想要}}} + \\cbad{\\boldsymbol\\omega \\times J\\boldsymbol\\omega}',
        sym: [['\\boldsymbol\\tau', '三个方向的力矩（N·m；τ 读“套”）'], ['J', '转动惯量：转起来多费劲（kg·m²，第 4 章）'], ['\\dot{\\boldsymbol\\omega}_{\\text{想要}}', '想要的角加速度（rad/s²；ω 上面一点 = ω 每秒变多少）'], ['\\boldsymbol\\omega', '现在的角速度（rad/s）'], ['\\boldsymbol\\omega \\times J\\boldsymbol\\omega', '陀螺项']],
        sub: `和“力 = 质量 × 加速度”一个道理。例：侧视模型 J = 0.03 kg·m²，想要 16.7 rad/s²，力矩 = 0.03 × 16.7 = ${f2(TAUW)} N·m，两侧推力差 ${f2(TAUW)} ÷ 0.25 m = ${f1(DF)} N。粗体 τ、ω 表示三个方向一起写（<b>向量</b>：带方向的箭头）。“×”是<b>叉乘</b>：两个箭头相乘，得到一个垂直于两者的新箭头。`,
        st: { cam: 'gyro', spin: 1, rot: 0 } },
      { id: 'gyro', type: 'count', kick: '陀螺项', say: '同时滚转又偏航，机头会被“拐”得抬起来。', small: 1, toc: '陀螺项：机头被拐起来',
        sub: `只需记住结果：同时绕滚转轴（角速度 p）和偏航轴（角速度 r）转时，俯仰方向多出 p·r·(J<sub>z</sub> − J<sub>x</sub>) 的力矩。用 x500 的惯量（第 4 章）：p = 1、r = 2 rad/s 时多出 ${GY(2).toFixed(3)} N·m。不补偿，机头就被拐得抬起来；反算时把这一项加进力矩，正好抵消。`,
        read: [ro('陀螺项', GY(2), 3, 'N·m', 'bad', '1 × 2 × (0.040 − 0.0217) ='), ro('不补：机头多抬', GY(2) / JX, 2, 'rad/s²', 'bad', '0.037 ÷ 0.0217 =')],
        st: { cam: 'gyro', spin: 1, rot: 0, rr: 2 },
        beats: [{ at: 0.4, set: { gyA: 1 }, dur: 0.8 }, { at: 1.4, show: '.r0' }, { at: 2.2, show: '.r1' }],
        more: [{ t: '陀螺项的数怎么来', html: `<p>用 PX4 的 Gazebo x500 模型的惯量 J = diag(0.0217, 0.0217, 0.040) kg·m²（第 4 章用过；diag 表示绕 x、y、z 三根轴的惯量分别是这三个数）：p = 1、r = 2 rad/s 时，1 × 2 × (0.040 − 0.0217) = ${GY(2).toFixed(4)} N·m。不补偿的话，它让俯仰角加速度多出 ${GY(2).toFixed(4)} ÷ 0.0217 = ${f2(GY(2) / JX)} rad/s²。平时角速度小，这一项也小；翻滚、急转时就要算上。</p>` }] },
      { id: 'gyrodemo', kick: '动手', type: 'demo', say: '拖动偏航角速度，看陀螺项怎么变。', toc: '动手：陀螺项',
        task: `<ol><li>把偏航角速度 r 拖到 0：只滚转、不偏航，红箭头消失：陀螺项为 0。</li><li>拖到 3 rad/s：红箭头变长，${GY(3).toFixed(3)} N·m。</li><li>记住：反算时把它加进力矩，正好抵消。</li></ol>`,
        st: { cam: 'gyro', spin: 1, rot: 0, gyA: 1 }, mount: gyroDemo },

      /* ---------- 反算之后，处处一样 ---------- */
      { sec: '反算之后，处处一样', id: 'fldemo', kick: '动手', type: 'demo', place: 'plate', say: '同一个 PD，倾角 0°、30°、45°：反算前后比一比。', small: 1, toc: '动手：反算前后',
        task: `<ol><li>先看“不反算”：机身固定在 0°、30°、45°，同一个 PD 让高度从 1.0 m 升到 1.5 m。三条线分开，30° 停在 ${f2(endZ(VS.l30))} m，45° 停在 ${f2(endZ(VS.l45))} m。</li><li>切到“反算：÷ cosθ”：三条线叠成一条，都到 1.50 m。</li></ol>`,
        st: { cam: 'hero', spin: 1 }, mount: flDemo,
        more: [{ t: '不反算时为什么停得低', html: `<p>不反算时，误差要大到让 P 项补上 m·g·(1/cosθ − 1) 才停：30° 时低 ${(LOW30 / 100).toFixed(2)} m，45° 时低 ${(LOW45 / 100).toFixed(2)} m。</p>` }] },
      { id: 'fl', kick: '反馈线性化', say: '反算后：实际加速度 = 想要的加速度，和倾角无关。', small: 1, toc: '反算后：要多少来多少',
        sub: '这正是第 10 章的<b>双积分器</b>：加速度累加成速度，速度累加成位置（<b>积分器</b>就是“累加器”，像推一辆没有摩擦的小车：推力决定加速度，速度和位置都是累出来的）。所以第 7 章的 PD、第 9 章的稳定性分析、第 10 章的 LQR 都能直接用，而且<b>在任何倾角下</b>都成立，不只在悬停附近。',
        st: { cam: 'rear', roll: 30, totA: 1, comp: 1, wt: 1, rot: 0.3 },
        link: holdT },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'w1', type: 'count', kick: '第一步：外环', say: '外环只说一句：我要 +0.2 m/s²。', toc: '外环：要 +0.2 m/s²',
        sub: '情景：机身倾斜 30° 横飞，高度 1.2 m，目标 1.5 m（还差 0.3 m），正以 0.4 m/s 上升。外环是第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4），这里它只决定“要多少加速度”。',
        read: [ro('还差', 0.3, 1, 'm', 'warn'), ro('上升速度', 0.4, 1, 'm/s', 'ink'), ro('想要的加速度', ADES, 1, 'm/s²', 'warn', '6 × 0.3 − 4 × 0.4 =')],
        st: { cam: 'rearW', cfol: 0.6, roll: 30, h: -0.3, zA: 1, rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2' }] },
      { id: 'w2', type: 'count', kick: '第二步：反算', say: `反算：2.74 × 10.01 ÷ 0.866 = ${f2(TWALK)} N。`, toc: `反算：${f2(TWALK)} N`,
        sub: `先算要多少向上的力：m(g + a) = 2.74 × (9.81 + 0.2) = ${f2(TLIN)} N；倾斜 30° 只有 cos30° = 0.866 那部分向上，所以再除以 0.866。约占最大推力的 ${pc(TWALK)}%。`,
        read: [ro('m(g + a)', TLIN, 2, 'N', 'b', '2.74 × 10.01 ='), ro('反算的推力', TWALK, 2, 'N', 'acc', '÷ 0.866 =', s => s.tot), ro('占最大', TWALK / TMAX * 100, 0, '%', 'acc')],
        st: { cam: 'rearW', cfol: 0.6, roll: 30, h: -0.3, zA: 1, rot: 0.3, totA: 1, tot: TLIN, comp: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, set: { tot: TWALK }, dur: 1.4, show: '.r1' }, { at: 2.6, show: '.r2' }] },
      { id: 'w3', type: 'count', kick: '对比线性版', say: `线性版只给 ${f1(TLIN)} N：想升，反而在掉。`, toc: '线性版：想升反而掉',
        sub: `不除 cos：向上只有 ${f2(TLIN)} × 0.866 = ${f2(TLIN * cosd(30))} N，比重量 ${f2(W)} N 还少，实际加速度是负的，往下掉。`,
        read: [ro('推力（线性版）', TLIN, 2, 'N', 'b'), ro('向上的部分', TLIN * cosd(30), 2, 'N', 'b', '× 0.866 ='), ro('实际加速度', ALIN, 2, 'm/s²', 'bad', '(23.75 − 26.88) ÷ 2.74 =')],
        st: { cam: 'rearW', cfol: 0.6, roll: 30, h: -0.3, zA: 1, rot: 0.3, totA: 1, tot: TLIN, comp: 1, wt: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2', set: { h: -0.42 }, dur: 2.0, e: 'in' }],
        more: [{ t: '完整的一步一步：外环 → 推力 → 转动 → 陀螺项 → 模型错了', mount: el => { el.innerHTML = '<p>七步，把这一章的数串起来。侧视简化模型：力臂 0.25 m，转动惯量 0.03 kg·m²。</p>'; K.steps(el, { title: '倾斜 30° 横飞时，高度在 1.2 m，目标 1.5 m，正以 0.4 m/s 上升', steps: walk }); } }] },

      /* ---------- 模型不准 ---------- */
      { sec: '模型不准会怎样', id: 'massq', kick: '停一下，想一想', type: 'pause', say: '模型以为 2.74 kg，其实 3.29 kg。动态逆悬停，最后停在哪？', small: 1,
        sub: `3.29 kg 比 2.74 kg 多 20%。四个选项：A 正好 2 m，反算会自动纠正；B 一直低约 ${EMC} cm；C 一直往下掉到地面；D 一直高约 ${EMC} cm。提示：反算只按 2.74 kg 给推力，多出的重量只能靠 PD 的 P 项（误差 × K<sub>p</sub>），而 P 项要有误差才出力。`,
        think: { a: `B：一直低约 ${EMC} cm。`, why: '不是“一直掉”：误差越大 P 项越大，低到 33 cm 时正好补上多出的重量，就停在那里。画面里虚线是高度目标。' },
        st: { cam: 'rearW', cfol: 0, rot: 0.3, zA: 1, totA: 1, tot: W },
        beats: [{ click: true, reveal: 1, set: { h: -EMASS }, dur: 2.0, e: 'out' }] },
      { id: 'masswhy', type: 'count', kick: '为什么低 33 cm', say: '多出的重量，只能靠 P 项“挣”出来。', toc: '多出的重量靠 P 项',
        sub: `刚开始：反算给 ${f2(W)} N，可真实重量是 ${f2(MBIG * G)} N，加速度 ${f2(W)} ÷ 3.29 − 9.81 = ${f2(AMASS)} m/s²，往下掉。停下来时：2.74 × 6 × 误差 = 多出的 ${f2(MBIG * G - W)} N。这和第 7 章“只用 P 挂重物会留下<b>稳态误差</b>（最后一直差着的那一截）”是同一件事。`,
        read: [ro('多出的重量', MBIG * G - W, 2, 'N', 'bad', '3.29 × 9.81 − 26.88 ='), ro('刚开始的加速度', AMASS, 2, 'm/s²', 'bad'), ro('停下时的误差', EMASS * 100, 0, 'cm', 'bad', '9.81 × 0.2 ÷ 6 =')],
        st: { cam: 'rearW', cfol: 0, rot: 0.3, zA: 1, totA: 1, tot: W, h: -EMASS },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'massdemo', kick: '动手', type: 'demo', place: 'plate', say: '横飞 ±2 m：把模型弄错，看会留下什么。', small: 1, toc: '动手：模型不准',
        task: `<ol><li>选“线性版”：每次横飞时高度往下掉；换成“动态逆”，几乎不掉。</li><li>点“质量 +20 %”：动态逆也一直低约 ${EMC} cm。</li><li>点“侧风 3 N”：水平方向一直偏约 ${(EWIND * 100).toFixed(0)} cm。</li><li>把惯量比拖到 0.3：转得慢、倾角冲过头，但不会留下一直存在的误差。</li></ol>`,
        st: { cam: 'hero', spin: 1 }, mount: massDemo },

      /* ---------- 补救与真实系统 ---------- */
      { sec: '补救与真实系统', id: 'fix', kick: '补救', say: '反算只能抵消模型知道的部分。', toc: '三种补救',
        fig: figFix, figCap: '模型不准时的三条路。后两条在第 14、15 章细讲。',
        cap: '不知道的那部分，要靠积分、估计或测量。<b>点一下</b>，一条一条看。',
        beats: [
          { click: true, on: ['.x-top', '.x-int'], focus: { t: '.x-int', label: '积分' }, cap: '<b>① 积分</b>（第 7 章）：把误差一直攒着，慢慢把推力补上去。简单，但慢。' },
          { click: true, on: ['.x-top', '.x-est'], focus: { t: '.x-est', label: '估计' }, cap: '<b>② 估计看不见的力</b>（第 14 章）：用测量把“模型没解释掉的力”估出来，再在反算里减掉。' },
          { click: true, on: ['.x-top', '.x-indi'], focus: { t: '.x-indi', label: 'INDI' }, cap: '<b>③ INDI</b>（增量动态逆，第 15 章）：不从零反算，直接用测到的加速度看“还差多少”。下一幕看它的式子。' }] },
      { id: 'indi', type: 'formula', kick: '第 15 章预告', say: '在现在的推力上，只补“想要 − 测到”的那一截。', small: 1, toc: '式子：INDI 预告',
        tex: 'T = \\cb{T_{\\text{现在}}} + m\\,\\big(\\cwarn{a_{\\text{想要}}} - \\cacc{a_{\\text{测到}}}\\big)',
        sym: [['T_{\\text{现在}}', '现在实际的推力（N）'], ['a_{\\text{想要}}', '外环要的加速度（m/s²）'], ['a_{\\text{测到}}', '加速度计测到的加速度（第 5 章）'], ['m', '质量（kg）']],
        sub: '测到的加速度里已经包含了风、质量误差的影响，所以 INDI 对模型不那么挑剔：m 只决定“补多快”，不决定“最后停在哪”，只要还差就继续补。代价是要能测加速度和实际推力，而且测量有噪声和延迟。',
        st: { cam: 'hero', spin: 1, rot: 0.6 },
        more: [{ t: '为什么 INDI 对模型不挑剔', html: '<p>本章的反算 T = m(g + a<sub>想要</sub>)/cosθ 每一项都靠模型：m 错了，结果就错。INDI（Incremental Nonlinear Dynamic Inversion，增量非线性动态逆）换个问法：“现在的推力产生了测到的加速度；还差多少？”差值 a<sub>想要</sub> − a<sub>测到</sub> 乘上 m 就是要补的推力。这里 m 只决定“补多快”，不决定“最后停在哪”：只要还差，就继续补。代价是要能测加速度（加速度计，第 5 章）和实际推力，而且测量有噪声和延迟。细节、和观测器的关系、PX4 能不能用，第 15 章讲。</p><p>第 14 章的扰动观测器思路相近：用测量把“模型没解释掉的力”估出来，再在反算里减掉。</p>' }] },
      { id: 'px4', kick: '在真实飞控里', say: 'PX4 的高度也除以 cos；转动那一层不反算。', small: 1, toc: 'PX4 里的反算',
        sub: '<b>PX4</b>（最常用的开源飞控软件，第 6 章）的位置控制把想要的竖直加速度换成推力时，也除以“机身 z 轴和竖直方向夹角”的 cos，这正是本章的高度反算。角速度环是 PID 加前馈，里面没有惯量 J，也没有 ω × Jω：惯量的影响被“藏”进调出来的增益里。',
        chips: [{ t: '第 4 章', s: '反算用的模型从这来' }, { t: '第 10 章', s: 'LQR：反算后任何倾角都能用' }, { t: '第 12 章', s: '三维的反算：SE(3)' }, { t: '第 13 章', s: '从轨迹反算推力和角速度' }, { t: '第 14 章', s: '估计看不见的力' }, { t: '第 15 章', s: 'INDI：用测量代替模型' }], chipCols: 3,
        st: { cam: 'hero', spin: 1, rot: 0.6 },
        beats: [{ at: 0.6, chip: [0, 1] }, { at: 1.4, chip: [0, 1, 2, 3] }, { at: 2.2, chip: [0, 1, 2, 3, 4, 5] }, { at: 0.2, set: { caz: PI + 1.3 }, dur: 8, e: 'io', amb: 1 }],
        more: [{ t: 'PX4 里的反算（v1.18 源码）', html: `<p><b>推力除以倾斜</b>：位置控制 <span class="mono">mc_pos_control</span> 的 <span class="mono">PositionControl::_accelerationControl()</span> 把想要的竖直加速度换成推力：竖直推力 = 悬停油门 × (1 + a/g)（用 <span class="mono">MPC_THR_HOVER</span>，出厂 0.5，或飞行中由 <span class="mono">mc_hover_thrust_estimator</span> 模块估出的悬停油门），再除以“目标机身 z 轴和竖直方向夹角的 cos”。这正是本章的高度反算，只是用的是<b>目标</b>姿态，而且推力模型是线性的（油门正比于推力）。</p>
<p><span class="mono">MPC_ACC_DECOUPLE</span>（出厂 1）：算倾斜方向时竖直方向只用 g，不把想要的竖直加速度混进去，飞得更平顺，大机动时跟踪略差。</p>
<p><b>转动没有反算</b>：角速度环（<span class="mono">lib/rate_control</span>）是 PID + 前馈：力矩 = P·误差 + 积分 − D·角加速度 + FF·目标角速度，里面没有惯量 J，也没有 ω × Jω。惯量的影响被“藏”进调出来的增益里。在角速度环里做动态逆（INDI）的例子见 Smeur 等 2016（延伸阅读）。</p>` }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '“动态逆”（NDI）的思路是什么？',
        o: ['把增益调到最大，误差就小了', '先定想要的加速度，再用模型反算该给的推力和力矩', '不用模型，只靠积分慢慢补', '只在悬停点附近把模型拉直'], a: 1,
        e: '动态逆把模型反过来用：“想要这么大的加速度，该给多大的推力？”容易选的“只在悬停点附近把模型拉直”是第 10 章 LQR 的做法（线性化），正是本章要改进的。',
        w: { 0: '动态逆不靠调增益：它用模型把非线性算回去，增益还是外环原来那组。', 2: '只靠积分慢慢补是第 7 章的办法；动态逆恰恰要用模型。', 3: '这是第 10 章 LQR 的做法（线性化），离悬停越远越不准，正是本章要改进的。' },
        h: '名字里的“逆”：把模型倒过来解（@{ndi}）。', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: '示例飞机（2.74 kg）倾斜 30° 还要保持高度，推力要多大？',
        o: [`${f2(W)} N`, `${f2(Tinv(0, 30))} N`, `${f2(W * cosd(30))} N`, `${f2(Tinv(0, 60))} N`], a: 1,
        e: `向上的只有 T·cos30°，所以 T = 26.88 ÷ 0.866 = ${f2(Tinv(0, 30))} N。容易选的 26.88 N 是水平悬停的值，倾斜后向上的部分不够。`,
        w: { 0: '26.88 N 是水平悬停的值；倾斜后只有 cos30° 那部分向上，不够托住重量。', 2: `${f2(W * cosd(30))} N 是把 cos 乘错了方向：26.88 × 0.866。要除以 cos，推力变大而不是变小。`, 3: `${f2(Tinv(0, 60))} N 是倾斜 60° 时要的推力（÷ 0.5）。` },
        h: '向上的那部分（T·cosθ）要等于重力（@{altf}）。', st: { cam: 'rearW', roll: 30, totA: 1, tot: W, comp: 1, wt: 1, rot: 0.3 } },
      { type: 'quiz', q: '为什么反算以后，一组固定的 PD 增益在 0°、30°、45° 倾角下表现完全一样？',
        o: ['因为 PD 增益很大', '因为倾角不影响推力', '因为反算把非线性抵消了，外环看到的总是“要多少加速度就来多少”', '因为用了积分'], a: 2,
        e: '反算每一拍都按测到的倾角除以 cos，把倾斜的影响抵消掉，剩下的是一个和倾角无关的简单系统。容易选的“倾角不影响推力”反了：倾角当然影响推力的竖直部分，正因为影响，才要除掉它。',
        w: { 0: `增益没变：同一组 PD 不反算时，30° 低 ${LOW30.toFixed(0)} cm、45° 低 ${LOW45.toFixed(0)} cm。`, 1: '倾角当然影响推力向上的部分（T·cosθ）；正因为影响，才要除掉它。', 3: '这个 PD 里没有积分。' },
        h: '回想@{fldemo}：切换“不反算 / 反算”时，变的是什么？', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: '模型以为 2.74 kg，实际 3.29 kg。动态逆 + PD（K<sub>p</sub> 6）悬停，最后会？',
        o: ['正好停在目标', `一直低约 ${EMC} cm`, '一直往下掉到地面', '上下晃停不下来'], a: 1,
        e: `反算只按 2.74 kg 给推力，多出的重量要靠 P 项：误差 = 9.81 × 0.2 ÷ 6 ≈ ${f2(EMASS)} m。容易选的“一直往下掉”忽略了 P 项：误差越大 P 项越大，到 ${EMC} cm 正好补上。`,
        w: { 0: '反算不会“自动纠正”它不知道的东西：它一直按 2.74 kg 给推力。', 2: `不会一直掉：误差越大，P 项出力越大，低到约 ${EMC} cm 时正好补上多出的重量。`, 3: '这组 PD 的 D 项（K<sub>d</sub> 4）会把晃动刹住，它最后停下来，只是停得低（@{massdemo}里看得到）。' },
        h: '和第 7 章只用 P 挂重物的情况一样（@{masswhy}）。', st: { cam: 'rearW', cfol: 0, rot: 0.3, zA: 1, totA: 1, tot: W, h: -EMASS } },
      { type: 'quiz', q: '力矩反算 τ = Jω̇ + ω × Jω 里，ω × Jω 是做什么的？',
        o: ['抵消重力', '补偿电机延迟', '抵消陀螺项：同时绕两根轴转时在第三根轴上“拐”出的力矩', '代表空气阻力'], a: 2,
        e: `ω × Jω 是第 4 章的陀螺项。滚转 1、偏航 2 rad/s 时它约 ${GY(2).toFixed(3)} N·m，不补会让俯仰角加速度多出 ${f2(GY(2) / JX)} rad/s²。容易选的“抵消重力”不对：重力过机身中心，不产生力矩。`,
        w: { 0: '重力作用在机身中心，不产生力矩；这个式子管的是转动。', 1: '电机延迟是时间上的滞后，这个式子里没有时间延迟项。', 3: '这个式子来自第 4 章的欧拉方程，里面没有空气阻力。' },
        h: '它由两个角速度相乘得到（@{gyro}）。', st: { cam: 'gyro', spin: 1, gyA: 1, rr: 2 } },
      { type: 'quiz', q: '第 15 章的 INDI 和本章的动态逆，最大的不同是？',
        o: ['INDI 不需要任何测量', 'INDI 用测到的加速度代替模型里不准的那部分，只补“还差多少”', 'INDI 只能控制高度', 'INDI 就是把增益调大'], a: 1,
        e: 'INDI 在现在的推力上补 m(a想要 − a测到)：风、质量误差的影响已经包含在测到的加速度里，所以对模型不挑剔。容易选的“不需要任何测量”正好反了：它恰恰需要测量（加速度计）。',
        w: { 0: '正好反了：INDI 恰恰需要测量（加速度计，第 5 章）。', 2: '不只高度：在角速度环里做 INDI 也很常见（PX4 那一幕的展开里提到 Smeur 等 2016）。', 3: 'INDI 改的是“推力怎么算”（用测量补差值），不是调增益。' },
        h: '看@{indi}的式子：里面多了哪一个量？', st: { cam: 'hero', spin: 1 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 11 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>先定加速度，再反算输入</b>：推力 = m(g + a) ÷ cosφcosθ；力矩 = Jω̇ + ω × Jω。', '<b>反算后处处一样</b>：非线性被抵消，一组固定增益在任何倾角都好用。', `<b>模型错了就留误差</b>：质量多 20% → 低约 ${EMC} cm；第 14、15 章来补。`],
        sub: '下一章（第 12 章 · 几何控制 SE(3)）：把这一章的反算推广到三维：先算“推力该朝哪”，再算姿态误差，大角度也不出错。',
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0, spin: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与模型来源', html: `<ul>
<li>J.-J. E. Slotine, W. Li, 1991. <i>Applied Nonlinear Control</i>. Prentice Hall. 第 6 章 Feedback Linearization：反馈线性化的入门讲法。</li>
<li>H. K. Khalil, 2002. <i>Nonlinear Systems</i>（第 3 版）. Prentice Hall. 第 13 章：反馈线性化的严格理论（较难）。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼的模型和推力反算。</li>
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric Tracking Control of a Quadrotor UAV on SE(3). <i>IEEE CDC</i>. 三维的推力和力矩反算（第 12 章）。</li>
<li>E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, 2016. Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles. <i>Journal of Guidance, Control, and Dynamics</i> 39(3), doi:10.2514/1.G001490. 角速度环 INDI（第 15 章）。</li>
<li>E. Tal, S. Karaman, 2021. Accurate Tracking of Aggressive Quadrotor Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential Flatness. <i>IEEE Transactions on Control Systems Technology</i> 29(3):1203–1218. 外环 INDI + 微分平坦（第 13、15 章）。</li>
<li>PX4 User Guide: Controller Diagrams，<span class="mono">docs.px4.io/main/en/flight_stack/controller_diagrams.html</span>。</li></ul>
<p><b>模型来源：</b>X500 三维模型：PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause（桨缩放到 10 英寸）。${K.ours('', '')}本章的图和曲线都由本章代码按文中模型绘制。公式排版：KaTeX（MIT）。</p>` }] },
    ],
  });
})();
