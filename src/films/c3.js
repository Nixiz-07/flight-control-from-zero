/* 第 3 章 · 四旋翼为什么能飞 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c3film.md).
   Content source: src/c3.js (verified numbers, readability-reviewed text, demos, quiz) and the pilot tour.

   Physics (all recomputed in node, see storyboards/c3film.md): m = 2.74 kg, W = m g = 26.88 N, T_max = 1.95 W = 52.41 N
   (13.10 N per rotor), hover 51.3 %, 6.72 N per rotor; ±0.5 N per rotor -> 7.22 / 6.22 N; roll torque 0.174 × 2 = 0.35 N·m,
   yaw torque 0.014 × 2 = 0.028 N·m (1/12 of roll); 20° tilt: 25.26 N vertical / 9.19 N horizontal at hover thrust,
   W / cos 20° = 28.60 N (54.6 %, +6 %) keeps height, 9.78 N horizontal -> 3.57 m/s²; without extra thrust: 1.62 N short ->
   0.59 m/s² -> 1.18 m in 2 s, 6.7 m sideways; max tilt arccos(1/1.95) = 59.1°.  Motors PX4 quad X: 1 FR CCW, 2 RL CCW,
   3 FL CW, 4 RR CW.  Every force arrow uses one scale: 0.028 m per newton. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;
  const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, F1 = TMAX / 4, HOV = W / 4, DF = 0.5, HPCT = 100 / 1.95;
  const ARM = 0.174, KMR = 0.014;
  const C20 = Math.cos(K.rad(20)), S20 = Math.sin(K.rad(20)), T20 = W / C20, TH = K.deg(Math.acos(1 / 1.95));
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto"><figcaption>${credit}</figcaption></figure>`;
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;

  /* rotor thrust patterns (N): hover, all up, roll right (left pair faster), pitch down (rear pair faster), yaw right (CCW pair faster) */
  const hov4 = { f1: HOV, f2: HOV, f3: HOV, f4: HOV };
  const UP4 = { f1: HOV + DF, f2: HOV + DF, f3: HOV + DF, f4: HOV + DF };
  const ROLL = { f1: HOV - DF, f2: HOV + DF, f3: HOV + DF, f4: HOV - DF };
  const PITCHD = { f1: HOV - DF, f2: HOV + DF, f3: HOV - DF, f4: HOV + DF };
  const YAWR = { f1: HOV + DF, f2: HOV + DF, f3: HOV - DF, f4: HOV - DF };
  /* total thrust split into vertical / horizontal parts, from the body up axis */
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };

  /* ---------------- figures (K.S diagrams from src/c3.js) ---------------- */
  const bx0 = 150, bx1 = 770, bsc = (bx1 - bx0) / TMAX;
  const figHover = S.svg(820, 170,
    S.text(20, 58, '四个桨合起来', 'sv-t', 'start') +
    `<rect x="${bx0}" y="40" width="${bx1 - bx0}" height="28" rx="5" class="sv-box"/><rect x="${bx0}" y="40" width="${(W * bsc).toFixed(1)}" height="28" rx="5" class="sv-fill-acc" opacity=".8"/>` +
    S.text(bx0 + W * bsc / 2, 30, '悬停：托住重量 2.74 × 9.81 = 26.9 N', 'sv-t') + S.text(bx1, 88, '最大 52.4 N（重量的 1.95 倍）', 'sv-s', 'end') + S.text(bx0 + W * bsc, 88, '51%', 'sv-n') +
    S.text(20, 128, '每个桨', 'sv-t', 'start') +
    [0, 1, 2, 3].map(i => { const x = bx0 + i * 160, w = 140, sc = w / F1;
      return `<rect x="${x}" y="112" width="${w}" height="20" rx="4" class="sv-box"/><rect x="${x}" y="112" width="${(HOV * sc).toFixed(1)}" height="20" rx="4" class="sv-fill-acc" opacity=".55"/>` + S.text(x + w / 2, 152, '用 6.72 N / 最多 13.1 N', 'sv-s'); }).join(''),
    '悬停推力占最大推力的 51%');

  const NUM = { fr: 1, rl: 2, fl: 3, rr: 4 }, CCW = { fr: 1, rl: 1 };
  function topQuad(cx, cy, fast, slow, title, sub, yaw) {
    const s = 44, r = 25, P = { fl: [-s, -s], fr: [s, -s], rl: [-s, s], rr: [s, s] };
    let b = `<line x1="${cx - s}" y1="${cy - s}" x2="${cx + s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/><line x1="${cx + s}" y1="${cy - s}" x2="${cx - s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/>` +
      `<rect x="${cx - 13}" y="${cy - 15}" width="26" height="30" rx="4" class="sv-fill-ink"/><path d="M${cx} ${cy - 84} l-8 12 h16 z" class="sv-fill-warn"/>` + S.text(cx + 12, cy - 74, '机头', 'sv-s warn', 'start');
    Object.keys(P).forEach(k => {
      const x = cx + P[k][0], y = cy + P[k][1], c = CCW[k] ? 'acc' : 'b', f = fast.includes(k), sl = slow.includes(k);
      b += `<circle cx="${x}" cy="${y}" r="${r}" class="sv-box" style="stroke:none"/><circle cx="${x}" cy="${y}" r="${r}" class="sv-l-${c}" style="stroke-width:${f ? 4.5 : 1.6}"${sl ? ' stroke-dasharray="4 4"' : ''}/>` + S.text(x, y + 5, NUM[k] + (CCW[k] ? '逆' : '顺'), 'sv-s ' + c);
      if (f || sl) b += S.text(x + (P[k][0] > 0 ? 1 : -1) * (r + 10), y + (P[k][1] > 0 ? 22 : -16), f ? '快' : '慢', f ? 'sv-t' : 'sv-s', P[k][0] > 0 ? 'start' : 'end');
    });
    if (yaw) b += `<path d="M${cx} ${cy - 24} A24 24 0 1 1 ${cx - 24} ${cy}" class="sv-l-warn" marker-end="url(#AH-warn)"/>`;
    return b + S.text(cx, cy + 102, title, 'sv-t') + S.text(cx, cy + 120, sub, 'sv-s');
  }
  const figFour = S.svg(820, 262,
    topQuad(105, 112, ['fl', 'fr', 'rl', 'rr'], [], '上升：四个一起快', '总推力') + topQuad(310, 112, ['fl', 'rl'], ['fr', 'rr'], '左边快、右边慢', '向右倒：滚转（roll）') +
    topQuad(515, 112, ['rl', 'rr'], ['fl', 'fr'], '后面快、前面慢', '机头低下：俯仰（pitch）') + topQuad(720, 112, ['fr', 'rl'], ['fl', 'rr'], '“逆”那对快', '机身顺时针转：偏航（yaw）', 1),
    '俯视图：四种改转速的方式，对应总推力、滚转、俯仰、偏航');

  /* mixing table (FRD signs, as PX4): [motor, position, spin, roll sign, pitch sign, yaw sign] */
  const MIX = [['1', '右前', '逆', -1, 1, 1], ['2', '左后', '逆', 1, -1, 1], ['3', '左前', '顺', 1, 1, -1], ['4', '右后', '顺', -1, -1, -1]];
  const CX = [22, 62, 100, 146, 196, 244, 292, 344], sg = v => v > 0 ? '+1' : '−1';
  const mixTop = (cx, cy) => {
    const s = 46, P = { fl: [-s, -s], fr: [s, -s], rl: [-s, s], rr: [s, s] };
    let b = `<line x1="${cx - s}" y1="${cy - s}" x2="${cx + s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/><line x1="${cx + s}" y1="${cy - s}" x2="${cx - s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/>` +
      `<path d="M${cx} ${cy - 88} l-8 12 h16 z" class="sv-fill-warn"/>` + S.text(cx + 12, cy - 78, '机头', 'sv-s warn', 'start');
    Object.keys(P).forEach(k => { const x = cx + P[k][0], y = cy + P[k][1], c = CCW[k] ? 'acc' : 'b';
      b += g('m' + NUM[k], `<circle cx="${x}" cy="${y}" r="24" class="sv-box" style="stroke:none"/><circle cx="${x}" cy="${y}" r="24" class="sv-l-${c}" style="stroke-width:2.5"/>` + S.text(x, y + 5, NUM[k] + (CCW[k] ? '逆' : '顺'), 'sv-t')); });
    return b;
  };
  const COLK = ['cT', 'cR', 'cP', 'cY'], RY = i => 268 + i * 30;
  const figMix = S.svg(390, 430,
    mixTop(190, 120) + ['电机', '位置', '转向'].map((h, i) => S.text(CX[i], 236, h, 'sv-s')).join('') + `<line x1="4" y1="246" x2="386" y2="246" class="sv-l-grid"/>` +
    MIX.map((r, i) => S.text(CX[0], RY(i), r[0], 'sv-t') + S.text(CX[1], RY(i), r[1], 'sv-s') + S.text(CX[2], RY(i), r[2], 'sv-s ' + (r[2] === '逆' ? 'acc' : 'b'))).join('') +
    ['总推力', '滚转', '俯仰', '偏航'].map((h, j) => g(COLK[j], `<rect x="${CX[3 + j] - 23}" y="220" width="46" height="150" rx="6" fill="transparent"/>` + S.text(CX[3 + j], 236, h, 'sv-s') + MIX.map((r, i) => S.text(CX[3 + j], RY(i), j ? sg(r[2 + j]) : '+1', 'sv-n')).join(''))).join('') +
    g('cE', `<rect x="${CX[7] - 32}" y="220" width="70" height="150" rx="6" fill="transparent"/>` + S.text(CX[7], 236, '例：右滚', 'sv-s warn') + MIX.map((r, i) => S.text(CX[7], RY(i), f2(HOV + DF * r[3]) + ' N', 'sv-nw')).join('')) +
    S.text(195, 396, '每个电机 = 总推力 ÷ 4，再按符号加减', 'sv-s') + S.text(195, 418, '正方向同 PX4：滚转 + 右侧下，俯仰 + 抬头，偏航 + 顺时针', 'sv-s'),
    '混控表：四个旋钮怎样加减到四个电机上');

  /* thrust needed to hold height vs tilt */
  const need = []; for (let a = 0; a <= 64; a += 1) need.push([a, HPCT / Math.cos(K.rad(a))]);
  const figNeed = S.svg(420, 270,
    S.text(228, 264, '倾角 θ（°）', 'sv-s') +
    g('np', S.plot(0, 0, 420, 250, { title: '保持高度需要的推力（% 最大值）', x: [0, 64], y: [40, 110], xu: '°', xt: [0, 20, 40, 59], yt: [51, 72, 100], series: [{ pts: need, c: 'acc' }], hl: [{ v: 100, c: 'bad' }] })) +
    S.text(52, 48, '最大推力 100%', 'sv-s bad', 'start') +
    g('nmax', `<line x1="${44 + TH / 64 * 368}" y1="26" x2="${44 + TH / 64 * 368}" y2="224" class="sv-l-bad" stroke-dasharray="3 3" style="stroke-width:1"/>` + S.text(44 + TH / 64 * 368 - 4, 214, '59°', 'sv-s bad', 'end')) +
    g('n20', `<circle cx="${44 + 20 / 64 * 368}" cy="${26 + (110 - HPCT / C20) / 70 * 198}" r="5" class="sv-fill-acc"/>` + S.text(44 + 20 / 64 * 368, 196, '20° → 55%', 'sv-s acc')) +
    g('n45', `<circle cx="${44 + 45 / 64 * 368}" cy="${26 + (110 - HPCT / Math.cos(K.rad(45))) / 70 * 198}" r="5" class="sv-fill-acc"/>` + S.text(44 + 45 / 64 * 368 - 10, 118, '45° → 72%', 'sv-s acc', 'end')),
    '保持高度需要的推力随倾角增大');

  /* the side-view model of the demo run offline: tilt 20° with and without extra thrust */
  function run(pct) {
    const q = new K.Quad({ z: 1.5 }), out = [[0, 1.5]];
    for (let n = 1; n <= 1000; n++) { q.step(0.002, pct / 100 * q.Tmax, K.att(q, K.rad(20))); if (n % 20 === 0) out.push([n * 0.002, q.z]); }
    return out;
  }
  const figDrop = () => S.svg(420, 270, S.text(228, 264, '时间（s）', 'sv-s') +
    S.plot(0, 0, 420, 250, { title: '倾 20° 后的高度（m）', x: [0, 2], y: [0, 2], xu: 's', yt: [0, 0.5, 1, 1.5, 2], series: [{ pts: run(HPCT), c: 'bad', label: '不加推力' }, { pts: run(HPCT / C20), c: 'acc', label: '加推力' }] }),
    '推力不变时，倾斜后会掉高度');

  /* 6 things to control, 4 knobs */
  const kx = 10, ax = 205, px = 400, ys = [34, 104, 174, 244], bw = 150, bh = 46;
  const figUnder = S.svg(560, 300,
    S.text(kx + bw / 2, 18, '手里的 4 个旋钮', 'sv-s acc') + S.text(ax + bw / 2, 18, '转动角度', 'sv-s') + S.text(px + bw / 2, 18, '要控制的位置', 'sv-s') +
    g('kT', S.box(kx, ys[0], bw, bh, '总推力', '', 'hl')) + g('kR', S.box(kx, ys[1], bw, bh, '滚转力矩', '', 'hl')) + g('kP', S.box(kx, ys[2], bw, bh, '俯仰力矩', '', 'hl')) + g('kY', S.box(kx, ys[3], bw, bh, '偏航力矩', '', 'hl')) +
    g('aR', S.box(ax, ys[1], bw, bh, '滚转角', '左右歪')) + g('aP', S.box(ax, ys[2], bw, bh, '俯仰角', '前后歪')) + g('aY', S.box(ax, ys[3], bw, bh, '偏航角', '机头朝向')) +
    g('pZ', S.box(px, ys[0], bw, bh, '上下 z')) + g('pY', S.box(px, ys[1], bw, bh, '左右 y')) + g('pX', S.box(px, ys[2], bw, bh, '前后 x')) +
    g('eT', S.arrow(kx + bw, ys[0] + 23, px - 2, ys[0] + 23, { c: 'acc', label: '直接' })) +
    g('eR', S.arrow(kx + bw, ys[1] + 23, ax - 2, ys[1] + 23, { c: 'acc' })) + g('eP', S.arrow(kx + bw, ys[2] + 23, ax - 2, ys[2] + 23, { c: 'acc' })) + g('eY', S.arrow(kx + bw, ys[3] + 23, ax - 2, ys[3] + 23, { c: 'acc' })) +
    g('hR', S.arrow(ax + bw, ys[1] + 23, px - 2, ys[1] + 23, { dash: 1, label: '先歪', side: 'above' })) + g('hP', S.arrow(ax + bw, ys[2] + 23, px - 2, ys[2] + 23, { dash: 1, label: '先歪', side: 'above' })) +
    S.text(px + bw / 2, ys[3] + 28, '朝向只管往哪边看', 'sv-s'),
    '6 个要控制的量，只有 4 个旋钮');

  /* walkthrough (details drawer): hover -> tilt -> move -> brake, side view with 2 rotors (the demo model, arm 0.25 m) */
  const NS = 5;
  const side = (th, TL, TR, lines, extra) => S.svg(820, 220, `<line x1="40" y1="200" x2="420" y2="200" class="sv-l-grid"/>` + S.quad(230, 140, th, 90, { fl: TL * NS, fr: TR * NS }) +
    S.text(120, 214, '左侧 ' + f2(TL) + ' N', 'sv-n') + S.text(340, 214, '右侧 ' + f2(TR) + ' N', 'sv-n') + lines.map((l, i) => S.text(460, 50 + i * 30, l[0], l[1] || 'sv-t', 'start')).join('') + (extra || ''), '侧视图：两侧推力');
  const Th = W / 2, T2 = T20 / 2;
  const walk = [
    { svg: side(0, Th, Th, [['悬停：两侧推力相等', 'sv-t'], ['合力 2 × 13.44 = 26.88 N', 'sv-n'], ['= 重量 2.74 × 9.81，正好托住', 'sv-s'], ['两侧一样大，机身不转', 'sv-s']]),
      t: '<b>悬停</b>：从后面看只有左右两侧（每侧代表两个桨），各 <b>13.44 N</b>，合起来 26.88 N 正好等于重量。' },
    { svg: side(8, Th + 1, Th - 1, [['先转身：左边 +1 N，右边 −1 N', 'sv-t'], ['总推力不变，仍是 26.88 N', 'sv-s'], ['力矩 = (14.44 − 12.44) × 0.25 m = 0.5 N·m', 'sv-n'], ['角加速度 = 0.5 ÷ 0.03 = 16.7 rad/s²', 'sv-n'], ['先加速转、再反向刹住，约 0.29 s 到 20°', 'sv-s']],
      `<path d="M300 70 A80 80 0 0 1 330 100" class="sv-l-warn" marker-end="url(#AH-warn)"/>`),
      t: '<b>先转身</b>：左边多推 1 N、右边少推 1 N。两侧的差乘以力臂 0.25 m，得到 <b>0.5 N·m</b> 的力矩，机身向右歪（滚转）；大约 <b>0.29 s</b> 歪到 20°。' },
    { svg: side(20, Th, Th, [['歪到 20°，推力还是 26.88 N', 'sv-t'], ['竖直：26.88 × cos20° = 25.26 N', 'sv-nb'], ['比重量少 1.62 N → 往下掉 0.59 m/s²', 'sv-s bad'], ['水平：26.88 × sin20° = 9.19 N', 'sv-nw']]),
      t: '<b>只歪不加推力</b>：竖直分量只剩 <b>25.26 N</b>，托不住 26.88 N 的重量，于是一边往右走、一边往下掉。' },
    { svg: side(20, T2, T2, [['推力加到 28.60 N（54.6%）', 'sv-t'], ['竖直：28.60 × cos20° = 26.88 N，托住了', 'sv-nb'], ['水平：28.60 × sin20° = 9.78 N', 'sv-nw'], ['加速度 9.78 ÷ 2.74 = 3.57 m/s²', 'sv-n'], ['1 s 后：速度 3.57 m/s，走了 1.79 m', 'sv-s']],
      S.arrow(200, 186, 270, 186, { c: 'warn', label: '3.57 m/s²', side: 'above' })),
      t: '<b>加推力</b>：总推力 = 26.88 ÷ cos20° = <b>28.60 N</b>。高度保住了，水平方向 9.78 N 推着它以 <b>3.57 m/s²</b> 加速。' },
    { svg: side(-20, T2, T2, [['刹车：反方向歪 20°', 'sv-t'], ['水平：−9.78 N → −3.57 m/s²', 'sv-nw'], ['从 3.57 m/s 减到 0 要 1 s', 'sv-n'], ['要停下来，也得先转身', 'sv-s']],
      S.arrow(270, 186, 200, 186, { c: 'warn', label: '−3.57 m/s²', side: 'above' })),
      t: '<b>刹车</b>：没有“倒车”可挂，只能往反方向歪 20°，让水平分量朝后，<b>1 s</b> 把 3.57 m/s 减到 0。不管加速还是刹车，第一步都是转身。' },
  ];

  /* ---------------- demos ---------------- */
  /* mixer on the shared 3D stage: four knobs -> four motor thrusts (clipped to 0..13.1 N) */
  function mixer(box, api) {
    const d = K.demo(box, '动手', '混控器：四个旋钮 → 四个电机', '');
    const gauges = K.telemetry(d, [1, 2, 3, 4].map(n => ({ key: 'f' + n, label: n + ' 号电机', unit: 'N', fmt: v => v.toFixed(2), bar: [0, 13.1], warn: v => v >= 13.09 || v <= 0.001 ? 'bad' : v > 11 ? 'warn' : '' })));
    const got4 = K.telemetry(d, [{ key: 'T', label: '实际总推力', unit: 'N', fmt: v => v.toFixed(1) }, { key: 'R', label: '滚转力矩', unit: 'N·m', fmt: v => v.toFixed(2) },
      { key: 'P', label: '俯仰力矩', unit: 'N·m', fmt: v => v.toFixed(2) }, { key: 'Y', label: '偏航力矩', unit: 'N·m', fmt: v => v.toFixed(3) }, { key: 'sat', label: '饱和' }]);
    const c = K.box(d, 'controls');
    const mT = K.slider(c, { id: 'f3-mT', label: '总推力', min: 0, max: 52.4, step: 0.1, value: +W.toFixed(2), fmt: v => v.toFixed(1) + ' N', on: mix });
    const mR = K.slider(c, { id: 'f3-mR', label: '滚转力矩（+ 右侧向下）', min: -0.6, max: 0.6, step: 0.01, value: 0, fmt: v => v.toFixed(2) + ' N·m', on: mix });
    const mP = K.slider(c, { id: 'f3-mP', label: '俯仰力矩（+ 抬头）', min: -0.6, max: 0.6, step: 0.01, value: 0, fmt: v => v.toFixed(2) + ' N·m', on: mix });
    const mY = K.slider(c, { id: 'f3-mY', label: '偏航力矩（+ 俯视顺时针）', min: -0.06, max: 0.06, step: 0.001, value: 0, fmt: v => v.toFixed(3) + ' N·m', on: mix });
    K.btn(K.box(c, 'btnrow'), '回到悬停', () => { mT.set(+W.toFixed(2)); mR.set(0); mP.set(0); mY.set(0); }, 'primary');
    K.box(d, 'legend', '右边三维图里的青色箭头 = 1～4 号电机各自的推力（同一个比例尺，13.1 N 是开满）。顶到头的电机会亮圈。上面一行读数是每个电机的推力，下面一行是用这四个推力反算出的“实际”总推力和力矩。<b>饱和</b>：某个电机要的推力超出 0～13.1 N，只能给到头，这时实际得到的力矩会比你要的小。');
    K.box(d, 'assume', '<b>简化：</b>只算混控这一步，飞机不会真的动。电机位置取 PX4 X500 机架参数 ±0.174 m，反扭矩系数取电机数据表拟合的 0.014 m，每个电机最大 13.1 N；超出范围就简单截断，没有做 PX4 那样“先保滚转、俯仰”的重新分配。');
    function mix() {
      /* f_i = T/4 + s_roll τx/(4 l) + s_pitch τy/(4 l) + s_yaw τz/(4 k_m), then clip to [0, F1] */
      const want = MIX.map(r => mT.v / 4 + r[3] * mR.v / (4 * ARM) + r[4] * mP.v / (4 * ARM) + r[5] * mY.v / (4 * KMR));
      const got = want.map(f => K.clamp(f, 0, F1)), sat = want.map((f, i) => Math.abs(f - got[i]) > 1e-6);
      const sum = (k, fs) => MIX.reduce((a, r, i) => a + (k < 0 ? fs[i] : r[k] * fs[i]), 0);
      api.set({ f1: got[0], f2: got[1], f3: got[2], f4: got[3], h1: +sat[0], h2: +sat[1], h3: +sat[2], h4: +sat[3] });
      gauges.set({ f1: got[0], f2: got[1], f3: got[2], f4: got[3] });
      got4.set({ T: sum(-1, got), R: ARM * sum(3, got), P: ARM * sum(4, got), Y: KMR * sum(5, got), sat: sat.some(x => x) ? sat.map((x, i) => x ? i + 1 : '').filter(Boolean).join('、') + ' 号顶到头' : '无' });
      if (sat.some(x => x)) api.done('看到“饱和”了：顶到头的电机给不出你要的力矩，所以真飞机不能把推力开满。');
    }
    mix();
  }

  /* side-view flight: the same K.Quad model as src/c3.js (arm 0.25 m, inertia 0.03 kg·m², 30 ms motor lag) */
  function flight(box, api) {
    const d = K.demo(box, '动手', '侧面看一架四旋翼', '');
    const row = K.box(d, 'pn-row'); row.style.cssText = 'display:flex;flex-wrap:wrap;gap:12px;align-items:center';
    const cvBox = K.box(row, 'pn-cv'); cvBox.style.cssText = 'flex:3 1 300px;min-width:0';
    const cvo = K.canvas(cvBox, 0.46, 190);
    const hzBox = K.box(row, 'pn-hz'); hzBox.style.cssText = 'flex:1 1 140px;min-width:0;max-width:180px';
    const hz = K.horizon(hzBox, { size: 160 });
    const tl = K.telemetry(d, [{ key: 'z', label: '高度', unit: 'm', fmt: v => v.toFixed(2) }, { key: 'vx', label: '水平速度', unit: 'm/s', fmt: v => v.toFixed(2) },
      { key: 'th', label: '倾角', unit: '°', fmt: v => v.toFixed(1) },
      { key: 'lift', label: '竖直分量 / 重量', unit: '%', fmt: v => v.toFixed(0), bar: [80, 120], warn: v => Math.abs(v - 100) < 2 ? 'ok' : 'warn' },
      { key: 'need', label: '保持高度要的推力', unit: '%', fmt: v => typeof v === 'number' ? v.toFixed(1) : v }]);
    const cH = K.canvas(d, 0.2, 110); if (K.glow) K.glow(cH);
    const hbuf = K.buf(8), ctl = K.box(d, 'controls'), q = new K.Quad({ z: 1.5 });
    let crashed = '', trail = [], tt = 0, okT = 0;
    const mode = K.seg(ctl, { label: '操作方式', options: [['a', '推力 + 倾角'], ['b', '直接控制两个桨']], value: 'a', on: () => { show(); reset(); } });
    const sT = K.slider(ctl, { id: 'f3-T', label: '总推力（占最大值）', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
    const sA = K.slider(ctl, { id: 'f3-A', label: '倾角（正值向右倒）', min: -35, max: 35, step: 1, value: 0, fmt: v => v + '°' });
    const sL = K.slider(ctl, { id: 'f3-L', label: '左侧桨', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
    const sR = K.slider(ctl, { id: 'f3-R', label: '右侧桨', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '重来', reset, 'primary');
    K.btn(br, '回到悬停值', () => { sT.set(51.3); sA.set(0); sL.set(51.3); sR.set(51.3); });
    K.box(d, 'legend', '左边：从飞机后面看。蓝箭头 = 总推力，橙箭头 = 它的水平分量，淡色线 = 飞过的轨迹，格子每格 1 m。右边圆盘是<b>姿态仪</b>（驾驶舱里的仪表）：上蓝下棕 = 天和地，机身往右歪时地平线反方向倾斜。下面的曲线是高度随时间（横轴秒，纵轴米），虚线是起点 1.5 m。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（二维），左右两侧各代表两个桨，力臂取 0.25 m（真机 0.174 m），转动惯量 0.03 kg·m²；电机约 30 ms 追上指令；不计空气阻力；“推力 + 倾角”模式里倾角由一个理想的姿态控制器自动跟上。悬停推力准确值 1 ÷ 1.95 = 51.3%。');
    function show() { const a = mode.v === 'a', vis = (s, on) => { s.el.hidden = !on; s.el.style.display = on ? '' : 'none'; }; vis(sT, a); vis(sA, a); vis(sL, !a); vis(sR, !a); }
    function reset() { q.reset(0, 1.5); crashed = ''; trail = []; hbuf.clear(); tt = 0; okT = 0; }
    show();
    api.loop(dt => {
      if (!crashed) K.sub(dt, 0.002, h => {
        let Tc, Mc;
        if (mode.v === 'a') { Tc = sT.v / 100 * q.Tmax; Mc = K.att(q, K.rad(sA.v)); }
        else { const TL = sL.v / 100 * q.Tmax / 2, TR = sR.v / 100 * q.Tmax / 2; Tc = TL + TR; Mc = (TL - TR) * q.L; }
        q.step(h, Tc, Mc);
      });
      if (!crashed) { if (Math.abs(q.th) > K.rad(100)) crashed = '翻过去了。点“重来”。'; else if (q.x < -5.5 || q.x > 5.5 || q.z > 5) crashed = '飞出画面了。点“重来”。'; }
      tt += dt; hbuf.push(tt, q.z);
      trail.push([q.x, q.z]); if (trail.length > 240) trail.shift();
      const o = cvo.fit(), c = K.col(), v = K.view(o.w, o.h, -5.5, 5.5, -0.2, 4.6, 8), ctx = o.ctx;
      K.grid(ctx, v, c, 1);
      ctx.strokeStyle = c.acc; ctx.globalAlpha = 0.35; ctx.lineWidth = 2; ctx.beginPath();
      trail.forEach((p, i) => i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1]))); ctx.stroke(); ctx.globalAlpha = 1;
      const f = q.T / q.Tmax, dm = q.M / q.L / q.Tmax;
      K.drawQuad(ctx, v.X(q.x), v.Y(q.z), q.th, v.s * 1.6, { thrust: [f + dm, f - dm] });
      const sx = v.X(q.x), sy = v.Y(q.z), L = v.s * 1.1 * f;
      K.arrow(ctx, sx, sy, sx + Math.sin(q.th) * L * 1.4, sy - Math.cos(q.th) * L * 1.4, c.b, 3);
      if (Math.abs(q.th) > 0.02) K.arrow(ctx, sx, sy, sx + Math.sin(q.th) * L * 1.4, sy, c.warn, 3);
      if (crashed) { ctx.fillStyle = c.panel; ctx.globalAlpha = 0.85; ctx.fillRect(0, o.h / 2 - 28, o.w, 56); ctx.globalAlpha = 1; K.text(ctx, crashed, o.w / 2, o.h / 2 + 6, c.bad, '600 18px "Noto Sans SC", sans-serif', 'center'); }
      const hb2 = cH.fit();
      K.plot(hb2.ctx, 0, 0, hb2.w, hb2.h, { title: '高度', unit: 'm', x: K.win(tt, 8), y: [0, 4], series: [{ buf: hbuf, i: 1, color: c.acc, label: '高度' }], hl: [{ v: 1.5, color: c.soft, label: '起点 1.5 m' }], xfmt: x => x.toFixed(0) + 's' });
      const lift = q.T * Math.cos(q.th) / (q.m * K.g) * 100;
      if (hz) hz.set(K.deg(q.th), 0);
      tl.set({ z: q.z, vx: q.vx, th: K.deg(q.th), lift, need: mode.v === 'a' ? HPCT / Math.cos(K.rad(sA.v)) : '—' });
      /* task check: tilted ≥ 15° with the vertical part back at ≈ 100 % of the weight for 1 s (the height line stays flat) */
      if (mode.v === 'a' && Math.abs(sA.v) >= 15 && Math.abs(lift - 100) < 1.5 && Math.abs(q.th) > K.rad(14) && !crashed) { okT += dt; if (okT > 1) api.done(`做到了：倾 ${Math.abs(sA.v)}° 时，推力 ${sT.v.toFixed(1)}% 让高度线变平，飞机越飞越快地往${sA.v > 0 ? '右' : '左'}走。`); } else okT = 0;
    });
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c3', num: 3, part: 1, title: '四旋翼为什么能飞', sub: '推力、力矩、混控、欠驱动，以及为什么要先倾斜才能移动', minutes: 15,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c4', num: 4, title: '动力学模型' },
    state: { tot: W, totA: 0, wt: 0, comp: 0, xm: 0, lev: 0, arcY: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      rear: { caz: PI, cel: 0.16, cdist: 1.7, cty: 0 }, rearW: { caz: PI, cel: 0.14, cdist: 3.6, cty: 0.02 },
      side: { caz: PI / 2, cel: 0.16, cdist: 1.7, cty: 0 }, top: { caz: PI, cel: 1.36, cdist: 1.45, cty: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（粗）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (Math.abs(s.roll) > 3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `竖直 ${f1(vertN(s))} N`, lpad: -0.3, loff: [0, -0.2, 0], legend: '竖直分量' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `水平 ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '水平分量' },
        { id: 'xm', at: [0, 0.04, 0], dir: [0, 1, 0], len: 0.32, op: 'xm', color: 'bad', label: '✕ 没有这样的力', loff: [0, -0.1, -0.08] },
        { id: 'lev', frame: 'body', at: [ARM, 0, 0.07], dir: [0, -1, 0], len: ARM, op: 'lev', color: 'warn', w: 0.005, label: '力臂 0.174 m', lpad: 0.05, loff: [0, 0, 0.1], legend: '力臂（转轴到桨的距离）' },
      ],
      lines: [{ id: 'axis', frame: 'body', pts: [[-0.45, 0, 0.07], [0.45, 0, 0.07]], dash: true, op: 'lev', color: 'warn', legend: '滚转轴（虚线）' }],
      arcs: [{ id: 'yaw', r: 0.36, arc: 4.6, ccw: false, op: 'arcY', color: 'warn', off: [0, 0, 0.2], legend: '机头转动的方向' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 3 章', say: '四个桨，怎么飞？', toc: '四个桨，怎么飞？', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 四个桨只能改转速，怎么就能上升、倾斜、转头？② 为什么横着走必须先歪？③ 手里只有 4 个“旋钮”，却要管 6 个量，这意味着什么？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 1 章（电机 + 桨 = 推力）、第 2 章（机身的三个转角）。',
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.2, cdist: 1.75 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放，电机比真机大一号。${K.ours('', '')}橙色数字是 PX4 的电机编号，箭头长短表示推力，所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。机身的动作是示意，不是仿真。</p>` }] },
      { id: 'motors', kick: '飞控手里有什么', say: '飞控能改的，只有四个桨的转速。',
        sub: '<b>飞控</b> = 飞机上的小电脑。编号按 <b>PX4</b>（最常用的开源飞控软件，第 6 章细讲）的规定：<b>1 右前、2 左后、3 左前、4 右后</b>。',
        st: { cam: 'top', cdist: 1.6, h: 'land', spin: 0, rot: 0, lab: 1, lt: 'name' }, v2: 'top',
        beats: [{ at: 1.0, set: { h1: 1 }, dur: 0.3, focus: { t: 'm1', label: '1 号' } }, { at: 1.5, set: { h2: 1 }, dur: 0.3, focus: { t: 'm2', label: '2 号' } }, { at: 2.0, set: { h3: 1 }, dur: 0.3, focus: { t: 'm3', label: '3 号' } },
          { at: 2.5, set: { h4: 1 }, dur: 0.3, focus: { t: 'm4', label: '4 号' } }, { at: 3.4, set: { h1: 0, h2: 0, h3: 0, h4: 0 }, dur: 0.8, focus: null }] },
      { kick: '推力', say: '桨把空气往下推，空气就把桨往上推。',
        sub: '这股向上的力叫<b>推力</b>（第 1 章讲过：电机带着桨转）。桨转得越快，推力越大。青色箭头 = 每个桨的推力，越长越大。',
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0 },
        beats: [{ at: 0.3, set: { spin: 1, flow: 1 }, dur: 1.2 }, { at: 1.1, set: { rot: 1 }, dur: 0.8 }, { at: 1.7, set: { h: 0 }, dur: 2.6 }] },
      { kick: '悬停', say: '要悬停，四个推力加起来 = 重量。',
        sub: '<b>N</b>（牛顿）是力的单位：1 kg 的东西大约重 9.8 N。重量 = 质量 × 9.81。',
        read: [ro('质量', M, 2, 'kg', 'ink'), ro('重量', W, 1, 'N', 'bad', '2.74 × 9.81 ='), ro('每个桨', HOV, 2, 'N', 'acc', '26.9 ÷ 4 =')],
        st: { cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.6, cty: 0, flow: 0.5 },
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.0, set: { wt: 1 }, dur: 0.6, show: '.r1' }, { at: 2.0, show: '.r2' }, { at: 2.8, set: { totA: 1, tot: W, rot: 0.3 }, dur: 0.9 }] },
      { kick: '力气还剩多少', say: '四个桨开到最大，一共能推 52.4 N。',
        sub: '第 1 章的<b>推重比</b>：开满能推起 1.95 倍体重。所以悬停只用了 <b>51%</b>，剩下的一半留着做动作。半透明的长箭头 = 每个桨开到最大时的推力（13.1 N）。',
        read: [ro('最大推力', TMAX, 1, 'N', 'acc', '13.1 N × 4 ='), ro('悬停用掉', HPCT, 0, '%', 'acc', '26.9 ÷ 52.4 =')],
        bar: { v: HPCT, labels: [[0, '0'], [HPCT, '悬停 26.9 N'], [100, '最大 52.4 N']] },
        st: { cam: 'hero' },
        beats: [{ at: 0.5, set: { ghost: 1 }, dur: 0.8, show: '.r0' }, { at: 1.6, show: '.r1, .flm-barw' }],
        more: [{ t: '51% 的图解', html: K.fig(figHover, '悬停：四个桨合起来要托住 26.9 N，只占开满（52.4 N）的 51%；每个桨用 6.72 N，最多 13.1 N。') + '<p>51% 说的是推力，不是转速。推力大致和转速的平方成正比，51% 的推力大约对应 √0.51 ≈ 71% 的转速。</p>' }] },
      { id: 'rw1', kick: '第一个直觉', rw: { from: '四个桨一起加速 → 往前飞？', to: '四个桨一起加速 → 只会直直往上。' }, toc: '四个一起加速：只会往上',
        sub: '推力总是朝着机身的“头顶”。四个一样大，就没有理由往哪边偏。',
        st: { cam: 'hero', cdist: 2.3, cty: 0.1 },
        beats: [{ at: 0.9, set: UP4, dur: 0.4 }, { at: 1.0, set: { h: 0.45 }, dur: 2.4, e: 'in' }, { at: 1.6, strike: 1 }, { at: 2.3, type: 1 }, { at: 3.5, set: hov4, dur: 0.4 }] },

      /* ---------- 四种动作 ---------- */
      { sec: '四个桨，四种动作', kick: '第一种转动', say: '左边快、右边慢 → 机身向右倒。', cut: 1,
        sub: '左边 2、3 号各 7.22 N，右边 1、4 号各 6.22 N（悬停的 6.72 N 各加、减 0.5 N）。这种左右歪叫<b>滚转</b>（roll，第 2 章的三个转角之一）。',
        note: '这里只看转动，先不管歪了以后的平移（@{tilt20}再看）。',
        st: { cam: 'rear', lab: 1, lt: 'fs' },
        beats: [{ at: 0.6, set: Object.assign({ h2: 1, h3: 1 }, ROLL), dur: 0.4 }, { at: 1.0, set: { roll: 15 }, dur: 2.6, e: 'in' }, { at: 3.6, set: hov4, dur: 0.3 }, { at: 3.9, show: '.flm-note' }] },
      { kick: '为什么会倒', say: '力不在转轴上，就会“拧”。', cut: 1,
        sub: '拧的效果叫<b>力矩</b> = 力 × <b>力臂</b>（力离转轴多远）。像推门：手离门轴越远，越好推。虚线是滚转的转轴，它穿过机身中心、从机尾指向机头。',
        read: [ro('力臂', ARM, 3, 'm', 'warn'), ro('滚转力矩', ARM * 4 * DF, 2, 'N·m', 'ink', '0.174 × (7.22 + 7.22 − 6.22 − 6.22) =')],
        st: Object.assign({ cam: 'rear', caz: PI - 0.5, cel: 0.55, cdist: 1.45, lab: 1, lt: 'fs', h2: 1, h3: 1 }, ROLL),
        beats: [{ at: 0.6, set: { lev: 1 }, dur: 0.8, show: '.r0' }, { at: 1.8, show: '.r1' }] },
      { kick: '第二种转动', say: '后面快、前面慢 → 机头低下去。', cut: 1,
        sub: '后面 2、4 号快，前面 1、3 号慢。前后点头叫<b>俯仰</b>（pitch）。镜头现在在飞机右侧，机头朝右。',
        st: { cam: 'side', lab: 1, lt: 'fs' },
        beats: [{ at: 0.6, set: Object.assign({ h2: 1, h4: 1 }, PITCHD), dur: 0.4 }, { at: 1.0, set: { pitch: -15 }, dur: 2.6, e: 'in' }, { at: 3.6, set: hov4, dur: 0.3 }] },
      { id: 'yawq', kick: '停一下，想一想', say: '想让机头向右转，该让哪两个桨加速？', cut: 1, type: 'pause',
        sub: '“向右转” = 从上往下看顺时针。提示：桨往一个方向转，空气会把机身往<b>反方向</b>拧。青色弧 = 逆时针转的桨（1、2 号），蓝色弧 = 顺时针转的桨（3、4 号）。',
        think: { a: '1 号和 2 号（逆时针转的那对）。', why: '它们把机身往顺时针方向拧。这一对转得更快、拧得更用力，机头就向右转。下两幕细看。' },
        st: { cam: 'top', lab: 1, lt: 'spin' }, v2: 'top',
        beats: [{ at: 0.5, set: { arcS: 1 }, dur: 0.8 }, { click: true, reveal: 1, set: { h1: 1, h2: 1 }, dur: 0.4 }] },
      { kick: '反扭矩', say: '桨往哪边转，机身就被往反方向拧。',
        sub: '这叫<b>反扭矩</b>（橙色箭头）。单旋翼直升机要装尾桨，就是为了抵消它。四个桨两两反着转：一样快时，拧来拧去正好抵消，机头不动。',
        st: { cam: 'top', lab: 1, lt: 'spin', arcS: 0.35 }, v2: 'top',
        beats: [{ at: 0.5, set: { arcR: 1 }, dur: 0.8 }] },
      { id: 'yaw', kick: '第三种转动', say: '逆时针那对加速 → 机头向右转。',
        sub: '1、2 号 7.22 N，3、4 号 6.22 N：四个加起来没变，高度不变，只多了一点顺时针的拧。转头叫<b>偏航</b>（yaw）。同样差 0.5 N，偏航力矩只有滚转的约 1/12，所以转头比倾斜慢。',
        st: { cam: 'top', cel: 0.95, cdist: 1.7, lab: 1, lt: 'fs' }, v2: 'top',
        beats: [{ at: 0.6, set: Object.assign({ h1: 1, h2: 1, arcY: 1 }, YAWR), dur: 0.4 }, { at: 1.0, set: { yaw: 90 }, dur: 4.5, e: 'in' }, { at: 5.5, set: hov4, dur: 0.3 }] },
      { kick: '小结一下', say: '四个转速 → 总推力 + 三个力矩。',
        sub: '所以飞控手里其实有 4 个“旋钮”：总推力、滚转力矩、俯仰力矩、偏航力矩。下面四格依次亮起。',
        chips: [{ t: '总推力', s: '四个一起快' }, { t: '滚转', s: '左右差' }, { t: '俯仰', s: '前后差' }, { t: '偏航', s: '两对差' }],
        st: { cam: 'hero', lab: 1, lt: 'num' },
        beats: [
          { at: 0.8, set: Object.assign({ h: 0.12 }, UP4), dur: 0.8, chip: 0 },
          { at: 2.2, set: Object.assign({ h: 0.12, roll: 8 }, ROLL), dur: 0.8, chip: 1 },
          { at: 3.6, set: Object.assign({ roll: 0, pitch: -8 }, PITCHD), dur: 0.8, chip: 2 },
          { at: 5.0, set: Object.assign({ pitch: 0, yaw: 40 }, YAWR), dur: 1.2, chip: 3 },
          { at: 6.6, set: Object.assign({ h: 0, yaw: 40 }, hov4), dur: 0.8, chip: [0, 1, 2, 3] }],
        more: [{ t: '反扭矩、推力和转速；四种动作的俯视图', html: `<ul>
<li>四个桨两两反着转（PX4 的 X 型布局）。每个桨转动时空气会反过来拧机身（反扭矩）；平时两对互相抵消，让“逆”那对快一点，机身就往反方向（顺时针）转头。</li>
<li>每个桨最多约 13.1 N（52.4 N ÷ 4），悬停时各用约 6.72 N。</li>
<li>反扭矩只有推力的约 0.014 倍（单位 m，X500 电机数据表拟合值），而推力差产生滚转、俯仰力矩的力臂是 0.174 m。同样改 0.5 N，偏航力矩 0.014 × 2 = 0.028 N·m，只有滚转（0.35 N·m）的约 1/12。</li></ul>` +
          K.fig(figFour, '粗圈 = 转快，虚线圈 = 转慢；数字是 PX4 的电机编号。') + img('px4_basic_movements_multicopter.png', '多旋翼的滚转、俯仰、偏航', '图：PX4 User Guide，CC BY 4.0', 520) }] },

      /* ---------- 混控 ---------- */
      { sec: '混控：旋钮变成电机', id: 'mixtab', kick: '混控', say: '反过来：从 4 个旋钮，算出 4 个电机。', small: 1, toc: '混控表：一列一个旋钮',
        fig: figMix, figCap: '混控表。<b>+1</b> = 这个电机多推一份，<b>−1</b> = 少推一份。正方向和 PX4 一样：滚转 + = 右侧向下，俯仰 + = 抬头，偏航 + = 俯视顺时针。',
        cap: '控制器给出的是“要多大总推力、三个力矩各多大”。把它们换算成四个电机各自的推力，这一步叫<b>混控</b>（PX4 里叫<b>控制分配</b>）。<b>点一下</b>，一列一列看。',
        beats: [
          { click: true, on: ['.cT', '.m1', '.m2', '.m3', '.m4'], focus: { t: '.cT', label: '总推力' }, cap: '<b>总推力</b>：四个电机都 +1，平均分。' },
          { click: true, on: ['.cR', '.m2', '.m3'], focus: { t: '.cR', label: '滚转' }, cap: '<b>滚转 +</b>（右侧向下）：左侧 2、3 号加，右侧 1、4 号减。' },
          { click: true, on: ['.cP', '.m1', '.m3'], focus: { t: '.cP', label: '俯仰' }, cap: '<b>俯仰 +</b>（抬头）：前面 1、3 号加，后面 2、4 号减。' },
          { click: true, on: ['.cY', '.m1', '.m2'], focus: { t: '.cY', label: '偏航' }, cap: '<b>偏航 +</b>（俯视顺时针）：逆时针那对 1、2 号加。' },
          { click: true, on: ['.cE', '.cR', '.m2', '.m3'], focus: { t: '.cE', label: '例子' }, cap: '<b>例子</b>：向右滚，左侧各 +0.5 N → 1～4 号依次 6.22 / 7.22 / 7.22 / 6.22 N。总推力还是 26.88 N。' }] },
      { kick: '混控的式子', type: 'formula', say: '把这张表竖着写，就是下面这个式子。',
        tex: '\\begin{bmatrix}\\cacc{T}\\\\ \\tau_x\\\\ \\tau_y\\\\ \\tau_z\\end{bmatrix}=\\begin{bmatrix}1&1&1&1\\\\ -l&l&l&-l\\\\ l&-l&l&-l\\\\ k_m&k_m&-k_m&-k_m\\end{bmatrix}\\begin{bmatrix}f_1\\\\f_2\\\\f_3\\\\f_4\\end{bmatrix}',
        sym: [['T', '总推力（N）'], ['\\tau_x,\\ \\tau_y,\\ \\tau_z', '滚转、俯仰、偏航力矩（N·m；τ 读“套”）'], ['f_1 \\ldots f_4', '1～4 号电机的推力（N）'], ['l', '力臂 0.174 m：电机到滚转轴、俯仰轴的距离'], ['k_m', '0.014 m：反扭矩是推力的多少倍（偏航那一行用它代替力臂）']],
        sub: '中间的方括号叫<b>矩阵</b>，就是一张数表。读法：<b>左边第几行 = 矩阵这一行的 4 个数，分别乘 f<sub>1</sub>…f<sub>4</sub> 再加起来</b>。比如第一行：T = f<sub>1</sub> + f<sub>2</sub> + f<sub>3</sub> + f<sub>4</sub>；第二行：τ<sub>x</sub> = l ×（左侧 f<sub>2</sub> + f<sub>3</sub> − 右侧 f<sub>1</sub> − f<sub>4</sub>），就是“力 × 力臂”。',
        st: { cam: 'top', cel: 1.1, cdist: 1.6, lab: 1, lt: 'num' },
        more: [{ t: '混控表怎么读；反过来算每个电机', html: `<p>正方向用 FRD（第 2 章：机身 x 朝前、y 朝右、z 朝下，和 PX4 一致）：滚转 + 右侧向下，俯仰 + 抬头，偏航 + 俯视顺时针。</p>
<p>反过来算（混控器真正做的事）：第 i 个电机 = 平分的 T/4，加上三个力矩各自摊到它头上的份额：</p>${K.tex('f_i = \\frac{\\cacc{T}}{4} + \\frac{s_{x,i}\\,\\tau_x}{4l} + \\frac{s_{y,i}\\,\\tau_y}{4l} + \\frac{s_{z,i}\\,\\tau_z}{4k_m}', { display: true })}
<p>s 是表里这一格的 +1 或 −1。为什么除以 4l：4 个电机一起分担这个力矩，每个只要出 1/4，再除以力臂换成推力。例子：总推力 26.88 N，滚转力矩 = 0.174 m × (14.44 − 12.44) N = 0.35 N·m。</p>` }] },
      { id: 'mixer', kick: '动手', type: 'demo', say: '拖动四个旋钮，看它们怎样分到四个电机上。', toc: '动手：混控器',
        task: '<ol><li>只把<b>滚转</b>拖到 +0.30 N·m：左侧 2、3 号升到 7.15 N，右侧 1、4 号降到 6.29 N，实际总推力仍是 26.9 N。</li><li>点“回到悬停”，只把<b>偏航</b>拖到 +0.030 N·m：1、2 号 7.26 N，3、4 号 6.18 N。推力差比 ① 还大，力矩却小了 10 倍。</li><li>回到悬停，把<b>总推力</b>拉到 52.4 N（开满），再把俯仰拖到 +0.30：前面 1、3 号顶到 13.1 N（变红、亮圈），实际俯仰力矩只有约 0.15 N·m，是你要的一半。</li></ol>',
        st: { cam: 'hero', caz: PI + 0.6, cel: 0.6, cdist: 1.9, lab: 1, lt: 'num' },
        mount: mixer },

      /* ---------- 先歪再走 ---------- */
      { sec: '想平移，先倾斜', kick: '第二个直觉', rw: { from: '想往右飞 → 把飞机往右推？', to: '推力只能顺着机身朝“头顶”：想往右，先向右歪。' }, cut: 1, toc: '想往右：先向右歪',
        sub: '四个推力都垂直于机身（沿第 2 章的机身 z 轴），没有一个桨是横着推的。',
        st: { cam: 'rear', cdist: 3.0, cty: 0.22, rot: 0.3, totA: 1, tot: W },
        beats: [{ at: 0.5, set: { xm: 1 }, dur: 0.5 }, { at: 1.6, strike: 1 }, { at: 2.2, type: 1 }, { at: 2.6, set: { xm: 0 }, dur: 0.6 }] },
      { id: 'tilt20', kick: '慢动作：歪 20°', say: '歪了以后，推力一部分往右推，竖直那截变短了。',
        sub: '把斜着的推力箭头拆成竖直、水平两截。<b>cos</b>（余弦）和 <b>sin</b>（正弦）就是这两截占的比例：cos 20° ≈ 0.94，竖直那截只剩推力的 94%；sin 20° ≈ 0.34。',
        read: [ro('推力', W, 1, 'N', 'acc'), ro('竖直', W * C20, 1, 'N', 'b', '26.9 × cos θ =', s => vertN(s)), ro('水平', W * S20, 1, 'N', 'warn', '26.9 × sin θ =', s => horzN(s)), ro('倾角 θ', 20, 0, '°', 'ink', '', s => s.roll)],
        st: { cam: 'rear', cdist: 3.3, cty: 0.12, rot: 0.3, totA: 1, tot: W, comp: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1, .r2, .r3' }, { at: 0.6, set: { roll: 20 }, dur: 4, e: 'io' }] },
      { id: 'drop', kick: '停一下，想一想', say: '推力不加，会怎样？', cut: 1, type: 'pause',
        sub: '竖直那截只剩 <b>25.3 N</b>，重量却是 <b>26.9 N</b>（红色箭头）。',
        think: { a: '一边往右走，一边往下掉：2 秒大约掉 1 米。', why: '竖直方向少了约 1.6 N，托不住，就以 0.59 m/s² 往下加速，2 秒掉 1.18 m。水平那截 9.2 N 同时把它往右推，2 秒走约 6.7 m（镜头跟着飞机，看地面的格子往左流）。' },
        st: { cam: 'rearW', rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1, roll: 20, h: 0.5 },
        beats: [{ click: true, reveal: 1 }, { at: 0.2, set: { y: 0.5 * (W * S20 / M) * 4, h: 0.5 - 0.5 * ((W - W * C20) / M) * 4 }, dur: 2, e: 'in' }],
        more: [{ t: '两条高度曲线（同一个模型算的）', mount: el => { el.innerHTML = K.fig(figDrop(), '横轴：时间（秒）；纵轴：高度（米），从 1.5 m 开始。红线：推力保持 51%，2 秒掉 1 米；青线：推力加到 55%，高度保住（刚开始那 0.3 s 机身还没歪够，多出的推力让它带着约 8 cm/s 慢慢上升）。用的是@{fly}“侧面飞一飞”的同一个模型离线算的。'); } }] },
      { kick: '补上推力', say: '把推力加到 26.9 ÷ cos 20° = 28.6 N。', cut: 1,
        sub: '竖直那截又等于重量，高度保住了。代价：推力要多约 6%（51% → 55%）。',
        read: [ro('推力', T20, 1, 'N', 'acc', '', s => s.tot), ro('竖直', W, 1, 'N', 'b', '', s => vertN(s)), ro('水平', W * Math.tan(K.rad(20)), 1, 'N', 'warn', '', s => horzN(s))],
        st: { cam: 'rearW', rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1, roll: 20 },
        beats: [{ at: 0.4, show: '.r0, .r1, .r2' }, { at: 0.8, set: { tot: T20 }, dur: 1.8 }] },
      { id: 'need', kick: '保持高度的式子', type: 'formula', say: '竖直那截要等于重量，所以：需要的推力 = 重量 ÷ cos θ。', toc: '式子：推力 = 重量 ÷ cos θ',
        tex: ['\\cb{T\\cos\\theta} = \\cbad{mg}\\quad\\Rightarrow\\quad \\cacc{T} = \\frac{\\cbad{mg}}{\\cos\\theta}', '\\theta_{\\max} = \\arccos\\frac{1}{1.95} \\approx 59^\\circ'],
        sym: [['T', '总推力（N）'], ['\\theta', '倾斜角（读“西塔”）'], ['m g', '重量 = 质量 2.74 kg × 重力加速度 9.81 m/s²'], ['\\arccos', '反余弦：“cos 等于这个数时，角是多少”']],
        sub: '推力最多是重量的 1.95 倍，所以 cos θ 最小只能到 1 ÷ 1.95 = 0.51，θ 最多约 59°（红色虚线）。曲线越往右越陡：倾 20° 要 55%，倾 45° 要 72%。',
        fig: figNeed, figCap: '横轴：倾角 θ（度）；纵轴：保持高度所需推力占最大推力的百分比。碰到红线（100% = 开满）的地方约 59°。',
        beats: [{ at: 0.8, on: ['.n20'], focus: { t: '.n20', label: '20° → 55%' } }, { at: 2.4, on: ['.n45'], focus: { t: '.n45', label: '45° → 72%' } }, { at: 4.0, on: ['.nmax'], focus: { t: '.nmax', label: '最多约 59°' } }],
        more: [{ t: '曲线细节', html: '<p>倾 20° 要多 6%（到 55%），倾 45° 要多 41%（到 72%）；推重比 1.95 时最大推力只够倾到 arccos(1/1.95) ≈ 59°。这是理想上限：实际还要给姿态控制留出推力差的余量，能稳定保持的倾角会更小。</p>' }] },
      { kick: '这才开始平移', say: '9.8 N 推着 2.74 kg：每过 1 秒，速度多 3.57 m/s。',
        sub: '<b>m/s²</b>（米每二次方秒）= 每秒速度增加多少。要停下？没有“倒车”可挂，只能往反方向歪，同样先转身。',
        read: [ro('加速度', G * Math.tan(K.rad(20)), 2, 'm/s²', 'warn', '9.8 ÷ 2.74 =')],
        st: { cam: 'rearW', caz: PI + 0.35, rot: 0.3, totA: 1, tot: T20, comp: 1, wt: 1, roll: 20, cfol: 0.93 },
        beats: (() => { const a = G * Math.tan(K.rad(20)), t1 = 1.3, x1 = 0.5 * a * t1 * t1, v = a * t1, t2 = 0.6, x2 = x1 + v * t2;
          return [{ at: 0.4, show: '.r0' }, { at: 0.6, set: { y: x1 }, dur: t1, e: 'in' }, { at: 0.6 + t1, set: { y: x2, roll: -20 }, dur: t2, e: 'lin' },
            { at: 0.6 + t1 + t2, set: { y: x2 + x1 }, dur: t1, e: 'out' }, { at: 0.6 + 2 * t1 + t2, set: { roll: 0, tot: W, cfol: 1 }, dur: 0.8 }]; })(),
        more: [{ t: '用侧视模型把整个过程算一遍（悬停 → 转身 → 平移 → 刹车）', mount: el => { el.innerHTML = '<p>站在飞机正后方看：只看得到左右两侧，每侧代表前后两个桨。这个简化模型里力臂取 0.25 m，转动惯量取 0.03 kg·m²（“转起来有多沉”：力矩 ÷ 转动惯量 = 角加速度，就像力 ÷ 质量 = 加速度）。rad 是弧度，1 rad ≈ 57°。</p>'; K.steps(el, { title: '从悬停到向右平移 20°，再刹住', steps: walk }); } }] },
      { kick: '最多能歪多少', say: '推力开满 52.4 N，竖直那截还得托住 26.9 N。', cut: 1,
        sub: '所以 cos θ 不能小于 26.9 ÷ 52.4 = 0.51，θ 最多约 <b>59°</b>。再歪就托不住，一定往下掉。',
        note: '这里只看力，先不管平移。',
        read: [ro('倾角 θ', TH, 0, '°', 'ink', '', s => s.roll), ro('推力', TMAX, 1, 'N', 'acc', '26.9 ÷ cos θ =', s => s.tot), ro('竖直', W, 1, 'N', 'b', '', s => vertN(s))],
        link: s => { s.tot = W / Math.cos(K.rad(s.roll)); },
        st: { cam: 'rearW', cdist: 4.7, cty: 0.3, rot: 0.3, totA: 1, tot: W, comp: 1, wt: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1, .r2' }, { at: 0.6, set: { roll: TH }, dur: 4, e: 'io' }, { at: 4.8, show: '.flm-note' }] },
      { id: 'fly', kick: '动手', type: 'demo', place: 'plate', say: '侧面飞一飞：歪 20°，再把推力补够。', toc: '动手：侧面飞一飞',
        task: '<ol><li>“推力 + 倾角”模式：把<b>倾角</b>拉到 20°，看飞机往右走、高度线往下掉，读数“竖直分量 / 重量”低于 100%。</li><li>点“重来”，倾角仍是 20°，把<b>总推力</b>拉到 55%（读数“保持高度要的推力”告诉你该给多少）：高度线变平，飞机越飞越快地往右走。</li><li>切到“直接控制两个桨”：只把左侧桨调高 1%，机身会一直往右歪、最后翻过去。要稳住姿态，得有人一直盯着倾角、不停地调两侧推力，这就是后面各章“控制器”要做的事。</li></ol>',
        st: { cam: 'hero' }, mount: flight },

      /* ---------- 欠驱动 ---------- */
      { sec: '4 个旋钮，6 个量', kick: '数一数', say: '要管 6 个量，手里只有 4 个旋钮。', small: 1, toc: '欠驱动：4 个旋钮管 6 个量',
        fig: figUnder, figCap: '左：4 个旋钮。中：三个转角（第 2 章）。右：三个位置。实线 = 能直接推；虚线 = 要先歪才能推到。',
        cap: '6 个量：位置 3 个（上下、左右、前后），转角 3 个（滚转、俯仰、偏航）。<b>点一下</b>，看每个旋钮管到哪。',
        beats: [
          { click: true, on: ['.kT', '.eT', '.pZ'], focus: { t: '.kT', label: '总推力' }, cap: '<b>总推力</b>直接管上下：推力本来就朝上。' },
          { click: true, on: ['.kR', '.kP', '.kY', '.eR', '.eP', '.eY', '.aR', '.aP', '.aY'], focus: { t: '.aR, .aP, .aY', label: '三个转角' }, cap: '<b>三个力矩</b>管三个转角。' },
          { click: true, on: ['.aR', '.aP', '.hR', '.hP', '.pY', '.pX'], focus: { t: '.pY, .pX', label: '没有旋钮' }, cap: '左右、前后<b>没有旋钮</b>：只有滚转、俯仰歪了，推力才有水平那截，才能管到它们。' },
          { click: true, on: ['.kY', '.eY', '.aY'], focus: { t: '.aY', label: '偏航' }, cap: '<b>偏航角</b>只管机头朝哪，不直接推动飞机。' },
          { click: true, on: null, focus: null, cap: '旋钮比要管的量少，这叫<b>欠驱动</b>（under-actuated）。所以飞控分两层：外层管位置、算出“该歪多少度”；里层管姿态、算出力矩。这种一层套一层的结构叫<b>级联控制</b>，第 8 章细讲。' }] },
      { kick: '在真实飞控里', say: '这一章讲的，就是“控制器”和“电机”之间的那一步。', small: 1, toc: 'PX4 里的混控',
        fig: img('px4_mixing_overview.png', 'PX4 中控制器到电机的流程', '图：PX4 User Guide，CC BY 4.0', 640), figCap: 'PX4 官方文档里的流程图（英文原图），从左往右读。',
        sub: '图从左到右：position setpoint（位置目标）→ Generic controllers（位置、姿态、角速度几层控制器）→ desired torque &amp; thrust（想要的力矩和推力，就是本章的 4 个旋钮）→ output allocation（按机型分配，括号里的 mixing 就是混控）→ actuator commands（给每个电机的指令）。',
        st: { cam: 'hero' },
        more: [{ t: 'PX4 的控制分配和电机编号', html: `<ul>
<li><b>控制分配</b>：模块 <span class="mono">control_allocator</span> 接收“三个力矩 + 推力”，输出每个电机 0～1 的指令。<span class="mono">CA_ROTORn_PX / PY</span> 是第 n 个电机的位置（米，FRD），<span class="mono">CA_ROTORn_KM</span> 的正负号表示转向（正 = 逆时针）。PX4 v1.13 及以前用固定的混控文件，之后换成了这个模块。</li>
<li><b>电机编号</b>：1 右前（逆）、2 左后（逆）、3 左前（顺）、4 右后（顺）。PX4 自带 X500 仿真机架（<span class="mono">4001_gz_x500</span>）的参数正是 PX/PY = (0.174, 0.174)、(−0.174, −0.174)、(0.174, −0.174)、(−0.174, 0.174)，KM = +0.05、+0.05、−0.05、−0.05（参数里从 0 数起，0 号 = 1 号电机）。</li>
<li><b>真机上</b>：第一次起飞前，要在地面站 QGroundControl 的 Actuators 页面逐个转电机，核对编号和转向。接错一个，起飞瞬间就会翻。某个电机已经顶到 0 或 100% 时，PX4 会优先保住滚转、俯仰，先牺牲偏航。</li></ul>` + img('px4_QuadRotorX.svg', 'PX4 四旋翼 X 型电机编号', '图：PX4 User Guide，CC BY 4.0（蓝 = 逆时针，绿 = 顺时针）', 240) }] },
      { kick: '顺便看看', say: '同样的物理，在火星。', model: 'ingenuity', cut: 1, toc: '番外：火星直升机',
        sub: 'NASA 的火星直升机 Ingenuity 重 1.8 kg，桨尖到桨尖约 1.2 m。火星空气不到地球的 1%，重力约是地球的 38%（3.71 m/s²），所以它的桨要转得非常快。道理还是同一条：推力要托住重量。',
        note: '它是共轴双旋翼（上下两副桨反着转，反扭矩互相抵消），倾斜靠的是另一套操纵机构，和四旋翼不一样。三维模型：NASA/JPL-Caltech（按 1/2 比例显示）。',
        st: { cam: 'hero', caz: PI + 0.5, cel: 0.25, cdist: 1.9, cty: 0.05, flow: 0, rot: 0.6 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.8, show: '.flm-note' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '无人机正在悬停，你想让它向<b>左</b>平移。第一步应该怎么做？',
        o: ['四个桨一起加速', '让机身向左倾：右侧两个桨暂时转快一点', '让机身向右倾：左侧两个桨暂时转快一点', '让对角那对桨转快一点'], a: 1,
        e: '推力垂直于机身。机身向左倾，推力才有朝左的一截。右侧两个桨更快，右边被抬高，机身就向左倒。容易选的“向右倾、左侧桨快”方向反了：那样推力的水平分量朝右，飞机往右走。',
        w: { 0: '四个一起加速，推力还是朝正上方，只会上升（@{rw1}）。', 2: '方向反了：左侧桨快，机身向右倒，推力的水平那截朝右，飞机往右走。', 3: '对角那对快，是反扭矩不平衡，机身原地转头（偏航），推力不会朝左。' },
        h: '想想推力箭头插在机身上：要有向左的一截，机身该往哪边倒？', st: { cam: 'hero' } },
      { type: 'quiz', q: '倾角 20°，总推力保持 51% 不动，会发生什么？',
        o: ['水平移动，高度不变', '水平移动，同时往下掉', '原地不动', '往上升'], a: 1,
        e: '竖直那截变成 T·cos20° ≈ 0.94T，托不住重量了（@{drop}：差 1.62 N）。要把推力加到 51% ÷ cos20° ≈ 55% 才能保住高度。容易选的“高度不变”忽略了推力已经斜了、朝上那截变短。',
        w: { 0: '推力没变，但它斜了，朝上那截变短（26.9 → 25.3 N），托不住重量，会往下掉。', 2: '推力有了水平那截（9.2 N），一定会横着走。', 3: '方向想反了：歪斜只会让朝上那截变短，不会变长。' },
        h: '倾斜以后，推力竖直方向的那一截变长了还是变短了？', st: { cam: 'rearW', roll: 20, totA: 1, comp: 1, rot: 0.3 } },
      { type: 'quiz', q: '2.74 kg 的飞机倾 20° 并保持高度，水平加速度大约是多少？',
        o: ['0.59 m/s²', '3.57 m/s²', '9.81 m/s²', '28.6 m/s²'], a: 1,
        e: '保持高度时推力要加到 28.6 N，它的水平那截 28.6 × sin20° = 9.78 N，÷ 2.74 kg ≈ 3.57 m/s²。容易选的 0.59 m/s² 是推力不加时往下掉的加速度，不是水平的。',
        w: { 0: '0.59 m/s² 是推力不加时往下掉的加速度（竖直方向），不是水平的。', 2: '9.81 m/s² 是重力加速度；要倾到 45° 才有这么大的水平加速度。', 3: '28.6 是推力，单位是 N，不是加速度。' },
        h: '先算推力要加到多少（26.9 ÷ cos20°），再取它的水平那截（× sin20°），最后 ÷ 质量。', st: { cam: 'rearW', roll: 20, totA: 1, tot: T20, comp: 1, wt: 1, rot: 0.3 } },
      { type: 'quiz', q: '原地转头（偏航）靠的是什么？',
        o: ['一侧推力比另一侧大', '两对反着转的桨，反扭矩不平衡', '机身倾斜', '尾桨'], a: 1,
        e: '一对逆时针、一对顺时针。两对转速不一样，反扭矩不再抵消，机身就会转。这个力矩比较小（同样差 0.5 N，只有滚转的约 1/12），所以四旋翼转头比倾斜慢。容易选的“一侧推力比另一侧大”产生的是滚转或俯仰（机身歪），不是转头。',
        w: { 0: '一侧推力大，产生的是滚转或俯仰：机身歪，不是转头。', 2: '机身倾斜只会让推力有水平那截，让飞机横着走。', 3: '四旋翼没有尾桨。尾桨是单旋翼直升机用来抵消反扭矩的。' },
        h: '回想@{yawq}到@{yaw}：转头时是哪两个电机变快？为什么？', st: { cam: 'top', lab: 1, lt: 'spin', arcR: 0.6 }, v2: 'top' },
      { type: 'quiz', q: 'PX4 四旋翼 X 型里，1 号电机在哪、怎么转（从上往下看）？',
        o: ['左前，顺时针', '右前，逆时针', '右后，顺时针', '左后，逆时针'], a: 1,
        e: '1 右前（逆）、2 左后（逆）、3 左前（顺）、4 右后（顺）。对角的两个转向相同。容易选的“左前，顺时针”是 3 号：PX4 的编号不是绕一圈数的，1、2 号在对角上，要记住（真机上要在地面站里核对）。',
        w: { 0: '左前、顺时针的是 3 号。PX4 的编号不是绕一圈数的。', 2: '右后、顺时针的是 4 号。', 3: '左后、逆时针的是 2 号：它和 1 号在对角上，转向相同。' },
        h: '翻回@{motors}，或@{mixtab}混控表的第一行。', st: { cam: 'top', h: 'land', spin: 0, rot: 0, lab: 0 }, v2: 'top' },
      { type: 'quiz', q: '如果一架无人机的推力最多只有自身重量的 1.1 倍，在保持高度的前提下，它最多能倾斜多少度？',
        o: ['约 25°', '约 45°', '约 60°', '想倾多少都行'], a: 0,
        e: '要满足 1.1 × cos θ ≥ 1，即 cos θ ≥ 0.91，θ ≤ 24.6°。容易选的“约 60°”是推重比 1.95 时的答案：推重比小，能倾的角度也小。' + K.ours('', '示例飞机的推重比是 1.95') + '，理论上最多能倾约 59°；实际还要给姿态控制留余量。',
        w: { 1: '45° 时 cos = 0.71，需要 1 ÷ 0.71 = 1.41 倍重量的推力，比 1.1 倍大。', 2: '约 60° 是推重比 1.95 时的答案。推重比只有 1.1，能倾的角度小得多。', 3: '倾斜后需要的推力 = 重量 ÷ cos θ，越歪越大，总会超过最大推力。' },
        h: '保持高度要求：最大推力 × cos θ ≥ 重量（@{need}的式子）。', st: { cam: 'rearW', cdist: 4.2, roll: 25, totA: 1, wt: 1, rot: 0.3 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 3 章 · 完', say: '这一章，就这三件事。',
        take: ['四个转速 = 一个总推力 + 三个力矩，混控表负责互相换算（<b>混控</b>）。', '想平移，先倾斜；倾斜了要加推力（÷ cos θ），倾斜有上限（约 59°）。', '4 个旋钮管 6 个量：<b>欠驱动</b>，所以飞控“先转身、再移动”，分成外层和里层（第 8 章）。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>R. Mahony, V. Kumar, P. Corke，Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor，IEEE Robotics &amp; Automation Magazine，19(3)，2012。</li>
<li>全权，《多旋翼飞行器设计与控制》，电子工业出版社，2018（英文版 Introduction to Multicopter Design and Control，Springer，2017）。</li>
<li>PX4 官方文档，Control Allocation：<span class="mono">docs.px4.io/main/en/concept/control_allocation.html</span></li>
<li>PX4 官方文档，Airframe Reference（各机型电机编号和转向图）：<span class="mono">docs.px4.io/main/en/airframes/airframe_reference.html</span></li>
<li>PX4 源码 <span class="mono">src/modules/control_allocator/module.yaml</span>（CA_ROTOR* 定义，KM 正值 = 逆时针）。</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}Ingenuity 三维模型：NASA/JPL-Caltech（不代表 NASA 认可本课程）。电机编号图、基本动作图、混控位置图：PX4 User Guide，CC BY 4.0，未修改。</p>` }] },
    ],
  });
})();
