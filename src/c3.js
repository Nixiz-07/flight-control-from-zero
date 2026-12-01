K.add({ id: 'c3', num: 3, title: '四旋翼为什么能飞', sub: '推力、力矩、混控、欠驱动，以及为什么要先倾斜才能移动', render(el) {
const S = K.S;
/* page-enter motion (shell.html CSS): solid strokes draw themselves in, in document order; pop() fades a group in */
const anim = (svg, d0, step) => { let k = 0; d0 = d0 == null ? 0.2 : d0; step = step || 0.12;
  return svg.replace(/<(line|path|polyline)\b[^>]*>/g, t => {
    if (!/class="sv-l-(acc|warn|bad|b|ink)"/.test(t) || /stroke-dasharray/.test(t)) return t;
    const d = `--d:${(d0 + step * k++).toFixed(2)}s;`;
    t = t.replace('class="sv-l-', 'pathLength="1" class="draw sv-l-');
    return /style="/.test(t) ? t.replace('style="', 'style="' + d) : t.replace(/\/?>$/, m => ` style="${d}"${m}`);
  }); };
const pop = (body, d) => `<g class="pop" style="--d:${d}s">${body}</g>`;
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
const img = (file, alt, credit, w) => `<figure class="svgfig narrow"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:6px"><figcaption>${credit}</figcaption></figure>`;
/* numbers of this chapter (same model as the demo: K.Quad, m = 2.74 kg, max thrust = 1.95 x weight) */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, HOV = 100 / 1.95;   /* 26.88 N, 52.41 N, 51.3 % */
const f2 = v => v.toFixed(2), f1 = v => v.toFixed(1);
/* real X500 geometry for the mixing example (PX4 4001_gz_x500: CA_ROTOR*_PX/PY = +-0.174 m; datasheet k_m = 0.014 m) */
const ARM = 0.174, KMR = 0.014, F4 = W / 4, DF = 0.5;
const rollReal = ARM * (2 * (F4 + DF) - 2 * (F4 - DF)), yawReal = KMR * (2 * (F4 + DF) - 2 * (F4 - DF));

/* ---------- figure: hover thrust = 51 % of max ---------- */
const bx0 = 150, bx1 = 770, bsc = (bx1 - bx0) / TMAX;
const figHover = S.svg(820, 170,
  S.text(20, 58, '四个桨合起来', 'sv-t', 'start') +
  `<rect x="${bx0}" y="40" width="${bx1 - bx0}" height="28" rx="5" class="sv-box"/>` +
  `<rect x="${bx0}" y="40" width="${(W * bsc).toFixed(1)}" height="28" rx="5" class="sv-fill-acc" opacity=".8"/>` +
  S.text(bx0 + W * bsc / 2, 30, '悬停：托住重量 2.74 × 9.81 = 26.9 N', 'sv-t') +
  S.text(bx1, 88, '最大 52.4 N（重量的 1.95 倍）', 'sv-s', 'end') +
  S.text(bx0 + W * bsc, 88, '51%', 'sv-n') +
  S.text(20, 128, '每个桨', 'sv-t', 'start') +
  [0, 1, 2, 3].map(i => {
    const x = bx0 + i * 160, w = 140, sc = w / (TMAX / 4);
    return `<rect x="${x}" y="112" width="${w}" height="20" rx="4" class="sv-box"/><rect x="${x}" y="112" width="${(W / 4 * sc).toFixed(1)}" height="20" rx="4" class="sv-fill-acc" opacity=".55"/>` +
      S.text(x + w / 2, 152, '用 6.72 N / 最多 13.1 N', 'sv-s');
  }).join(''),
  '悬停推力占最大推力的 51%');

/* ---------- figure: top view, four ways to change the four rotor speeds ---------- */
/* PX4 quadrotor X (4001_gz_x500, CA_ROTOR0..3): 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW */
const NUM = { fr: 1, rl: 2, fl: 3, rr: 4 }, CCW = { fr: 1, rl: 1 };
function topQuad(cx, cy, fast, slow, title, sub, yaw) {
  const s = 44, r = 25, P = { fl: [-s, -s], fr: [s, -s], rl: [-s, s], rr: [s, s] };
  let b = `<line x1="${cx - s}" y1="${cy - s}" x2="${cx + s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/><line x1="${cx + s}" y1="${cy - s}" x2="${cx - s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/>` +
    `<rect x="${cx - 13}" y="${cy - 15}" width="26" height="30" rx="4" class="sv-fill-ink"/>` +
    `<path d="M${cx} ${cy - 84} l-8 12 h16 z" class="sv-fill-warn"/>` + S.text(cx + 12, cy - 74, '机头', 'sv-s warn', 'start');
  Object.keys(P).forEach(k => {
    const x = cx + P[k][0], y = cy + P[k][1], c = CCW[k] ? 'acc' : 'b', f = fast.includes(k), sl = slow.includes(k);
    b += `<circle cx="${x}" cy="${y}" r="${r}" class="sv-box" style="stroke:none"/><circle cx="${x}" cy="${y}" r="${r}" class="sv-l-${c}" style="stroke-width:${f ? 4.5 : 1.6}"${sl ? ' stroke-dasharray="4 4"' : ''}/>` +
      S.text(x, y + 5, NUM[k] + (CCW[k] ? '逆' : '顺'), 'sv-s ' + c);
    if (f || sl) b += S.text(x + (P[k][0] > 0 ? 1 : -1) * (r + 10), y + (P[k][1] > 0 ? 22 : -16), f ? '快' : '慢', f ? 'sv-t' : 'sv-s', P[k][0] > 0 ? 'start' : 'end');
  });
  if (yaw) b += `<path d="M${cx} ${cy - 24} A24 24 0 1 1 ${cx - 24} ${cy}" class="sv-l-warn" marker-end="url(#AH-warn)"/>`;
  return b + S.text(cx, cy + 102, title, 'sv-t') + S.text(cx, cy + 120, sub, 'sv-s');
}
const figFour = anim(S.svg(820, 262,
  pop(topQuad(105, 112, ['fl', 'fr', 'rl', 'rr'], [], '上升：四个一起快', '总推力'), 0.2) +
  pop(topQuad(310, 112, ['fl', 'rl'], ['fr', 'rr'], '左边快、右边慢', '向右倒：滚转（roll）'), 0.5) +
  pop(topQuad(515, 112, ['rl', 'rr'], ['fl', 'fr'], '后面快、前面慢', '机头低下：俯仰（pitch）'), 0.8) +
  pop(topQuad(720, 112, ['fr', 'rl'], ['fl', 'rr'], '“逆”那对快', '机身顺时针转：偏航（yaw）', 1), 1.1),
  '俯视图：四种改转速的方式，对应总推力、滚转、俯仰、偏航'), 0.2, 0.06);

/* ---------- figure: mixing table (FRD signs, as PX4) ---------- */
const MIX = [['1', '右前', '逆', -1, 1, 1], ['2', '左后', '逆', 1, -1, 1], ['3', '左前', '顺', 1, 1, -1], ['4', '右后', '顺', -1, -1, -1]];
const CX = [22, 62, 100, 146, 196, 244, 292, 344], sg = v => v > 0 ? '+1' : '−1';
const mixTop = (cx, cy, vals) => {
  const s = 46, P = { fl: [-s, -s], fr: [s, -s], rl: [-s, s], rr: [s, s] };
  let b = `<line x1="${cx - s}" y1="${cy - s}" x2="${cx + s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/><line x1="${cx + s}" y1="${cy - s}" x2="${cx - s}" y2="${cy + s}" class="sv-l-ink" style="stroke-width:4"/>` +
    `<path d="M${cx} ${cy - 88} l-8 12 h16 z" class="sv-fill-warn"/>` + S.text(cx + 12, cy - 78, '机头', 'sv-s warn', 'start');
  Object.keys(P).forEach(k => {
    const x = cx + P[k][0], y = cy + P[k][1], c = CCW[k] ? 'acc' : 'b';
    b += g('m' + NUM[k], `<circle cx="${x}" cy="${y}" r="24" class="sv-box" style="stroke:none"/><circle cx="${x}" cy="${y}" r="24" class="sv-l-${c}" style="stroke-width:2.5"/>` + S.text(x, y + 5, NUM[k] + (CCW[k] ? '逆' : '顺'), 'sv-t'));
    if (vals) b += S.text(x + (P[k][0] > 0 ? 32 : -32), y + 5, vals[NUM[k] - 1] + ' N', 'sv-n', P[k][0] > 0 ? 'start' : 'end');
  });
  return b;
};
const COLK = ['cT', 'cR', 'cP', 'cY'];
const RY = i => 268 + i * 30;
const figMix = S.svg(390, 430,
  mixTop(190, 120) +
  ['电机', '位置', '转向'].map((h, i) => S.text(CX[i], 236, h, 'sv-s')).join('') +
  `<line x1="4" y1="246" x2="386" y2="246" class="sv-l-grid"/>` +
  MIX.map((r, i) => S.text(CX[0], RY(i), r[0], 'sv-t') + S.text(CX[1], RY(i), r[1], 'sv-s') + S.text(CX[2], RY(i), r[2], 'sv-s ' + (r[2] === '逆' ? 'acc' : 'b'))).join('') +
  ['总推力', '滚转', '俯仰', '偏航'].map((h, j) => g(COLK[j], `<rect x="${CX[3 + j] - 23}" y="220" width="46" height="150" rx="6" fill="transparent"/>` + S.text(CX[3 + j], 236, h, 'sv-s') +
    MIX.map((r, i) => S.text(CX[3 + j], RY(i), j ? sg(r[2 + j]) : '+1', 'sv-n')).join(''))).join('') +
  g('cE', `<rect x="${CX[7] - 32}" y="220" width="70" height="150" rx="6" fill="transparent"/>` + S.text(CX[7], 236, '例：右滚', 'sv-s warn') +
    MIX.map((r, i) => S.text(CX[7], RY(i), f2(F4 + DF * r[3]) + ' N', 'sv-nw')).join('')) +
  S.text(195, 396, '每个电机 = 总推力 ÷ 4，再按符号加减', 'sv-s') +
  S.text(195, 418, '正方向同 PX4：滚转 + 右侧下，俯仰 + 抬头，偏航 + 顺时针', 'sv-s'),
  '混控表：四个旋钮怎样加减到四个电机上');

/* ---------- figure: thrust is always perpendicular to the body (tilt th in degrees, + = leans right) ---------- */
const th20 = K.rad(20), T20 = W / Math.cos(th20), ps = 5.5, cx = 210, cy = 200;
function vecSvg(thd) {
  const th = K.rad(thd), T = W / Math.cos(th), tx = cx + T * ps * Math.sin(th), ty = cy - T * ps * Math.cos(th), hz = T * Math.sin(th), ax = hz / M;
  const sgn = thd >= 0 ? 1 : -1;
  return S.svg(820, 360,
    S.quad(cx, cy, thd, 78, {}) +
    g('vT', `<line x1="${cx}" y1="${cy}" x2="${tx.toFixed(1)}" y2="${ty.toFixed(1)}" class="sv-l-acc" style="stroke-width:3.5" marker-end="url(#AH-acc)"/>` + S.text((cx + tx) / 2 + 14 * sgn, (cy + ty) / 2 - 10, '推力 ' + T.toFixed(1) + ' N', 'sv-n', sgn > 0 ? 'start' : 'end')) +
    g('vZ', `<line x1="${cx}" y1="${cy}" x2="${cx}" y2="${ty.toFixed(1)}" class="sv-l-b" marker-end="url(#AH-b)"/>` + S.text(cx - 12 * sgn, ty + 50, '竖直 ' + W.toFixed(1) + ' N', 'sv-nb', sgn > 0 ? 'end' : 'start')) +
    (Math.abs(thd) > 0.5 ? g('vX', `<line x1="${cx}" y1="${ty.toFixed(1)}" x2="${tx.toFixed(1)}" y2="${ty.toFixed(1)}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text((cx + tx) / 2, ty - 12, '水平 ' + Math.abs(hz).toFixed(1) + ' N', 'sv-nw')) : g('vX', '')) +
    `<line x1="${cx}" y1="${cy + 12}" x2="${cx}" y2="${cy + 12 + W * ps}" class="sv-l-ink" marker-end="url(#AH-ink)"/>` + S.text(cx - 10, cy + 120, '重力 26.9 N', 'sv-s', 'end') +
    `<circle cx="${(cx + 78 * Math.cos(th)).toFixed(1)}" cy="${(cy + 78 * Math.sin(th)).toFixed(1)}" r="12" class="sv-fill-warn" opacity=".3"/>` +
    S.text(450, 70, '倾斜 θ = ' + thd.toFixed(0) + '°', 'sv-big', 'start') +
    S.text(450, 110, '推力 = 26.9 ÷ cos' + Math.abs(thd).toFixed(0) + '° = ' + T.toFixed(1) + ' N（' + (T / TMAX * 100).toFixed(1) + '%）', 'sv-n', 'start') +
    S.text(450, 140, '竖直：' + T.toFixed(1) + ' × cosθ = 26.9 N，托住重量', 'sv-nb', 'start') +
    S.text(450, 170, '水平：' + T.toFixed(1) + ' × sinθ = ' + Math.abs(hz).toFixed(1) + ' N', 'sv-nw', 'start') +
    S.text(450, 200, '÷ 2.74 kg = ' + Math.abs(ax).toFixed(2) + ' m/s² 的水平加速度', 'sv-s', 'start') +
    S.text(450, 250, '拖动橙色圆点（或下面的滑块）改倾角', 'sv-s', 'start'),
    '倾斜时推力分成竖直和水平两部分');
}

/* ---------- figure: thrust needed to hold height vs tilt ---------- */
const need = []; for (let a = 0; a <= 64; a += 1) need.push([a, HOV / Math.cos(K.rad(a))]);
const amax = K.deg(Math.acos(1 / 1.95));
const figNeed = anim(S.svg(420, 270,
  S.text(228, 264, '倾角 θ（°）', 'sv-s') +
  S.plot(0, 0, 420, 250, { title: '保持高度需要的推力（% 最大值）', x: [0, 64], y: [40, 110], xu: '°', xt: [0, 20, 40, 59], yt: [51, 72, 100],
    series: [{ pts: need, c: 'acc' }], hl: [{ v: 100, c: 'bad' }] }).replace(/(<polyline [^>]*class=")/, '$1trace ') + S.text(52, 48, '最大推力 100%', 'sv-s bad', 'start') +
  `<line x1="${44 + amax / 64 * 368}" y1="26" x2="${44 + amax / 64 * 368}" y2="224" class="sv-l-bad" stroke-dasharray="3 3" style="stroke-width:1"/>` +
  S.text(44 + 20 / 64 * 368, 206, '20° → 55%', 'sv-s acc') + S.text(44 + 45 / 64 * 368 - 10, 118, '45° → 72%', 'sv-s acc', 'end'),
  '保持高度需要的推力随倾角增大'), 0.3);

/* ---------- figure: the demo's own model run offline: tilt 20 deg with and without extra thrust ---------- */
function run(pct) {
  const q = new K.Quad({ z: 1.5 }), out = [[0, 1.5]];
  for (let n = 1; n <= 1000; n++) { q.step(0.002, pct / 100 * q.Tmax, K.att(q, th20)); if (n % 20 === 0) out.push([n * 0.002, q.z]); }
  return out;
}
const rA = run(HOV), rB = run(HOV / Math.cos(th20));
const figDrop = anim(S.svg(420, 270,
  S.text(228, 264, '时间（s）', 'sv-s') +
  S.plot(0, 0, 420, 250, { title: '倾 20° 后的高度（m）', x: [0, 2], y: [0, 2], xu: 's', yt: [0, 0.5, 1, 1.5, 2],
    series: [{ pts: rA, c: 'bad', label: '不加推力' }, { pts: rB, c: 'acc', label: '加推力' }] }).replace(/(<polyline [^>]*class=")/g, '$1trace '),
  '推力不变时，倾斜后会掉高度'), 0.3, 0.3);

/* ---------- figure: 6 things to control, 4 knobs ---------- */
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

/* ---------- figure: relation to other chapters ---------- */
const figRel = S.svg(820, 190,
  pop(S.box(10, 10, 180, 70, '第 1 章 硬件', '电机 + 桨 = 推力，推重比'), 0.2) + pop(S.box(220, 10, 180, 70, '第 2 章 坐标系', '机身 z 轴、三个转角'), 0.4) +
  pop(S.box(430, 10, 180, 70, '第 3 章（本章）', '推力 + 力矩 → 先歪再走', 'hl'), 0.6) + pop(S.box(640, 10, 175, 70, '第 4 章 动力学', '把这些写成方程'), 0.8) +
  S.arrow(190, 45, 218, 45) + S.arrow(400, 45, 428, 45) + S.arrow(610, 45, 638, 45) +
  S.box(430, 112, 180, 64, '第 6 章 PX4', '控制分配 = 本章混控表', 'px') + S.arrow(520, 80, 520, 110, { dash: 1 }) +
  S.text(640, 140, '第 4 章再加上：电机延迟、', 'sv-s', 'start') + S.text(640, 160, '空气阻力、转动惯量', 'sv-s', 'start'),
  '和前后章的关系');

/* ---------- walkthrough: hover -> tilt -> move -> brake (side view, 2 rotors = the demo model) ---------- */
const NS = 5;   /* px per N for rotor arrows */
function side(th, TL, TR, lines, extra) {
  return S.svg(820, 220,
    `<line x1="40" y1="200" x2="420" y2="200" class="sv-l-grid"/>` +
    S.quad(230, 140, th, 90, { fl: TL * NS, fr: TR * NS }) +
    S.text(120, 214, '左侧 ' + f2(TL) + ' N', 'sv-n') + S.text(340, 214, '右侧 ' + f2(TR) + ' N', 'sv-n') +
    lines.map((l, i) => S.text(460, 50 + i * 30, l[0], l[1] || 'sv-t', 'start')).join('') + (extra || ''), '侧视图：两侧推力');
}
const Th = W / 2, T2 = T20 / 2;
const realFig = S.svg(820, 250,
  mixTop(200, 130, MIX.map(r => f2(F4 + DF * r[3]))) +
  S.text(420, 44, '换成真实的 4 个电机（从上往下看）', 'sv-t', 'start') +
  S.text(420, 74, '左侧 2、3 号各 +0.5 N，右侧 1、4 号各 −0.5 N', 'sv-s', 'start') +
  S.text(420, 104, '总推力：2 × 7.22 + 2 × 6.22 = 26.88 N，不变', 'sv-n', 'start') +
  S.text(420, 134, '滚转力矩：0.174 m × (14.44 − 12.44) = ' + f2(rollReal) + ' N·m', 'sv-n', 'start') +
  S.text(420, 158, '（X 形：每个桨离滚转轴只有 0.174 m）', 'sv-s', 'start') +
  S.text(420, 192, '同样 ±0.5 N 换成偏航：0.014 × 2 = ' + yawReal.toFixed(3) + ' N·m', 'sv-nw', 'start') +
  S.text(420, 214, '只有滚转的 1/' + (rollReal / yawReal).toFixed(0) + '，所以转头比倾斜慢', 'sv-s', 'start'),
  '混控：真实四个电机的推力');
const steps = [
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
  { svg: realFig,
    t: '<b>回到真实的四个电机</b>：第 2 步的“左边 +1 N、右边 −1 N”，按混控表就是 2、3 号各 <b>7.22 N</b>，1、4 号各 <b>6.22 N</b>。真实 X 形机架上每个桨离滚转轴 0.174 m，力矩是 <b>' + f2(rollReal) + ' N·m</b>（侧视模型把力臂简化成 0.25 m，算出 0.5 N·m）。' },
];
/* ---------- formulas ---------- */
const T = s => K.tex(s, { display: true });
const texMix = T('\\begin{bmatrix}\\cacc{T}\\\\ \\tau_x\\\\ \\tau_y\\\\ \\tau_z\\end{bmatrix}=\\begin{bmatrix}1&1&1&1\\\\ -l&l&l&-l\\\\ l&-l&l&-l\\\\ k_m&k_m&-k_m&-k_m\\end{bmatrix}\\begin{bmatrix}f_1\\\\f_2\\\\f_3\\\\f_4\\end{bmatrix},\\quad l=0.174\\,\\text{m},\\ k_m=0.014\\,\\text{m}') +
  T('f_i = \\frac{\\cacc{T}}{4} + \\frac{s_{x,i}\\,\\tau_x}{4l} + \\frac{s_{y,i}\\,\\tau_y}{4l} + \\frac{s_{z,i}\\,\\tau_z}{4k_m}');
const texVec = T('\\qc{fz}{b}{F_z} = \\qc{thr}{acc}{T}\\cos\\theta,\\qquad \\qc{fx}{warn}{F_x} = \\qc{thr}{acc}{T}\\sin\\theta,\\qquad a_x = \\frac{\\qc{fx}{warn}{T\\sin\\theta}}{m}');
const texNeed = T('\\cacc{T}_{\\text{需要}} = \\frac{mg}{\\cos\\theta},\\qquad \\theta_{\\max} = \\arccos\\frac{1}{1.95} \\approx 59^\\circ');

el.innerHTML = `
<div id="hook"></div>
<div class="btnrow" id="hookBtns"></div>
<p class="try" data-chip="试一试">依次点上面的“上升、向右滚、低头、转头”，盯住右边模型上的青色箭头：箭头越长，那个电机的<span class="term">推力</span>（桨把空气往下推、空气反过来把飞机往上托的力，单位牛顿 N）越大。看每个动作是哪几根箭头变长、哪几根变短。机身的动作只是示意，不是仿真。</p>
<p class="legend">封面上三个数字怎么读：飞控（飞机上的控制电脑）能直接调的只有 <b>4 个“旋钮”</b>，就是本章要讲的“总推力 + 三个转动力矩”；而飞机要管住 <b>6 个量</b>：位置 3 个（前后、左右、上下）加转角 3 个（第 2 章的滚转、俯仰、偏航）。<b>51%</b>：${K.ours('', '示例飞机')}四个桨开满能推起 1.95 倍体重（第 1 章的<span class="term">推重比</span>），所以悬停只需要 1 ÷ 1.95 ≈ 51% 的最大推力。</p>
<p style="margin:18px 0"><a class="btn primary" href="#c3film" style="font-size:17px;padding:12px 22px;border-radius:10px;text-decoration:none;display:inline-block">▶ 观看导览（约 4 分钟）</a> <span style="color:var(--soft);font-size:14px">一段点击翻页的动画，先看懂本章的来龙去脉</span></p>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>四个桨只能改转速，怎么就能上升、倾斜、转头？</li>
<li>为什么横着走必须先歪？歪 20° 推力要加多少？</li>
<li>4 个“旋钮”管 6 个量，这叫什么，意味着什么？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c1">第 1 章</a>（电机 + 桨 = 推力，推重比）、<a href="#c2">第 2 章</a>（机身 z 轴，三个转角）。</p>
${K.more('展开：51% 的图解',K.fig(figHover, '飞控能直接改的只有四个桨的转速，转得越快，<span class="term">推力</span>越大。' + K.ours('', '示例飞机（接近 Holybro X500 V2 加机械臂的量级）约 2.74 kg') + '，四个桨开满能推 1.95 倍重量（推重比，第 1 章），所以悬停只用 1 ÷ 1.95 ≈ 51%。'))}
${K.more('展开：同样的物理，在火星', `<div id="mars3d"></div><p>NASA 的火星直升机 Ingenuity 重 1.8 kg，桨尖到桨尖约 1.2 m。火星空气不到地球的 1%（NASA），重力约是地球的 38%（3.71 m/s²），所以它的桨要转得非常快。道理还是同一条：推力要托住重量。它是共轴双旋翼（上下两副桨反着转），倾斜靠的是另一套操纵机构，和四旋翼不一样。三维模型：NASA/JPL-Caltech（图中按 1/2 比例显示）。</p>`)}
${K.more('展开：三维模型说明', `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放，电机比真机大一号。${K.ours('', '')}橙色数字是 PX4 的电机编号，箭头长短表示推力。上面的按钮只示意“哪几个电机变快”，机身姿态是示意，不是仿真。</p>`)}

<h2>四个桨，四种动作</h2>
<p class="lead1">四个转速 = 一个总推力 + 三个转动力矩（力 × 力臂，“拧”的力）。</p>
<div class="legend"><p style="margin:0 0 6px">先认识四个词：</p><ul style="margin:0">
<li><b>推力</b>：每个桨把飞机往上托的力，转得越快越大。</li>
<li><b><span class="term">力矩</span></b>：让东西转起来的“拧劲” = 力 × <span class="term">力臂</span>（力到转轴的距离），单位 N·m。推门时手离门轴越远越省力，就是力臂大。左边的桨推得比右边大，机身就被拧得往右歪。</li>
<li><b>三个转角</b>（第 2 章讲过）：<span class="term">滚转</span>（roll，左右歪）、<span class="term">俯仰</span>（pitch，抬头低头）、<span class="term">偏航</span>（yaw，机头左右转）。</li>
<li><b><span class="term">反扭矩</span></b>：桨朝一个方向转，空气会把机身往反方向拧（单旋翼直升机要装尾桨，就是为了抵消它）。所以四个桨两对反着转：1、2 号俯视逆时针（图中标“逆”，小图里蓝色），3、4 号顺时针（“顺”，绿色），两对的反扭矩平时正好抵消。</li>
</ul><p style="margin:6px 0 0">电机编号见下面 3D 图右上角的小图。编号是 PX4（开源飞控软件，第 6 章细讲）的规定。</p></div>
<div id="pYaw"></div>
<div id="stFour"></div>
<p class="try" data-chip="试一试">点右边的 4 张卡片（或 ▶ 按钮），对照 3D 图右上角的编号小图（红三角 = 机头），看每种动作是哪几号电机的箭头变长、哪几号变短。前后左右都按“站在飞机后面、面朝机头”来说。</p>
${K.more('展开：反扭矩、推力和转速；俯视图', `<ul>
<li>四个桨两两反着转（PX4 的 X 型布局）。每个桨转动时空气会反过来拧机身（<span class="term">反扭矩</span>）；平时两对互相抵消，让“逆”那对快一点，机身就往反方向（顺时针）转头。</li>
<li>51% 说的是推力，不是转速。推力大致和转速的平方成正比，51% 的推力大约对应 √0.51 ≈ 71% 的转速。</li>
<li>每个桨最多约 13.1 N（52.4 N ÷ 4），悬停时各用约 6.72 N。</li>
<li>反扭矩只有推力的约 0.014 倍（单位 m，X500 电机数据表拟合值），而推力差产生滚转、俯仰力矩的力臂是 0.174 m。同样改 0.5 N，偏航力矩只有滚转的约 1/12，所以四旋翼转头通常比倾斜慢。</li>
</ul>` + K.fig(figFour, '粗圈 = 转快，虚线圈 = 转慢；数字是 PX4 的电机编号。') +
  img('px4_basic_movements_multicopter.png', '多旋翼的滚转、俯仰、偏航', '图：PX4 User Guide，CC BY 4.0', 520))}

<h2>混控：旋钮变成电机</h2>
<p class="lead1">每个电机 = 总推力 ÷ 4，再按表里的符号加减三个力矩的份额。</p>
<p>上一页是“想做某个动作，让哪几个桨快”。反过来，控制器给出的是“要多大总推力、三个力矩各多大”（4 个旋钮），要把它们换算成四个电机各自的推力，这一步叫<span class="term">混控</span>（PX4 里叫<span class="term">控制分配</span>）。表里 <b>+1</b> = 这个电机多推一份，<b>−1</b> = 少推一份。点右边卡片一列一列看。</p>
<div id="stMix"></div>
<div class="formula">${texMix}</div>
<p class="legend">读法：上面一行式子就是把表竖着写。左边 4 个数是 4 个旋钮：<b>T</b> 总推力（N）；<b>τ<sub>x</sub>、τ<sub>y</sub>、τ<sub>z</sub></b>（τ 读“套”）分别是滚转、俯仰、偏航力矩（N·m）。右边 <b>f<sub>1</sub>…f<sub>4</sub></b> 是 1～4 号电机的推力（N）。中间的方括号叫<span class="term">矩阵</span>，乘法规则是：<b>左边第几行 = 矩阵这一行的 4 个系数，分别乘 f<sub>1</sub>…f<sub>4</sub> 再加起来</b>。比如第一行 T = f<sub>1</sub> + f<sub>2</sub> + f<sub>3</sub> + f<sub>4</sub>；第二行 τ<sub>x</sub> = l ×（左侧 f<sub>2</sub> + f<sub>3</sub> − 右侧 f<sub>1</sub> − f<sub>4</sub>），就是“力 × 力臂”。<b>l</b> = 0.174 m：电机到滚转轴、俯仰轴的距离（力臂）；<b>k<sub>m</sub></b> = 0.014 m：反扭矩是推力的多少倍（所以偏航那一行用它代替力臂）。下面一行是反过来算：第 i 个电机 f<sub>i</sub> = 平分的 T/4，加上三个力矩各自摊到它头上的份额；<b>s</b> 是表里这一格的 +1 或 −1。</p>
${K.more('展开：混控表怎么读', `<p>正方向用 FRD（第 2 章：机身 x 朝前、y 朝右、z 朝下，和 PX4 一致）：滚转 + 右侧向下，俯仰 + 抬头，偏航 + 俯视顺时针。为什么下面一行除以 4l：4 个电机一起分担这个力矩，每个只要出 1/4，再除以力臂换成推力。例子里总推力仍是 26.88 N，滚转力矩 = 0.174 m × (14.44 − 12.44) N = ${f2(rollReal)} N·m。</p>`)}

<h2>推力永远垂直于机身</h2>
<p class="lead1">推力像插在机身上的箭头：机身歪到哪，它就指向哪。</p>
<p>上两页讲了桨怎样让机身转起来。转起来有什么用？每个桨只能沿自己的转轴往上推，四个推力合起来永远沿机身的“竖轴”（第 2 章的机身 z 轴），机身平着时它只能朝正上方。想往右走，就得让机身先往右歪，推力箭头跟着歪，才有朝右的一截。</p>
<div id="vec"></div>
<p class="try" data-chip="试一试">把滑块拖到 0°：推力箭头竖直朝上，没有水平（橙色）那截，飞机不会横着走。拖到 20°、再拖到 40°：橙色水平箭头越来越长，右边的水平加速度越来越大；同时推力（青色）要越来越大才能让竖直那截仍等于重量 26.9 N。拖到负值：机身往左歪，橙色箭头朝左。注：这张图假设推力已经自动加到刚好托住重量，为什么要加、加多少，下一页“歪了就要加推力”讲。</p>
<div class="formula" id="fVec">${texVec}</div>
<p class="legend">读法：<b>把斜着的推力箭头拆成竖直、水平两截</b>。T：总推力（N）；θ（读“西塔”）：倾斜角；F<sub>z</sub>：竖直那截，负责托住重量；F<sub>x</sub>：水平那截，负责推飞机横着走；a<sub>x</sub>：水平加速度（m/s²）= 水平力 ÷ 质量 m（牛顿第二定律）。<span class="term">cos</span>、<span class="term">sin</span>（余弦、正弦）是高中三角函数：一根长 1 的箭头歪了 θ 角，它的竖直投影长 cosθ、水平投影长 sinθ。θ = 0° 时 cos = 1、sin = 0（全部朝上）；θ = 20° 时 cos ≈ 0.94、sin ≈ 0.34。鼠标停在公式某一项上，图里对应的箭头会亮。</p>

<h2>歪了就要加推力</h2>
<p class="lead1">保持高度要 51% ÷ cosθ：倾 20° 要 55%。</p>
<p>上一页看到：歪了以后，推力只有 cosθ 那一截朝上。cosθ 比 1 小，推力不变的话，朝上的那截就托不住重量。先猜一下会发生什么：</p>
<div id="pDrop"></div>
${K.fig(figNeed, '横轴：倾角 θ（度）；纵轴：保持高度所需推力占最大推力的百分比。曲线越往右越陡：倾 20° 要 55%，倾 45° 要 72%；碰到红色虚线（100% = 全开）的地方约 59°，再歪就怎么也托不住了。', 'narrow')}
<div class="formula">${texNeed}</div>
<p class="legend">读法：<b>竖直那截 T·cosθ 要等于重量 m·g，所以需要的推力 = 重量 ÷ cosθ</b>（m：质量 2.74 kg；g：重力加速度 9.81 m/s²）。推力最多是重量的 1.95 倍，所以 cosθ 最小只能到 1 ÷ 1.95；<span class="term">arccos</span>（反余弦）就是“反过来查角度”：cos 等于这个数时角是多少，答案约 59°，记作 θ<sub>max</sub>（最大倾角）。</p>
${K.more('展开：曲线细节', `<p>倾 20° 要多 6%（到 55%），倾 45° 要多 41%（到 72%）；推重比 1.95 时最大推力只够倾到 arccos(1/1.95) ≈ 59°（理想上限，实际还要给姿态控制留余量）。“推力不变”的那条曲线用“动手”一节的同一个模型离线算：倾 20° 后 2 秒掉了 1 米；加到 55% 就不再往下掉（刚开始那 0.3 s 机身还没歪够，多出的推力让它带着约 8 cm/s 慢慢上升）。</p>`)}

<h2>6 个量，只有 4 个旋钮</h2>
<p class="lead1">前后、左右没有旋钮能直接推，只能“先转身、再移动”。这叫<span class="term">欠驱动</span>。</p>
<p>把前几页合起来数一数。要管的 6 个量：位置 3 个（前后 x、左右 y、上下 z）和转角 3 个（滚转、俯仰、偏航）。手里的旋钮只有 4 个：总推力和三个力矩。“驱动”就是能直接推它，旋钮比要管的量少，就叫<span class="term">欠驱动</span>（under-actuated）。点右边卡片，看每个旋钮管到哪。</p>
<div id="stUnder"></div>
<p class="legend">这意味着什么：想去前后左右某个位置，控制器不能直接下命令，只能先算“该歪多少度”，再让姿态去跟这个角度。所以飞控天然分成两层：外层管位置、算出想要的倾角；里层管姿态、算出力矩。这种一层套一层的结构叫<span class="term">级联控制</span>，<a href="#c8">第 8 章</a>细讲。</p>

<h2>用数字走一遍</h2>
<p class="lead1">把“先转身、再移动、再刹车”用真实数字算一遍。</p>
<p>为了看清楚，先站在飞机正后方看（侧视图）：只看得到左右两侧，每侧代表前后两个桨。这个简化模型里，两侧到中心的力臂取 0.25 m，<span class="term">转动惯量</span>取 0.03 kg·m²（转动惯量是“转起来有多沉”，相当于转动里的质量：力矩 ÷ 转动惯量 = <span class="term">角加速度</span>，就像力 ÷ 质量 = 加速度）。角度单位 rad 是<span class="term">弧度</span>，1 rad ≈ 57°。点“下一步”往下走，最后一步换回真实的四个电机。</p>
<div id="walk1"></div>

<h2>动手：侧面飞一飞</h2>
<div id="d3"></div>

<h2>动手：混控器</h2>
<div id="d3m"></div>

<h2>前后章与真实系统</h2>
<p class="lead1">本章的推力、力矩和混控表，在真实飞控里就是“控制器”和“电机”之间的那一步。</p>
${K.fig(figRel, '第 4 章把这些力和力矩写成方程，再加上电机反应要时间、空气阻力、转动惯量；第 6 章看 PX4 怎么做混控。')}
<p><b>PX4</b> 是跑在飞控板上的开源飞控软件，第 6 章细讲。下面是它官方文档里的流程图（英文原图），从左到右读：position setpoint（位置目标）→ Generic controllers（通用控制器：位置、姿态、角速度几层）→ desired torque &amp; thrust（想要的力矩和推力，就是本章的 4 个旋钮）→ Vehicle-specific output allocation（按机型做输出分配，括号里 mixing 就是混控）→ actuator commands（给每个电机的指令）→ 电机。</p>
${img('px4_mixing_overview.png', 'PX4 中控制器到电机的流程', 'PX4 里混控（控制分配）的位置。图：PX4 User Guide，CC BY 4.0', 640)}
${K.more('展开：PX4 的控制分配和电机编号', `<ul>
<li><b>PX4 的控制分配</b>（PX4 是跑在飞控板上的开源飞控软件，第 6 章细讲）：模块 <span class="mono">control_allocator</span> 接收“三个力矩 + 推力”，输出每个电机 0～1 的指令。<span class="mono">CA_ROTORn_PX / PY</span> 是第 n 个电机的位置（米，FRD），<span class="mono">CA_ROTORn_KM</span> 的正负号表示转向（正 = 逆时针）。PX4 v1.13 及以前用固定的混控文件，之后换成了这个模块。</li>
<li><b>电机编号</b>：PX4 四旋翼 X 型是 1 右前（逆）、2 左后（逆）、3 左前（顺）、4 右后（顺），见下图（蓝 = 逆时针，绿 = 顺时针）。PX4 自带 X500 仿真机架（<span class="mono">4001_gz_x500</span>）的参数正是 PX/PY = (0.174, 0.174)、(−0.174, −0.174)、(0.174, −0.174)、(−0.174, 0.174)，KM = +0.05、+0.05、−0.05、−0.05（参数里从 0 数起，0 号 = 1 号电机）。</li>
<li><b>真机上</b>：第一次起飞前，要在地面站 QGroundControl 的 Actuators 页面逐个转电机，核对编号和转向。接错一个，起飞瞬间就会翻。某个电机已经顶到 0 或 100% 时，PX4 会优先保住滚转、俯仰，先牺牲偏航。</li>
</ul>` + img('px4_QuadRotorX.svg', 'PX4 四旋翼 X 型电机编号', '图：PX4 User Guide，CC BY 4.0', 240))}
${K.ours('', '')}

<h2>小测验</h2>
<div id="q3"></div>

<h2>记住三件事 · 延伸阅读</h2>
<div id="tiles"></div>
<h3>延伸阅读</h3>
<ul class="refs">
<li>R. Mahony, V. Kumar, P. Corke，Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor，IEEE Robotics &amp; Automation Magazine，19(3)，2012。</li>
<li>全权，《多旋翼飞行器设计与控制》，电子工业出版社，2018（英文版 Introduction to Multicopter Design and Control，Springer，2017）。</li>
<li>PX4 官方文档，Control Allocation。<span class="mono">docs.px4.io/main/en/concept/control_allocation.html</span></li>
<li>PX4 官方文档，Airframe Reference（各机型电机编号和转向图）。<span class="mono">docs.px4.io/main/en/airframes/airframe_reference.html</span></li>
<li>PX4 源码 <span class="mono">src/modules/control_allocator/module.yaml</span>（CA_ROTOR* 定义，KM 正值 = 逆时针）。</li>
</ul>
<p class="assume"><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}Ingenuity 三维模型：NASA/JPL-Caltech（不代表 NASA 认可本课程）。电机编号图、基本动作图、混控位置图：PX4 User Guide，CC BY 4.0，未修改。</p>`;
K.texAll(el);

/* ---------- page 0: hook — X500 (with the arm in the full build), buttons show which motors speed up ---------- */
const hk = K.hook(el.querySelector('#hook'), { title: '第 3 章 · 四旋翼为什么能飞', lead: '四个桨只能改转速，却能上升、倾斜、转头。',
  stats: [{ v: 4, label: '个旋钮' }, { v: 6, label: '个要管的量' }, { v: 51, unit: '%', label: '悬停推力' }],
  visual: K.ours('', 'x500'), model3d: { arrows: true, numbers: true, spin: 5, hud: () => '<span>箭头 = 每个电机的推力</span>' } });
const PAT = { hover: [[0, 0, 0, 0], 0, 0, 0], up: [[1, 1, 1, 1], 0, 0, 0], roll: [[-1, 1, 1, -1], 15, 0, 0], pitch: [[-1, 1, -1, 1], 0, -12, 0], yaw: [[1, 1, -1, -1], 0, 0, 1] };
function patLoop(viewer, box, getP) {
  let yaw = 0;
  K.loop(dt => { if (!box.offsetParent) return; const P = PAT[getP()]; if (P[3]) yaw = (yaw + 40 * dt) % 360; else yaw *= 0.95;
    viewer.set({ thrust: P[0].map(s => HOV / 100 + 0.2 * s), roll: P[1], pitch: P[2], yaw }); });
}
let hp = 'hover';
const hb = el.querySelector('#hookBtns');
const hbs = [['hover', '悬停'], ['up', '上升'], ['roll', '向右滚'], ['pitch', '低头'], ['yaw', '转头']].map(([k, lab]) => {
  const b = K.btn(hb, lab, () => { hp = k; hbs.forEach(x => x.classList.toggle('primary', x === b)); }, k === 'hover' ? 'primary' : ''); return b; });
if (hk.viewer) patLoop(hk.viewer, hk.el, () => hp);
const mars = K.drone3d(el.querySelector('#mars3d'), { model: 'ingenuity', axes: false, world: false, arrows: true, bob: true, spin: 8, ratio: '16 / 9', hud: () => '<span>Ingenuity · NASA/JPL-Caltech</span>' });
if (mars) mars.set({ thrust: [0.5, 0.5, 0.5, 0.5] });

/* ---------- page 1: four motions on the 3D model (predict first) ---------- */
let fp = 'up';
const stF = K.stage(el.querySelector('#stFour'), { title: '四种改转速的方式', svg: '', steps: [
  { t: '<b>上升</b>：四个一起快，总推力变大。' },
  { t: '<b>向右滚</b>：左边 2、3 号快，右边 1、4 号慢。' },
  { t: '<b>低头</b>：后面 2、4 号快，前面 1、3 号慢。' },
  { t: '<b>转头</b>：逆时针那对 1、2 号快，反扭矩让机身顺时针转。' },
], onStep: k => { fp = ['up', 'roll', 'pitch', 'yaw'][k]; } });
const fFig = stF.el.querySelector('.stage-fig');
const fV = K.drone3d(fFig, { model: 'x500', axes: false, world: false, arrows: true, numbers: true, ratio: '16 / 10', view: { az: -2.2, el: 0.75, dist: 1.45 } });
if (fV) patLoop(fV, fFig, () => fp);
const badge = K.h(`<img src="${IMG}px4_QuadRotorX.svg" alt="PX4 四旋翼 X 型电机编号（PX4 User Guide，CC BY 4.0）" title="PX4 User Guide，CC BY 4.0" style="position:absolute;right:8px;top:8px;width:84px;background:#fff;border-radius:8px;padding:4px;opacity:.95">`);
(fFig.querySelector('.v3d') || fFig).appendChild(badge);
K.predict(el.querySelector('#pYaw'), { q: '想让机头向右转（俯视顺时针），该让哪两个电机加速？', options: ['1 和 2（逆时针那对）', '3 和 4（顺时针那对）', '1 和 3（前面两个）', '四个一起'], answer: 0,
  hint: '每个桨的反扭矩和它的转向相反。想要机身顺时针转，该加强哪一对的反扭矩？',
  reveal: '<p><b>对：1 和 2。</b>它们俯视逆时针转，反扭矩把机身往顺时针拧；让它们加速，这一对的反扭矩变大，压过另一对，机身就向右转头。<br>容易选错的 B（3 和 4）：它们顺时针转，反扭矩是逆时针的，加速后机头会向<b>左</b>转，方向正好反了。C（1 和 3，前面两个）：一个逆一个顺，反扭矩互相抵消，转不了头；而且前面推力变大会让机头抬起来，那是俯仰。D（四个一起）：反扭矩仍然平衡，只会上升。<br>下面第 4 张卡片“转头”演示了这一步。</p>', onReveal: () => stF.go(3) });

/* ---------- page 2: mixing table, column by column ---------- */
K.stage(el.querySelector('#stMix'), { title: '一列一个旋钮', svg: figMix, steps: [
  { t: '<b>总推力</b>：四个电机都 +1，平均分。', on: ['.cT', '.m1', '.m2', '.m3', '.m4'] },
  { t: '<b>滚转 +</b>（右侧向下）：左侧 2、3 号加，右侧 1、4 号减。', on: ['.cR', '.m2', '.m3'] },
  { t: '<b>俯仰 +</b>（抬头）：前面 1、3 号加，后面 2、4 号减。', on: ['.cP', '.m1', '.m3'] },
  { t: '<b>偏航 +</b>（俯视顺时针）：逆时针那对 1、2 号加。', on: ['.cY', '.m1', '.m2'] },
  { t: '<b>例子</b>：向右滚，左侧各 +0.5 N → 6.22 / 7.22 / 7.22 / 6.22 N。', on: ['.cE', '.cR', '.m2', '.m3'] },
] });

/* ---------- page 3: draggable tilt, thrust components ---------- */
const vb = el.querySelector('#vec');
let tilt = 20;
const vf = K.h(`<figure class="svgfig">${vecSvg(tilt)}<figcaption>推力只能沿机身 z 轴，横着走只能先歪。</figcaption></figure>`); vb.appendChild(vf);
const vSet = th => { tilt = th; vf.querySelector('svg').outerHTML = vecSvg(th); };
const sTilt = K.slider(K.box(vb, 'controls'), { id: 'c3-tilt', label: '倾角 θ（正值向右倒）', min: -40, max: 40, step: 1, value: 20, fmt: v => v + '°', on: vSet });
let vDrag = false;
const vPick = e => { const sv = vf.querySelector('svg'), r = sv.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * 820, y = (e.clientY - r.top) / r.height * 360;
  if (x > 420) return; sTilt.set(Math.round(K.clamp(K.deg(Math.atan2(y - cy, x - cx)), -40, 40))); };
vf.addEventListener('pointerdown', e => { vDrag = true; vf.setPointerCapture(e.pointerId); vPick(e); });
vf.addEventListener('pointermove', e => { if (vDrag) vPick(e); });
vf.addEventListener('pointerup', () => { vDrag = false; });
vf.style.touchAction = 'none';
K.link(el.querySelector('#fVec'), { thr: '.vT', fz: '.vZ', fx: '.vX' });

/* ---------- page 4: predict, then the height-drop curves ---------- */
K.predict(el.querySelector('#pDrop'), { q: '倾 20°、推力还保持 51% 不动，2 秒后飞机会怎样？', options: ['高度不变，只往右走', '一边往右走，一边掉约 1 米', '往上升'], answer: 1,
  hint: '倾斜以后，推力竖直方向的那一截变长了还是变短了？',
  reveal: box => { box.innerHTML = `<p><b>对：一边往右走，一边掉。</b>20° 时竖直那截只剩 26.88 × cos20° ≈ 25.26 N，比重量少 1.62 N，飞机以约 0.59 m/s² 往下加速，2 秒掉了约 1 米（下图红线）。容易选的 A“高度不变”错在：推力没变，但它斜了，朝上的那截变短了。C“往上升”把方向想反了：歪斜只会让朝上的那截变短，不会变长。</p>` +
    K.fig(figDrop, '横轴：时间（秒）；纵轴：高度（米），从 1.5 m 开始。红线：推力保持 51%，2 秒掉 1 米；青线：推力加到 55%，高度保住。用的是“动手：侧面飞一飞”那一页的同一个模型离线算的。', 'narrow'); if (K.glow) K.glow(box.querySelector('svg')); } });
if (K.glow) el.querySelectorAll('svg').forEach(sv => { if (sv.querySelector('.trace')) K.glow(sv); });

/* ---------- page 5: under-actuation ---------- */
K.stage(el.querySelector('#stUnder'), { title: '4 个旋钮，6 个量', svg: figUnder, steps: [
  { t: '<b>总推力</b>直接管上下：推力本来就朝上。', on: ['.kT', '.eT', '.pZ'], dot: '.eT line' },
  { t: '<b>三个力矩</b>管三个转角。', on: ['.kR', '.kP', '.kY', '.eR', '.eP', '.eY', '.aR', '.aP', '.aY'], dot: ['.eR line', '.eP line', '.eY line'] },
  { t: '<b>滚转、俯仰</b>歪了，推力才有水平分量，才能管左右、前后。', on: ['.aR', '.aP', '.hR', '.hP', '.pY', '.pX'], dot: ['.hR line', '.hP line'] },
  { t: '<b>偏航角</b>只管机头朝哪，不直接推动飞机。', on: ['.kY', '.eY', '.aY'], dot: '.eY line' },
] });

/* ---------- page 6: walkthrough ---------- */
K.steps(el.querySelector('#walk1'), { title: '从悬停到向右平移 20°，再刹住', steps });

/* ---------- page 7: side-view demo with an artificial horizon, telemetry and a glowing height trace ---------- */
const d = K.demo(el.querySelector('#d3'), '动手', '侧面看一架四旋翼',
  '先用“推力 + 倾角”飞；再切到“直接控制两个桨”，试着悬停不动。');
const row = K.box(d, 'pn-row'); row.style.cssText = 'display:flex;flex-wrap:wrap;gap:12px;align-items:center';
const cvBox = K.box(row, 'pn-cv'); cvBox.style.cssText = 'flex:3 1 380px;min-width:0';
const cvo = K.canvas(cvBox, 0.5, 220);
const hzBox = K.box(row, 'pn-hz'); hzBox.style.cssText = 'flex:1 1 170px;min-width:0;max-width:220px';
const hz = K.horizon(hzBox, { size: 190 });
const tl = K.telemetry(d, [
  { key: 'z', label: '高度', unit: 'm', fmt: v => v.toFixed(2) }, { key: 'vx', label: '水平速度', unit: 'm/s', fmt: v => v.toFixed(2) },
  { key: 'th', label: '倾角', unit: '°', fmt: v => v.toFixed(1) },
  { key: 'lift', label: '竖直分量 / 重量', unit: '%', fmt: v => v.toFixed(0), bar: [80, 120], warn: v => Math.abs(v - 100) < 2 ? 'ok' : 'warn' },
  { key: 'need', label: '保持高度要的推力', unit: '%', fmt: v => v.toFixed(1) }]);
const cH = K.canvas(d, 0.22, 120);
if (K.glow) K.glow(cH);
const hbuf = K.buf(8);
const ctl = K.box(d, 'controls');
const q = new K.Quad({ z: 1.5 });
let crashed = '', trail = [], tt = 0;
const mode = K.seg(ctl, { label: '操作方式', options: [['a', '推力 + 倾角'], ['b', '直接控制两个桨']], value: 'a', on: () => { show(); reset(); } });
const sT = K.slider(ctl, { id: 'c3-T', label: '总推力（占最大值）', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
const sA = K.slider(ctl, { id: 'c3-A', label: '倾角（正值向右倒）', min: -35, max: 35, step: 1, value: 0, fmt: v => v + '°' });
const sL = K.slider(ctl, { id: 'c3-L', label: '左侧桨', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
const sR = K.slider(ctl, { id: 'c3-R', label: '右侧桨', min: 0, max: 100, step: 0.1, value: 51.3, fmt: v => v.toFixed(1) + '%' });
const br = K.box(ctl, 'btnrow');
K.btn(br, '重来', reset, 'primary');
K.btn(br, '回到悬停值', () => { sT.set(51.3); sA.set(0); sL.set(51.3); sR.set(51.3); });
K.box(d, 'legend', '怎么看：左边是从飞机后面看的侧视图，蓝箭头是总推力，橙箭头是它的水平分量，淡色线是飞过的轨迹，格子每格 1 m。右边圆盘是<span class="term">姿态仪</span>（飞机驾驶舱里的仪表）：上蓝下棕 = 天和地，机身往右歪时地平线会反方向倾斜，左上角 ROLL 是滚转角。下面的曲线是高度随时间（横轴秒，纵轴米），虚线是起点 1.5 m。');
K.box(d, 'try', '<b>试一试</b>① “推力 + 倾角”模式：把倾角拉到 20°，看飞机往右走、下面的高度线往下掉，读数“竖直分量 / 重量”低于 100%。点“重来”，倾角仍是 20°，把总推力拉到 55%（读数“保持高度要的推力”会告诉你该给多少）：高度线变平，竖直分量回到约 100%，飞机越飞越快地往右走。② 切到“直接控制两个桨”：只把左侧桨调高 1%，机身会一直往右歪、最后翻过去。这就是本章的要点：要稳住姿态，得有人一直盯着倾角、不停地调两侧推力，这正是后面各章“控制器”要做的事。');
/* .ctl is display:flex, which beats the hidden attribute: toggle display instead */
function show() { const a = mode.v === 'a', vis = (s, on) => { s.el.hidden = !on; s.el.style.display = on ? '' : 'none'; }; vis(sT, a); vis(sA, a); vis(sL, !a); vis(sR, !a); }
function reset() { q.reset(0, 1.5); crashed = ''; trail = []; hbuf.clear(); tt = 0; }
show();
K.loop(dt => {
  if (!cvBox.offsetParent) return;
  if (!crashed) K.sub(dt, 0.002, h => {
    let Tc, Mc;
    if (mode.v === 'a') { Tc = sT.v / 100 * q.Tmax; Mc = K.att(q, K.rad(sA.v)); }
    else { const TL = sL.v / 100 * q.Tmax / 2, TR = sR.v / 100 * q.Tmax / 2; Tc = TL + TR; Mc = (TL - TR) * q.L; }
    q.step(h, Tc, Mc);
  });
  if (!crashed) {
    if (Math.abs(q.th) > K.rad(100)) crashed = '翻过去了。点“重来”。';
    else if (q.x < -5.5 || q.x > 5.5 || q.z > 5) crashed = '飞出画面了。点“重来”。';
  }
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
  K.text(ctx, '蓝箭头：总推力    橙箭头：推力的水平分量', 10, o.h - 10, c.soft);
  if (crashed) { ctx.fillStyle = c.panel; ctx.globalAlpha = 0.85; ctx.fillRect(0, o.h / 2 - 28, o.w, 56); ctx.globalAlpha = 1; K.text(ctx, crashed, o.w / 2, o.h / 2 + 6, c.bad, '600 18px "Noto Sans SC", sans-serif', 'center'); }
  const hb2 = cH.fit();
  K.plot(hb2.ctx, 0, 0, hb2.w, hb2.h, { title: '高度', unit: 'm', x: K.win(tt, 8), y: [0, 4], series: [{ buf: hbuf, i: 1, color: c.acc, label: '高度' }], hl: [{ v: 1.5, color: c.soft, label: '起点 1.5 m' }], xfmt: x => x.toFixed(0) + 's' });
  const lift = q.T * Math.cos(q.th) / (q.m * K.g) * 100;
  if (hz) hz.set(K.deg(q.th), 0);
  tl.set({ z: q.z, vx: q.vx, th: K.deg(q.th), lift, need: mode.v === 'a' ? HOV / Math.cos(K.rad(sA.v)) : '—' });
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维），左右两侧各代表两个桨，力臂取 0.25 m（真实 X 形机架对滚转轴的力臂是 0.174 m），转动惯量取 0.03 kg·m²；电机推力不能瞬间变，这里假设它约 30 ms 追上指令（第 4 章叫“一阶延迟”；数据表没有这项，PX4 的 X500 仿真模型用 12.5 ms 加速、25 ms 减速）；不计空气阻力；“推力 + 倾角”模式里，你给的倾角由程序里一个理想的姿态控制器自动跟上（它直接读仿真里的真实角度），所以你只管给角度。悬停推力准确值是 1 ÷ 1.95 = 51.3%，正文里四舍五入写成 51%。姿态仪显示的是侧视的倾角（当作滚转）。');

/* ---------- page 8: the mixer on a 3-D X500 with per-motor gauges ---------- */
const dm = K.demo(el.querySelector('#d3m'), '动手', '混控器：四个旋钮 → 四个电机',
  '拖动四个旋钮，看混控表把它们分到 1～4 号电机上。');
const FMAX = TMAX / 4;
const v3 = K.drone3d(dm, { model: 'x500', axes: false, world: false, arrows: true, numbers: true, ratio: '16 / 9', hint: '拖动旋转视角',
  hud: () => '<span>箭头 = 每个电机的推力；橙色数字 = PX4 电机编号</span>' });
const gauges = K.telemetry(dm, [1, 2, 3, 4].map(n => ({ key: 'f' + n, label: n + ' 号电机', unit: 'N', fmt: v => v.toFixed(2), bar: [0, 13.1], warn: v => v >= 13.09 || v <= 0.001 ? 'bad' : v > 11 ? 'warn' : '' })));
const got4 = K.telemetry(dm, [{ key: 'T', label: '实际总推力', unit: 'N', fmt: v => v.toFixed(1) }, { key: 'R', label: '滚转力矩', unit: 'N·m', fmt: v => v.toFixed(2) },
  { key: 'P', label: '俯仰力矩', unit: 'N·m', fmt: v => v.toFixed(2) }, { key: 'Y', label: '偏航力矩', unit: 'N·m', fmt: v => v.toFixed(3) }, { key: 'sat', label: '饱和' }]);
const ctl2 = K.box(dm, 'controls');
const mT = K.slider(ctl2, { id: 'c3-mT', label: '总推力', min: 0, max: 52.4, step: 0.1, value: +W.toFixed(2), fmt: v => v.toFixed(1) + ' N', on: mix });
const mR = K.slider(ctl2, { id: 'c3-mR', label: '滚转力矩（+ 右侧向下）', min: -0.6, max: 0.6, step: 0.01, value: 0, fmt: v => v.toFixed(2) + ' N·m', on: mix });
const mP = K.slider(ctl2, { id: 'c3-mP', label: '俯仰力矩（+ 抬头）', min: -0.6, max: 0.6, step: 0.01, value: 0, fmt: v => v.toFixed(2) + ' N·m', on: mix });
const mY = K.slider(ctl2, { id: 'c3-mY', label: '偏航力矩（+ 俯视顺时针）', min: -0.06, max: 0.06, step: 0.001, value: 0, fmt: v => v.toFixed(3) + ' N·m', on: mix });
K.btn(K.box(ctl2, 'btnrow'), '回到悬停', () => { mT.set(+W.toFixed(2)); mR.set(0); mP.set(0); mY.set(0); }, 'primary');
K.box(dm, 'legend', '这一页就是混控表活起来（3D 图里黄色尖头 = 机头，默认视角是从斜前方看，所以右前的 1 号显示在画面左边；可以拖动旋转）：上面四个读数是 1～4 号电机各自的推力（每个最多 13.1 N），下面一行是用这四个推力反算出的“实际”总推力和力矩。<span class="term">饱和</span>：某个电机要的推力超出 0～13.1 N，只能给到头，这时实际得到的力矩会比你要的小。');
K.box(dm, 'try', '<b>试一试</b>① 只把滚转拖到 +0.30 N·m：左侧 2、3 号升到 7.15 N，右侧 1、4 号降到 6.29 N，实际总推力仍是 26.9 N（滚转不改变总推力）。② 回到悬停，只把偏航拖到 +0.030 N·m：1、2 号 7.26 N，3、4 号 6.18 N。推力差比 ① 还大，力矩却小了 10 倍，这就是偏航滑块范围小 10 倍、转头比倾斜慢的原因。③ 回到悬停，把总推力拉到 52.4 N（全开），再把俯仰拖到 +0.30：前面 1、3 号要的推力超过 13.1 N，变红、“饱和”一栏显示它们顶到头，实际俯仰力矩只有约 0.15 N·m，是你要的一半。所以真飞机不能把推力开满，要给转动留余量。');
function mix() {
  /* f_i = T/4 + s_roll tau_x/(4 l) + s_pitch tau_y/(4 l) + s_yaw tau_z/(4 k_m); then clip to [0, FMAX] */
  const want = MIX.map(r => mT.v / 4 + r[3] * mR.v / (4 * ARM) + r[4] * mP.v / (4 * ARM) + r[5] * mY.v / (4 * KMR));
  const got = want.map(f => K.clamp(f, 0, FMAX)), sat = want.map((f, i) => Math.abs(f - got[i]) > 1e-6);
  const sum = (k, fs) => MIX.reduce((a, r, i) => a + (k < 0 ? fs[i] : r[k] * fs[i]), 0);
  if (v3) v3.set({ thrust: got.map(f => f / FMAX) });
  gauges.set({ f1: got[0], f2: got[1], f3: got[2], f4: got[3] });
  got4.set({ T: sum(-1, got), R: ARM * sum(3, got), P: ARM * sum(4, got), Y: KMR * sum(5, got), sat: sat.some(x => x) ? sat.map((x, i) => x ? i + 1 : '').filter(Boolean).join('、') + ' 号顶到头' : '无' });
}
mix();
K.box(dm, 'assume', '<b>这个实验做了哪些简化：</b>只算混控这一步，飞机不会真的动（没有动力学）。电机位置取 PX4 X500 机架参数 ±0.174 m，反扭矩系数取电机数据表拟合的 0.014 m，每个电机最大 13.1 N；超出范围就简单截断，没有做 PX4 那样“先保滚转、俯仰”的重新分配。三维模型是示意，看箭头长短即可；浏览器不支持 WebGL 时只显示数字。');

/* ---------- page 11: tiles ---------- */
K.tiles(el.querySelector('#tiles'), [
  { icon: 'gauge', stat: { v: 51, unit: '%' }, title: '悬停只用约一半推力', text: '四个转速 = 总推力 + 三个力矩，混控表负责互换。' },
  { icon: 'drone', title: '想平移，先倾斜', text: '推力垂直于机身；倾斜后推力要 ÷ cosθ。' },
  { icon: 'propeller', title: '4 个旋钮管 6 个量', text: '欠驱动；转头靠反扭矩差，比倾斜弱约 12 倍。' },
  { title: '机身 z 轴和三个转角', text: '推力永远沿机身 z 轴；第 2 章的旋转矩阵 R 的第三列，就是这根轴在世界里指向哪。', href: '#c2', go: '回顾第 2 章' },
]);

K.quiz(el.querySelector('#q3'), 'c3', [
  { q: '无人机正在悬停，你想让它向<b>左</b>平移。第一步应该怎么做？',
    o: ['四个桨一起加速', '让机身向左倾：右侧两个桨暂时转快一点', '让机身向右倾：左侧两个桨暂时转快一点', '让对角那对桨转快一点'], a: 1,
    e: '推力垂直于机身。机身向左倾，推力才有朝左的一截。右侧两个桨更快，右边被抬高，机身就向左倒。容易选的“向右倾、左侧桨快”方向反了：那样推力的水平分量朝右，飞机往右走。“四个一起加速”只会上升；“对角那对快”会转头（偏航），都不会让推力朝左。',
    h: '想想推力箭头插在机身上：要有向左的分量，机身该往哪边倒？' },
  { q: '用“推力 + 倾角”方式，把倾角拉到 20°，总推力保持 51% 不动，会发生什么？',
    o: ['水平移动，高度不变', '水平移动，同时往下掉', '原地不动', '往上升'], a: 1,
    e: '竖直分量变成 T·cos20° ≈ 0.94T，托不住重量了（“用数字走一遍”里算过：差 1.62 N）。要把推力加到 51% ÷ cos20° ≈ 55% 才能保住高度。容易选的“高度不变”忽略了推力已经斜了、朝上那截变短；“往上升”把方向想反了；“原地不动”也不对，因为推力有了水平分量，一定会横着走。',
    h: '倾斜以后，推力箭头竖直方向的那一截变长了还是变短了？' },
  { q: '2.74 kg 的飞机倾 20° 并保持高度，水平加速度大约是多少？',
    o: ['0.59 m/s²', '3.57 m/s²', '9.81 m/s²', '28.6 m/s²'], a: 1,
    e: '保持高度时推力要加到 28.6 N，它的水平分量 28.6 × sin20° = 9.78 N，÷ 2.74 kg ≈ 3.57 m/s²（也可以写成 g × tan20°，tan = sin ÷ cos）。容易选的 0.59 m/s² 是推力不加时往下掉的加速度，不是水平的；9.81 m/s² 是重力加速度，要倾到 45° 才有这么大的水平加速度；28.6 是推力（N），不是加速度。',
    h: '先算推力要加到多少（26.9 ÷ cos20°），再取它的水平分量（× sin20°），最后 ÷ 质量。' },
  { q: '原地转头（偏航）靠的是什么？',
    o: ['一侧推力比另一侧大', '两对反向旋转的桨的反扭矩不平衡', '机身倾斜', '尾桨'], a: 1,
    e: '对角那对顺时针、另一对逆时针。两对转速不一样，反扭矩不再抵消，机身就会转。这个力矩比较小，所以四旋翼转头通常比倾斜慢。容易选的“一侧推力比另一侧大”产生的是滚转或俯仰（机身歪），不是转头；“机身倾斜”只会让飞机横着走；四旋翼没有尾桨，尾桨是单旋翼直升机用来抵消反扭矩的。',
    h: '回想“四个桨，四种动作”那一页的第 4 张卡片：转头时是哪两个电机变快？' },
  { q: 'PX4 四旋翼 X 型里，1 号电机在哪、怎么转（从上往下看）？',
    o: ['左前，顺时针', '右前，逆时针', '右后，顺时针', '左后，逆时针'], a: 1,
    e: '1 右前（逆）、2 左后（逆）、3 左前（顺）、4 右后（顺），见“混控”那一页的表。对角的两个转向相同。容易选的“左前，顺时针”是 3 号；PX4 的编号不是按顺时针一圈数的，所以 1、2 号在对角上，要记住（或真机上在地面站里核对）。',
    h: '翻回“混控：旋钮变成电机”那一页的表，看第一行。' },
  { q: '如果一架无人机的推力最多只有自身重量的 1.1 倍，在保持高度的前提下，它最多能倾斜多少度？',
    o: ['约 25°', '约 45°', '约 60°', '想倾多少都行'], a: 0,
    e: '要满足 1.1 × cosθ ≥ 1，即 cosθ ≥ 0.91，θ ≤ 24.6°。容易选的“约 60°”是推重比 1.95 时的答案，推重比小，能倾的角度也小；“想倾多少都行”忽略了倾斜后需要的推力 = 重量 ÷ cosθ 会越来越大，总会超过最大推力。' + K.ours('', '示例飞机的推重比是 1.95') + '，理论上最多能倾约 59°。这是把推力全部开满的理想上限：实际飞行还要给姿态控制留出推力差的余量，能稳定保持的倾角会更小。',
    h: '保持高度要求竖直分量 = 重量，也就是 最大推力 × cosθ ≥ 重量。' },
]);
} });
