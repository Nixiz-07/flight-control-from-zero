K.add({ id: 'c11', num: 11, title: '反馈线性化与 NDI', sub: '先定想要的加速度，再用模型反算推力和力矩', render(el) {
const S = K.S;
/* numbers of this chapter: the course's demo aircraft (m = 2.74 kg, Tmax = 1.95 x weight = 52.41 N, side-view pitch inertia
   0.03 kg m^2, lever arm 0.25 m, motor lag 30 ms), c4's 3-D inertia J = diag(0.0217, 0.0217, 0.040) kg m^2 (PX4 gz x500) and
   c7's PD gains (Kp 6 /s^2, Kd 4 /s). Every number is recomputed in tests_basics/c11b/numbers.js with this same model. */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, IY = 0.03, ARM = 0.25, TAU = 0.03, H = 0.002;
const JX = 0.0217, JZ = 0.040;
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), D = r => r * 180 / Math.PI, R = d => d * Math.PI / 180;
const cosd = d => Math.cos(R(d));
const Tinv = (a, th) => M * (K.g + a) / cosd(th);          /* altitude inversion, roll 0 */

/* figure helpers (same conventions as Part 1/2): page-enter hooks (.draw / .pop), named groups for K.stage / K.link */
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}" style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.head === false ? '' : ` marker-end="url(#AH-${c})"`}/>`; };
const pl = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p.map(v => (+v).toFixed(1)).join(',')).join(' ')}" pathLength="1" class="sv-l-${c} draw${o.cls ? ' ' + o.cls : ''}" style="fill:none;--d:${o.d || 0.3}s"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.head === false ? '' : ` marker-end="url(#AH-${c})"`}/>`; };
const OK = 'style="stroke:var(--ok)"';
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
const glow = root => { const s = root && root.querySelector('svg'); if (s && K.glow) K.glow(s); };

/* glowing response plot (600 x 250): series [{pts, c, dash, label}], annotations by the caller in plot coordinates */
function respSvg(o) {
  const X0 = 44, X1 = 592, Y0 = 26, Y1 = 224;
  const X = t => X0 + (t - o.x[0]) / (o.x[1] - o.x[0]) * (X1 - X0), Y = v => Y1 - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (Y1 - Y0);
  let b = S.plot(0, 0, 600, 250, { title: o.title, x: o.x, y: o.y, xu: 's', xt: o.xt, yt: o.yt, series: o.series, hl: o.hl || [] });
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|bad|warn)"\/>/g, '<polyline points="$1" class="sv-l-$2 trace"/>');
  return S.svg(600, 250, b + (o.ann ? o.ann(X, Y) : ''), o.label || o.title);
}

/* ---------- the model (2-D side view, the same as the demo): outer PD, then either the inversion or the hover-linear law ----------
   inversion: F = m_hat (a_des + g e_z) -> tilt atan2(Fx, Fz), thrust Fz / cos(current tilt);
   linear (designed at hover, like an LQR): tilt = a_x / g, thrust = m_hat (g + a_z).
   attitude: wanted angular acceleration 25 (w_des - w), w_des = 8 (th_des - th) (limit 7 rad/s), torque = J_hat x that. */
function makeSim(o) {
  const s = { x: -2, z: 2, vx: 0, vz: 0, th: 0, w: 0, T: 0, Mo: 0, t: 0, thd: 0 };
  s.reset = () => { Object.assign(s, { x: -2, z: 2, vx: 0, vz: 0, th: 0, w: 0, Mo: 0, t: 0, thd: 0 }); s.T = M * (1 + (o.dm || 0)) * K.g; };
  s.reset();
  s.step = (xr, zr) => {
    const mt = M * (1 + (o.dm || 0)), Ihat = IY * (o.jf || 1);
    const ax = K.clamp(4 * (xr - s.x) - 3.2 * s.vx, -8, 8), az = 6 * (zr - s.z) - 4 * s.vz;
    let thd, Tc;
    if (o.inv) { thd = K.clamp(Math.atan2(M * ax, M * (K.g + az)), -R(45), R(45)); Tc = M * (K.g + az) / Math.cos(s.th); }
    else { thd = K.clamp(ax / K.g, -R(45), R(45)); Tc = M * (K.g + az); }
    const wd = K.clamp(8 * (thd - s.th), -7, 7), Mc = Ihat * 25 * (wd - s.w);
    const a = Math.min(1, H / TAU); s.T += (K.clamp(Tc, 0, TMAX) - s.T) * a;
    const Mm = ARM * Math.max(0.3, Math.min(s.T, TMAX - s.T)); s.Mo += (K.clamp(Mc, -Mm, Mm) - s.Mo) * a;
    s.vx += (s.T * Math.sin(s.th) + (o.wind || 0)) / mt * H; s.vz += (s.T * Math.cos(s.th) / mt - K.g) * H; s.w += s.Mo / IY * H;
    s.x += s.vx * H; s.z += s.vz * H; s.th += s.w * H; s.t += H; s.thd = thd;
  };
  return s;
}
/* offline: one 4 m hop (x -2 -> +2) at 2 m height, returns z(t) every 20 ms and the lowest point */
function hop(o, dur) {
  const s = makeSim(o), pts = [[0, s.z]]; let zmin = 9, thmax = 0;
  for (let n = 1; n <= Math.round(dur / H); n++) { s.step(2, 2); zmin = Math.min(zmin, s.z); thmax = Math.max(thmax, Math.abs(s.th)); if (n % 10 === 0) pts.push([n * H, s.z]); }
  return { pts, zmin, thmax: D(thmax) };
}
const HOPL = hop({ inv: 0 }, 5), HOPI = hop({ inv: 1 }, 5);
/* page 6: altitude step 1.0 -> 1.5 m at a held tilt (the attitude loop holds it), inversion or not */
function vstep(th, inv, dur) {
  let z = 1.0, v = 0, T = W / cosd(th); const c = cosd(th), pts = [[0, z]];
  for (let n = 1; n <= Math.round(dur / H); n++) {
    const a = 6 * (1.5 - z) - 4 * v, Tc = K.clamp(inv ? M * (K.g + a) / c : M * (K.g + a), 0, TMAX);
    T += (Tc - T) * Math.min(1, H / TAU); v += (T * c / M - K.g) * H; z += v * H;
    if (n % 10 === 0) pts.push([n * H, z]);
  }
  return pts;
}
const VS = {}; [0, 30, 45].forEach(th => { VS['i' + th] = vstep(th, 1, 6); VS['l' + th] = vstep(th, 0, 6); });
const endZ = p => p[p.length - 1][1];

/* walkthrough numbers (c7's state: error 0.3 m, rising at 0.4 m/s; tilt 30 deg) */
const ADES = 6 * 0.3 - 4 * 0.4, TLIN = M * (K.g + ADES), TWALK = TLIN / cosd(30), ALIN = TLIN * cosd(30) / M - K.g;
const TAUW = IY * 16.7, DF = TAUW / ARM;
const GY = (r, p) => (p == null ? 1 : p) * r * (JZ - JX);           /* |omega x J omega| on pitch for roll rate p, yaw rate r */
const MBIG = 1.2 * M, AMASS = W / MBIG - K.g, EMASS = K.g * 0.2 / 6, EWIND = 3 / (M * 4);
const MAXTILT = D(Math.acos(W / TMAX));

/* ---------- page 1: three places where "double in, double out" fails (K.stage) ---------- */
const figNL = (() => {
  const px = 26, py = 30, pw = 170, ph = 120;
  const X = n => px + n * pw, Y = v => py + ph - v * ph;
  const lin = `<line x1="${X(0)}" y1="${Y(0)}" x2="${X(1)}" y2="${Y(0.62)}" class="sv-l-b" style="stroke-width:2.5"/>` + S.text(X(1) + 4, Y(0.62) + 4, '线性', 'sv-nb', 'start');
  const sq = `<polyline points="${Array.from({ length: 21 }, (_, i) => { const n = i / 20; return X(n).toFixed(1) + ',' + Y(n * n).toFixed(1); }).join(' ')}" class="sv-l-acc" style="fill:none;stroke-width:2.5"/>` + S.text(X(1) + 4, Y(1) + 10, 'T ∝ n²', 'sv-n', 'start');
  const axes = `<line x1="${X(0)}" y1="${Y(0)}" x2="${X(1.06)}" y2="${Y(0)}" class="sv-l-ink" style="stroke-width:1"/><line x1="${X(0)}" y1="${Y(0)}" x2="${X(0)}" y2="${Y(1.1)}" class="sv-l-ink" style="stroke-width:1"/>` +
    S.text(X(0.5), Y(0) + 18, '输入（如电机转速 n）', 'sv-s') + S.text(X(0) + 4, Y(1.1) - 4, '输出（推力）', 'sv-s', 'start');
  /* tilted quad, thrust along body, its vertical part */
  const cx = 390, cy = 165, th = 32, Lt = 125, ex = cx + Lt * Math.sin(R(th)), ey = cy - Lt * Math.cos(R(th));
  const rr = 80, rx = cx + rr * Math.cos(R(th)), ry = cy + rr * Math.sin(R(th));
  const quad = S.quad(cx, cy, th, rr, {});
  const tilt = ln(cx, cy - 6, ex, ey, 'acc', { w: 3, d: 0.3 }) + S.text(ex + 8, ey + 6, '推力 T', 'sv-n', 'start') +
    `<line x1="${cx}" y1="${cy - 6}" x2="${cx}" y2="${ey.toFixed(1)}" class="sv-l-warn" stroke-dasharray="5 4" style="stroke-width:2.2" marker-end="url(#AH-warn)"/>` +
    S.text(cx - 10, ey + 14, '向上只剩', 'sv-s warn', 'end') + S.text(cx - 10, ey + 32, 'T·cosθ', 'sv-nw', 'end');
  const rot = `<circle cx="${rx.toFixed(1)}" cy="${(ry - 16).toFixed(1)}" r="10" class="sv-l-acc" style="fill:none;stroke-width:2"/>` +
    S.text(rx + 18, ry - 30, '转速 n 加倍', 'sv-s acc', 'start') + S.text(rx + 18, ry - 12, '→ 推力 ×4', 'sv-n', 'start');
  const gyro = `<path d="M${cx - 120} ${cy + 62} A 110 34 0 0 0 ${cx + 50} ${cy + 88}" class="sv-l-bad" style="fill:none;stroke-width:2.2" marker-end="url(#AH-bad)"/>` +
    S.text(cx - 120, cy + 116, 'ω × Jω：同时绕两根轴转，会互相“拐”', 'sv-s bad', 'start');
  return S.svg(600, 300, g('p-axes', axes) + g('p-lin', lin) + g('p-sq', sq) + g('q-body', quad) + g('q-tilt', tilt) + g('q-rot', rot) + g('q-gyro', gyro),
    '线性与非线性：推力倾斜、推力与转速平方、陀螺项');
})();

/* ---------- page 3: the inversion block diagram (K.stage) ---------- */
const figInv = S.svg(600, 268,
  g('n-out', S.box(6, 40, 120, 60, '外环', 'PD / LQR', 'px')) +
  g('a-ad', ln(126, 70, 176, 70, 'warn', { d: 0.2 }) + S.text(151, 58, 'a 想要', 'sv-nw')) +
  g('n-inv', S.box(178, 34, 140, 72, '用模型反算', 'm、J、倾角', 'hl')) +
  g('a-u', ln(318, 70, 372, 70, 'acc', { d: 0.4 }) + S.text(345, 58, 'T、τ', 'sv-n')) +
  g('n-pl', S.box(374, 34, 140, 72, '真实飞机', '牛顿–欧拉（第 4 章）')) +
  g('a-a', ln(514, 70, 566, 70, 'acc', { d: 0.6 }) + S.text(540, 58, 'a 实际', 'sv-n')) +
  g('a-fb', pl([[444, 106], [444, 150], [248, 150], [248, 110]], 'b', { d: 0.8, dash: 1 }) + S.text(346, 168, '测到的倾角、角速度送回反算', 'sv-s b')) +
  g('n-eq', `<rect x="168" y="20" width="356" height="160" rx="12" class="sv-l-ok" ${OK} stroke-dasharray="7 5" fill="none" style="stroke:var(--ok);fill:none;stroke-width:1.6"/>` +
    S.text(346, 200, '模型准时，这两块合起来：想要多少加速度，就来多少', 'sv-t')) +
  S.text(300, 248, '外环眼里只剩一个最简单的系统，于是一组固定增益处处好用', 'sv-s acc'),
  '动态逆：外环给想要的加速度，反算块用模型算出推力和力矩，真实飞机产生的加速度正好等于想要的');

/* ---------- page 4: altitude inversion, live figure ---------- */
function figAlt(th, a) {
  const T = Tinv(a, th), over = T > TMAX + 1e-9, sc = 3.0, cx = 210, cy = 200;
  const ex = cx + T * sc * Math.sin(R(th)), ey = cy - T * sc * Math.cos(R(th)), vy = cy - T * sc * Math.cos(R(th));
  const wy = cy + W * sc * 0.55;
  const pct = T / TMAX * 100, bx = 420, bw = 150, by = 40, bh = 200, fill = Math.min(1, T / TMAX) * bh;
  return S.svg(600, 290,
    `<line x1="40" y1="${cy}" x2="380" y2="${cy}" class="sv-l-grid"/>` +
    S.quad(cx, cy, th, 56, {}) +
    `<g class="f-T tx-fig">` + `<line x1="${cx}" y1="${cy}" x2="${ex.toFixed(1)}" y2="${ey.toFixed(1)}" class="sv-l-${over ? 'bad' : 'acc'}" style="stroke-width:3.2" marker-end="url(#AH-${over ? 'bad' : 'acc'})"/>` +
      S.text(ex + 8, ey + 4, `T = ${f2(T)} N`, over ? 'sv-s bad' : 'sv-n', 'start') + `</g>` +
    `<g class="f-cos tx-fig"><line x1="${cx - 70}" y1="${cy}" x2="${cx - 70}" y2="${vy.toFixed(1)}" class="sv-l-warn" stroke-dasharray="5 4" style="stroke-width:2.4" marker-end="url(#AH-warn)"/>` +
      S.text(cx - 78, (cy + vy) / 2, `向上 ${f2(T * cosd(th))} N`, 'sv-nw', 'end') + `</g>` +
    `<g class="f-W tx-fig"><line x1="${cx}" y1="${cy + 4}" x2="${cx}" y2="${wy.toFixed(1)}" class="sv-l-ink" style="stroke-width:2.4" marker-end="url(#AH-ink)"/>` +
      S.text(cx - 10, wy - 4, `重力 ${f2(W)} N`, 'sv-s', 'end') + `</g>` +
    S.text(cx, 24, `倾角 ${th}°，想要的竖直加速度 ${a > 0 ? '+' : ''}${a} m/s²`, 'sv-t') +
    `<rect x="${bx}" y="${by}" width="${bw}" height="${bh}" rx="6" class="sv-box"/>` +
    `<rect x="${bx}" y="${(by + bh - fill).toFixed(1)}" width="${bw}" height="${fill.toFixed(1)}" rx="6" class="sv-fill-${over ? 'bad' : 'acc'}" opacity=".55"/>` +
    `<line x1="${bx - 6}" y1="${by + bh - W / TMAX * bh}" x2="${bx + bw + 6}" y2="${by + bh - W / TMAX * bh}" class="sv-l-soft" stroke-dasharray="4 4"/>` +
    S.text(bx + bw / 2, by + bh - W / TMAX * bh + 18, '水平悬停 51%', 'sv-t') +
    S.text(bx + bw / 2, by - 8, '占最大推力 52.4 N', 'sv-s') +
    S.text(bx + bw / 2, by + bh + 24, over ? `要 ${pct.toFixed(0)}%：推力不够！` : `${pct.toFixed(0)}%`, over ? 'sv-t bad' : 'sv-n') +
    S.text(bx + bw / 2, by + bh + 44, over ? '会往下掉' : '', 'sv-s bad'),
    '倾斜后推力要除以 cosθ 才能托住重量');
}

/* ---------- page 6: feedback linearization, one plot, two modes ---------- */
const figFL = inv => respSvg({ title: inv ? '加了反算：从 1.0 m 升到 1.5 m（机身保持倾斜）' : '不反算（推力 = m(g + a)）：同样的指令', x: [0, 6], y: [0.7, 1.6],
  xt: [0, 1, 2, 3, 4, 5, 6], yt: [0.8, 1, 1.2, 1.4, 1.5], hl: [{ v: 1.5, c: 'warn', label: '目标 1.5 m' }],
  series: [{ pts: VS[(inv ? 'i' : 'l') + 0], c: 'acc', label: '倾角 0°' }, { pts: VS[(inv ? 'i' : 'l') + 30], c: 'b', label: '30°' }, { pts: VS[(inv ? 'i' : 'l') + 45], c: 'bad', dash: inv ? 1 : 0, label: '45°' }],
  ann: (X, Y) => inv ? S.text(X(3.2), Y(1.15), '三条线叠在一起：倾角不再影响高度', 'sv-s acc', 'start')
    : S.text(X(5.9), Y(endZ(VS.l30)) + 16, `停在 ${f2(endZ(VS.l30))} m`, 'sv-s b', 'end') + S.text(X(5.9), Y(endZ(VS.l45)) - 8, `停在 ${f2(endZ(VS.l45))} m`, 'sv-s bad', 'end') });

/* ---------- page 7: walkthrough figures (820 x 230) ---------- */
const scene = (th, note) => `<line x1="20" y1="200" x2="300" y2="200" class="sv-l-grid"/>` +
  `<line x1="20" y1="60" x2="300" y2="60" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(24, 52, '目标 1.5 m', 'sv-s warn', 'start') +
  S.quad(150, 93, th, 44, {}) + S.text(100, 98, '1.2 m', 'sv-n', 'end') + (note || '');
const eq = (lines) => lines.map((l, i) => S.text(360, 50 + i * 34, l[0], l[1] || 'sv-t', 'start')).join('');
const bar = (T, c, lab) => { const w = 380 * Math.min(1, T / TMAX); return `<rect x="360" y="176" width="380" height="22" rx="4" class="sv-box"/><rect x="360" y="176" width="${w.toFixed(1)}" height="22" rx="4" class="sv-fill-${c}" opacity=".6"/>` +
  `<line x1="${(360 + 380 * W / TMAX).toFixed(1)}" y1="170" x2="${(360 + 380 * W / TMAX).toFixed(1)}" y2="204" class="sv-l-soft" stroke-dasharray="3 3"/>` + S.text(750, 192, lab, 'sv-s', 'start'); };
const vUp = S.arrow(230, 110, 230, 70, { c: 'b', label: '0.4 m/s', side: 'right' });
const W1 = S.svg(820, 230, scene(30, vUp) + eq([['想要的加速度 = Kp × 误差 − Kd × 速度'], [`= 6 × 0.3 − 4 × 0.4 = +${f1(ADES)} m/s²`, 'sv-nw'], ['（第 7 章的 PD，这里只决定“要多少加速度”）', 'sv-s']]), '想要的加速度');
const W2 = S.svg(820, 230, scene(30, vUp) + eq([[`m(g + a) = 2.74 × ${f2(K.g + ADES)} = ${f2(TLIN)} N`], [`÷ cos30° (0.866) = ${f2(TWALK)} N`, 'sv-n'], ['倾斜时只有 cosθ 那部分向上，所以先除掉', 'sv-s']]) + bar(TWALK, 'acc', `${(TWALK / TMAX * 100).toFixed(0)}%`), '反算推力');
const W3 = S.svg(820, 230, scene(30, S.arrow(230, 70, 230, 120, { c: 'bad', label: '往下', side: 'right' })) + eq([[`不除 cos：推力 ${f2(TLIN)} N`, 'sv-nb'], [`向上 ${f2(TLIN)} × 0.866 = ${f2(TLIN * cosd(30))} N < 重力 ${f2(W)} N`, 'sv-t'], [`实际加速度 ${f2(ALIN)} m/s²：想升，反而在掉`, 'sv-s bad']]) + bar(TLIN, 'b', `${(TLIN / TMAX * 100).toFixed(0)}%`), '线性版');
const W4 = S.svg(820, 230, S.quad(150, 120, 0, 70, { fl: 30, fr: 50 }) + S.text(80, 60, '−1.0 N', 'sv-nb') + S.text(220, 40, '+1.0 N', 'sv-n') +
  `<path d="M95 165 A 60 30 0 0 0 205 165" class="sv-l-warn" style="fill:none;stroke-width:2.2" marker-end="url(#AH-warn)"/>` +
  eq([['转动也一样：假设姿态环想要角加速度 16.7 rad/s²'], [`力矩 = J × 角加速度 = 0.03 × 16.7 = ${f2(TAUW)} N·m`, 'sv-n'], [`两侧推力差 = ${f2(TAUW)} ÷ 0.25 m = ${f1(DF)} N`, 'sv-n'], ['（侧视简化模型，J = 0.03 kg·m²，第 4 章）', 'sv-s']]), '转动反算');
const W5 = S.svg(820, 230, S.quad(150, 120, 0, 70, {}) + `<ellipse cx="150" cy="120" rx="110" ry="26" class="sv-l-b" style="fill:none;stroke-width:1.8" stroke-dasharray="5 4"/>` +
  S.text(150, 172, '同时：滚转 1 rad/s + 偏航 2 rad/s', 'sv-s b') +
  eq([['三维时还多一项陀螺项 ω × Jω'], [`(0.040 − 0.0217) × 1 × 2 = ${GY(2).toFixed(3)} N·m（俯仰）`, 'sv-n'], [`不补：俯仰角加速度多 ${f2(GY(2) / JX)} rad/s²`, 'sv-s bad'], ['反算时把它加进力矩，正好抵消', 'sv-s acc']]), '陀螺项');
const W6 = S.svg(820, 230, scene(0, S.text(150, 150, '实际 3.29 kg', 'sv-s bad')) + eq([['模型说 2.74 kg，实际 3.29 kg（+20%）'], [`悬停给 ${f2(W)} N ÷ 3.29 kg − 9.81 = ${f2(AMASS)} m/s²`, 'sv-s bad'], ['反算“以为”的和真实发生的不一样了', 'sv-s']]), '模型错了');
const W7 = S.svg(820, 230, `<line x1="20" y1="200" x2="300" y2="200" class="sv-l-grid"/><line x1="20" y1="60" x2="300" y2="60" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(24, 52, '目标', 'sv-s warn', 'start') +
  S.quad(150, 60 + EMASS * 300, 0, 44, {}) + S.arrow(250, 62, 250, 60 + EMASS * 300 - 2, { c: 'bad', label: `低 ${(EMASS * 100).toFixed(0)} cm`, side: 'right' }) +
  eq([['多出的重量只能靠 PD 的 P 项“挣”出来'], [`2.74 × 6 × 误差 = 3.29 × 9.81 − ${f2(W)}`, 'sv-t'], [`误差 = 9.81 × 0.2 ÷ 6 ≈ ${f2(EMASS)} m`, 'sv-s bad'], ['模型不准 → 留下误差（第 14、15 章来补）', 'sv-s']]), '稳态误差');

/* ---------- page 9: what to do about model error ---------- */
const figFix = S.svg(820, 250,
  pop(S.box(300, 8, 220, 52, '模型不准 → 留下误差', '质量、惯量、风……', 'dim'), 0.1) +
  ln(330, 60, 140, 104, 'soft', { d: 0.3 }) + ln(410, 60, 410, 104, 'soft', { d: 0.4 }) + ln(490, 60, 680, 104, 'soft', { d: 0.5 }) +
  pop(S.box(20, 106, 240, 82, '① 积分（第 7 章）', '误差攒着慢慢补：简单，但慢'), 0.3) +
  pop(S.box(290, 106, 240, 82, '② 估计看不见的力（第 14 章）', '算出“多出来的力”再减掉', 'b'), 0.5) +
  pop(S.box(560, 106, 240, 82, '③ INDI（第 15 章）', '用测到的加速度代替模型', 'hl'), 0.7) +
  S.text(410, 222, '三条路都保留本章的反算骨架，只是把“模型里不准的那部分”换成测量或估计', 'sv-s acc'),
  '模型不准时的三种补救');

const TX_ALT = '\\qc{T}{acc}{T}\\,\\qc{cos}{warn}{\\cos\\phi\\cos\\theta} - \\qc{W}{ink}{m g} = m\\,a \\quad\\Rightarrow\\quad \\qc{T}{acc}{T} = \\dfrac{m\\,(g + \\cwarn{a_{\\text{想要}}})}{\\qc{cos}{warn}{\\cos\\phi\\,\\cos\\theta}}';
const TX_ROT = '\\boldsymbol\\tau = J\\,\\cwarn{\\dot{\\boldsymbol\\omega}_{\\text{想要}}} + \\cbad{\\boldsymbol\\omega \\times J\\boldsymbol\\omega}';
const TX_INDI = 'T = \\cb{T_{\\text{现在}}} + m\\,\\big(\\cwarn{a_{\\text{想要}}} - \\cacc{a_{\\text{测到}}}\\big)';

el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>为什么按悬停点设计的线性控制器（如第 10 章的 LQR）一到大角度就不准？</li>
<li>“动态逆”（NDI）怎么从想要的加速度反算出推力和力矩？倾斜时推力要加多少？</li>
<li>模型不准会怎样？后面几章怎么补救？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c3">第 3 章</a> 推力垂直于机身 · <a href="#c4">第 4 章</a> 牛顿–欧拉方程 · <a href="#c7">第 7 章</a> PD 与前馈 · <a href="#c10">第 10 章</a> LQR</p>

<h2>三处“不成正比”</h2>
<p class="lead1">线性 = 输入加倍，输出也加倍。飞机有三处不是这样。</p>
<div id="stNL"></div>
<p>不成正比的关系叫<span class="term">非线性</span>。<a href="#c10">第 10 章</a>的做法是在悬停点附近把弯曲线换成直线（<span class="term">线性化</span>），再设计增益；这一章换一个思路：用模型把弯曲的部分“算回去”。</p>
${K.more('展开：线性的严格说法；三处非线性的来历', `<p><span class="term">线性</span>：输出和输入成正比，而且几个输入的效果可以直接相加，像弹簧秤：挂 2 倍重，伸长 2 倍。画出来是一条过原点的直线。</p>
<p>第 4 章的牛顿–欧拉方程里有三处非线性：① 推力只沿机身 z 轴（第 3 章），倾斜 θ 后向上的部分是 T·cosθ，cos 是一条弯曲线；② 推力和电机转速的平方成正比（T = k·n²，第 3、4 章），转速加倍推力变 4 倍；③ 欧拉方程里的陀螺项 ω × (J·ω)：两个角速度相乘。</p>
<p>第 10 章的 LQR 先在悬停点附近把弯曲线“拉直”（只看悬停点附近一小段，把曲线当成它在这一点的切线），再在直线模型上设计增益。离悬停越远（倾角越大、转得越快），直线和真实曲线差得越多，设计时算好的性能就不再成立。</p>`)}

<h2>线性控制器只在悬停附近准</h2>
<p class="lead1">按悬停点设计的控制器，把推力 T 全当成向上的。</p>
<p>悬停点附近 cosθ ≈ 1、sinθ ≈ θ（θ 用弧度，第 10 章），于是这种“线性版”控制器认为：<b>倾角 = 水平加速度 ÷ g，推力 = m·(g + 竖直加速度)</b>。可倾斜以后，向上的只有 T·cosθ。</p>
<div id="prLin"></div>
${K.more('展开：这个“线性版”和第 10 章的关系；实验设置', `<p>第 10 章的 LQR 在悬停点线性化后，算出的控制律也是这个形状（只是增益由 LQR 算出）。这里两种控制器用同一组外环增益（水平 4 /s²、3.2 /s，竖直 6 /s²、4 /s），倾角都限制在 45°（PX4 的 MPC_TILTMAX_AIR 出厂值），区别只在推力和倾角怎么算。</p>
<p>第 12 章会用一个更激进的例子再看这个问题，并把解决办法推广到三维。</p>`)}

<h2>动态逆：先定加速度，再反算</h2>
<p class="lead1">像开车：知道车多重、油门多灵，就能算出想要 1 m/s² 该踩多深。</p>
<div id="stInv"></div>
<p><span class="term">模型</span>就是第 4 章那套方程加上参数（质量 m、转动惯量 J……），它回答“给这么大的推力，会产生多大的加速度”。<span class="term">动态逆</span>（NDI，Nonlinear Dynamic Inversion，非线性动态逆）把问题倒过来：“想要这么大的加速度，该给多大的推力？”</p>
${K.more('展开：为什么叫“反馈”线性化；和前馈的关系', `
<p>反算要用到飞机<b>现在</b>的状态（倾角、角速度），它们来自测量（第 5 章的状态估计）。所以这是一种反馈：每一拍都用新的测量把非线性重新抵消一次。抵消之后剩下的系统是线性的，这就叫<span class="term">反馈线性化</span>（feedback linearization）。</p>
<p>和第 7 章的<span class="term">前馈</span>比：前馈 m·g 是反算的最简单特例（想要的加速度为 0、机身水平时）。动态逆把它推广到任意倾角、任意想要的加速度。</p>`)}

<h2>高度：推力除以倾斜</h2>
<p class="lead1">倾斜时只有 cosφ·cosθ 那一份推力向上，所以先除掉它。</p>
<div class="formula" id="fxAlt">${tex(TX_ALT)}
<div class="where">φ 横滚角、θ 俯仰角（第 2 章）；cosφ·cosθ = 机身 z 轴有多“朝上”（水平时为 1）；m 质量 2.74 kg，g 9.81 m/s²，a<sub>想要</sub>：外环要的竖直加速度。</div></div>
<div id="figAlt"></div>
<div id="prAlt"></div>
${K.more('展开：推导和几个数', `<p>竖直方向的牛顿第二定律：向上的力（推力的竖直部分 T·cosφ·cosθ）减去重力 m·g，等于质量乘竖直加速度。把想要的加速度代进去，解出 T，就是上面的式子。</p>
<p>示例飞机（只倾俯仰，φ = 0，想要的加速度 0）：0° → ${f2(W)} N（51%）；20° → ${f2(Tinv(0, 20))} N；30° → ${f2(Tinv(0, 30))} N（${(Tinv(0, 30) / TMAX * 100).toFixed(0)}%）；40° → ${f2(Tinv(0, 40))} N；45° → ${f2(Tinv(0, 45))} N（${(Tinv(0, 45) / TMAX * 100).toFixed(0)}%）。最大推力 52.4 N 时 cosθ = 26.88 ÷ 52.41，θ ≈ ${f1(MAXTILT)}°，再歪就托不住重量。倾斜 30° 还想向上 2 m/s²：${f2(Tinv(2, 30))} N（${(Tinv(2, 30) / TMAX * 100).toFixed(0)}%）。横滚和俯仰各 20°：cos20° × cos20° = ${(cosd(20) ** 2).toFixed(3)}，要 ${f2(W / cosd(20) ** 2)} N。</p>
<p>第 3 章“歪了就要加推力”讲的就是这件事；这一章把它看成“反算”的一个例子。推力和电机转速的平方关系（T ∝ n²）也要反算：想要的推力开平方，才得到该给的转速。</p>`)}

<h2>转动：力矩也能反算</h2>
<p class="lead1">力矩 = 惯量 × 想要的角加速度，再加上陀螺项把“互相拐”抵消掉。</p>
<div class="formula" id="fxRot">${tex(TX_ROT)}
<div class="where">τ：三个方向的力矩（N·m）；J：转动惯量（转起来多费劲，第 4 章）；ω̇<sub>想要</sub>：想要的角加速度；ω：现在的角速度；ω × Jω：陀螺项。</div></div>
<p>粗体 τ、ω 表示三个方向一起写（向量）。“×”是<span class="term">叉乘</span>：两个箭头相乘，得到一个垂直于两者的新箭头。这里只需记住结果：同时绕滚转轴（角速度 p）和偏航轴（角速度 r）转时，俯仰方向多出 p·r·(J<sub>z</sub> − J<sub>x</sub>) 的力矩。不补偿，机头就会被“拐”得抬起来；反算时把这一项加进力矩，正好抵消。</p>
<div id="v3d"></div>
${K.more('展开：陀螺项的数怎么来', `<p>用 PX4 的 Gazebo x500 模型的惯量 J = diag(0.0217, 0.0217, 0.040) kg·m²（第 4 章用过；diag 表示绕 x、y、z 三根轴的惯量分别是这三个数）：p = 1、r = 2 rad/s 时，1 × 2 × (0.040 − 0.0217) = ${GY(2).toFixed(4)} N·m。不补偿的话，它让俯仰角加速度多出 ${GY(2).toFixed(4)} ÷ 0.0217 = ${f2(GY(2) / JX)} rad/s²。平时角速度小，这一项也小；翻滚、急转时就要算上。</p>`)}

<h2>反算之后，处处一样</h2>
<p class="lead1">反算把非线性抵消掉，外环看到的永远是“要多少加速度就来多少”。</p>
<p>实验：姿态环把机身固定在 0°、30°、45°，只看高度从 1.0 m 升到 1.5 m，外环都是同一个 PD（K<sub>p</sub> 6、K<sub>d</sub> 4）。用图上方的按钮在“不反算”和“反算”之间切换，比较三条线。</p>
<div id="figFL"></div>
<p>反算以后，竖直方向变成：实际加速度 = 想要的加速度，和倾角无关。这正是<a href="#c10">第 10 章</a>的双积分器（加速度累加成速度，速度累加成位置），所以第 7 章的 PD、第 9 章的稳定性分析、第 10 章的 LQR 都能直接用，而且<b>在任何倾角下</b>都成立，不只在悬停附近。</p>
${K.more('展开：不反算时为什么停得低', `<p>不反算时，误差要大到让 P 项补上 m·g·(1/cosθ − 1) 才停：30° 时低 ${(1.5 - endZ(VS.l30)).toFixed(2)} m，45° 时低 ${(1.5 - endZ(VS.l45)).toFixed(2)} m。</p>`)}

<h2>用数字走一遍</h2>
<div id="walk"></div>

<h2>动手：模型不准会怎样</h2>
<div id="prDemo"></div>
<div id="demo"></div>

<h2>补救：估计，或者直接测</h2>
<p class="lead1">反算只能抵消模型知道的部分；不知道的，要靠估计或测量。</p>
${K.fig(figFix, '三条路，后两章细讲。')}
<div class="formula" id="fxIndi">${tex(TX_INDI)}
<div class="where">第 15 章预告（INDI，增量动态逆）：不从零反算，而是在现在的推力上，只补“想要的加速度 − 测到的加速度”这一差值。测到的加速度里已经包含风、质量误差的影响，所以对模型不那么挑剔。</div></div>
${K.more('展开：为什么 INDI 对模型不挑剔', `<p>本章的反算 T = m(g + a<sub>想要</sub>)/cosθ 每一项都靠模型：m 错了，结果就错。INDI（Incremental Nonlinear Dynamic Inversion）换个问法：“现在的推力产生了测到的加速度；还差多少？”差值 a<sub>想要</sub> − a<sub>测到</sub> 乘上 m 就是要补的推力。这里 m 只决定“补多快”，不决定“最后停在哪”：只要还差，就继续补。代价是要能测加速度（加速度计，第 5 章）和实际推力，而且测量有噪声和延迟。细节、和观测器的关系、PX4 能不能用，第 15 章讲。</p>
<p>第 14 章的扰动观测器思路相近：用测量把“模型没解释掉的力”估出来，再在反算里减掉。</p>`)}

<h2>前后章与真实系统</h2>
<p class="lead1">反算这个想法，后面每一章几乎都在用。</p>
<div id="tlRel"></div>
${K.more('展开：PX4 里的反算（v1.18 源码）', `<p><b>推力除以倾斜</b>：位置控制 <span class="mono">mc_pos_control</span> 的 <span class="mono">PositionControl::_accelerationControl()</span> 把想要的竖直加速度换成推力：竖直推力 = 悬停油门 × (1 + a/g)（用<span class="mono">MPC_THR_HOVER</span>，出厂 0.5，或飞行中由 <span class="mono">mc_hover_thrust_estimator</span> 模块估出的悬停油门），再除以“目标机身 z 轴和竖直方向夹角的 cos”。这正是本章的高度反算，只是用的是<b>目标</b>姿态，而且推力模型是线性的（油门正比于推力）。</p>
<p><span class="mono">MPC_ACC_DECOUPLE</span>（出厂 1）：算倾斜方向时竖直方向只用 g，不把想要的竖直加速度混进去，飞得更平顺，大机动时跟踪略差。</p>
<p><b>转动没有反算</b>：角速度环（<span class="mono">lib/rate_control</span>）是 PID + 前馈：力矩 = P·误差 + 积分 − D·角加速度 + FF·目标角速度，里面没有惯量 J，也没有 ω × Jω。惯量的影响被“藏”进调出来的增益里。在角速度环里做动态逆（INDI）的例子见 Smeur 等 2016（延伸阅读）。</p>`)}
${K.ours('', '')}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="quiz"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>J.-J. E. Slotine, W. Li, 1991. <i>Applied Nonlinear Control</i>. Prentice Hall. 第 6 章 Feedback Linearization：反馈线性化的入门讲法。</li>
<li>H. K. Khalil, 2002. <i>Nonlinear Systems</i>（第 3 版）. Prentice Hall. 第 13 章：反馈线性化的严格理论（较难）。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼的模型和推力反算。</li>
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric Tracking Control of a Quadrotor UAV on SE(3). <i>IEEE CDC</i>. 三维的推力和力矩反算（第 12 章）。</li>
<li>E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, 2016. Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles. <i>Journal of Guidance, Control, and Dynamics</i> 39(3), doi:10.2514/1.G001490. 角速度环 INDI（第 15 章）。</li>
<li>E. Tal, S. Karaman, 2021. Accurate Tracking of Aggressive Quadrotor Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential Flatness. <i>IEEE Transactions on Control Systems Technology</i> 29(3):1203–1218. 外环 INDI + 微分平坦（第 13、15 章）。</li>
<li>PX4 User Guide: Controller Diagrams，<a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams.html" target="_blank" rel="noopener">docs.px4.io</a>。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面和陀螺项 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）${K.ours('', '')}。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。其余图为本课程绘制。</p>`;

if (K.texAll) K.texAll(el);
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));

/* ---------- page 0: cover — the X500 tilts 0 -> 40 deg and its thrust grows as 1 / cos ---------- */
const hk = K.hook ? K.hook(el.querySelector('#hook'), { title: '第 11 章 · 反馈线性化与 NDI',
  lead: '先想好要多大加速度，再用模型反算该给多少推力。',
  stats: [{ v: +f1(W), unit: 'N', label: '水平悬停要的推力', dec: 1 }, { v: +f1(Tinv(0, 40)), unit: 'N', label: '倾斜 40° 悬停要的推力', dec: 1 }, { v: Math.round(MAXTILT), unit: '°', label: '最多歪这么多还能托住' }],
  visual: K.ours('', 'x500'),
  model3d: { arrows: true, spin: 0, bob: false, view: { az: -1.57, el: 0.25, dist: 1.35 }, hud: s => `<span>${s && s.hudTxt ? s.hudTxt : '倾斜越多，推力越大'}</span>` } }) : null;
if (hk && hk.viewer) {
  let t = 0;
  K.loop(dt => { if (!hk.el.offsetParent) return; t += dt;
    const th = 20 * (1 - Math.cos(2 * Math.PI * t / 6)), T = W / cosd(th), f = T / TMAX;
    hk.viewer.set({ pitch: -th, roll: 0, yaw: 0, thrust: [f, f, f, f], hudTxt: `倾角 ${th.toFixed(0)}° → 推力 ${f1(T)} N（${(f * 100).toFixed(0)}%）` });
  });
}

/* ---------- page 1 ---------- */
stage('#stNL', { title: '哪里不成正比', svg: figNL, steps: [
  { t: '<b>线性</b>：输入加倍，输出也加倍，画出来是一条过原点的直线（蓝）。', on: ['.p-axes', '.p-lin'] },
  { t: '<b>推力歪了</b>：推力只沿机身（第 3 章）。倾斜 θ 后，向上的只剩 T·cosθ。', on: ['.q-body', '.q-tilt'], dot: '.q-tilt line' },
  { t: '<b>推力 ∝ 转速²</b>（∝ 读作“正比于”）：转速加倍，推力变 4 倍（左上的曲线，第 3 章）。', on: ['.p-axes', '.p-sq', '.q-body', '.q-rot'] },
  { t: '<b>陀螺项 ω × Jω</b>（ω 角速度，J 转动惯量，“转动”一页细讲）：同时绕两根轴转时，会在第三根轴上“拐”一下（第 4 章）。', on: ['.q-body', '.q-gyro'], dot: '.q-gyro path' },
  { t: '按悬停点设计的线性控制器（比如第 10 章的 LQR）把这些都当成悬停点附近的<b>直线</b>：离悬停越远，越不准。', on: ['.p-axes', '.p-lin', '.p-sq', '.q-body', '.q-tilt', '.q-rot', '.q-gyro'] },
] });

/* ---------- page 2: predict -> hop plot ---------- */
const hopFig = () => K.fig(respSvg({ title: '横飞 4 m 时的高度（目标一直是 2 m）', x: [0, 5], y: [1.7, 2.06], xt: [0, 1, 2, 3, 4, 5], yt: [1.7, 1.8, 1.9, 2],
  hl: [{ v: 2, c: 'warn', label: '目标 2 m' }],
  series: [{ pts: HOPL.pts, c: 'b', label: `线性版（最大倾角 ${HOPL.thmax.toFixed(0)}°）` }, { pts: HOPI.pts, c: 'acc', label: '动态逆' }],
  ann: (X, Y) => { const p = HOPL.pts.reduce((a, q) => q[1] < a[1] ? q : a); return `<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[1]).toFixed(1)}" r="5" class="sv-fill-b"/>` + S.text(X(p[0]) + 10, Y(p[1]) + 4, `掉了 ${((2 - p[1]) * 100).toFixed(0)} cm`, 'sv-nb', 'start'); } }),
  `蓝：线性版倾斜后推力不够，高度掉 ${((2 - HOPL.zmin) * 100).toFixed(0)} cm；青色：反算后只差 ${((2 - HOPI.zmin) * 100).toFixed(0)} cm（电机延迟造成）。`);
if (K.predict) K.predict(el.querySelector('#prLin'), { q: `用这种“线性版”控制器让飞机横飞 4 m，机身最多倾斜约 ${HOPL.thmax.toFixed(0)}°。飞行中高度会怎样？`,
  options: ['保持 2 m 不变', '往下掉一截', '往上升一截', '来回晃停不下来'], answer: 1,
  hint: '它给的推力是 m·g，可倾斜后向上的只剩 T·cosθ。',
  reveal: box => { box.innerHTML = hopFig(); glow(box); } });

/* ---------- page 3 ---------- */
stage('#stInv', { title: '动态逆走一圈', svg: figInv, steps: [
  { t: '<b>想要</b>：外环（第 7 章的 PD，或第 10 章的 LQR）只说“我要 +0.2 m/s² 的加速度”。', on: ['.n-out', '.a-ad'], dot: '.a-ad line' },
  { t: '<b>反算</b>：用模型和测到的倾角，算出该给的推力和力矩。这就是<b>动态逆</b>（NDI）。', on: ['.n-inv', '.a-u', '.a-fb'], dot: ['.a-fb polyline', '.a-u line'] },
  { t: '<b>飞机</b>：真实飞机按物理规律动。模型准的话，产生的加速度正好是 +0.2 m/s²。', on: ['.n-pl', '.a-a'], dot: '.a-a line' },
  { t: '<b>抵消</b>：反算和飞机合起来，像一根“加速度直接听话”的直线。这叫<b>反馈线性化</b>。', on: ['.n-inv', '.n-pl', '.n-eq'] },
] });

/* ---------- page 4: live altitude-inversion figure + predict ---------- */
{
  const box = el.querySelector('#figAlt');
  const fig = K.h(`<figure class="svgfig" style="max-width:720px"><div class="lv"></div><figcaption>拖倾角：青色箭头（推力）变长，橙色虚线（向上的部分）始终托住重量。超过约 ${MAXTILT.toFixed(0)}° 推力不够，变红。</figcaption></figure>`);
  const ctl = K.box(box, 'controls'); box.appendChild(fig);
  let th = 30, a = 0;
  const draw = () => { fig.querySelector('.lv').innerHTML = figAlt(th, a); };
  K.slider(ctl, { id: 'c11-tilt', label: '倾角 θ', min: 0, max: 65, step: 1, value: th, fmt: v => v + '°', on: v => { th = v; draw(); } });
  K.seg(ctl, { label: '想要的竖直加速度', options: [['0', '0（悬停）'], ['2', '+2 m/s²（上升）']], value: '0', on: v => { a = +v; draw(); } });
  draw();
  if (K.link) K.link(el.querySelector('#fxAlt'), { T: '.f-T', cos: '.f-cos', W: '.f-W' });
}
if (K.predict) K.predict(el.querySelector('#prAlt'), { q: '倾斜 60° 还想保持高度（不升不降），示例飞机做得到吗？',
  options: ['做得到，只要 26.9 N', '做得到，要 31.0 N', `做不到：要 ${f1(Tinv(0, 60))} N > 52.4 N`, '做不到：倾斜后推力会变成 0'], answer: 2,
  hint: 'cos60° = 0.5：推力要变成水平悬停的 2 倍。',
  reveal: `对：26.88 ÷ 0.5 = ${f2(Tinv(0, 60))} N，比最大推力 52.4 N 还多。反算算得出来，但电机给不了——反算不能突破物理极限。把上面的倾角拖到 60° 看看。` });

/* ---------- page 5: 3-D gyro term ---------- */
{
  const box = el.querySelector('#v3d');
  const ctl = K.box(box, 'controls'), ro = K.box(box, 'readout');
  let r = 2;
  const v3 = K.drone3d ? K.drone3d(K.box(box, 'v3wrap'), { model: 'x500', axes: false, arrows: false, numbers: false, bob: false, spin: 0, ratio: '16 / 7',
    hint: '拖动旋转视角', view: { az: -0.9, el: 0.38, dist: 1.25 } }) : null;
  const upd = () => {
    const gy = GY(r);
    ro.innerHTML = `<span>滚转 p <b>1.0 rad/s</b></span><span>偏航 r <b>${f1(r)} rad/s</b></span><span>陀螺项（俯仰）<b>${gy.toFixed(3)} N·m</b></span><span>不补：机头多抬 <b>${f2(gy / JX)} rad/s²</b></span>`;
    if (v3) {
      v3.arrow('p', { dir: [1, 0, 0], frame: 'body', origin: [0, 0, 0], length: 0.32, color: 'b', label: '滚转轴 p' });
      v3.arrow('r', { dir: [0, 0, 1], frame: 'body', origin: [0, 0, 0], length: 0.12 + 0.1 * r, color: 'b', label: '偏航轴 r' });
      if (gy > 1e-4) v3.arrow('gy', { dir: [0, 1, 0], frame: 'body', origin: [0, 0, -0.06], length: 0.05 + gy * 8, color: 'bad', label: '陀螺效应：抬头' }); else v3.arrow('gy', null);
    }
  };
  K.slider(ctl, { id: 'c11-r', label: '偏航角速度 r（滚转 p 固定 1 rad/s）', min: 0, max: 3, step: 0.1, value: r, fmt: v => v.toFixed(1) + ' rad/s', on: v => { r = v; upd(); } });
  if (!v3) box.appendChild(K.h(`<p class="try">（这台设备显示不了 3D。）同时绕滚转轴和偏航轴转时，俯仰方向会多出一个力矩。</p>`));
  else box.appendChild(K.h(`<p class="try" data-chip="试一试">把 r 拖到 3：红箭头（陀螺效应）变长。反算时在力矩里加上 ω × Jω，正好把它抵消。</p>`));
  upd();
}

/* ---------- page 6: feedback linearization, toggle ---------- */
{
  const box = el.querySelector('#figFL');
  const ctl = K.box(box, 'controls');
  const fig = K.h(`<figure class="svgfig" style="max-width:720px"><div class="lv"></div><figcaption></figcaption></figure>`); box.appendChild(fig);
  const set = v => { const inv = v === '1'; fig.querySelector('.lv').innerHTML = figFL(inv);
    fig.querySelector('figcaption').innerHTML = inv ? '同一个 PD、同一组增益，倾角 0°、30°、45° 的曲线完全一样：反算后外环面对的永远是同一个简单系统。'
      : `不反算：倾角越大，推力越不够，最后停得越低（30° 低 ${((1.5 - endZ(VS.l30)) * 100).toFixed(0)} cm，45° 低 ${((1.5 - endZ(VS.l45)) * 100).toFixed(0)} cm）。`;
    glow(fig); };
  K.seg(ctl, { label: '推力怎么算', options: [['0', '不反算'], ['1', '反算：÷ cosθ']], value: '0', on: set });
  set('0');
}

/* ---------- page 7: walkthrough ---------- */
K.steps(el.querySelector('#walk'), { title: '倾斜 30° 横飞时，高度在 1.2 m，目标 1.5 m，正以 0.4 m/s 上升', steps: [
  { svg: W1, t: `<b>外环</b>：PD（K<sub>p</sub> 6、K<sub>d</sub> 4）只算想要的加速度：6 × 0.3 − 4 × 0.4 = <b>+${f1(ADES)} m/s²</b>。` },
  { svg: W2, t: `<b>反算推力</b>：m(g + a) = <b>${f2(TLIN)} N</b>，除以 cos30° 得 <b>${f2(TWALK)} N</b>，约占最大推力 ${(TWALK / TMAX * 100).toFixed(0)}%。` },
  { svg: W3, t: `<b>对比线性版</b>：只给 <b>${f2(TLIN)} N</b>，向上只有 ${f2(TLIN * cosd(30))} N，实际加速度 <b>${f2(ALIN)} m/s²</b>：想升反而掉。` },
  { svg: W4, t: `<b>转动反算</b>：假设姿态环想要角加速度 16.7 rad/s²，力矩 0.03 × 16.7 = <b>${f2(TAUW)} N·m</b>，两侧推力差 <b>${f1(DF)} N</b>。` },
  { svg: W5, t: `<b>陀螺项</b>：滚转 1、偏航 2 rad/s 时多出 <b>${GY(2).toFixed(3)} N·m</b>；不补，俯仰角加速度多出 <b>${f2(GY(2) / JX)} rad/s²</b>（机头越抬越快）。` },
  { svg: W6, t: `<b>模型错了</b>：其实是 3.29 kg。悬停给 ${f2(W)} N，实际加速度 <b>${f2(AMASS)} m/s²</b>，往下掉。` },
  { svg: W7, t: `<b>留下误差</b>：多出的 ${f2(MBIG * K.g - W)} N 只能靠 P 项，误差 = 9.81 × 0.2 ÷ 6 ≈ <b>${f2(EMASS)} m</b>，一直低一截（第 7 章的稳态误差）。` },
] });

/* ---------- page 8: predict, then the demo ---------- */
const d = K.demo(el.querySelector('#demo'), '动手', '模型不准会怎样：横飞 ±2 m',
  '飞机每 5 秒在 −2 m 和 +2 m 之间横飞一次，高度目标 2 m。先比较两种控制器，再把模型弄错。');
const cv = K.canvas(d, 0.42, 280);
if (K.glow) K.glow(cv);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'ez', label: '高度误差', unit: 'cm', fmt: v => (Math.abs(v) < 0.5 ? 0 : v).toFixed(0), warn: v => Math.abs(v) > 15 ? 'bad' : Math.abs(v) > 5 ? 'warn' : 'ok' },
  { key: 'ex', label: '水平误差', unit: 'cm', fmt: v => v.toFixed(0) },
  { key: 'th', label: '倾角', unit: '°', fmt: v => (Math.abs(v) < 0.5 ? 0 : v).toFixed(0), warn: v => Math.abs(v) > 40 ? 'warn' : '' },
  { key: 'T', label: '推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 100], warn: v => v > 99 ? 'bad' : v > 85 ? 'warn' : 'ok' },
]) : null;
const ro = tl ? null : K.box(d, 'readout');
const ctl = K.box(d, 'controls');
const P = { inv: 1, dm: 0, jf: 1, wind: 0 };
const sim = makeSim(P);
let xr = 2, tSw = 0;
const hb = K.buf(10);
const mode = K.seg(ctl, { label: '控制器', options: [['0', '线性版（按悬停点设计）'], ['1', '动态逆（反算）']], value: '1', on: v => { P.inv = +v; } });
const sM = K.slider(ctl, { id: 'c11-dm', label: '真实质量比模型多（模型以为 2.74 kg）', min: -20, max: 20, step: 5, value: 0, fmt: v => (v > 0 ? '+' : '') + v + ' %', on: v => { P.dm = v / 100; } });
const sJ = K.slider(ctl, { id: 'c11-jf', label: '模型里的惯量 ÷ 真实惯量', min: 0.3, max: 2, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1), on: v => { P.jf = v; } });
const sW = K.slider(ctl, { id: 'c11-w', label: '看不见的侧风力（向右）', min: 0, max: 5, step: 0.5, value: 0, fmt: v => v.toFixed(1) + ' N', on: v => { P.wind = v; } });
const br = K.box(ctl, 'btnrow');
K.btn(br, '模型全对', () => { sM.set(0); sJ.set(1); sW.set(0); });
K.btn(br, '质量 +20 %', () => { sM.set(20); });
K.btn(br, '侧风 3 N', () => { sW.set(3); });
K.btn(br, '重来', () => { sim.reset(); xr = 2; tSw = 0; hb.clear(); });
d.appendChild(K.h(`<p class="try" data-chip="试一试">① 选“线性版”，看每次横飞时高度往下掉；换成“动态逆”，几乎不掉。② 点“质量 +20 %”：动态逆也会一直低约 ${(EMASS * 100).toFixed(0)} cm。③ 点“侧风 3 N”：水平方向一直偏约 ${(EWIND * 100).toFixed(0)} cm。④ 把惯量比拖到 0.3：转得慢、倾角冲过头，但不会留下一直存在的误差。</p>`));
if (K.predict) K.predict(el.querySelector('#prDemo'), { q: '模型以为飞机 2.74 kg，其实是 3.29 kg（+20%）。用动态逆悬停在 2 m，最后会停在哪？',
  options: ['正好 2 m：反算会自动纠正', `一直低约 ${(EMASS * 100).toFixed(0)} cm`, '一直往下掉到地面', `一直高约 ${(EMASS * 100).toFixed(0)} cm`], answer: 1,
  hint: '反算只按 2.74 kg 给推力，多出的 0.55 kg 重量只能靠 PD 的 P 项；P 项要有误差才出力。',
  reveal: `对：多出的 5.4 N 要靠 2.74 × 6 × 误差来补，误差约 ${f2(EMASS)} m（和第 7 章挂重物一样）。不是“一直掉”：误差越大 P 项越大，到 ${(EMASS * 100).toFixed(0)} cm 时正好补上。下面已经设成“质量 +20 %”。`,
  onReveal: () => { mode.set('1'); sM.set(20); } });
K.loop(dt => {
  if (!d.offsetParent) return;
  K.sub(Math.min(dt, 0.05), H, () => { sim.step(xr, 2); tSw += H; if (tSw >= 5) { tSw = 0; xr = -xr; } });
  hb.push(sim.t, sim.z, sim.x, xr);
  const c = K.col(), o = cv.fit(), ctx = o.ctx, wS = Math.round(o.w * 0.42);
  const v = K.view(wS, o.h, -3, 3, 0.4, 3.0, 10);
  ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
  for (let x = -3; x <= 3; x++) { ctx.beginPath(); ctx.moveTo(v.X(x), v.Y(0.4)); ctx.lineTo(v.X(x), v.Y(3)); ctx.stroke(); }
  ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-3), v.Y(2)); ctx.lineTo(v.X(3), v.Y(2)); ctx.stroke(); ctx.setLineDash([]);
  K.text(ctx, '高度目标 2 m', v.X(-2.9), v.Y(2) - 6, c.warn);
  ctx.fillStyle = c.warn; ctx.beginPath(); ctx.arc(v.X(xr), v.Y(2), 5, 0, 7); ctx.fill();
  K.text(ctx, '水平目标', v.X(xr), v.Y(2) + 18, c.warn, null, 'center');
  const f = sim.T / TMAX;
  K.drawQuad(ctx, v.X(sim.x), v.Y(sim.z), sim.th, v.s * 2.4, { thrust: [f, f] });
  if (P.wind > 0) { K.arrow(ctx, v.X(-2.9), v.Y(0.8), v.X(-2.9) + 18 + P.wind * 10, v.Y(0.8), c.bad, 2.5); K.text(ctx, `风 ${f1(P.wind)} N`, v.X(-2.9), v.Y(0.8) - 8, c.bad); }
  const w = K.win(sim.t, 10), pw = o.w - wS;
  K.plot(ctx, wS, 0, pw, o.h * 0.5, { title: '高度', unit: 'm', x: w, y: [1.5, 2.5], series: [{ buf: hb, i: 1, color: c.acc, label: '实际' }], hl: [{ v: 2, color: c.warn, label: '目标' }], xfmt: x => x.toFixed(0) + 's' });
  K.plot(ctx, wS, o.h * 0.5, pw, o.h * 0.5, { title: '水平位置', unit: 'm', x: w, y: [-3, 3], series: [{ buf: hb, i: 3, color: c.warn, dash: [6, 4], label: '目标' }, { buf: hb, i: 2, color: c.b, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
  const ez = (2 - sim.z) * 100, ex = (xr - sim.x) * 100;
  if (tl) tl.set({ ez, ex, th: D(sim.th), T: f * 100 });
  else ro.innerHTML = `<span>高度误差 <b>${ez.toFixed(0)} cm</b></span><span>倾角 <b>${D(sim.th).toFixed(0)}°</b></span>`;
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维），示例飞机（推重比 1.95，电机一阶延迟 30 ms，侧视惯量 0.03 kg·m²）；控制器直接读真实位置、速度、倾角和角速度，没有噪声和测量延迟；推力直接给（不模拟“推力 ∝ 转速²”，相当于这一层已经反算准确）；外环是 PD（水平 4 /s²、3.2 /s，竖直 6 /s²、4 /s），没有积分；倾角限 45°，水平加速度限 8 m/s²；“动态逆”= 力 m(a + g) 定倾角、推力 = 竖直部分 ÷ cos(当前倾角)，“线性版”= 倾角 a/g、推力 m(g + a)；姿态都用“惯量 × 想要的角加速度”反算力矩，惯量用模型值；侧风是恒定水平力，不计空气阻力；每 2 ms 算一次。“线性控制器只在悬停附近准”“反算之后”“用数字走一遍”三页的曲线和数字都是用这个模型离线算的。');

/* ---------- page 10 / 11: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlRel'), [
    { title: '第 4 章：模型从哪来', text: '反算用的正是牛顿–欧拉方程和它的参数。', href: '#c4', go: '回顾第 4 章' },
    { title: '第 10 章：LQR', text: '在悬停点拉直模型；反算后它能在任何倾角用。', href: '#c10', go: '回顾第 10 章' },
    { title: '第 12 章：几何控制 SE(3)', text: '三维的反算：力向量定方向，投影定推力。', href: '#c12', go: '去第 12 章' },
    { title: '第 13 章：微分平坦', text: '从轨迹反算出推力和角速度。', href: '#c13', go: '去第 13 章' },
    { title: '第 14 章：抗干扰', text: '把模型不知道的力估出来再减掉。', href: '#c14', go: '去第 14 章' },
    { title: '第 15 章：INDI', text: '用测到的加速度代替模型。', href: '#c15', go: '去第 15 章' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'math-function', title: '先定加速度，再反算输入', text: '推力 = m(g + a) ÷ cosφcosθ；力矩 = Jω̇ + ω × Jω。' },
    { icon: 'chart-line', title: '反算后处处一样', text: '非线性被抵消，一组固定增益在任何倾角都好用。' },
    { icon: 'alert-triangle', stat: { v: Math.round(EMASS * 100), unit: 'cm' }, title: '模型错了就留误差', text: '质量多 20% → 低约 33 cm；第 14、15 章来补。' },
  ]);
}

K.quiz(el.querySelector('#quiz'), 'c11', [
  { q: '“动态逆”（NDI）的思路是什么？', o: ['把增益调到最大，误差就小了', '先定想要的加速度，再用模型反算该给的推力和力矩', '不用模型，只靠积分慢慢补', '只在悬停点附近把模型拉直'], a: 1,
    e: '动态逆把模型反过来用：“想要这么大的加速度，该给多大的推力？”只在悬停点拉直模型的是第 10 章 LQR 的做法，正是本章要改进的。', h: '名字里的“逆”：把模型倒过来解。' },
  { q: '示例飞机（2.74 kg）倾斜 30° 还要保持高度，推力要多大？', o: [`${f2(W)} N`, `${f2(Tinv(0, 30))} N`, `${f2(W * cosd(30))} N`, `${f2(Tinv(0, 60))} N`], a: 1,
    e: `向上的只有 T·cos30°，所以 T = 26.88 ÷ 0.866 = ${f2(Tinv(0, 30))} N。26.88 N 是水平悬停的值，倾斜后不够；23.28 N 是把 cos 乘错了方向。`, h: '向上的那部分要等于重力。' },
  { q: '为什么反算以后，一组固定的 PD 增益在 0°、30°、45° 倾角下表现完全一样？', o: ['因为 PD 增益很大', '因为倾角不影响推力', '因为反算把非线性抵消了，外环看到的总是“要多少加速度就来多少”', '因为用了积分'], a: 2,
    e: '反算每一拍都按测到的倾角除以 cos，把倾斜的影响抵消掉，剩下的是一个和倾角无关的简单系统。倾角本身当然影响推力的竖直部分——正因为影响，才要除掉它。这个 PD 里也没有积分。' },
  { q: '模型以为 2.74 kg，实际 3.29 kg。动态逆 + PD（K<sub>p</sub> 6）悬停，最后会？', o: ['正好停在目标', `一直低约 ${(EMASS * 100).toFixed(0)} cm`, '一直往下掉到地面', '上下晃停不下来'], a: 1,
    e: `反算只按 2.74 kg 给推力，多出的重量要靠 P 项：误差 = 9.81 × 0.2 ÷ 6 ≈ ${f2(EMASS)} m。不会一直掉，因为误差越大 P 项越大，到 33 cm 正好补上。反算不会“自动纠正”它不知道的东西。`, h: '和第 7 章挂重物的情况一样。' },
  { q: '力矩反算 τ = Jω̇ + ω × Jω 里，ω × Jω 是做什么的？', o: ['抵消重力', '补偿电机延迟', '抵消陀螺项：同时绕两根轴转时在第三根轴上“拐”出的力矩', '代表空气阻力'], a: 2,
    e: `ω × Jω 是第 4 章的陀螺项。滚转 1、偏航 2 rad/s 时它约 ${GY(2).toFixed(3)} N·m，不补会让俯仰角加速度多出 ${f2(GY(2) / JX)} rad/s²。重力过机身中心，不产生力矩；电机延迟是另一回事。` },
  { q: '第 15 章的 INDI 和本章的动态逆，最大的不同是？', o: ['INDI 不需要任何测量', 'INDI 用测到的加速度代替模型里不准的那部分，只补“还差多少”', 'INDI 只能控制高度', 'INDI 就是把增益调大'], a: 1,
    e: 'INDI 在现在的推力上补 m(a想要 − a测到)：风、质量误差的影响已经包含在测到的加速度里，所以对模型不挑剔。它恰恰需要测量（加速度计），不是“不需要测量”。' },
]);
} });
