K.add({ id: 'c4', num: 4, title: '动力学模型', sub: '力和力矩怎样变成运动，仿真器怎样一步一步算出来', render(el) {
const S = K.S;
/* numbers of this chapter: the course's demo aircraft (K.Quad: m = 2.74 kg, side-view pitch inertia 0.03 kg m^2,
   lever arm 0.25 m, motor time constant 30 ms, max thrust 1.95 x weight) */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, TAU = 0.03, IY = 0.03, ARM = 0.25;
const TC = 0.6 * TMAX;                         /* 31.45 N: the step command used in the walkthrough and the demo */
const R_CM = 12.7;                             /* 10-inch (1045) propeller radius, cm */
const f2 = v => v.toFixed(2);
const RM = () => (K.RM ? K.RM() : false);

/* figure helpers: page-enter animation hooks (.draw / .pop) and named groups for K.stage / K.link */
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}" style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}" marker-end="url(#AH-${c})"/>`; };
const trace = (s, d, extra) => s.replace(/<polyline points="([^"]*)" class="sv-l-acc"\/>/g, `<polyline points="$1" pathLength="1" class="sv-l-acc trace draw${extra ? ' ' + extra : ''}" style="--d:${d || 0.3}s"/>`);

/* exact solution of: tau T' = Tc - T, m z'' = T - m g (level body), T(0) = m g, z(0) = 2, v(0) = 0 */
function exact(t, tau, Tc) {
  const A = (Tc - W) / M, e = Math.exp(-t / tau);
  return { T: Tc - (Tc - W) * e, v: A * (t - tau * (1 - e)), z: 2 + A * (t * t / 2 - tau * t + tau * tau * (1 - e)) };
}
/* the simulator: explicit Euler with step h; motor either explicit Euler ('euler') or the exact exponential ('exp') */
function simulate(h, tau, Tc, tEnd, meth) {
  let T = W, v = 0, z = 2, t = 0; const out = [[0, T, v, z, 0]];
  const kM = meth === 'exp' ? 1 - Math.exp(-h / tau) : h / tau;
  const n = Math.round(tEnd / h);
  for (let i = 0; i < n; i++) {
    const a = (T - W) / M;                       /* Newton, with the values at the start of the step */
    z += v * h; v += a * h; T += kM * (Tc - T);  /* every state moves along its start-of-step slope */
    t += h; out.push([t, T, v, z, (T - W) / M]);
    if (!isFinite(T) || Math.abs(T) > 1e6) break;
  }
  return out;
}

/* ---------- figure: translation (forces), staged one force per card ---------- */
const th = 15, cx = 190, cy = 150, ths = K.rad(th);
const tipx = cx + 115 * Math.sin(ths), tipy = cy - 115 * Math.cos(ths);
const figTrans = S.svg(420, 300,
  S.quad(cx, cy, th, 85, {}) +
  g('f-W', ln(cx, cy + 14, cx, cy + 104, 'warn', { w: 3 }) + S.text(cx + 14, cy + 96, '重力 m·g', 'sv-s warn', 'start')) +
  g('f-T', ln(cx, cy, tipx, tipy, 'acc', { w: 3.5 }) + S.text(tipx + 8, tipy + 4, '推力 T', 'sv-n', 'start') + S.text(tipx + 8, tipy + 20, '沿机身 z 轴', 'sv-s', 'start')) +
  g('f-D', ln(cx - 20, cy + 30, cx - 100, cy + 30, 'ink', { w: 3 }) + S.text(cx - 104, cy + 50, '阻力 D', 'sv-t', 'start') + S.text(cx - 104, cy + 66, '和速度反向', 'sv-s', 'start')) +
  `<line x1="${cx + 120}" y1="${cy + 40}" x2="${cx + 175}" y2="${cy + 40}" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(cx + 147, cy + 60, '速度 v', 'sv-s') +
  g('f-F', ln(20, 40, 80, 58, 'bad', { w: 2.5 }) + S.text(20, 30, '扰动 F（风、碰撞）', 'sv-s bad', 'start')) +
  g('f-A', ln(cx, cy, cx + 70, cy - 30, 'b', { w: 4 }) + S.text(cx + 76, cy - 34, 'a = 合力 ÷ m', 'sv-nb', 'start')) +
  S.text(210, 290, '箭头只是示意，长短不按比例', 'sv-s'),
  '平动：重力、推力、阻力、扰动加起来，除以质量就是加速度 a');

/* ---------- figure: rotation (torques); parts updated in place by the slider ---------- */
const RX = [60, 320], RY = 121;
const figRot = S.svg(720, 260,
  g('r-body', S.quad(190, 160, 0, 130, {})) +
  `<line id="c4-rL" x1="${RX[0]}" y1="${RY}" x2="${RX[0]}" y2="${RY - 72}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` +
  `<line id="c4-rR" x1="${RX[1]}" y1="${RY}" x2="${RX[1]}" y2="${RY - 62}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` +
  `<text id="c4-rLt" x="${RX[0]}" y="${RY - 82}" text-anchor="middle" class="sv-n">左 14.44 N</text>` +
  `<text id="c4-rRt" x="${RX[1]}" y="${RY - 72}" text-anchor="middle" class="sv-n">右 12.44 N</text>` +
  g('r-arc', `<path id="c4-rarc" d="M130 200 A70 36 0 0 0 250 200" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/>` + S.text(190, 236, '机身向右歪', 'sv-s warn')) +
  S.text(400, 96, '力矩 τ = 推力差 × 力臂', 'sv-s', 'start') +
  `<text id="c4-rtq" x="400" y="122" class="sv-n">2.0 N × 0.25 m = 0.500 N·m</text>` +
  S.text(400, 166, '角加速度 = τ ÷ 转动惯量 J', 'sv-s', 'start') +
  `<text id="c4-ral" x="400" y="192" class="sv-n">0.500 ÷ 0.03 = 16.7 rad/s²</text>`,
  '转动：推力差 × 力臂 = 力矩，力矩 ÷ 转动惯量 = 角加速度');
function updRot(root, dF) {
  const L = W / 2 + dF / 2, R = W / 2 - dF / 2, tq = dF * ARM, al = tq / IY, q = s => root.querySelector(s);
  if (!q('#c4-rL')) return;
  q('#c4-rL').setAttribute('y2', RY - L * 5); q('#c4-rR').setAttribute('y2', RY - R * 5);
  q('#c4-rLt').setAttribute('y', RY - L * 5 - 10); q('#c4-rRt').setAttribute('y', RY - R * 5 - 10);
  q('#c4-rLt').textContent = `左 ${f2(L)} N`; q('#c4-rRt').textContent = `右 ${f2(R)} N`;
  q('#c4-rarc').style.strokeWidth = (1 + dF * 1.2).toFixed(1); q('#c4-rarc').style.opacity = dF < 0.05 ? 0.15 : 1;
  q('#c4-rtq').textContent = `${dF.toFixed(1)} N × 0.25 m = ${tq.toFixed(3)} N·m`;
  q('#c4-ral').textContent = `${tq.toFixed(3)} ÷ 0.03 = ${al.toFixed(1)} rad/s²`;
}

/* ---------- figure: the chain inside a multirotor model (staged, a signal dot travels the arrows) ---------- */
const figChain = S.svg(480, 320,
  g('c-cmd', S.box(10, 20, 140, 56, '油门指令', '4 个电机，0–1')) +
  g('c-mot', S.box(170, 20, 140, 56, '电机', '一阶延迟 τ', 'hl')) +
  g('c-prop', S.box(330, 20, 140, 56, '每个桨', '推力 T = k·ω²')) +
  ln(150, 48, 168, 48, 'soft', { cls: 'a1', d: 0.3 }) + ln(310, 48, 328, 48, 'soft', { cls: 'a2', d: 0.5 }) +
  ln(400, 76, 400, 128, 'soft', { cls: 'a3', d: 0.7 }) +
  g('c-sum', S.box(330, 130, 140, 56, '合力 + 合力矩', '第 3 章的混控')) +
  ln(330, 158, 312, 158, 'acc', { cls: 'a4', d: 0.9 }) +
  g('c-ne', S.box(170, 130, 140, 56, '牛顿–欧拉方程', '求出加速度', 'hl')) +
  g('c-int', ln(170, 158, 152, 158, 'acc', { cls: 'a6', d: 1.1 }) + S.text(161, 122, '积分 h', 'sv-s acc')) +
  g('c-new', S.box(10, 130, 140, 56, '新的状态', '位置 · 速度 · 姿态')) +
  g('c-ext', S.box(100, 250, 370, 56, '外力：重力、阻力、地面效应、扰动', '阻力看速度，地面效应看高度', 'b')) +
  ln(400, 250, 400, 190, 'b', { cls: 'a5', d: 1.3 }) +
  `<polyline points="80,186 80,278 98,278" class="sv-l-soft a7" stroke-dasharray="5 4" style="fill:none" marker-end="url(#AH-soft)"/>` + S.text(74, 236, '速度、高度', 'sv-s', 'end'),
  '一个多旋翼模型里的环节：指令 → 电机 → 桨 → 合力 → 方程 → 积分 → 新状态，外力再依赖新状态');

/* ---------- figure: motor first-order lag (tau adjustable) ---------- */
function figLag(tau) {
  const pts = []; for (let t = 0; t <= 0.15001; t += 0.002) pts.push([t, exact(t, tau, TC).T]);
  const pl = 44, pr = 412, pb = 224, pt = 26, lx = t => pl + t / 0.15 * (pr - pl), ly = v => pb - (v - 26) / (32.5 - 26) * (pb - pt);
  const T63 = W + 0.632 * (TC - W), T95 = W + 0.95 * (TC - W);
  return S.svg(420, 250,
    trace(S.plot(0, 0, 420, 250, { title: '推力（N，横轴：秒）', x: [0, 0.15], y: [26, 32.5], xt: [0, 0.03, 0.06, 0.09, 0.12], yt: [27, 29, 31],
      series: [{ pts: [[0, 26], [0, 26]], c: 'warn', dash: 1, label: '指令' }, { pts, c: 'acc', label: '实际' }] }), 0.3, 'l-T') +
    g('l-cmd', `<polyline points="${lx(0)},${ly(W)} ${lx(0)},${ly(TC)} ${lx(0.15)},${ly(TC)}" class="sv-l-warn" stroke-dasharray="6 4" style="fill:none"/>`) +
    (tau <= 0.15 ? g('l-tau', pop(`<line x1="${lx(tau)}" y1="${ly(T63)}" x2="${lx(tau)}" y2="${pb}" class="sv-l-b" stroke-dasharray="3 3" style="stroke-width:1.5"/><circle cx="${lx(tau)}" cy="${ly(T63)}" r="5" class="sv-fill-b"/>` +
      S.text(lx(tau) + 8, ly(T63) + 18, `τ = ${Math.round(tau * 1000)} ms：走完 63%`, 'sv-s b', 'start'), 0.7)) : '') +
    (3 * tau <= 0.15 ? pop(`<line x1="${lx(3 * tau)}" y1="${ly(T95)}" x2="${lx(3 * tau)}" y2="${pb}" class="sv-l-soft" stroke-dasharray="3 3" style="stroke-width:1"/>` +
      S.text(lx(3 * tau) + 6, ly(T95) + 34, '3τ：95%', 'sv-s', 'start'), 1.1) : ''),
    '一阶延迟：指令一步跳上去，推力按指数曲线追上去');
}

/* ---------- figure: rotor drag (arrow grows with airspeed) ---------- */
function figDrag(v) {
  const L = 14 + v * 11;
  return S.svg(320, 250,
    `<ellipse cx="170" cy="100" rx="100" ry="11" class="sv-fill-ink" opacity=".3"/>` +
    `<line x1="170" y1="100" x2="170" y2="160" class="sv-l-ink" style="stroke-width:4"/>` +
    `<rect x="150" y="160" width="40" height="22" rx="4" class="sv-fill-ink"/>` +
    `<line x1="205" y1="176" x2="${205 + 10 + v * 8}" y2="176" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(205, 200, `机身速度 v = ${v} m/s`, 'sv-s', 'start') +
    (v > 0 ? `<line x1="165" y1="78" x2="${(165 - L).toFixed(1)}" y2="78" class="sv-l-b" style="stroke-width:3" marker-end="url(#AH-b)"/>` + S.text(Math.max(60, 165 - L / 2), 66, '转子阻力 D', 'sv-nb') : S.text(170, 66, '不动：没有转子阻力', 'sv-s')) +
    S.text(160, 236, 'D ≈ −c · 转速 · 速度', 'sv-t'),
    '桨盘在空气里横着走，转动的桨叶产生一个向后的力，飞得越快越大');
}

/* ---------- figure: ground effect (Cheeseman & Bennett 1955, isolated rotor): rotor over a floor + the curve ---------- */
const cb = zr => 1 / (1 - Math.pow(1 / (4 * Math.max(zr, 0.6)), 2));
const gePts = []; for (let zr = 0.6; zr <= 5.0001; zr += 0.05) gePts.push([zr, cb(zr)]);
const gx = v => 194 + (v - 0.5) / 4.5 * 218, gy = v => 224 - (v - 1) / 0.25 * 198;
function figGround(hcm) {
  const zr = hcm / R_CM, r = cb(zr), FY = 226, ry = FY - hcm * 2.5, hw = R_CM * 2.5;
  let wash = '';
  [-0.8, -0.3, 0.3, 0.8].forEach(f => {
    const x0 = 70 + f * hw, x1 = 70 + f * hw * 1.8;
    wash += `<path d="M${x0.toFixed(1)} ${ry + 8} Q ${x0.toFixed(1)} ${FY - 6} ${x1.toFixed(1)} ${FY - 4}" class="sv-l-b" stroke-dasharray="4 5" style="fill:none;stroke-width:1.4;opacity:.7">` +
      (RM() ? '' : `<animate attributeName="stroke-dashoffset" from="18" to="0" dur="0.9s" repeatCount="indefinite"/>`) + '</path>';
  });
  return S.svg(420, 250,
    `<line x1="6" y1="${FY}" x2="140" y2="${FY}" class="sv-l-ink" style="stroke-width:3"/>` + S.text(70, FY + 18, '地面', 'sv-s') + wash +
    `<ellipse cx="70" cy="${ry}" rx="${hw}" ry="6" class="sv-fill-acc" opacity=".55"/><rect x="62" y="${ry - 16}" width="16" height="16" rx="3" class="sv-fill-ink"/>` +
    g('g-z', `<line x1="128" y1="${ry}" x2="128" y2="${FY}" class="sv-l-warn" style="stroke-width:2"/>` + S.text(132, (ry + FY) / 2 + 4, 'z', 'sv-nw', 'start')) +
    g('g-R', `<line x1="70" y1="${ry - 22}" x2="${70 + hw}" y2="${ry - 22}" class="sv-l-acc" style="stroke-width:2"/>` + S.text(70 + hw / 2, ry - 28, 'R', 'sv-n')) +
    trace(S.plot(150, 0, 270, 250, { title: 'T / T∞（横轴 z ÷ R）', x: [0.5, 5], y: [1, 1.25], xt: [1, 2, 3, 4, 5], yt: [1, 1.1, 1.2],
      series: [{ pts: gePts, c: 'acc' }] }), 0.3) +
    `<line x1="${gx(zr)}" y1="26" x2="${gx(zr)}" y2="224" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1.2"/>` +
    `<circle cx="${gx(zr)}" cy="${gy(r)}" r="6" class="sv-fill-warn"/>` +
    S.text(gx(zr) + (zr > 3.4 ? -10 : 10), gy(r) - 10, '+' + ((r - 1) * 100).toFixed(1) + '%' + (zr < 0.6 ? '（公式下限）' : ''), 'sv-n', zr > 3.4 ? 'end' : 'start'),
    '地面效应：越贴近地面，同样转速推得越多；几个桨半径以外基本消失');
}

/* ---------- figure: explicit Euler, built segment by segment (each segment = the slope at its start) ---------- */
function figEuler(hms) {
  const h = hms / 1000, s = simulate(h, TAU, TC, 0.2, 'euler'), pl = 44, pr = 712, pt = 26, pb = 214, y0 = 18, y1 = 44;
  const X = t => pl + t / 0.2 * (pr - pl), Y = v => pb - (v - y0) / (y1 - y0) * (pb - pt);
  const exPts = []; for (let t = 0; t <= 0.2001; t += 0.002) exPts.push([t, exact(t, TAU, TC).T]);
  const r = h / TAU, div = r > 2, osc = r > 1;
  let seg = '';
  for (let i = 0; i + 1 < s.length && s[i][0] < 0.2; i++) {
    const d = (0.3 + 0.28 * i).toFixed(2);
    seg += `<line x1="${X(s[i][0]).toFixed(1)}" y1="${Y(s[i][1]).toFixed(1)}" x2="${X(s[i + 1][0]).toFixed(1)}" y2="${Y(s[i + 1][1]).toFixed(1)}" pathLength="1" class="sv-l-acc trace draw e-tan" style="--d:${d}s;stroke-width:2.5"/>` +
      `<circle cx="${X(s[i][0]).toFixed(1)}" cy="${Y(s[i][1]).toFixed(1)}" r="4" class="sv-fill-acc pop" style="--d:${d}s"/>`;
  }
  const hx0 = X(0.02), hx1 = X(0.02 + h);
  return S.svg(720, 240,
    `<defs><clipPath id="c4-eclip${hms}"><rect x="${pl}" y="${pt}" width="${pr - pl}" height="${pb - pt}"/></clipPath></defs>` +
    S.plot(0, 0, 720, 240, { title: `推力（N，横轴：秒），步长 h = ${hms} ms（τ 的 ${r.toFixed(2)} 倍）`, x: [0, 0.2], y: [y0, y1], xt: [0, 0.05, 0.1, 0.15], yt: [20, 27, 31, 40],
      series: [{ pts: exPts, c: 'warn', dash: 1, label: '精确解' }, { pts: [[0, 0], [0, 0]], c: 'acc', label: '欧拉' }] }) +
    `<g clip-path="url(#c4-eclip${hms})">${seg}</g>` +
    g('e-h', `<line x1="${hx0}" y1="44" x2="${hx1}" y2="44" class="sv-l-warn" style="stroke-width:2.5"/><line x1="${hx0}" y1="38" x2="${hx0}" y2="50" class="sv-l-warn"/><line x1="${hx1}" y1="38" x2="${hx1}" y2="50" class="sv-l-warn"/>` +
      S.text(hx1 + 6, 49, '一步 h', 'sv-s warn', 'start')) +
    (osc ? pop(`<rect x="${pr - 150}" y="${pb - 44}" width="140" height="32" rx="6" class="sv-fill-bad" opacity=".9"/>` + `<text x="${pr - 80}" y="${pb - 23}" text-anchor="middle" class="sv-t" style="fill:#fff">${div ? '数值发散' : '来回跳（假象）'}</text>`, 1.2) : ''),
    '显式欧拉：每步沿起点的斜率走 h；步长越大越偏离精确解');
}

/* ---------- figure: relation to the other chapters ---------- */
const REL = [['第 2 章 坐标系', '旋转矩阵 R', '机身 → 世界', ''], ['第 3 章 为什么能飞', '四个转速 →', '推力 + 三个力矩', ''], ['第 4 章 动力学模型', '力 → 加速度', '→ 积分出运动', 'hl'],
  ['第 5 章 状态估计', '模型预测', '+ 传感器纠正', ''], ['第二部分 控制', '照着模型设计', '在仿真里先试', 'px']];
const figRel = S.svg(820, 150, REL.map((r, i) => {
  const x = 6 + i * 164;
  return pop(`<rect x="${x}" y="20" width="144" height="100" rx="8" class="sv-box ${r[3]}"/>` + S.text(x + 72, 50, r[0], 'sv-t') + S.text(x + 72, 78, r[1], 'sv-s') + S.text(x + 72, 98, r[2], 'sv-s'), 0.2 + 0.2 * i) +
    (i < 4 ? ln(x + 145, 70, x + 162, 70, i === 1 || i === 2 ? 'acc' : 'soft', { d: 0.3 + 0.2 * i }) : '');
}).join(''), '第 2、3 章 → 第 4 章 → 第 5 章、第二部分');

/* ---------- walkthrough: one explicit-Euler step at a time, h = 10 ms ---------- */
const H = 0.01, rows = simulate(H, TAU, TC, 0.03, 'euler');   /* [t, T, v, z, a] after each step */
const ex10 = exact(H, TAU, TC).T;
function ledger(k, note) {
  const cols = [70, 170, 300, 440, 580, 710], head = ['步', '时间', '推力 T', '加速度 a', '速度 v', '高度 z'];
  let b = head.map((t, i) => S.text(cols[i], 26, t, 'sv-t')).join('') + S.text(cols[1], 44, 'ms', 'sv-s') + S.text(cols[2], 44, 'N', 'sv-s') +
    S.text(cols[3], 44, 'm/s²', 'sv-s') + S.text(cols[4], 44, 'm/s', 'sv-s') + S.text(cols[5], 44, 'm', 'sv-s');
  for (let i = 0; i <= Math.min(k, 3); i++) {
    const r = rows[i], y = 74 + i * 28, on = i === k;
    if (on) b += `<rect x="20" y="${y - 19}" width="770" height="26" rx="5" class="sv-fill-tint"/>`;
    const cls = on ? 'sv-n' : 'sv-s';
    b += S.text(cols[0], y, String(i), cls) + S.text(cols[1], y, (r[0] * 1000).toFixed(0), cls) + S.text(cols[2], y, f2(r[1]), cls) +
      S.text(cols[3], y, (r[4]).toFixed(3), cls) + S.text(cols[4], y, r[2].toFixed(4), cls) + S.text(cols[5], y, r[3].toFixed(5), cls);
  }
  return S.svg(820, 200, b + S.text(410, 190, note, 'sv-s acc'), '逐步计算表');
}
const figRotStep = S.svg(820, 200,
  S.quad(190, 130, 0, 100, { fl: 66, fr: 56 }) + S.text(80, 60, '左 14.44 N', 'sv-n', 'end') + S.text(300, 70, '右 12.44 N', 'sv-n', 'start') +
  S.text(430, 40, '力矩 = (14.44 − 12.44) × 0.25 = 0.5 N·m', 'sv-t', 'start') +
  S.text(430, 70, '角加速度 = 0.5 ÷ 0.03 = 16.7 rad/s²', 'sv-n', 'start') +
  S.text(430, 100, '一步（10 ms）后的角速度：', 'sv-s', 'start') +
  S.text(430, 122, '0 + 16.7 × 0.01 = 0.167 rad/s', 'sv-n', 'start') +
  S.text(430, 152, '角度这一步还不变（用的是步首的角速度 0）', 'sv-s', 'start') +
  S.text(430, 178, '和推力、速度、高度同一个套路', 'sv-s', 'start'), '转动也一样逐步积分');
const errs = [[0.002, '2 ms'], [0.01, '10 ms'], [0.05, '50 ms']].map(([h, l]) => {
  const s = simulate(h, TAU, TC, 1, 'euler'), z = s[s.length - 1][3]; return [l, z, (exact(1, TAU, TC).z - z) * 1000];
});
const zEx1 = exact(1, TAU, TC).z;
const figErr = S.svg(820, 200,
  S.text(20, 26, `1 秒后的高度：精确解 ${zEx1.toFixed(3)} m`, 'sv-t', 'start') +
  errs.map((e, i) => { const y = 60 + i * 46, w = e[2] / 45 * 520;
    return S.text(110, y + 15, '步长 ' + e[0], 'sv-t', 'end') + `<rect x="130" y="${y}" width="${w.toFixed(1)}" height="22" rx="4" class="sv-fill-${i === 2 ? 'bad' : 'acc'}" opacity=".75"/>` +
      S.text(140 + w, y + 16, `${e[1].toFixed(3)} m，差 ${e[2].toFixed(1)} mm`, i === 2 ? 'sv-s bad' : 'sv-n', 'start'); }).join(''),
  '步长越大，误差越大');

/* ---------- formulas (K.tex; \qc{name}{colour}{…} terms are hover-linked to figure parts with K.link) ---------- */
const TX_TRANS = 'm\\,\\qc{res}{b}{\\mathbf a} = \\qc{weight}{warn}{m\\mathbf g} + \\qc{thrust}{acc}{\\mathbf R\\,T\\,\\mathbf e_z} + \\qc{drag}{ink}{\\mathbf D} + \\qc{dist}{bad}{\\mathbf F}';
const TX_ROT = '\\qc{inertia}{ink}{J}\\,\\dot{\\boldsymbol\\omega} + \\boldsymbol\\omega \\times J\\boldsymbol\\omega = \\qc{torque}{warn}{\\boldsymbol\\tau}';
const TX_LAG = '\\qc{tau}{b}{\\tau}\\,\\dot T = \\qc{cmd}{warn}{T_{\\text{指令}}} - \\qc{thr}{acc}{T}';
const TX_DRAG = '\\mathbf D = -c\\,\\omega\\,\\mathbf v_\\perp';
const TX_GE = '\\frac{T}{T_\\infty} = \\frac{1}{1 - \\left(\\qc{R}{acc}{R} / 4\\qc{z}{warn}{z}\\right)^2}';
const TX_EUL = 'x_{k+1} = x_k + \\qc{h}{warn}{h}\\cdot \\qc{slope}{acc}{f(x_k)}';
const tex = s => K.tex ? K.tex(s, { display: true }) : s;

el.innerHTML = `
<div id="hook"></div>
<div id="pred0"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>飞机下一瞬间会怎么动？“牛顿–欧拉方程”说的是什么？</li>
<li>真实的电机、空气、地面让理想模型差在哪里？</li>
<li>仿真器怎样一步步“算”出运动？步长为什么不能太大？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c1">第 1 章</a> 电机与桨 · <a href="#c2">第 2 章</a> 机体坐标系 · <a href="#c3">第 3 章</a> 推力和力矩</p>

<h2>力决定加速度</h2>
<p class="lead1">所有力加起来，除以质量，就是加速度。</p>
<div id="stTrans"></div>
<div class="formula" id="fxTrans">${tex(TX_TRANS)}</div>
<p class="legend">读法：<b>质量 × 加速度 = 所有力加起来</b>（牛顿第二定律，管“位置怎么变”，叫<span class="term">平动</span>）。粗体字母是<span class="term">矢量</span>：既有大小又有方向的量，就是图里的箭头。m：质量 2.74 kg；<b>a</b>：加速度；<b>g</b>：重力加速度，竖直向下 9.81 m/s²；T：四个桨推力的总和（一个数，单位 N）；<b>e</b><sub>z</sub>：沿机身 z 轴、长度为 1 的箭头；<b>R</b>：旋转矩阵（第 2 章讲过：把机身上的方向换算成世界里的方向）。所以 <b>R</b>·T·<b>e</b><sub>z</sub> 就是“沿机身 z 轴、大小为 T 的推力箭头”。<b>D</b>：阻力；<b>F</b>：扰动。鼠标停在公式的某一项上，图里对应的箭头会亮。</p>
${K.more('坐标系', `<p>这里世界坐标的 z 轴朝上（第 2 章的 ENU / FLU），所以重力是 −9.81 m/s² 的 z 分量。PX4 内部用 NED（z 朝下），写法不同，物理一样。</p>`)}

<h2>力矩决定角加速度</h2>
<p class="lead1">力矩 ÷ 转动惯量 = 角加速度。拖一下推力差。</p>
<p>第 3 章讲过：<span class="term">力矩</span> = 力 × 力臂，是让东西转起来的“劲”；<span class="term">转动惯量</span> J 说的是“转起来有多费劲”，相当于转动里的质量。两边推力不一样，就有力矩，机身就开始转。</p>
<div id="rotbox"></div>
<p class="try" data-chip="试一试">把推力差拖到 0：力矩为 0，机身不再歪。拖到 4 N：力矩和角加速度都变成默认（2 N）的两倍。</p>
<div class="formula" id="fxRot">${tex(TX_ROT)}</div>
<p class="legend">读法：先看左边第一项和右边，<b>J × 角加速度 = 力矩</b>，和上一页的“m × a = 力”一模一样，只是换成了转动（这条叫<span class="term">欧拉方程</span>）。ω：角速度，每秒转多少弧度（rad/s）；ω 头上加一点（ω̇）：ω 每秒变多少，也就是角加速度（rad/s²），本课程里字母头上的点都读作“每秒变多少”；τ：力矩（N·m）。左边第二项 ω × Jω 叫<span class="term">陀螺项</span>，平常飞行时只有力矩的几个百分点，入门时先不管（展开里有数字）。上一页和这一页的两条方程合起来叫<span class="term">牛顿–欧拉方程</span>：把整架飞机看成一块不会变形的<span class="term">刚体</span>，力决定它怎么移动，力矩决定它怎么转。</p>
${K.more('陀螺项有多大；图里的数', `<p>J 其实是三个方向各一个数（绕前后、左右、上下三根轴各有一个转动惯量）。ω × (J·ω) 叫<span class="term">陀螺项</span>：机身同时绕两个轴转时，三个方向的惯量不一样，会互相“拐”一下。举个数：取 PX4 的 Gazebo x500 仿真模型里机身的惯量 J = diag(0.0217, 0.0217, 0.040) kg·m²，同时以 1 rad/s 滚转、2 rad/s 偏航，ω × (J·ω) 只在俯仰方向有 0.037 N·m，约是 0.5 N·m 的 7%。一般飞行时角速度更小，所以入门推导常先略掉它；大角速度机动时要算上。</p>
<p>图里是本课程示例飞机的侧视模型：每侧代表两个桨，力臂 0.25 m，转动惯量取 0.03 kg·m²。默认的 14.44 N / 12.44 N 是第 3 章的例子。</p>`)}

<h2>模型是一条链</h2>
<p class="lead1">指令要先过电机、桨、外力几关，才变成运动。</p>
<p>前两页的方程只管“力 → 加速度”。真实飞机里，力本身也不是想要多少就有多少。这一页先看全貌，后面三页（电机延迟、空气和地面、仿真器一步一步算）逐个讲。图里 ω 是桨的转速，k 是推力系数（第 1 章：推力和转速的平方成正比）。<span class="term">积分</span>在这里的意思很朴素：知道一个量“每秒变多少”（比如加速度 = 速度每秒变多少），就一小段一小段地把变化加上去，得到新的速度和位置；h 是每一小段的时长（<a href="#c4-6">“仿真器一步一步算”</a>一页细讲）。</p>
<div id="stChain"></div>
<div id="tlChain"></div>

<h2>电机要几十毫秒才跟上</h2>
<p class="lead1">指令一步跳上去，推力要追一会儿：差得多追得快，快追上时越追越慢。</p>
<p>电机带着桨有惯性，转速不能瞬间改变。这一页看“追”的过程有多慢。<span class="term">阶跃</span>：指令在某一刻突然从一个值跳到另一个值，像台阶一样。</p>
<div id="prLag"></div>
<div id="lagbox"></div>
<div class="formula" id="fxLag">${tex(TX_LAG)}</div>
<p class="legend">读法：<b>推力每秒变多少 = (指令 − 现在的推力) ÷ τ</b>。差得多就追得快，快追上时就追得慢，所以永远是一条越来越平的曲线，这种环节叫<span class="term">一阶延迟</span>。T：实际推力（N）；Ṫ（头上一点）：T 每秒变多少；T<sub>指令</sub>：控制器要的推力；τ（读作“套”）：<span class="term">时间常数</span>，单位秒。规律：过 1 个 τ 走完差值的 63%，过 3 个 τ 走完 95%。示例飞机取 τ = 30 ms。</p>
${K.more('严格地说；对控制的后果', `<p>严格说一阶延迟的是电机转速，推力随转速变；这里直接写成推力，方便看。63% 和 95% 来自这条方程的解：走完的比例 = 1 − e<sup>−t/τ</sup>，t = τ 时是 1 − e<sup>−1</sup> ≈ 0.63，t = 3τ 时 ≈ 0.95（e ≈ 2.718）。</p>
<p>后果：控制器下令之后，力要过几十毫秒才到位。内环越快（第 6 章的角速度环每秒几百次），这个延迟越显眼，PX4 和控制器设计都要考虑它。</p>`)}

<h2>空气和地面也会推一把</h2>
<p class="lead1">飞得越快，桨“拖”得越多；越贴地，同样转速推得越多。</p>
<p>前面的力只算了重力和推力。真实空气还会多给两个力。<span class="term">桨盘</span>：桨转起来扫过的那个圆盘。<b>转子阻力</b>（左图）：桨盘横着在空气里走时，产生一个向后的力，转速越高、飞得越快越大。<b>地面效应</b>（右图）：桨往下吹的气流被地面挡住，像垫了一层气垫，同样转速推力变大。右图纵轴 T / T<sub>∞</sub> = 离地 z 处的推力 ÷ 远离地面时的推力（∞ 读作“无穷远”）；横轴 z ÷ R = 离地高度是桨半径 R 的几倍。</p>
<div id="prGround"></div>
<div class="figrow" id="airrow"><div id="dragbox"></div><div id="gebox"></div></div>
${K.more('公式：转子阻力', `<div class="formula">${tex(TX_DRAG)}</div><p>D：每个桨的转子阻力；c：阻力系数；ω：桨的转速；v<sub>⊥</sub>：桨相对空气、在桨盘平面内的速度分量；负号：和速度反向。原因：桨盘横着穿过空气时，前进那一侧的桨叶迎风更强。机身本身也有阻力（和速度平方成正比）。低速时这些力都不大，几米每秒以后就看得见：同样倾角飞不了那么快，刹车时又帮你减速。图里的箭头只表示“和速度成正比”，不按真实大小。</p>`)}
${K.more('公式：地面效应', `<div class="formula" id="fxGE">${tex(TX_GE)}</div><p>T：离地 z 处的推力；T<sub>∞</sub>：远离地面时同样转速的推力；R：桨半径（10 英寸桨 12.7 cm）；z：桨盘离地高度。公式来自直升机研究（Cheeseman &amp; Bennett 1955，单个旋翼），z 小于约 0.6 R 时不再适用（图里在 0.6 R 以下保持不变）；整架四旋翼的实测值和单桨不完全一样（Sanchez-Cuevas 等 2017）。原因：吹下去的气流被地面挡住。后果：起飞、降落、贴地悬停时飞机像被“托”了一下，高度控制容易轻微抖动；贴近天花板时会被“吸”上去（天花板效应）。</p>`)}

<h2>仿真器一步一步算</h2>
<p class="lead1">把时间切成小步 h，每步沿“现在的斜率”走一小段。</p>
<p>前面的方程只告诉我们“每秒变多少”。计算机没法连续地算，只能把时间切成一小段一小段，每段假设变化率不变，往前推一步。这就是上一页链条里的“积分”，也是所有仿真器的做法。</p>
<div class="formula" id="fxEul">${tex(TX_EUL)}</div>
<p class="legend">读法：<b>下一步的值 = 这一步的值 + 步长 × 这一步的变化率</b>。x：任何一个随时间变的量（推力、速度、高度、角度……，统称<span class="term">状态</span>）；下标 k：第 k 步；h：<span class="term">步长</span>，每一步的时长；f(x<sub>k</sub>)：x 现在每秒变多少，也就是曲线在这一点的<span class="term">斜率</span>（越陡变得越快）。这种只用这一步开头的斜率的做法叫<span class="term">显式欧拉法</span>。图里橙色虚线是<span class="term">精确解</span>：用数学公式直接解出来的准确答案，用来检查仿真算得对不对。</p>
<p>为什么步长不能太大：拿电机这一环来说，每走一步，“离指令还差多少”就乘上 (1 − h/τ)。h 比 τ 小，这个数在 0 和 1 之间，差值一步步变小，正常。h 比 τ 大（比如 45 ms，τ = 30 ms），这个数变成负的（−0.5），差值正负来回翻，曲线来回跳。h 比 2τ = 60 ms 还大，这个数比 −1 还小，差值越乘越大，结果冲向无穷大，叫<span class="term">数值发散</span>。这是算法出的错，不是物理。</p>
<div id="eulbox"></div>
${K.more('展开：步长怎么选、别的积分方法', `<p>经验：步长要比模型里最快的时间常数小很多（例如十分之一以下）。</p>
<p>常见的改进：<b>半隐式欧拉</b>（先更新速度，再用新速度更新位置；本课程的演示飞机就是这样算的），<b>龙格–库塔法</b>（RK4，一步里多算几次斜率取平均，更准），<b>隐式方法</b>（用这一步结尾的值，最稳，但每步要解方程）。对一阶延迟这种简单环节，还可以直接用它的精确解：每步走完差值的 1 − e<sup>−h/τ</sup>，无论步长多大都不会发散。</p>`)}

<h2>用数字走一遍</h2>
<div id="walk4"></div>

<h2>动手：步长太大会怎样</h2>
<div id="prDemo"></div>
<div id="d4"></div>

<h2>和前后章的关系</h2>
<p class="lead1">上游给出力和力矩，下游用模型做预测、设计控制器。</p>
${K.fig(figRel, '本章（蓝绿）承上启下。')}
<div id="tlRel"></div>

<h2>参数从哪里来</h2>
<p class="lead1">模型里的每个数都要测出来。</p>
<p>常用的办法是<span class="term">拟合</span>：先测一批数据（比如不同转速下的推力），再找一组参数，让公式算出的曲线和测到的点贴得最近。</p>
<div id="tlSrc"></div>
${K.more('展开：每个参数怎么测（表）', `<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>怎么得到</th><th>示例飞机的数</th></tr>
<tr><td>质量 m</td><td>带电池、带负载直接称重</td><td>2.74 kg</td></tr>
<tr><td>转动惯量 J</td><td>CAD 模型里按零件质量算；或把飞机吊起来做双线摆、三线摆，量摆动周期反推</td><td>侧视模型取 0.03 kg·m²</td></tr>
<tr><td>推力系数 k、反扭矩系数、最大推力</td><td><b>推力台</b>：电机加桨固定在测力计上，扫一遍油门，记录推力、扭矩、转速，拟合 T = k·ω²</td><td>最大推力 = 1.95 × 重量 = 52.4 N</td></tr>
<tr><td>电机时间常数 τ</td><td>推力台上给阶跃指令，看转速多久走完 63%；或看飞行日志里电调回传的转速</td><td>30 ms</td></tr>
<tr><td>阻力系数、地面效应</td><td>风洞、推力台贴近平板，或从飞行数据拟合</td><td>示例模型里不计</td></tr>
<tr><td>整机</td><td><span class="term">系统辨识</span>：飞一段专门的激励动作，记录输入和响应，反过来拟合上面的参数</td><td>—</td></tr>
</table></div>`)}
${K.more('展开：PX4 和真机上能看到的', `<p>PX4（第 6 章）本身<b>不跑</b>完整的动力学模型，只用其中几个数：<span class="mono">MPC_THR_HOVER</span>（悬停油门的初始猜测，飞行中由悬停推力估计器修正）、<span class="mono">CA_ROTOR*_PX / PY / KM</span>（每个桨的位置和反扭矩系数，用于第 3 章的混控）、<span class="mono">THR_MDL_FAC</span>（油门和推力之间的非线性）。真机上：起降时离地十几厘米内会被地面效应“托”一下；电机延迟表现为角速度跟踪总慢一拍；快速平飞时要比理想模型多歪一点才能保持速度。</p>`)}
${K.ours('', K.more('展开：一个公开的参考（PX4 Gazebo x500 仿真模型）', `<p>PX4 的 Gazebo x500 仿真模型用的正是这一章的结构：推力 T = k·ω²、反扭矩和推力成正比、电机一阶延迟（加速 12.5 ms、减速 25 ms）、转子阻力 −c·ω·v<sub>⊥</sub>（c = 8.06×10⁻⁵），机身惯量 diag(0.0217, 0.0217, 0.040) kg·m²。MuJoCo、Gazebo 这类物理引擎每步的步长通常是 1–4 ms。</p>`))}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q4"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. —— 四旋翼牛顿–欧拉模型的标准入门。</li>
<li>F. Furrer, M. Burri, M. Achtelik, R. Siegwart, 2016. RotorS — A Modular Gazebo MAV Simulator Framework. In <i>Robot Operating System (ROS): The Complete Reference (Vol. 1)</i>, Springer. —— 电机一阶延迟 + 转子阻力的仿真模型（PX4 Gazebo 电机模型的来源）。</li>
<li>M. Faessler, A. Franchi, D. Scaramuzza, 2018. Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag for Accurate Tracking of High-Speed Trajectories. <i>IEEE Robotics and Automation Letters</i> 3(2):620–626. —— 转子阻力怎么建模、高速时有多重要。</li>
<li>P. J. Sanchez-Cuevas, G. Heredia, A. Ollero, 2017. Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control. <i>International Journal of Aerospace Engineering</i>, 1823056. —— 四旋翼地面效应的实测和公式（单桨公式出自 Cheeseman &amp; Bennett 1955, ARC R&amp;M 3021）。</li>
<li>MuJoCo 官方文档：Computation → Numerical integration，<a href="https://mujoco.readthedocs.io/en/stable/computation/index.html" target="_blank" rel="noopener">mujoco.readthedocs.io</a>。—— 仿真器里的积分器和步长。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）与 SO-101 机械臂 CAD（© TheRobotStudio，Apache-2.0，经简化并转为 GLB）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: cover (3D X500 + arm) and the predictor ---------- */
if (K.hook) K.hook(el.querySelector('#hook'), {
  title: '第 4 章 · 动力学模型',
  lead: '给我现在和指令，我算出将来。',
  stats: [{ v: 2.74, unit: 'kg', label: '质量（示例飞机）' }, { v: 30, unit: 'ms', label: '电机时间常数' }, { v: 52.4, unit: 'N', label: '最大推力' }],
  visual: 'x500arm' });
{
  const hk = K.demo(el.querySelector('#pred0'), '试一试', '预言机：给一个指令，看模型算出的 1.5 秒', '<b>试一试</b>：倾角调到 0°、推力调到 51.5%（第 3 章算过：悬停约需最大推力的 51%），橙色虚线几乎缩成一点，飞机原地悬停。再把倾角拉大：飞机向右跑得更远，但推力不加就会往下掉。每改一次，橙色虚影随之重算；点“放飞”看飞机沿着它飞。'), HOR = 1.5;
  const cvh = K.canvas(hk, 0.36, 230), ctl = K.box(hk, 'controls'), ro = K.box(hk, 'readout');
  let pred = null, play = -1;
  const recompute = () => { pred = null; play = -1; };
  const sTi = K.slider(ctl, { id: 'c4-hk-t', label: '指令：倾角（正值向右倒）', min: 0, max: 25, step: 1, value: 15, fmt: v => v + '°', on: recompute });
  const sTh = K.slider(ctl, { id: 'c4-hk-T', label: '指令：总推力（占最大值）', min: 45, max: 58, step: 0.5, value: 53, fmt: v => v.toFixed(1) + '%', on: recompute });
  const br = K.box(ctl, 'btnrow');
  const bGo = K.btn(br, '放飞 ▶', () => { play = 0; }, 'primary');
  function predict() {
    const q = new K.Quad({ x: 0, z: 1.5 }), out = [[0, q.x, q.z, q.th, q.T]];
    for (let n = 1; n <= HOR / 0.002; n++) { q.step(0.002, sTh.v / 100 * q.Tmax, K.att(q, K.rad(sTi.v))); if (n % 5 === 0) out.push([n * 0.002, q.x, q.z, q.th, q.T]); }
    return out;
  }
  K.loop(dt => {
    if (!hk.offsetParent) return;
    if (!pred) pred = predict();
    if (play >= 0) play = Math.min(HOR, play + dt);
    const c = K.col(), o = cvh.fit(), ctx = o.ctx, v = K.view(o.w, o.h, -0.5, 4.5, -0.05, 3.2, 8);
    K.grid(ctx, v, c, 1);
    ctx.save(); ctx.strokeStyle = c.warn; ctx.lineWidth = 2; ctx.setLineDash([6, 5]); ctx.beginPath();
    pred.forEach((p, i) => i ? ctx.lineTo(v.X(p[1]), v.Y(p[2])) : ctx.moveTo(v.X(p[1]), v.Y(p[2]))); ctx.stroke(); ctx.restore();
    [0.75, 1.5].forEach(t => {
      const p = pred[Math.round(t / 0.01)];
      K.drawQuad(ctx, v.X(p[1]), v.Y(p[2]), p[3], v.s * 2, { alpha: 0.3, color: c.warn });
      K.text(ctx, t + ' s 后', v.X(p[1]) + v.s * 0.3, v.Y(p[2]) - v.s * 0.75, c.warn, '600 12px "Noto Sans SC", sans-serif', 'center');
    });
    const cur = play >= 0 ? pred[Math.min(pred.length - 1, Math.round(play / 0.01))] : pred[0];
    K.drawQuad(ctx, v.X(cur[1]), v.Y(cur[2]), cur[3], v.s * 2, { thrust: [cur[4] / TMAX, cur[4] / TMAX] });
    K.text(ctx, '橙色虚线和虚影：模型算出的将来', 10, 18, c.soft);
    const end = pred[pred.length - 1];
    bGo.textContent = play >= HOR ? '再放一次 ▶' : '放飞 ▶';
    ro.innerHTML = `<span>输入：倾角 <b>${sTi.v}°</b>，推力 <b>${sTh.v.toFixed(1)}%</b></span><span>预言 1.5 秒后：前进 <b>${end[1].toFixed(2)} m</b>，高度 <b>${end[2].toFixed(2)} m</b>（起点 1.5 m）</span>` +
      (play >= 0 ? `<span>已飞 <b>${play.toFixed(2)} s</b></span>` : '');
  });
  K.box(hk, 'assume', '<b>简化：</b>第 3 章的示例飞机侧视模型（2.74 kg，二维）；倾角由一个理想化的姿态控制器自动去追指令值（控制器怎么做，第二部分讲）；不计阻力和地面效应。“放飞”回放的就是模型算出的那条轨迹。');
}

/* ---------- page 1: forces, one per card; formula terms linked to the arrows ---------- */
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
stage('#stTrans', { title: '一个力一个力加上去', svg: figTrans, steps: [
  { t: '<b>重力</b>：m·g，永远竖直向下。', on: '.f-W', draw: '.f-W line' },
  { t: '<b>推力</b>：四个桨的总和，只能沿机身 z 轴（第 3 章）。', on: '.f-T', draw: '.f-T line' },
  { t: '<b>阻力</b>：和速度方向相反，飞得越快越大。', on: '.f-D', draw: '.f-D line' },
  { t: '<b>扰动</b>：风、碰撞、挂的东西。', on: '.f-F', draw: '.f-F line' },
  { t: '<b>加起来 ÷ 质量</b> = 加速度 a（蓝色）。', on: ['.f-A', '.f-W', '.f-T', '.f-D', '.f-F'], draw: '.f-A line', dot: '.f-A line' },
] });
if (K.link) K.link(el.querySelector('#fxTrans'), { weight: '.f-W', thrust: '.f-T', drag: '.f-D', dist: '.f-F', res: '.f-A' });

/* ---------- page 2: rotation with a thrust-difference slider ---------- */
{
  const rb = el.querySelector('#rotbox');
  const holder = K.h(`<figure class="svgfig">${figRot}<figcaption>默认：左 14.44 N、右 12.44 N，力矩 0.5 N·m。</figcaption></figure>`);
  rb.appendChild(holder);
  const ctl = K.box(rb, 'controls');
  K.slider(ctl, { id: 'c4-dF', label: '左右推力差', min: 0, max: 4, step: 0.1, value: 2, fmt: v => v.toFixed(1) + ' N', on: v => updRot(holder, v) });
  updRot(holder, 2);
  if (K.link) K.link(el.querySelector('#fxRot'), { torque: '.r-arc', inertia: '.r-body' });
}

/* ---------- page 3: the chain, staged with a travelling signal dot ---------- */
stage('#stChain', { title: '一条指令走一遍', svg: figChain, steps: [
  { t: '<b>油门 → 电机</b>：电机要几十毫秒才转到位。', on: ['.c-cmd', '.c-mot'], dot: '.a1' },
  { t: '<b>电机 → 桨</b>：转速变成推力 T = k·ω² 和反扭矩。', on: ['.c-mot', '.c-prop'], dot: '.a2' },
  { t: '<b>合力</b>：桨的力加上外力（重力、阻力、地面效应、扰动）。', on: ['.c-prop', '.c-sum', '.c-ext'], dot: ['.a3', '.a5'] },
  { t: '<b>方程 → 积分</b>：牛顿–欧拉给出加速度，积分一步得到新状态。', on: ['.c-ne', '.c-int', '.c-new'], dot: ['.a4', '.a6'] },
  { t: '<b>再回到外力</b>：阻力看速度，地面效应看高度，外力也跟着变。', on: ['.c-new', '.c-ext'], dot: '.a7' },
] });
if (K.tiles) K.tiles(el.querySelector('#tlChain'), [
  { icon: 'engine', title: '电机延迟 τ', text: '下一页', href: '#c4-4', go: '去看' },
  { icon: 'propeller', title: '转子阻力 · 地面效应', text: '再下一页', href: '#c4-5', go: '去看' },
  { icon: 'math-function', title: '积分一步 h', text: '“仿真器一步一步算”一页', href: '#c4-6', go: '去看' },
]);

/* ---------- page 4: predict, then the lag curve with a tau slider ---------- */
{
  const box = el.querySelector('#prLag'), lb = el.querySelector('#lagbox');
  lb.innerHTML = K.fig(figLag(TAU).replace(/<polyline[^>]*l-T[^>]*\/>/, '').replace(/<g class="l-tau">[\s\S]*?<\/g><\/g>/, '').replace(/<g class="pop" style="--d:1.1s">[\s\S]*?<\/g>/, ''), '实际推力怎么追上去？先猜，再看。', 'narrow');
  const draw = b => {
    b = lb; b.innerHTML = '';
    const fig = K.h(`<figure class="svgfig narrow">${figLag(TAU)}<figcaption>橙色虚线：指令；蓝绿曲线：实际推力；蓝点：1 个 τ（走完 63%）；灰虚线：3 个 τ（95%）。<b>试一试</b>：拖下面的 τ，τ 越大，曲线越平缓、追得越慢。示例飞机取 30 ms。</figcaption></figure>`);
    b.appendChild(fig);
    const ctl = K.box(b, 'controls');
    K.slider(ctl, { id: 'c4-ltau', label: '电机时间常数 τ', min: 10, max: 50, step: 5, value: 30, fmt: v => v + ' ms', on: v => { fig.querySelector('svg').outerHTML = figLag(v / 1000); if (K.glow) K.glow(fig.querySelector('svg')); } });
    if (K.glow) K.glow(fig.querySelector('svg'));
  };
  const T30 = exact(TAU, TAU, TC).T;
  if (K.predict) K.predict(box, { q: `推力指令从 ${f2(W)} N 一步跳到 ${f2(TC)} N。电机时间常数 τ = 30 ms 的意思是：30 ms 后推力走完差值的 63%（约 ${T30.toFixed(1)} N）。那么 90 ms（3 个 τ）后，大约走完多少？`,
    options: ['100%：已经到了', '约 95%：还差一点', '约 63%：停住不动了', '约 190%：冲过头'], answer: 1,
    hint: '越接近指令追得越慢：每过一个 τ，剩下的差值只剩 37%。',
    reveal: rb => { rb.innerHTML = '对：剩下的差值每过一个 τ 只剩 37%，三次就是 37% × 37% × 37% ≈ 5%，所以 90 ms 走完约 95%，理论上永远差一点点。它不会停住，也不会冲过头（曲线只会越来越平）。下面拖 τ 看曲线怎么变。'; draw(); } });
  else draw(box);
  if (K.link) K.link(el.querySelector('#fxLag'), { tau: '.l-tau', cmd: '.l-cmd', thr: '.l-T' });
}

/* ---------- page 5: drag (speed slider) and ground effect (height slider), with a predict card ---------- */
{
  const db = el.querySelector('#dragbox'), gb = el.querySelector('#gebox');
  const dfig = K.h(`<figure class="svgfig">${figDrag(5)}<figcaption><span class="term">转子阻力</span>：和“转速 × 速度”成正比。<b>试一试</b>：拖下面的平飞速度，箭头随速度变长；速度为 0 时没有。</figcaption></figure>`);
  db.appendChild(dfig);
  K.slider(K.box(db, 'controls'), { id: 'c4-dv', label: '平飞速度', min: 0, max: 10, step: 1, value: 5, fmt: v => v + ' m/s', on: v => { dfig.querySelector('svg').outerHTML = figDrag(v); } });
  const gfig = K.h(`<figure class="svgfig">${figGround(R_CM)}<figcaption><span class="term">地面效应</span>：离地 1 个桨半径，推力 +6.7%。<b>试一试</b>：拖下面的离地高度，越低推力加得越多；超过 3 个桨半径（约 38 cm）就不到 1%。</figcaption></figure>`);
  gb.appendChild(gfig);
  K.slider(K.box(gb, 'controls'), { id: 'c4-gz', label: '桨盘离地高度', min: 6, max: 63, step: 0.1, value: R_CM, fmt: v => v.toFixed(1) + ' cm', on: v => { gfig.querySelector('svg').outerHTML = figGround(v); } });
  if (K.predict) K.predict(el.querySelector('#prGround'), { q: '桨离地只有一个桨半径（12.7 cm）时，同样转速，推力会？',
    options: ['变小', '不变', '变大几个百分点', '翻倍'], answer: 2, hint: '吹下去的气流被地面挡住了，像垫了一层气垫。',
    reveal: '对：单桨公式给出 <b>+6.7%</b>；离地 2 个桨半径时只剩 +1.6%。下面右图可以拖高度看。' });
}

/* ---------- page 6: Euler construction with a step-size switch ---------- */
{
  const box = el.querySelector('#eulbox');
  const fig = K.h(`<figure class="svgfig">${figEuler(10)}<figcaption>蓝绿折线：仿真每一步沿斜率走的线段；橙色虚线：精确解。<b>试一试</b>：点下面的 10 / 45 / 70 ms。步长远小于 τ：贴着精确解。大于 τ：来回跳。大于 2τ（60 ms）：发散。</figcaption></figure>`);
  box.appendChild(fig);
  const set = v => { fig.querySelector('svg').outerHTML = figEuler(+v); if (K.glow) K.glow(fig.querySelector('svg')); };
  K.seg(K.box(box, 'controls'), { label: '步长 h', options: [['10', '10 ms'], ['45', '45 ms'], ['70', '70 ms']], value: '10', on: set });
  if (K.glow) K.glow(fig.querySelector('svg'));
  if (K.link) K.link(el.querySelector('#fxEul'), { h: '.e-h', slope: '.e-tan' });
}

/* ---------- page 7: walkthrough ---------- */
K.steps(el.querySelector('#walk4'), { title: '示例飞机悬停在 2 m，推力指令突然加到 60%，步长 10 ms', steps: [
  { svg: ledger(0, `指令 0.6 × 52.4 = ${f2(TC)} N，重量 2.74 × 9.81 = ${f2(W)} N`),
    t: `<b>准备</b>：高度 2 m、速度 0，推力等于重量 <b>${f2(W)} N</b>。指令一下加到 <b>${f2(TC)} N</b>。每次往前算 h = 10 ms。` },
  { svg: ledger(1, `电机：${f2(W)} + (10/30) × (${f2(TC)} − ${f2(W)}) = ${f2(rows[1][1])} N`),
    t: `<b>第 1 步</b>：电机追上差值的 h/τ = 1/3，推力 <b>${f2(rows[1][1])} N</b>（精确解 ${f2(ex10)} N）。加速度用这一步<b>开头</b>的推力，所以还是 0。` },
  { svg: ledger(2, `a = (${f2(rows[1][1])} − ${f2(W)}) ÷ 2.74 = ${rows[1][4].toFixed(3)} m/s²，速度 0 + ${rows[1][4].toFixed(3)} × 0.01`),
    t: `<b>第 2 步</b>：多出 ${f2(rows[1][1] - W)} N，÷ 2.74 kg，加速度 <b>${rows[1][4].toFixed(3)} m/s²</b>，速度 <b>${rows[2][2].toFixed(4)} m/s</b>。` },
  { svg: ledger(3, `高度 2 + ${rows[2][2].toFixed(4)} × 0.01 = ${rows[3][3].toFixed(5)} m`),
    t: `<b>第 3 步</b>：高度第一次动了：<b>${rows[3][3].toFixed(5)} m</b>。推力 → 加速度 → 速度 → 高度，每环晚一步。` },
  { svg: figRotStep, t: '<b>转动同理</b>：力矩 0.5 N·m ÷ 0.03 kg·m² = <b>16.7 rad/s²</b>；一步后角速度 <b>0.167 rad/s</b>。' },
  { svg: figErr, t: `<b>一直算下去</b>：1 秒 = 100 步。步长 10 ms 差 <b>${errs[1][2].toFixed(1)} mm</b>，2 ms 差 <b>${errs[0][2].toFixed(1)} mm</b>，50 ms 差 <b>${errs[2][2].toFixed(1)} mm</b>。` },
] });

/* ---------- page 8: predict, then the instrument-panel demo ---------- */
const d = K.demo(el.querySelector('#d4'), '动手', '拖步长、改 τ、换算法',
  '同一个情景：悬停中推力指令突然跳到 60%。左图：电机推力；右图：仿真算出的高度比精确解低多少毫米。<b>试一试</b>：① 默认 h = 10 ms，蓝绿点贴着橙色虚线；② 把 h 拉到 45 ms，推力来回跳；③ 拉到 60 ms 以上，出现红字“数值发散”；④ 把“电机这一环怎么算”切到“精确解（指数）”：每步直接用精确公式算电机，h 再大也不发散。');
const cv = K.canvas(d, 0.36, 230);
if (K.glow) K.glow(cv);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'h', label: '步长 h', unit: 'ms', fmt: v => v.toFixed(0) },
  { key: 'tau', label: '时间常数 τ', unit: 'ms', fmt: v => v.toFixed(0) },
  { key: 'r', label: 'h / τ', unit: '', fmt: v => v.toFixed(2), bar: [0, 3], warn: v => v > 2 ? 'bad' : v > 1 ? 'warn' : 'ok' },
  { key: 'st', label: '电机这一环', unit: '' },
  { key: 'err', label: '1 秒时高度误差', unit: 'mm', fmt: v => Math.abs(v) < 1e4 ? v.toFixed(1) : '—', warn: v => Math.abs(v) > 30 ? 'warn' : '' },
]) : null;
const ctl = K.box(d, 'controls');
let cache = null;
const dirty = () => { cache = null; };
const sH = K.slider(ctl, { id: 'c4-h', label: '仿真步长 h', min: 1, max: 80, step: 1, value: 10, fmt: v => v + ' ms', on: dirty });
const sTau = K.slider(ctl, { id: 'c4-tau', label: '电机时间常数 τ', min: 10, max: 60, step: 5, value: 30, fmt: v => v + ' ms', on: dirty });
const meth = K.seg(ctl, { label: '电机这一环怎么算', options: [['euler', '显式欧拉'], ['exp', '精确解（指数）']], value: 'euler', on: dirty });
const br = K.box(ctl, 'btnrow');
K.btn(br, '恢复默认', () => { sH.set(10); sTau.set(30); meth.set('euler'); }, 'primary');
const ro = tl ? null : K.box(d, 'readout');
if (K.predict) K.predict(el.querySelector('#prDemo'), { q: '步长 45 ms（τ = 30 ms 的 1.5 倍）时，仿真算出的推力会？',
  options: ['平滑地追上指令', '越过指令，来回跳', '一直是 0', '立刻变成无穷大'], answer: 1,
  hint: '每步误差乘以 (1 − h/τ) = −0.5：符号来回变，大小在缩小。',
  reveal: '对：每步误差乘以 −0.5，来回跳但慢慢收敛。下面的实验已经把 h 设成 45 ms；再拉到 60 ms 以上看看。',
  onReveal: () => { sH.set(45); } });
function compute() {
  const h = sH.v / 1000, tau = sTau.v / 1000, sim = simulate(h, tau, TC, 1.2, meth.v), ex = [];
  for (let t = 0; t <= 1.2001; t += 0.004) { const e = exact(t, tau, TC); ex.push([t, e.T, e.v, e.z]); }
  sim.forEach(p => p.push((exact(p[0], tau, TC).z - p[3]) * 1000));   /* p[5]: height error in mm */
  let emax = 0; sim.forEach(p => { if (p[0] <= 1.2 && isFinite(p[5])) emax = Math.max(emax, Math.abs(p[5])); });
  const zEnd = (() => { let best = null; for (const p of sim) if (p[0] <= 1.0000001) best = p; return best; })();
  const div = sim.some(p => !isFinite(p[1]) || Math.abs(p[1] - TC) > 15);
  return { h, tau, sim, ex, ymax: Math.min(200, Math.max(10, Math.ceil(emax * 1.25 / 5) * 5)), zErr: zEnd ? (exact(zEnd[0], tau, TC).z - zEnd[3]) * 1000 : NaN, div };
}
K.loop(() => {
  if (!d.offsetParent) return;
  if (!cache) cache = compute();
  const C = cache, c = K.col(), o = cv.fit(), ctx = o.ctx, w2 = o.w / 2;
  const pA = K.plot(ctx, 0, 0, w2, o.h, { title: '电机推力', unit: 'N', x: [0, 0.3], y: [20, 42], xfmt: x => (x * 1000).toFixed(0) + 'ms',
    series: [{ pts: C.ex, i: 1, color: c.warn, dash: [6, 4], label: '精确解' }, { pts: C.sim, i: 1, color: c.acc, label: '仿真' }], hl: [{ v: TC, color: c.soft, label: '指令' }] });
  const pB = K.plot(ctx, w2, 0, w2, o.h, { title: '高度比精确解低多少', unit: 'mm', x: [0, 1.2], y: [-C.ymax * 0.1, C.ymax], xfmt: x => x.toFixed(1) + 's',
    series: [{ pts: [[0, 0], [1.2, 0]], color: c.warn, dash: [6, 4], label: '精确解' }, { pts: C.sim, i: 5, color: c.acc, label: '仿真' }] });
  ctx.fillStyle = c.acc;
  [[pA, 1, 0.3]].concat(C.h >= 0.02 ? [[pB, 5, 1.2]] : []).forEach(([p, i, tmax]) => C.sim.forEach(s => {
    if (s[0] > tmax || !isFinite(s[i])) return; const y = p.Y(s[i]); ctx.beginPath(); ctx.arc(p.X(s[0]), y, 3, 0, 7); ctx.fill();
  }));
  if (C.div) K.text(ctx, '数值发散', w2 / 2 + 20, o.h / 2, c.bad, '600 18px "Noto Sans SC", sans-serif', 'center');
  const r = C.h / C.tau;
  let verdict;
  if (meth.v === 'exp') verdict = '精确解：不会发散';
  else if (r <= 0.2) verdict = '准确';
  else if (r < 1) verdict = '能用，略走多';
  else if (r < 2) verdict = '来回跳（假象）';
  else if (r === 2) verdict = '一直跳，不收敛';
  else verdict = '发散';
  if (tl) tl.set({ h: C.h * 1000, tau: C.tau * 1000, r, st: verdict, err: isFinite(C.zErr) ? C.zErr : NaN });
  else ro.innerHTML = `<span>h / τ <b>${r.toFixed(2)}</b></span><span>电机这一环 <b>${verdict}</b></span><span>1 秒时高度误差 <b>${isFinite(C.zErr) && Math.abs(C.zErr) < 1e4 ? C.zErr.toFixed(1) + ' mm' : '—'}</b></span>`;
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看竖直方向，机身一直保持水平；没有控制器，推力指令是固定的一次阶跃；电机用一阶延迟（示例飞机 τ = 30 ms，可调）；不计阻力和地面效应；为了看清数值发散，推力不做 0 到最大值的限幅。“精确解”是这组方程的解析解，不是真实飞机的测量。高度这一环始终用显式欧拉。');

/* ---------- page 9 / 10 / 11: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlRel'), [
    { title: '第 3 章：推力和力矩从哪来', text: '四个转速 → 总推力 + 三个力矩', href: '#c3', go: '回顾第 3 章' },
    { title: '第 5 章：用模型做预测', text: '模型预测 + 传感器纠正 = 状态估计', href: '#c5', go: '去第 5 章' },
  ]);
  K.tiles(el.querySelector('#tlSrc'), [
    { icon: 'scale', stat: { v: 2.74, unit: 'kg' }, title: '称重', text: '质量 m：带电池、带负载称' },
    { icon: 'ruler-measure', stat: { v: 0.03, unit: 'kg·m²' }, title: 'CAD / 吊起来摆', text: '转动惯量 J（侧视模型取值）' },
    { icon: 'propeller', stat: { v: 52.4, unit: 'N' }, title: '推力台', text: '推力曲线、最大推力；给阶跃测 τ（30 ms）' },
    { icon: 'chart-line', title: '系统辨识', text: '让飞机做一段专门的动作，用记录下的数据把上面的数一起拟合出来' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'arrows-move', title: '力 ÷ 质量 = 加速度', text: '推力沿机身 z 轴；力矩 ÷ 转动惯量 = 角加速度。' },
    { icon: 'clock', stat: { v: 30, unit: 'ms' }, title: '电机慢一拍', text: '还有转子阻力、贴地时的地面效应。' },
    { icon: 'wave-sine', title: '步长 h 要远小于 τ', text: '仿真一小步一小步积分；步长超过 2τ 会发散。' },
  ]);
}

K.quiz(el.querySelector('#q4'), 'c4', [
  { q: '示例飞机（2.74 kg）机身水平，四个桨总推力稳定在 31.45 N，不计阻力，它的竖直加速度大约是多少？',
    o: ['0', '1.67 m/s² 向上', '11.5 m/s² 向上', '9.81 m/s² 向下'], a: 1,
    e: 'm·a = T − m·g = 31.45 − 26.88 = 4.57 N，a = 4.57 ÷ 2.74 ≈ 1.67 m/s²，向上。11.5 m/s² 是忘了减重力；9.81 m/s² 向下是忘了推力；0 是把推力当成刚好等于重量。', h: '先把推力和重力加起来（注意方向），再除以质量。' },
  { q: '说“电机时间常数 τ = 30 ms”，意思是？',
    o: ['30 ms 后推力正好到达指令', '指令阶跃后，30 ms 时走完变化量的约 63%', '电机每 30 ms 才能接收一次指令', '推力最多每 30 ms 翻一倍'], a: 1,
    e: '一阶延迟越接近越慢：1τ 时走完 63%，3τ 时 95%，理论上永远差一点点，所以“30 ms 后正好到达”不对。τ 也和指令多久来一次无关。' },
  { q: '用显式欧拉法算 τ = 30 ms 的电机，下面哪个步长会让推力越算越离谱（发散）？',
    o: ['2 ms', '10 ms', '30 ms', '70 ms'], a: 3,
    e: '每步“离指令还差多少”乘以 (1 − h/τ)。h = 70 ms 时这个数是 −1.33，比 −1 还小，差值越乘越大。30 ms 时这个数是 0，一步正好到位；10 ms、2 ms 都在 0 和 1 之间，稳定。' },
  { q: '一架四旋翼贴着地面（离地约一个桨半径）悬停，和在高空相比？',
    o: ['同样转速推力更小', '同样转速推力更大，约多几个百分点', '推力不变，只是噪声更大', '会被地面吸下去'], a: 1,
    e: '桨往下吹的气流被地面挡住，推力变大；单桨公式在离地 1 个桨半径时约 +6.7%，所以起降时飞机会被“托”一下。“被吸下去”说反了：贴近天花板时才会被往上吸。' },
  { q: '想得到电机加桨的推力系数 k（T = k·ω²），最直接的办法是？',
    o: ['称整机重量', '在推力台上扫油门，同时记录推力和转速再拟合', '看 CAD 模型', '让飞机悬停，读 PX4 的 MPC_THR_HOVER'], a: 1,
    e: '推力台直接测力和转速，再拟合出 k。称重只得到质量；CAD 主要给转动惯量；悬停油门只告诉你“悬停时要多大油门”这一个点，得不到整条推力曲线。' },
]);
} });
