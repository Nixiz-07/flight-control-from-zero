K.add({ id: 'c2', num: 2, title: '坐标系与姿态表示', sub: '世界坐标和机身坐标、ENU 和 NED、欧拉角、旋转矩阵、四元数、万向锁', render(el) {
const S = K.S;
const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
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
const img = (file, alt, credit, w) => `<figure class="svgfig narrow"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:6px"><figcaption>${credit}</figcaption></figure>`;

/* ---------- rotation helpers (the same matrices the demo uses) ---------- */
const mm = (A, B) => A.map(r => [0, 1, 2].map(j => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const rz = a => [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];
const ry = a => [[Math.cos(a), 0, Math.sin(a)], [0, 1, 0], [-Math.sin(a), 0, Math.cos(a)]];
const rx = a => [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
/* this chapter: world ENU (x east, y north, z up), body FLU (x nose, y left, z up), Z-Y-X order yaw -> pitch -> roll */
const eulR = (y, p, r) => mm(mm(rz(K.rad(y)), ry(K.rad(p))), rx(K.rad(r)));
const apR = (R, p) => [0, 1, 2].map(i => R[i][0] * p[0] + R[i][1] * p[1] + R[i][2] * p[2]);
const col = (R, j) => [R[0][j], R[1][j], R[2][j]];
const n2 = v => (Math.abs(v) < 0.005 ? 0 : v).toFixed(2);
const eul = R => [K.deg(Math.atan2(R[1][0], R[0][0])), K.deg(-Math.asin(K.clamp(R[2][0], -1, 1))), K.deg(Math.atan2(R[2][1], R[2][2]))];
/* ENU/FLU attitude -> NED/FRD attitude (PX4): R' = P R D, P swaps x/y and flips z, D flips y and z */
const PNED = [[0, 1, 0], [1, 0, 0], [0, 0, -1]], DFRD = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
const toPX4 = R => mm(mm(PNED, R), DFRD);
/* rotation about unit axis n (ENU) by angle a (rad) — Rodrigues */
const rod = (n, a) => { const c = Math.cos(a), s = Math.sin(a), C = 1 - c, [x, y, z] = n;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s], [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]; };
const wQ = R => { const tr = R[0][0] + R[1][1] + R[2][2], s = Math.sqrt(tr + 1) * 2; return [s / 4, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]; };
function quat(R) {
  const tr = R[0][0] + R[1][1] + R[2][2]; let w, x, y, z;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = s / 4; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s; }
  else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) { const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2; w = (R[2][1] - R[1][2]) / s; x = s / 4; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s; }
  else if (R[1][1] > R[2][2]) { const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2; w = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = s / 4; z = (R[1][2] + R[2][1]) / s; }
  else { const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2; w = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = s / 4; }
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
  return [w, x, y, z];
}
const wrap180 = a => ((a % 360) + 540) % 360 - 180;

/* ---------- oblique 3-D sketch: world x (east) to the right, y (north) into the page, z up ---------- */
const P3 = (cx, cy, s) => p => [cx + s * (p[0] + 0.45 * p[1]), cy - s * (p[2] + 0.32 * p[1])];
const seg3 = (pr, a, b, cls, extra) => { const A = pr(a), B = pr(b); return `<line x1="${A[0].toFixed(1)}" y1="${A[1].toFixed(1)}" x2="${B[0].toFixed(1)}" y2="${B[1].toFixed(1)}" class="${cls}"${extra || ''}/>`; };
function quad3(pr, R) {
  let b = ''; const a = 0.42;
  [[a, a], [a, -a], [-a, -a], [-a, a]].forEach(([x, y], i) => {
    const tip = apR(R, [x, y, 0]);
    b += seg3(pr, [0, 0, 0], tip, i < 2 ? 'sv-l-warn' : 'sv-l-ink', ' style="stroke-width:3.5"');
    let d = ''; for (let k = 0; k <= 20; k++) { const t = k / 20 * Math.PI * 2, P = pr(apR(R, [x + 0.17 * Math.cos(t), y + 0.17 * Math.sin(t), 0.04])); d += (k ? 'L' : 'M') + P[0].toFixed(1) + ' ' + P[1].toFixed(1); }
    b += `<path d="${d}" class="${i < 2 ? 'sv-l-warn' : 'sv-l-ink'}" style="stroke-width:1.3"/>`;
  });
  return b;
}
/* body axes of attitude R: vectors given explicitly (so they can be animated); labs = labels */
function axesV(pr, R, vs, labs) {
  const O = pr([0, 0, 0]), C = ['bad', 'ink', 'b'];
  return vs.map((p, i) => {
    const P = pr(apR(R, p)), c = C[i], lab = labs[i];
    return `<line x1="${O[0].toFixed(1)}" y1="${O[1].toFixed(1)}" x2="${P[0].toFixed(1)}" y2="${P[1].toFixed(1)}" class="sv-l-${c}" style="stroke-width:2.6" marker-end="url(#AH-${c})"/>` +
      (lab ? S.text(P[0] + (P[0] >= O[0] ? 8 : -8), P[1] + (P[1] > O[1] ? 14 : -4), lab, 'sv-s ' + (c === 'ink' ? '' : c), P[0] >= O[0] ? 'start' : 'end') : '');
  }).join('');
}
const axes3 = (pr, R, L, labs) => axesV(pr, R, [[L, 0, 0], [0, L, 0], [0, 0, L]], labs);
function worldAxes(pr, L) {
  return [[[L, 0, 0], '东 x'], [[0, L, 0], '北 y'], [[0, 0, L], '上 z']].map(([p, lab]) => {
    const O = pr([0, 0, 0]), P = pr(p);
    return `<line x1="${O[0]}" y1="${O[1]}" x2="${P[0].toFixed(1)}" y2="${P[1].toFixed(1)}" class="sv-l-soft" stroke-dasharray="4 4"/>` + S.text(P[0] + 4, P[1] - 4, lab, 'sv-s', 'start');
  }).join('');
}
/* a 3x3 matrix drawn with brackets; hc: column to highlight; o.groups wraps each column in <g class="mc{j}"> for hover links */
function mat(x, y, R, o) {
  o = o || {}; const cw = 64, rh = 24, w = cw * 3 + 10, cls = ['bad', '', 'b'];
  let b = '';
  if (o.hc != null) b += `<rect x="${x + 5 + o.hc * cw}" y="${y - 4}" width="${cw}" height="${rh * 3 + 8}" rx="5" class="sv-fill-tint"/>`;
  b += `<path d="M${x + 6} ${y - 4} h-6 v${rh * 3 + 8} h6 M${x + w - 6} ${y - 4} h6 v${rh * 3 + 8} h-6" class="sv-l-ink" style="stroke-width:1.4"/>`;
  for (let j = 0; j < 3; j++) {
    let c = '';
    if (o.head) c += S.text(x + 5 + cw * j + cw / 2, y - 12, ['x_b 机头', 'y_b 左侧', 'z_b 上方'][j], 'sv-s ' + cls[j]);
    for (let i = 0; i < 3; i++) { const show = !o.cols || o.cols.includes(j); c += S.text(x + 5 + cw * j + cw - 10, y + 17 + rh * i, show ? n2(R[i][j]) : '?', show ? (j === o.hc ? 'sv-n' : 'sv-t') : 'sv-s', 'end'); }
    b += o.groups ? g('mc' + j, `<rect x="${x + 5 + j * cw}" y="${y - 26}" width="${cw}" height="${rh * 3 + 30}" rx="5" fill="transparent"/>` + c) : c;
  }
  return b;
}
const arcP = (cx, cy, r, a0, a1, cls) => { let d = ''; for (let k = 0; k <= 32; k++) { const a = K.rad(a0 + (a1 - a0) * k / 32); d += (k ? 'L' : 'M') + (cx + r * Math.cos(a)).toFixed(1) + ' ' + (cy + r * Math.sin(a)).toFixed(1); } return `<path d="${d}" class="${cls}" style="stroke-width:1.6;fill:none"/>`; };

/* ---------- numbers of the worked example (ψ 30°, θ 15°, φ 0 in ENU / FLU = PX4 60°, −15°, 0) ---------- */
const R0 = eulR(30, 15, 0), I3 = eulR(0, 0, 0), Rz30 = eulR(30, 0, 0);
const MASS = 2.74, Tn = MASS * K.g / Math.cos(K.rad(15)), Fv = col(R0, 2).map(v => v * Tn), Fh = Math.hypot(Fv[0], Fv[1]);
const Fned = [Fv[1], Fv[0], -Fv[2]], E4 = eul(toPX4(R0));
const Q0 = wQ(R0), A0 = 2 * Math.acos(Q0[0]), N0 = Q0.slice(1).map(v => v / Math.sin(A0 / 2));

/* ---------- figure: world frame vs body frame (K.stage page) ---------- */
const prW0 = P3(46, 268, 58), prD = P3(270, 130, 84), Rwb = eulR(30, 15, 10);
const figWB = S.svg(440, 340,
  g('w-axes', worldAxes(prW0, 1.3) + `<circle cx="46" cy="268" r="4" class="sv-fill-ink"/>` + S.text(20, 298, '世界坐标：钉在地面', 'sv-s', 'start')) +
  g('p-arr', `<line x1="50" y1="264" x2="262" y2="136" class="sv-l-warn" stroke-dasharray="5 4" marker-end="url(#AH-warn)"/>` + S.text(150, 236, '位置 p', 'sv-s warn', 'start')) +
  g('body', quad3(prD, Rwb)) + g('b-axes', axes3(prD, Rwb, 1, ['x_b 机头', 'y_b 左', 'z_b 上'])) +
  g('imu', `<rect x="258" y="118" width="24" height="24" rx="4" class="sv-fill-acc" opacity=".85"/>` + S.text(270, 162, 'IMU', 'sv-s acc') +
    S.text(200, 298, '陀螺仪：绕机身轴转多快', 'sv-s acc', 'start') + S.text(200, 320, '加速度计：沿机身轴的分量', 'sv-s acc', 'start')),
  '世界坐标系固定在地面，机身坐标系固定在飞机上');

/* ---------- figure: ENU vs NED (top view, north up), driven by the nose heading h (deg from north, clockwise) ---------- */
function topFrame(cx, title, sub, ned, h) {
  const sa = K.rad(h - 90), hx = cx + 90 * Math.cos(sa), hy = 150 + 90 * Math.sin(sa);
  const psiE = wrap180(90 - h), psiN = wrap180(h);
  let b = S.text(cx, 24, title, 'sv-t') + S.text(cx, 44, sub, 'sv-s');
  const H = (c, lab) => `<line x1="${cx}" y1="150" x2="${cx + 110}" y2="150" class="sv-l-${c}" marker-end="url(#AH-${c})"/>` + S.text(cx + 114, 154, lab, 'sv-s ' + (c === 'bad' ? 'bad' : ''), 'start');
  const V = (c, lab) => `<line x1="${cx}" y1="150" x2="${cx}" y2="62" class="sv-l-${c}" marker-end="url(#AH-${c})"/>` + S.text(cx + 8, 72, lab, 'sv-s ' + (c === 'bad' ? 'bad' : ''), 'start');
  b += ned ? V('bad', 'x 北') + H('ink', 'y 东') : H('bad', 'x 东') + V('ink', 'y 北');
  b += `<circle cx="${cx}" cy="150" r="9" class="sv-l-b" style="stroke-width:1.6"/>` +
    (ned ? `<path d="M${cx - 6} 144 L${cx + 6} 156 M${cx + 6} 144 L${cx - 6} 156" class="sv-l-b" style="stroke-width:1.6"/>` + S.text(cx - 100, 186, 'z 下（指向地里）', 'sv-s b', 'start')
         : `<circle cx="${cx}" cy="150" r="3" class="sv-fill-b"/>` + S.text(cx - 100, 186, 'z 上（指向你）', 'sv-s b', 'start'));
  b += ned ? arcP(cx, 150, 48, -90, -90 + psiN, 'sv-l-warn') : arcP(cx, 150, 60, 0, -psiE, 'sv-l-warn');
  b += `<line x1="${cx}" y1="150" x2="${hx.toFixed(1)}" y2="${hy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/>` +
    `<circle cx="${hx.toFixed(1)}" cy="${hy.toFixed(1)}" r="11" class="sv-fill-warn" opacity=".25"/>` +
    S.text(hx + 22 * Math.cos(sa), hy + 22 * Math.sin(sa) + 4, '机头', 'sv-s warn', Math.cos(sa) > 0.3 ? 'start' : Math.cos(sa) < -0.3 ? 'end' : 'middle');
  return b + S.text(cx, 222, (ned ? 'ψ′ = ' + psiN.toFixed(0) : 'ψ = ' + psiE.toFixed(0)) + '°', 'sv-big') +
    S.text(cx, 244, ned ? '航向从北量起，顺时针为正' : '偏航从东量起，逆时针为正', 'sv-s');
}
const enuSvg = h => S.svg(820, 256,
  topFrame(200, 'ENU：x 东、y 北、z 上', 'ROS、Gazebo（仿真软件）、本课程的图、' + K.ours('', 'MuJoCo 里常这样摆'), false, h) +
  `<line x1="410" y1="20" x2="410" y2="246" class="sv-l-grid"/>` +
  topFrame(610, 'NED：x 北、y 东、z 下', 'PX4、航空、导航', true, h),
  '俯视图（地图北朝上）：同一个机头方向，ENU 和 NED 的偏航角');

/* ---------- figure: body axes FLU -> FRD by a half turn about the nose axis (angle a, animated) ---------- */
const prA = P3(300, 170, 110);
const flipSvg = a => { const c = Math.cos(a), s = Math.sin(a), frd = a > Math.PI / 2;
  return S.svg(820, 290, quad3(prA, I3) +
    axesV(prA, I3, [[1, 0, 0], [0, c, s], [0, -s, c]], ['x_b 机头（不动）', frd ? 'y_b 右' : 'y_b 左', frd ? 'z_b 下' : 'z_b 上']) +
    S.text(560, 90, frd ? 'FRD：前、右、下（PX4）' : 'FLU：前、左、上（本课程）', 'sv-big', 'start') +
    S.text(560, 130, '绕机头转 ' + K.deg(a).toFixed(0) + '°', 'sv-nw', 'start') +
    S.text(560, 160, 'y、z 同时反号：(x, y, z) → (x, −y, −z)', 'sv-s', 'start') +
    S.text(400, 282, '橙色两臂 = 机头一侧', 'sv-s'), '机身坐标 FLU 绕机头转半圈就是 FRD'); };

/* ---------- figure: the three Euler turns (2D, kept for K.more) ---------- */
const arc = (cx, cy, r, a0, a1, cls) => `<path d="M${(cx + r * Math.cos(K.rad(a0))).toFixed(1)} ${(cy + r * Math.sin(K.rad(a0))).toFixed(1)} A${r} ${r} 0 0 ${a1 > a0 ? 1 : 0} ${(cx + r * Math.cos(K.rad(a1))).toFixed(1)} ${(cy + r * Math.sin(K.rad(a1))).toFixed(1)}" class="${cls || 'sv-l-ink'}" style="stroke-width:1.4"/>`;
function topView(cx, cy, psi) {
  const a = -K.rad(psi), L = 62; let b = '';
  [45, -45, 135, -135].forEach((d, i) => { const t = a + K.rad(d); b += `<line x1="${cx}" y1="${cy}" x2="${(cx + L * Math.cos(t)).toFixed(1)}" y2="${(cy + L * Math.sin(t)).toFixed(1)}" class="sv-l-${i < 2 ? 'warn' : 'ink'}" style="stroke-width:3.5"/><circle cx="${(cx + L * Math.cos(t)).toFixed(1)}" cy="${(cy + L * Math.sin(t)).toFixed(1)}" r="14" class="sv-l-${i < 2 ? 'warn' : 'ink'}" style="stroke-width:1.3"/>`; });
  return b + `<line x1="${cx}" y1="${cy}" x2="${(cx + 95 * Math.cos(a)).toFixed(1)}" y2="${(cy + 95 * Math.sin(a)).toFixed(1)}" class="sv-l-bad" marker-end="url(#AH-bad)"/>`;
}
const figEuler = S.svg(810, 250,
  S.text(130, 22, '① 偏航 ψ：转头（从上往下看）', 'sv-t') + `<line x1="130" y1="130" x2="235" y2="130" class="sv-l-soft" stroke-dasharray="4 4"/>` + S.text(238, 134, '东', 'sv-s', 'start') +
  topView(130, 130, 30) + arc(130, 130, 78, 0, -30) + S.text(218, 100, 'ψ', 'sv-t', 'start') + S.text(130, 236, '绕竖直轴', 'sv-s') +
  S.text(405, 22, '② 俯仰 θ：低头 / 抬头（侧面看）', 'sv-t') + `<line x1="320" y1="140" x2="500" y2="140" class="sv-l-soft" stroke-dasharray="4 4"/>` +
  S.quad(405, 140, 20, 72) + `<line x1="405" y1="140" x2="${(405 + 98 * Math.cos(K.rad(20))).toFixed(1)}" y2="${(140 + 98 * Math.sin(K.rad(20))).toFixed(1)}" class="sv-l-bad" marker-end="url(#AH-bad)"/>` +
  arc(405, 140, 112, 0, 20) + S.text(522, 184, 'θ', 'sv-t', 'start') + S.text(405, 236, '绕机身左右轴（本课程：正值 = 机头向下）', 'sv-s') +
  S.text(680, 22, '③ 滚转 φ：左右歪（从后面看）', 'sv-t') + `<line x1="595" y1="140" x2="765" y2="140" class="sv-l-soft" stroke-dasharray="4 4"/>` +
  S.quad(680, 140, 20, 72) + arc(680, 140, 82, 0, 20) + S.text(767, 176, 'φ', 'sv-t', 'start') + S.text(680, 236, '绕机头方向的轴（正值 = 右侧向下）', 'sv-s'),
  '欧拉角：依次转三次');

/* ---------- figure: R columns (hover-linked to the formula) ---------- */
const figMat = S.svg(400, 190, mat(80, 56, R0, { head: 1, groups: 1 }) +
  S.text(200, 160, 'ψ = 30°、θ = 15°、φ = 0（ENU / FLU）', 'sv-s') + S.text(200, 180, '每一列 = 机身一根轴在世界里的方向', 'sv-s'), '旋转矩阵的三列');

/* ---------- figure: gimbal lock (2D mechanism, kept for K.more) ---------- */
const figLock = S.svg(810, 280,
  S.text(140, 22, '俯仰 0°：两根轴互相垂直', 'sv-t') +
  `<line x1="140" y1="150" x2="140" y2="50" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(146, 56, '偏航绕它（竖直轴）', 'sv-s', 'start') +
  S.quad(140, 150, 0, 70) + `<line x1="140" y1="150" x2="250" y2="150" class="sv-l-bad" marker-end="url(#AH-bad)"/>` + S.text(255, 190, '滚转绕它（机头）', 'sv-s bad', 'end') +
  S.text(425, 22, '俯仰 90°：机头朝下，两根轴重合', 'sv-t') +
  `<line x1="425" y1="150" x2="425" y2="50" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(445, 50, '偏航绕它', 'sv-s', 'start') +
  S.quad(425, 150, 90, 70) + `<line x1="425" y1="150" x2="425" y2="262" class="sv-l-bad" marker-end="url(#AH-bad)"/>` + S.text(445, 262, '滚转绕它（机头）', 'sv-s bad', 'start') +
  S.text(380, 115, '同一根', 'sv-s warn', 'end') + S.text(380, 131, '竖直线', 'sv-s warn', 'end') +
  `<line x1="575" y1="40" x2="575" y2="262" class="sv-l-grid"/>` +
  S.text(690, 50, '俯仰 90° 时这三组', 'sv-t') + S.text(690, 70, '算出同一个 R：', 'sv-t') +
  S.text(690, 104, '(ψ, φ) = (30°, 0°)', 'sv-n') + S.text(690, 130, '(ψ, φ) = (60°, 30°)', 'sv-n') + S.text(690, 156, '(ψ, φ) = (0°, −30°)', 'sv-n') +
  S.text(690, 194, '只有 ψ − φ = 30° 起作用', 'sv-s warn') + S.text(690, 214, '3 个数只剩 2 个有用', 'sv-s warn'),
  '万向锁的来源：俯仰到 90° 时，偏航轴和滚转轴转到了同一条线上');

/* ---------- figure: near the lock a 2° body rotation makes the Euler yaw jump (marker driven by a slider) ---------- */
const jump = []; for (let p = 0; p <= 89; p += 1) jump.push([p, Math.abs(eul(mm(rx(K.rad(2)), eulR(0, p, 0)))[0])]);
const J = p => jump[p][1];
const PX = v => 44 + v / 90 * (560 - 52), PY = v => (250 - 26) - v / 70 * (250 - 26 - 26);
const figJump = S.svg(560, 250, S.plot(0, 0, 560, 250, { title: '机身只转 2°，欧拉角里的偏航跳了多少', x: [0, 90], y: [0, 70], xu: '°', yt: [0, 20, 40, 60],
  series: [{ pts: jump, c: 'bad' }] }).replace(/(<polyline [^>]*class=")/, '$1trace ') +
  `<line class="jm-v sv-l-warn" x1="${PX(60)}" y1="26" x2="${PX(60)}" y2="224" stroke-dasharray="3 3"/><circle class="jm-c sv-fill-bad" cx="${PX(60)}" cy="${PY(J(60))}" r="6"/>`,
  '俯仰越接近 90°，同样一个 2° 的小转动，在欧拉角里变化越大');

/* ---------- figure: link to the other chapters ---------- */
const figRel = S.svg(820, 190,
  pop(S.box(10, 10, 180, 70, '第 1 章 硬件', 'IMU 在机身坐标里测'), 0.2) + pop(S.box(220, 10, 180, 70, '第 2 章（本章）', '机身 ↔ 世界：R 或 q', 'hl'), 0.4) +
  pop(S.box(430, 10, 180, 70, '第 3 章 为什么能飞', '推力沿 z_b：先歪再走'), 0.6) + pop(S.box(640, 10, 175, 70, '第 4 章 动力学', '用 R 写运动方程'), 0.8) +
  S.arrow(190, 45, 218, 45) + S.arrow(400, 45, 428, 45) + S.arrow(610, 45, 638, 45) +
  pop(S.box(220, 112, 180, 64, '第 5 章 状态估计', '从 IMU 算出 q') + S.box(430, 112, 180, 64, '第 6 章 PX4', '内部用 NED / FRD + q', 'px'), 1.0) +
  S.arrow(310, 80, 310, 110, { dash: 1 }) + S.arrow(370, 80, 470, 110, { dash: 1 }) +
  S.text(640, 150, '同一句“推力沿机身 z 轴”，', 'sv-s', 'start') + S.text(640, 170, '后面每章都要用到 R', 'sv-s', 'start'),
  '和前后章的关系');

/* ---------- figure: where the conversion happens in a real system (K.stage) ---------- */
const figReal = S.svg(340, 330,
  g('n-ros', S.box(40, 10, 260, 66, 'ROS 2 / 仿真', 'ENU / FLU', 'b')) +
  g('n-cv', S.box(40, 132, 260, 66, '在接口处换一次', '(x, y, z) → (y, x, −z)', 'hl')) +
  g('n-px4', S.box(40, 254, 260, 66, 'PX4', 'NED / FRD，姿态存成 q', 'px')) +
  g('a1', S.arrow(170, 76, 170, 130, { c: 'acc' })) + g('a2', S.arrow(170, 198, 170, 252, { c: 'acc' })),
  '坐标换算发生在接口处');

/* ---------- walkthrough diagrams ---------- */
const prWk = P3(170, 150, 100);
const wv = (R, lab, right) => S.svg(800, 250, worldAxes(prWk, 1.25) + quad3(prWk, R) + axes3(prWk, R, 1, lab) + right, '数字例子');
const vec = (x, y, name, v, cls) => S.text(x, y, name + ' = (' + v.map(n2).join(', ') + ')', cls || 'sv-t', 'start');
function qFig(cx, cy, label) {
  const n = [cx + 40, cy - 110];
  return `<line x1="${cx}" y1="${cy}" x2="${n[0]}" y2="${n[1]}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` + S.text(n[0] + 8, n[1] + 4, '转轴 n', 'sv-s acc', 'start') +
    `<ellipse cx="${cx + 22}" cy="${cy - 60}" rx="56" ry="17" transform="rotate(20 ${cx + 22} ${cy - 60})" class="sv-l-soft" stroke-dasharray="3 3"/>` +
    `<path d="M${cx - 30} ${cy - 76} A56 17 20 0 0 ${cx + 62} ${cy - 25}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text(cx - 40, cy - 30, '转 α', 'sv-s warn', 'end') + (label || '');
}
const bodyFig = S.svg(800, 250,
  S.quad(200, 170, 15, 80) +
  `<line x1="200" y1="170" x2="${200 + 7.2 * 6}" y2="${170 - 26.9 * 6}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` + S.text(256, 18, '推力 ' + Tn.toFixed(1) + ' N', 'sv-n', 'start') +
  `<line x1="200" y1="170" x2="200" y2="${170 - 26.9 * 6}" class="sv-l-b" stroke-dasharray="5 4" marker-end="url(#AH-b)"/>` + S.text(192, 60, '竖直 ' + Fv[2].toFixed(1) + ' N', 'sv-nb', 'end') + S.text(192, 78, '= 重量 m·g', 'sv-s', 'end') +
  `<line x1="200" y1="${170 - 26.9 * 6}" x2="${200 + 7.2 * 6}" y2="${170 - 26.9 * 6}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` +
  S.text(400, 46, '机身坐标里：推力 = (0, 0, ' + Tn.toFixed(1) + ')', 'sv-t', 'start') + S.text(400, 66, '（总是沿 z_b，第 3 章讲为什么）', 'sv-s', 'start') +
  S.text(400, 100, '世界坐标里 = R × (0, 0, T) = T × (R 第三列)', 'sv-t', 'start') +
  S.text(400, 124, '= ' + Tn.toFixed(1) + ' × (0.22, 0.13, 0.97)', 'sv-n', 'start') +
  S.text(400, 148, '= (' + Fv.map(v => v.toFixed(1)).join(', ') + ') N', 'sv-n', 'start') +
  S.text(400, 186, '水平合力 ' + Fh.toFixed(1) + ' N，朝东偏北 30°', 'sv-nw', 'start') +
  S.text(200, 238, '侧面看：机身倾 15°，推力跟着倾 15°', 'sv-s'), '机身里的向量换到世界里');
const quatFig = S.svg(800, 230, qFig(140, 190,
  S.text(330, 50, '同一个姿态 = 绕轴 n 转 α', 'sv-t', 'start') +
  vec(330, 82, 'n', N0, 'sv-n') + S.text(330, 108, 'α = ' + K.deg(A0).toFixed(1) + '°，α/2 = ' + K.deg(A0 / 2).toFixed(2) + '°', 'sv-n', 'start') +
  S.text(330, 142, 'q = (cos α/2, sin α/2 · n)', 'sv-t', 'start') + S.text(330, 168, '= (' + Q0.map(v => v.toFixed(3)).join(', ') + ')', 'sv-n', 'start') +
  S.text(330, 200, '0.96² + 0.03² + 0.13² + 0.26² = 1', 'sv-s', 'start')), '四元数');
const nedFig = S.svg(800, 230,
  S.text(30, 34, '本课程（ENU / FLU）', 'sv-t', 'start') + S.text(430, 34, 'PX4（NED / FRD）', 'sv-t', 'start') +
  `<line x1="400" y1="16" x2="400" y2="220" class="sv-l-grid"/>` +
  S.text(30, 74, '推力向量（东, 北, 上）', 'sv-s', 'start') + S.text(30, 96, '(' + Fv.map(v => v.toFixed(2)).join(', ') + ') N', 'sv-n', 'start') +
  S.text(430, 74, '推力向量（北, 东, 下）：x、y 对调，z 变号', 'sv-s', 'start') + S.text(430, 96, '(' + Fned.map(v => v.toFixed(2)).join(', ') + ') N', 'sv-nw', 'start') +
  S.text(30, 140, '欧拉角', 'sv-s', 'start') + S.text(30, 162, 'ψ = 30°，θ = 15°（低头），φ = 0', 'sv-n', 'start') +
  S.text(430, 140, '欧拉角：ψ′ = 90° − ψ，θ′ = −θ，φ′ = φ', 'sv-s', 'start') +
  S.text(430, 162, 'ψ′ = ' + E4[0].toFixed(0) + '°，θ′ = ' + E4[1].toFixed(0) + '°（低头），φ′ = ' + Math.abs(E4[2]).toFixed(0) + '°', 'sv-nw', 'start') +
  S.text(400, 210, '飞机没动，只是换了一套尺子：数字变了，物理不变', 'sv-s'), '同一个姿态在两套约定下的数字');

/* ---------- formulas ---------- */
const T = s => K.tex(s, { display: true });
const texWB = T('\\qc{vw}{b}{\\mathbf v_W} = R\\,\\qc{vb}{bad}{\\mathbf v_B}');
const texENU = T("\\psi' = 90^\\circ - \\psi,\\qquad (x,\\,y,\\,z)_{\\text{ENU}} \\;\\to\\; (y,\\,x,\\,-z)_{\\text{NED}}");
const texPRD = T("R' = P\\,R\\,D,\\quad P=\\begin{bmatrix}0&1&0\\\\1&0&0\\\\0&0&-1\\end{bmatrix},\\; D=\\begin{bmatrix}1&0&0\\\\0&-1&0\\\\0&0&-1\\end{bmatrix}") +
  T("\\psi'=90^\\circ-\\psi,\\quad \\theta'=-\\theta,\\quad \\phi'=\\phi");
const texEul = T('R = \\cwarn{R_z(\\psi)}\\,\\cb{R_y(\\theta)}\\,\\cbad{R_x(\\phi)}');
const cR = (j, s) => `\\q{c${j}}{${s}}`;
const texR = T('R=\\begin{bmatrix}' +
  [[`c_\\psi c_\\theta`, `c_\\psi s_\\theta s_\\phi - s_\\psi c_\\phi`, `c_\\psi s_\\theta c_\\phi + s_\\psi s_\\phi`],
   [`s_\\psi c_\\theta`, `s_\\psi s_\\theta s_\\phi + c_\\psi c_\\phi`, `s_\\psi s_\\theta c_\\phi - c_\\psi s_\\phi`],
   [`-s_\\theta`, `c_\\theta s_\\phi`, `c_\\theta c_\\phi`]].map(r => r.map((e, j) => cR(j, e)).join('&')).join('\\\\') + '\\end{bmatrix}');
const texQ = T('q=\\Big(\\cos\\tfrac{\\cwarn{\\alpha}}{2},\\ \\sin\\tfrac{\\cwarn{\\alpha}}{2}\\,\\cacc{\\mathbf n}\\Big),\\quad \\|q\\|=1') +
  T(`\\cacc{\\mathbf n}=(${N0.map(v => v.toFixed(2)).join(',\\,')}),\\ \\cwarn{\\alpha}=${K.deg(A0).toFixed(1)}^\\circ\\ \\Rightarrow\\ q=(${Q0.map(v => v.toFixed(3)).join(',\\,')})`);
const texLock = T('\\theta=90^\\circ:\\quad R=\\begin{bmatrix}0&-\\sin(\\psi-\\phi)&\\cos(\\psi-\\phi)\\\\0&\\cos(\\psi-\\phi)&\\sin(\\psi-\\phi)\\\\-1&0&0\\end{bmatrix}');

el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>世界坐标和机身坐标各钉在哪？IMU 的读数为什么要换算？</li>
<li>PX4 的 NED / FRD 和 ROS 的 ENU / FLU 差在哪，怎么换？</li>
<li>欧拉角、旋转矩阵、四元数各用在哪？万向锁是什么？</li>
</ol></div>
<p class="assume"><b>接着前两章：</b>第 0 章说状态估计要算出飞机的<b>姿态</b>（机身朝哪、歪了多少）；第 1 章说 IMU 装在飞控板上、跟着机身转。这一章讲：姿态怎么用数字写下来。封面右下角的小圆表叫<b>姿态仪</b>：上半是天、下半是地，中间的线是地平线，飞机一歪，地平线就反着歪。</p>
<p class="try"><b>先修：</b><a href="#c0">第 0 章</a>（全貌）、<a href="#c1">第 1 章</a>（IMU 装在机身上）。</p>
${K.more('展开：三维模型说明', `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放；电机比真机的 2216 大一号，只用来看朝向。机身三根轴按 PX4 的 FRD 画（x 前、y 右、z 下），地面上的是 NED 世界轴（北、东）。右下角的小仪表是“姿态仪”，飞行员看的就是它。</p>`)}

<h2>两套坐标：地上的和机上的</h2>
<p class="lead1"><b>坐标系</b> = 一个原点 + 三根互相垂直的轴，像三把钉在一起的尺子。世界坐标钉在地上不动；机身坐标钉在飞机上，跟着飞机转。IMU 测的是机身轴上的量。</p>
<div id="stWB"></div>
<p>同一根箭头（比如推力），用机身的尺子量是一组数，用世界的尺子量是另一组数。<b>向量</b>就是这样一根有方向、有长短的箭头，写成沿三根轴的三个数（叫<b>分量</b>）。两套尺子之间差的那个“转动”就是<b>姿态</b>；把姿态写成一张 3 × 3 的数表 R（叫<b>旋转矩阵</b>，后面专门讲），机身里的箭头 v<sub>B</sub> “乘上” R，就得到世界里的同一根箭头 v<sub>W</sub>：</p>
<div class="formula" id="fWB">${texWB}</div>
<p class="assume">下标 W = World（世界），B = Body（机身）。鼠标放到公式的字母上，图里对应的轴会亮。</p>
${K.more('展开：细说两套坐标', `<p><b>世界坐标系</b>原点通常取起飞点，三根轴不动，用来说位置和速度。<b>机身坐标系</b>原点在飞机重心附近，三根轴跟着机身转。IMU（惯性测量单元：陀螺仪 + 加速度计）焊在飞控板上，所以陀螺仪测“绕机身三根轴转多快”，加速度计测“沿机身三根轴的分量”。两套轴之间差的那个“转动”，就是姿态；有了它（写成矩阵 R），机身里的向量 v<sub>B</sub> 乘上 R 就成了世界里的 v<sub>W</sub>。</p>`)}

<h2>ENU 和 NED：同一方向两个数</h2>
<p class="lead1">世界坐标的三根轴怎么摆，有两种习惯。ROS（机器人操作系统，机器人领域最常用的软件框架）用 <b>ENU</b>：x 东、y 北、z 上。PX4 用 <b>NED</b>：x 北、y 东、z 下。同一个方向，两边写出来的数不一样。</p>
<p>机头在水平面上朝哪，用<b>偏航角</b> ψ（希腊字母，读“普赛”）表示。ENU 里从东量起、逆时针为正；NED 里叫<b>航向</b> ψ′，从北量起、顺时针为正。拖动图里任一边的橙色机头试试。</p>
<div id="enu"></div>
<p>所以换算是：航向 = 90° − 偏航；位置、速度这类向量把 x、y 对调，z 变号（“上”变成“下”）：</p>
<div class="formula">${texENU}</div>
<div id="pENU"></div>
${K.more('展开：两套世界坐标的来历', `<p><b>ENU</b>（East-North-Up）是 ROS（机器人操作系统）的标准（REP 103），Gazebo 也这样摆。<b>NED</b>（North-East-Down）是航空导航和 PX4（跑在飞控板上的开源飞控软件，第 6 章细讲）的标准，偏航（航向）从正北量起、顺时针为正。ENU 本来指“地球表面某一点的切平面”上的东、北、上三根轴，见下图。读别人的代码或日志时，先查清它用哪一套。</p>` +
  img('commons_ECEF_ENU_Longitude_Latitude_relationships.svg', 'ECEF 与 ENU 坐标的关系', '图：Mike1024，public domain，via Wikimedia Commons', 380))}

<h2>机身轴：FLU 和 FRD</h2>
<p class="lead1">机身的三根轴也有两种摆法。<b>FLU</b> = 前（Front）、左（Left）、上（Up），本课程和 ROS 用它。<b>FRD</b> = 前、右（Right）、下（Down），PX4 用它（和 NED 一样 z 朝下）。两者只差一个“绕机头转半圈”。点按钮看它转。</p>
<div id="flip"></div>
<p>转半圈后，x（机头）不变，y 和 z 都反了方向，所以机身里的向量这样换：</p>
<div class="formula">${T('(x,\\,y,\\,z)_{\\text{FLU}} \\;\\to\\; (x,\\,-y,\\,-z)_{\\text{FRD}}')}</div>
${K.more('展开：换算表和推导（含欧拉角，学完下一页再看）', `<div class="tblwrap"><table class="tbl">
<tr><th></th><th>本课程 / ROS</th><th>PX4</th><th>换算</th></tr>
<tr><td>世界</td><td>ENU</td><td>NED</td><td>(x, y, z) → (y, x, −z)</td></tr>
<tr><td>机身</td><td>FLU</td><td>FRD</td><td>(x, y, z) → (x, −y, −z)</td></tr>
<tr><td>偏航 / 俯仰 / 滚转</td><td>ψ, θ（+ 低头）, φ</td><td>ψ′, θ′（+ 抬头）, φ′</td><td>ψ′ = 90° − ψ，θ′ = −θ，φ′ = φ</td></tr>
</table></div>
<p>欧拉角（偏航 ψ、俯仰 θ、滚转 φ）下一页讲；这里先把换算公式列全，下一页之后再回来看：</p>${texPRD}<p>把 ENU/FLU 下的旋转矩阵 R 换成 NED/FRD 下的 R′ = P·R·D：P 把世界坐标的 x、y 对调、z 变号，D 把机身的 y、z 变号。再按同样的“偏航 → 俯仰 → 滚转”顺序从 R′ 读出三个角，就得到上式（我们用 2000 个随机姿态在 node 里核对过，误差为 0）。滚转不变，是因为两套机身坐标的 x 轴都朝前，y、z 同时反号，“右侧向下”在两边都是正的。本课程的二维图用 ENU / FLU，三维模型和“动手”一节用 PX4 的约定。</p>`)}

<h2>欧拉角：依次转三次</h2>
<p class="lead1">姿态最直观的写法：从“放平”开始，先转头（<b>偏航</b> ψ），再低头或抬头（<b>俯仰</b> θ，读“西塔”），最后左右歪（<b>滚转</b> φ，读“斐”）。这三个角合称<b>欧拉角</b>（Euler，数学家的名字）。点卡片一步步转。</p>
<p class="assume">右边的姿态仪：上半是天、下半是地，中间的线是地平线；下方的刻度带是航向。这里的角度按 PX4 的约定：俯仰正值 = 抬头，所以低头写成 −15°（本课程的 ENU / FLU 正好反过来，低头为正，后面的数字例子会用到）。</p>
<div id="stEul"></div>
<p>每一次转动都可以写成一个旋转矩阵，按顺序乘起来就是总的姿态 R。R<sub>z</sub>(ψ) 表示“绕 z 轴转 ψ 角”，其余同理：</p>
<div class="formula">${texEul}</div>
${K.more('展开：转动顺序也是约定；三步分开画', `<p>先转哪个、后转哪个，以及角度从哪个方向算起，都是约定，不同软件可能不同。这里用飞行器最常见的“偏航 → 俯仰 → 滚转”（Z-Y-X）顺序，PX4 也是这个顺序。顺序换了，同样三个数会得到不同的姿态。下面两张图：本课程约定下三步分开画，以及教科书常见的 z-y′-x″ 示意。</p>` +
  K.fig(figEuler, '从“放平、机头朝东”开始依次转三次（ENU / FLU 约定）。') +
  img('commons_Taitbrianzyx.svg', 'Tait-Bryan z-y′-x″ 转角示意', '图：Juansempere，CC BY 3.0，via Wikimedia Commons', 380))}

<h2>旋转矩阵：三列 = 三根轴</h2>
<p class="lead1">欧拉角是三个角度；同一个姿态还有两种写法。先看<b>旋转矩阵</b> R：把机身三根轴在世界里的方向，竖着排成三列。</p>
<div id="stRQ"></div>
${K.fig(figMat, '例子：偏航 30°、俯仰 15°（低头）。第一列 = 机头朝哪，第三列 = 机身上方（推力方向）朝哪，每列三个数是东、北、上三个分量。', 'narrow')}
<p><b>矩阵</b>就是排成方阵的一组数。“R 乘向量 v”的意思是：用 v 的三个数当权重，把 R 的三列加起来。比如推力在机身里是 (0, 0, T)，乘上 R 就只剩“T × 第三列”，也就是推力在世界里的方向和大小（第 3、4 章一直用）。</p>
${K.more('展开：R 的完整公式', `<p>把三次转动乘出来，R 的每一项都是 ψ、θ、φ 的正弦、余弦组合；c、s 是 cos、sin 的缩写（c<sub>ψ</sub> = cos ψ）。鼠标放到某一列上，上面图里的对应数字会亮。这个展开式在 node 里和三个矩阵逐个相乘的结果核对过。</p><div class="formula" id="fR">${texR}</div>`)}

<h2>四元数：绕一根轴转一次</h2>
<p class="lead1">上一页卡片 2 里看到：从放平开始，绕橙色轴 n 一次转 ${K.deg(A0).toFixed(1)}°，就到了同一个姿态。任何姿态都能这样“一步到位”。<b>四元数</b> q 就是把这根轴和这个角打包成 4 个数。</p>
<div class="formula">${texQ}</div>
<p class="assume">α = 转过的角，n = 转轴方向（三个数，长度为 1）。第一个数是 cos(α/2)，后三个是 sin(α/2) 乘 n。为什么用半角 α/2，入门时记住就行。四个数的平方和总是 1（‖q‖ = 1 就是这个意思）。q 和 −q 表示同一个姿态（−q 等于多转一整圈），所以代码里常约定第一个数 w ≥ 0。</p>
<div class="tblwrap"><table class="tbl">
<tr><th>三种写法</th><th>几个数</th><th>万向锁（下一页）</th><th>谁在用</th></tr>
<tr><td>欧拉角</td><td>3</td><td>有</td><td>人看：遥控器、地面站、日志显示</td></tr>
<tr><td>旋转矩阵</td><td>9</td><td>无</td><td>推导：把机身里的向量换到世界里（第 3、4 章）</td></tr>
<tr><td>四元数</td><td>4</td><td>无</td><td>程序：PX4 内部计算、姿态估计（第 5 章）</td></tr>
</table></div>
${K.more('展开：四元数的细节', `<p>四元数只用 4 个数（矩阵要 9 个），没有万向锁，两个姿态之间也好插值（取中间的姿态）；缺点是人眼看不懂，所以显示给人看时再换成欧拉角。−q 对应“绕 n 转 α + 360°”，多转一整圈，结果一样。（注意：绕 −n 转 −α 得到的还是 q 本身，不是 −q。）四元数的排序也有两种：(w, x, y, z) 和 (x, y, z, w)，PX4、MuJoCo 用前者，ROS 消息和一些库用后者。上面的 q 按本课程的 ENU / FLU 算；三维图里的转轴 n 按 NED 画。</p>`)}

<h2>万向锁：写法的毛病</h2>
<p class="lead1">欧拉角有个毛病：俯仰到 90°（机头朝正上或正下）时，偏航和滚转变成绕同一根轴转，三个数只剩两个有用。这叫<b>万向锁</b>。</p>
<div class="figrow">
${img('gimbal_xyz.gif', '三个环的万向节转到两环重合', '万向节：三个套在一起的环，各绕一根轴转。中间那个环转到 90° 时，外环和内环的转轴重合了。图：Lars H. Rohwedder，public domain，via Wikimedia Commons', 220)}
<div id="jumpBox"></div>
</div>
<p>用数字说：俯仰 = 90° 时，(偏航, 滚转) = (30°, 0°) 和 (60°, 30°) 算出完全一样的 R，只有两者之差起作用。所以在 90° 附近，机身只转一点点，算出来的欧拉角却可能大跳（右图）。拿欧拉角做计算的程序会跟着跳，所以<b>飞控内部用四元数或旋转矩阵</b>；平常悬停和巡航时俯仰离 90° 很远，给人看欧拉角没问题。</p>
${K.more('展开：公式和示意图', `<div class="formula">${texLock}</div>` + K.fig(figLock, '俯仰 90° 时，偏航轴和滚转轴重合。丢掉自由度的是这种写法，飞机照样能往任何方向转。') +
  `<p>右上图用同样的矩阵算：机身绕东西方向的轴只转 2°，从俯仰 89° 开始，欧拉角里的偏航和滚转各跳 ${J(89).toFixed(0)}°。拿欧拉角做计算的程序会跟着跳，所以飞控内部用四元数或旋转矩阵。正常悬停和巡航时俯仰离 ±90° 很远，所以人看欧拉角没问题。上面的公式（ENU 约定、Z-Y-X 顺序）在 node 里和逐个矩阵相乘的结果核对过。</p>`)}

<h2>用数字走一遍</h2>
<p class="lead1">把前面几页串起来：拿一个具体姿态（本课程 ENU 里偏航 30°、俯仰 15° 低头；PX4 里写成航向 60°、俯仰 −15°），一步步算出 R、推力在世界里的方向和四元数 q。点“下一步”。</p>
<div id="walk"></div>

<h2>动手：转动 X500</h2>
<div id="pDemo"></div>
<div id="d2"></div>

<h2>前后章与真实系统</h2>
<p class="lead1">本章的 R 和 q 后面每章都要用。真实系统里两套约定会碰头：ROS 2 和仿真用 ENU / FLU，PX4 用 NED / FRD，所以两边交换数据的地方（<b>接口</b>）要换算一次。</p>
${K.fig(figRel, '本章的 R 和 q，后面每章都要用。')}
<div id="stReal"></div>
${K.more('展开：PX4 和真机上的细节', `<ul>
<li><b>PX4</b>：所有内部消息默认用 NED / FRD；姿态存成四元数（消息 <span class="mono">vehicle_attitude</span> 的 q，顺序 w, x, y, z，表示从 FRD 机身到 NED 世界的转动）。地面站 QGroundControl 显示的滚转、俯仰、航向是从 q 换算出来的欧拉角。</li>
<li><b>真机上的 IMU</b>：飞机放平静止时，PX4 的加速度计读数约为 (0, 0, −9.8) m/s²（FRD 的 z 朝下；加速度计测的是“除重力以外的力”造成的加速度，桌面向上托着它）。</li>
<li><b>和 ROS 2 对接</b>：ROS 2 用 ENU / FLU。PX4 官方文档要求 ROS 2 节点自己转换，并提供 <span class="mono">px4_ros_com</span> 里的 <span class="mono">frame_transforms</span> 库。用 Gazebo 或 MuJoCo 搭仿真再接 PX4 时，在接口处换一次、内部统一一套，最不容易出错。</li>
</ul>` + img('px4_arch_fc_companion.svg', '飞控板和伴随计算机的连接', '图：PX4 User Guide，CC BY 4.0', 560))}
${K.ours('', '')}

<h2>小测验</h2>
<div id="q2"></div>

<h2>记住三件事 · 延伸阅读</h2>
<div id="tiles"></div>
<h3>延伸阅读</h3>
<ul class="refs">
<li>PX4 官方文档，ROS 2 User Guide：Frame conventions。<span class="mono">docs.px4.io/main/en/ros2/user_guide.html</span></li>
<li>T. Foote, M. Purvis，REP 103: Standard Units of Measure and Coordinate Conventions，ROS，2010。<span class="mono">ros.org/reps/rep-0103.html</span></li>
<li>J. Diebel，Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors，Stanford 技术报告，2006。</li>
<li>J. Solà，Quaternion kinematics for the error-state Kalman filter，arXiv:1711.02508，2017。</li>
<li>MuJoCo 官方文档，Modeling（坐标系与四元数 w, x, y, z 约定）。<span class="mono">mujoco.readthedocs.io</span></li>
</ul>
<p class="assume"><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。ENU 示意图：Mike1024，public domain。万向节动图：Lars H. Rohwedder，public domain（缩小）。Tait-Bryan 示意：Juansempere，CC BY 3.0。飞控与伴随计算机示意：PX4 User Guide，CC BY 4.0。以上图片内容均未修改。</p>`;
K.texAll(el);

/* ---------- page 0: hook — the X500 sways; a small artificial horizon mirrors it ---------- */
const hk = K.hook(el.querySelector('#hook'), { title: '第 2 章 · 坐标系与姿态', lead: '飞机朝哪？一把尺子钉在地上，一把钉在飞机上。',
  stats: [{ v: 2, label: '套坐标' }, { v: 3, label: '个欧拉角' }, { v: 4, label: '个数的四元数' }],
  visual: 'x500', model3d: { axes: true, world: true, spin: 6, bob: true, hud: st => `<span>航向 <b>${st.yaw.toFixed(0)}°</b> 俯仰 <b>${st.pitch.toFixed(0)}°</b> 滚转 <b>${st.roll.toFixed(0)}°</b></span>` } });
const hkVis = hk.el.querySelector('.hook-vis'); hkVis.style.position = 'relative';
const hkBox = K.box(hkVis, 'hk-hz'); hkBox.style.cssText = 'position:absolute;right:8px;bottom:34px;width:120px;pointer-events:none';
const hkHz = K.horizon ? K.horizon(hkBox, { size: 120 }) : null;
if (hk.viewer) { let t = 0; K.loop(dt => { if (!hkVis.offsetParent) return; t += dt; const r = 18 * Math.sin(t * 0.7), p = 12 * Math.sin(t * 0.5 + 1), y = 40 * Math.sin(t * 0.23);
  hk.viewer.set({ roll: r, pitch: p, yaw: y }); if (hkHz) hkHz.set(r, p, y); }); }

/* ---------- page 1: world vs body (stage) ---------- */
K.stage(el.querySelector('#stWB'), { title: '两套坐标', svg: figWB, steps: [
  { t: '<b>世界坐标</b>钉在地面（比如起飞点），三根轴不动。', on: '.w-axes' },
  { t: '<b>位置 p</b>：从世界原点量到飞机。', on: ['.w-axes', '.p-arr'], dot: '.p-arr line' },
  { t: '<b>机身坐标</b>钉在飞机上，飞机转，它也转。', on: ['.body', '.b-axes'], draw: '.b-axes line' },
  { t: '<b>IMU</b> 装在机身上：读数都是机身轴上的分量。', on: ['.b-axes', '.imu'] },
] });
K.link(el.querySelector('#fWB'), { vw: '.w-axes', vb: '.b-axes' });

/* ---------- page 2: ENU / NED with a draggable nose ---------- */
const enuBox = el.querySelector('#enu');
const enuFig = K.h(`<figure class="svgfig">${anim(enuSvg(60), 0.2, 0.1)}<figcaption>拖动任一边的橙色机头：两边是同一个方向，数字不同。</figcaption></figure>`);
enuBox.appendChild(enuFig);
const enuCtl = K.box(enuBox, 'controls');
const sH = K.slider(enuCtl, { id: 'c2-h', label: '机头方向（从北顺时针量）', min: 0, max: 359, step: 1, value: 60, fmt: v => v + '°', on: v => { enuFig.querySelector('svg').outerHTML = enuSvg(v); } });
let enuDrag = false;
const enuPick = e => { const sv = enuFig.querySelector('svg'), r = sv.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * 820, y = (e.clientY - r.top) / r.height * 256;
  const cx = x < 410 ? 200 : 610, h = Math.round((K.deg(Math.atan2(x - cx, -(y - 150))) + 360) % 360); sH.set(h % 360); };
enuFig.addEventListener('pointerdown', e => { enuDrag = true; enuFig.setPointerCapture(e.pointerId); enuPick(e); });
enuFig.addEventListener('pointermove', e => { if (enuDrag) enuPick(e); });
enuFig.addEventListener('pointerup', () => { enuDrag = false; });
enuFig.style.touchAction = 'none'; enuFig.style.cursor = 'grab';
K.predict(el.querySelector('#pENU'), { q: '机头朝正东。ENU 里偏航是 0°，PX4 显示的航向是多少？', options: ['0°', '90°', '−90°', '180°'], answer: 1,
  hint: 'PX4 的航向从正北量起、顺时针为正。', reveal: '<p>ψ′ = 90° − 0° = <b>90°</b>。上图已经转到正东。</p>', onReveal: () => sH.set(90) });

/* ---------- page 3: FLU -> FRD flip ---------- */
const flipBox = el.querySelector('#flip');
const flipFig = K.h(`<figure class="svgfig">${anim(flipSvg(0), 0.2)}<figcaption>x 轴不动，y、z 一起绕它转 180°。</figcaption></figure>`);
flipBox.appendChild(flipFig);
let flipA = 0, flipRaf = 0;
const flipTo = to => { cancelAnimationFrame(flipRaf); const a0 = flipA, t0 = performance.now(), dur = K.RM() ? 0 : 1200;
  const f = now => { const u = dur ? Math.min(1, (now - t0) / dur) : 1, e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2; flipA = a0 + (to - a0) * e;
    flipFig.querySelector('svg').outerHTML = flipSvg(flipA); if (u < 1) flipRaf = requestAnimationFrame(f); }; flipRaf = requestAnimationFrame(f); };
const flipBtns = K.box(flipBox, 'btnrow');
K.btn(flipBtns, '翻成 FRD（PX4）', () => flipTo(Math.PI), 'primary');
K.btn(flipBtns, '翻回 FLU', () => flipTo(0));

/* ---------- page 4: Euler angles step by step on the 3D model + artificial horizon ---------- */
const EUL = [[0, 0, 0], [60, 0, 0], [60, -15, 0], [60, -15, 20]];
let eulCur = [0, 0, 0], eulRaf = 0, eulV3 = null, eulHz = null;
function eulGo(k) { cancelAnimationFrame(eulRaf); const a = eulCur.slice(), b = EUL[k], t0 = performance.now(), dur = K.RM() ? 0 : 900;
  const f = now => { const u = dur ? Math.min(1, (now - t0) / dur) : 1, e = 1 - Math.pow(1 - u, 3); eulCur = a.map((v, i) => v + (b[i] - v) * e);
    if (eulV3) eulV3.set({ yaw: eulCur[0], pitch: eulCur[1], roll: eulCur[2] }); if (eulHz) eulHz.set(eulCur[2], eulCur[1], eulCur[0]);
    if (u < 1) eulRaf = requestAnimationFrame(f); }; eulRaf = requestAnimationFrame(f); }
const stE = K.stage(el.querySelector('#stEul'), { title: '依次转三次（PX4 的角度）', svg: '', steps: [
  { t: '<b>起点</b>：放平，机头朝北。' },
  { t: '<b>① 偏航</b> 0 → 60°：转头。姿态仪不动，航向带在走。' },
  { t: '<b>② 俯仰</b> 0 → −15°：低头。地平线往上移。' },
  { t: '<b>③ 滚转</b> 0 → 20°：右侧向下。地平线倾斜。' },
], onStep: k => eulGo(k) });
const eulFig = stE.el.querySelector('.stage-fig');
eulFig.style.cssText += ';display:flex;flex-wrap:wrap;gap:10px;align-items:center';
const eulBox = K.box(eulFig, 'eul3d'); eulBox.style.cssText = 'flex:2 1 260px;min-width:0';
eulV3 = K.drone3d(eulBox, { model: 'x500', axes: true, world: true, arrows: false, ratio: '4 / 3', view: { az: -2.3, el: 0.45, dist: 1.25 } });
const eulHb = K.box(eulFig, 'eulhz'); eulHb.style.cssText = 'flex:1 1 150px;min-width:0;max-width:190px';
eulHz = K.horizon(eulHb, { size: 170, heading: true });
eulGo(stE.i);

/* ---------- page 5: matrix and quaternion (3D model; card 2 shows the rotation axis n and turns the aircraft about it) ---------- */
const nNED = [N0[1], N0[0], -N0[2]];
let qLoop = null, rqV3 = null;
function rqGo(k) {
  if (qLoop) { qLoop.stop(); qLoop = null; }
  if (!rqV3) return;
  if (k === 0) { rqV3.arrow('n', null); rqV3.set({ yaw: E4[0], pitch: E4[1], roll: E4[2] }); return; }
  rqV3.arrow('n', { dir: nNED, frame: 'world', origin: [0, 0, 0], length: 0.5, color: 'warn', label: '转轴 n' });
  let t = 0;
  const show = s => { const e = eul(toPX4(rod(N0, A0 * s))); rqV3.set({ yaw: e[0], pitch: e[1], roll: e[2] }); };
  if (K.RM()) { show(1); return; }
  qLoop = K.loop(dt => { if (!rqFig.offsetParent) return; t += dt; show(Math.min(1, (t % 4) / 2.5)); });
}
const stRQ = K.stage(el.querySelector('#stRQ'), { title: '同一个姿态，两种写法', svg: '', steps: [
  { t: '<b>矩阵</b>：机身三根轴（红 x、蓝 y、青 z）在世界里的方向，排成三列。注意：三维图按 PX4 的约定画（y 朝右、z 朝下，航向 60°、俯仰 −15°）；下面的矩阵按本课程的 ENU / FLU 算（偏航 30°、俯仰 15°）。是同一个姿态，只是尺子不同。' },
  { t: '<b>四元数</b>：从放平开始，绕橙色轴 n 一次转 ' + K.deg(A0).toFixed(1) + '°，就到同一个姿态（下一页细讲）。' },
], onStep: k => rqGo(k) });
const rqFig = stRQ.el.querySelector('.stage-fig');
rqV3 = K.drone3d(rqFig, { model: 'x500', axes: true, world: true, arrows: false, ratio: '16 / 10', view: { az: -2.3, el: 0.45, dist: 1.3 },
  hud: st => `<span>航向 ${st.yaw.toFixed(0)}° 俯仰 ${st.pitch.toFixed(0)}° 滚转 ${st.roll.toFixed(0)}°（PX4）</span>` });
rqGo(stRQ.i);
K.link(el.querySelector('#fR'), { c0: '.mc0', c1: '.mc1', c2: '.mc2' });

/* ---------- page 6: gimbal-lock jump plot with a slider ---------- */
const jb = el.querySelector('#jumpBox'); jb.style.cssText = 'flex:2 1 320px;min-width:0';
const jFig = K.h(`<figure class="svgfig">${figJump}<figcaption>横轴：飞机原来的俯仰角；纵轴：机身再转 2° 后，欧拉角里的偏航变了多少。试一试：把滑块从 0° 慢慢拖到 89°。</figcaption></figure>`); jb.appendChild(jFig);
if (K.glow) K.glow(jFig.querySelector('svg'));
const jRo = K.box(jb, 'readout');
const jSet = p => { const sv = jFig.querySelector('svg'), v = sv.querySelector('.jm-v'), c = sv.querySelector('.jm-c');
  v.setAttribute('x1', PX(p)); v.setAttribute('x2', PX(p)); c.setAttribute('cx', PX(p)); c.setAttribute('cy', PY(J(p)));
  jRo.innerHTML = `<span>起始俯仰 <b>${p}°</b></span><span>机身只转 <b>2°</b></span><span>欧拉角的偏航跳了 <b class="${J(p) > 10 ? 'hot' : ''}">${J(p).toFixed(1)}°</b></span>`; };
K.slider(K.box(jb, 'controls'), { id: 'c2-jp', label: '起始俯仰', min: 0, max: 89, step: 1, value: 60, fmt: v => v + '°', on: jSet });
jSet(60);

/* ---------- page 7: walkthrough ---------- */
K.steps(el.querySelector('#walk'), { title: '偏航 30°、俯仰 15°、滚转 0（ENU）= PX4 的 60°、−15°、0', steps: [
  { svg: wv(I3, ['', '', ''], mat(470, 80, I3, { head: 1 }) + S.text(570, 200, '放平、机头朝东：R = 单位矩阵', 'sv-s')),
    t: '<b>起点</b>：放平、机头朝东（ENU 里偏航 0）。机身三根轴和世界三根轴重合，R 是<b>单位矩阵</b>：对角线是 1、其余是 0，意思是“没转”。' },
  { svg: wv(Rz30, ['x_b 机头', '', ''], mat(470, 80, Rz30, { head: 1, cols: [0] }) + vec(470, 200, '机头', col(Rz30, 0), 'sv-n')),
    t: '<b>偏航 30°</b>：绕竖直轴转头。机头变成 (cos30°, sin30°, 0) = <b>(0.87, 0.50, 0)</b>，朝东偏北。这就是 R 的第一列。' },
  { svg: wv(R0, ['x_b 机头', '', 'z_b 上方'], mat(470, 80, R0, { head: 1, cols: [0, 2], hc: 2 }) + vec(470, 200, '机身上方', col(R0, 2), 'sv-n')),
    t: '<b>俯仰 15°（低头）</b>：机头往下压，变成 <b>(0.84, 0.48, −0.26)</b>；机身正上方跟着往前倒，变成 <b>(0.22, 0.13, 0.97)</b>。竖直分量 0.97 就是 cos15°。' },
  { svg: wv(R0, ['x_b', 'y_b', 'z_b'], mat(470, 80, R0, { head: 1, hc: 2 }) + S.text(570, 200, '滚转 0，左侧轴只被偏航转过：(−0.50, 0.87, 0)', 'sv-s')),
    t: '<b>整个 R</b>：三列分别是机头、左侧、机身上方。' },
  { svg: bodyFig,
    t: '<b>机身 → 世界</b>：推力在机身坐标里永远是 (0, 0, T)，乘 R 时只用上第三列：世界里的推力 = T × R 的第三列。想保持高度，竖直分量要等于重量 2.74 × 9.81 = 26.9 N，所以 T = 26.9 / 0.97 = <b>' + Tn.toFixed(1) + ' N</b>。乘上 R，世界里是 <b>(' + Fv.map(v => v.toFixed(1)).join(', ') + ') N</b>，水平还剩 <b>' + Fh.toFixed(1) + ' N</b>。IMU 的读数也是这样乘 R 换到世界里的。' },
  { svg: quatFig,
    t: '<b>换成四元数</b>：同一个姿态也等于绕轴 (' + N0.map(v => v.toFixed(2)).join(', ') + ') 转 <b>' + K.deg(A0).toFixed(1) + '°</b>，打包成 q = <b>(' + Q0.map(v => v.toFixed(3)).join(', ') + ')</b>。只用 4 个数，平方和是 1。' },
  { svg: nedFig,
    t: '<b>换到 PX4 的 NED / FRD</b>：推力向量 x、y 对调、z 变号，成了 <b>(' + Fned.map(v => v.toFixed(2)).join(', ') + ') N</b>（z 是负的，因为“向上”在 NED 里是 −z）；欧拉角变成航向 <b>' + E4[0].toFixed(0) + '°</b>、俯仰 <b>' + E4[1].toFixed(0) + '°</b>、滚转 0。在 PX4 的日志里你会看到的是这组数。' },
] });

/* ---------- page 8: demo — instrument panel ---------- */
const d = K.demo(el.querySelector('#d2'), '动手', '转动一架三维的 X500',
  '滑块用 PX4 的约定（日志里看到的就是这组数），默认值就是上一节例子的姿态。');
const row = K.box(d, 'pn-row'); row.style.cssText = 'display:flex;flex-wrap:wrap;gap:12px;align-items:stretch';
const v3box = K.box(row, 'pn-3d'); v3box.style.cssText = 'flex:3 1 360px;min-width:0';
const v3 = K.drone3d(v3box, { model: 'x500', axes: true, world: true, arrows: false, ratio: '4 / 3' });
const side = K.box(row, 'pn-side'); side.style.cssText = 'flex:1 1 220px;min-width:0;display:flex;flex-direction:column;gap:10px;align-items:center';
const hz = K.horizon(side, { size: 210, heading: true });
const lockLamp = K.h('<div class="lock-lamp" style="font:700 13px var(--f-mono);letter-spacing:.08em;padding:4px 10px;border-radius:6px;border:1.5px solid var(--bad);color:var(--bad);opacity:.18;transition:opacity .2s">万向锁</div>');
side.appendChild(lockLamp);
const tl = K.telemetry(d, [
  { key: 'y', label: '航向 ψ′', unit: '°', fmt: v => v.toFixed(0) }, { key: 'p', label: '俯仰 θ′', unit: '°', fmt: v => v.toFixed(0), warn: v => Math.abs(v) >= 89 ? 'bad' : Math.abs(v) > 70 ? 'warn' : '' },
  { key: 'r', label: '滚转 φ′', unit: '°', fmt: v => v.toFixed(0) }]);
const info = K.box(d, 'formula', ''); info.style.fontSize = '14px';
const ctl = K.box(d, 'controls');
const sY = K.slider(ctl, { id: 'c2-y', label: '航向 ψ′（从北顺时针）', min: -180, max: 180, step: 1, value: 60, fmt: v => v + '°', on: upd });
const sP = K.slider(ctl, { id: 'c2-p', label: '俯仰 θ′（正值机头向上）', min: -90, max: 90, step: 1, value: -15, fmt: v => v + '°', on: upd });
const sR = K.slider(ctl, { id: 'c2-r', label: '滚转 φ′（正值右侧向下）', min: -180, max: 180, step: 1, value: 0, fmt: v => v + '°', on: upd });
const br = K.box(ctl, 'btnrow');
K.btn(br, '放平、机头朝北', () => { sY.set(0); sP.set(0); sR.set(0); });
K.btn(br, '回到例子的姿态', () => { sY.set(60); sP.set(-15); sR.set(0); });
K.btn(br, '俯仰 90°', () => sP.set(90), 'primary');
K.box(d, 'try', '<b>试一试</b>① 点“俯仰 90°”，右边的“万向锁”灯会亮；再分别拖滚转和航向：机身是不是做了同一个动作？② 点“回到例子的姿态”，下面的 R 和 q 应该和上一节算的一样。③ 只拖航向，看姿态仪下方的航向带怎么走。');
const f2 = v => (v >= 0 ? '&nbsp;' : '') + v.toFixed(2);
function upd() {
  if (v3) v3.set({ yaw: sY.v, pitch: sP.v, roll: sR.v });
  if (hz) hz.set(sR.v, sP.v, sY.v);
  /* PX4 angles -> this chapter's ENU / FLU angles: psi = 90 - psi', theta = -theta', phi = phi' */
  const ye = wrap180(90 - sY.v), pe = -sP.v, re = sR.v, R = eulR(ye, pe, re), Q = quat(R);
  const lock = Math.abs(sP.v) >= 89;
  lockLamp.style.opacity = lock ? '1' : '.18';
  tl.set({ y: sY.v, p: sP.v, r: sR.v });
  info.innerHTML = `<div style="color:var(--soft);font-family:var(--f-body)">同一个姿态，本课程的 ENU / FLU：偏航 ψ = ${ye.toFixed(0)}°，俯仰 θ = ${pe.toFixed(0)}°，滚转 φ = ${re.toFixed(0)}°。旋转矩阵 R：</div>
<div style="display:grid;grid-template-columns:repeat(3,auto);gap:2px 18px;justify-content:start;margin:6px 0 2px">
<span style="color:var(--bad)">x_b 机头</span><span>y_b 左</span><span style="color:var(--b)">z_b 推力</span>
${[0, 1, 2].map(i => [0, 1, 2].map(j => `<span>${f2(R[i][j])}</span>`).join('')).join('')}</div>
<div style="margin-top:6px"><span style="color:var(--soft);font-family:var(--f-body)">四元数 q = (w, x, y, z)：</span>(${Q.map(f2).join(', ')})</div>
${lock ? '<div style="margin-top:8px;color:var(--bad);font-family:var(--f-body);font-weight:600">万向锁：俯仰 +90° 时只有“航向 − 滚转”有意义，−90° 时只有“航向 + 滚转”有意义。</div>' : ''}`;
}
upd();
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只演示几何上的旋转怎么表示，没有任何动力学和控制。滑块是 PX4（NED / FRD）的欧拉角，顺序“航向 → 俯仰 → 滚转”；下面的 R 和 q 先换成本课程的 ENU / FLU（ψ = 90° − ψ′、θ = −θ′、φ = φ′）再算。三维模型是 PX4 仿真用的 x500（电机离中心 0.246 m），只用来看朝向。浏览器不支持 WebGL 时只显示数字。');
K.predict(el.querySelector('#pDemo'), { q: '把俯仰拉到 90° 后，分别拖滚转和拖航向，机身会怎样？', options: ['做两个不同的动作', '做同一个动作', '卡住，不能再转'], answer: 1,
  hint: '俯仰 90° 时机头朝上，想想偏航轴和滚转轴现在指向哪里。',
  reveal: '<p>两根转轴重合了，所以拖哪个都是同一个转动：这就是<b>万向锁</b>。下面的实验已经把俯仰拉到 90°，自己试试。</p>', onReveal: () => sP.set(90) });

/* ---------- page 9: the conversion in a real system ---------- */
K.stage(el.querySelector('#stReal'), { title: '接 ROS 2 时', svg: figReal, steps: [
  { t: '<b>ROS 2 / 仿真</b>：ENU / FLU。', on: '.n-ros' },
  { t: '<b>接口处</b>（两个程序交换数据的地方）换一次：世界里的量 (x, y, z) → (y, x, −z)；机身里的量 (x, y, z) → (x, −y, −z)。', on: ['.n-cv', '.a1'], dot: '.a1 line' },
  { t: '<b>PX4</b>：内部全用 NED / FRD 和四元数，它不替你换。', on: ['.n-px4', '.a2'], dot: ['.a1 line', '.a2 line'] },
] });

/* ---------- page 10: quiz ---------- */
K.quiz(el.querySelector('#q2'), 'c2', [
  { q: '飞机静止悬停、机身倾斜着，IMU 里的加速度计读到的三个数是在哪个坐标系里的分量？', o: ['世界坐标系（东、北、上）', '机身坐标系：沿机身三根轴的分量', '地面站的屏幕坐标', '取决于 GPS'], a: 1,
    e: 'IMU 焊在飞控板上，跟着机身一起转，所以读数天然是机身轴上的分量。它自己不知道东南西北，所以不是世界坐标；要变成世界里的量，得乘上姿态 R。' },
  { q: '旋转矩阵 R 的第三列代表什么？', o: ['机头方向', '机身 z 轴在世界里的方向，也就是推力方向（FLU 约定）', '重力方向', '速度方向'], a: 1,
    e: '每一列是机身一根轴在世界坐标里的方向。机头方向是第一列，不是第三列。第三列是机身 z 轴；按 FLU 约定 z 朝上，推力就沿着它（PX4 的 FRD 里 z 朝下，推力沿 −z）。' },
  { q: '一个速度在 ENU 里是 (东 3, 北 1, 上 2) m/s，PX4 的 NED 里写成什么？', o: ['(3, 1, 2)', '(1, 3, −2)', '(3, 1, −2)', '(−1, −3, 2)'], a: 1,
    e: 'NED 的 x 是北、y 是东、z 朝下：x、y 对调，z 变号，得到 (1, 3, −2)。(3, 1, −2) 只把 z 变了号，忘了 x、y 对调。' },
  { q: '在 ENU 约定里机头朝东偏北 30°（偏航 30°）。PX4 显示的航向是多少？', o: ['30°', '60°', '−30°', '120°'], a: 1,
    e: 'PX4 的航向从正北量起、顺时针为正：ψ′ = 90° − 30° = 60°。答 30° 是忘了换算：ENU 的 30° 是从东往北量的。' },
  { q: '欧拉角的俯仰到 90° 时会出什么问题？', o: ['角度超出范围报错', '偏航和滚转变成绕同一根轴转，这种写法丢掉一个自由度（万向锁）', '四元数失效', '飞机就不能再转了'], a: 1,
    e: '这时三个角度只剩两个有用；附近机身稍微一转，角度数值就可能剧烈变化。丢自由度的是写法，不是飞机：飞机照样能往任何方向转，所以“不能再转”不对；飞控内部用四元数就没有这个问题。' },
  { q: '四元数 q 和 −q 是什么关系？', o: ['方向相反的两个姿态', '同一个姿态', '一个是另一个的倒数', '没有关系'], a: 1,
    e: '−q 相当于绕 n 转 α + 360°，多转一整圈，姿态不变，所以不是“相反的姿态”。代码里常约定 w ≥ 0，避免两种写法来回跳。' },
]);

/* ---------- page 11: tiles ---------- */
K.tiles(el.querySelector('#tiles'), [
  { icon: 'axis-x', title: '姿态 = 两套坐标之间的转动', text: '世界坐标钉在地上，机身坐标钉在飞机上；IMU 测的是机身轴上的量。' },
  { icon: 'compass', title: 'PX4 用 NED / FRD', text: '(x, y, z) → (y, x, −z)，ψ′ = 90° − ψ，俯仰变号。' },
  { icon: 'cpu', stat: { v: 4, unit: '个数' }, title: '欧拉角给人看，四元数给程序', text: '矩阵给推导（第三列 = 推力方向）；欧拉角会万向锁。' },
  { title: 'IMU 装在机身上', text: '它的读数为什么要乘 R，回顾第 1 章。', href: '#c1', go: '回顾第 1 章' },
]);
} });
