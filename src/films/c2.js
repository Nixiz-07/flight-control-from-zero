/* 第 2 章 · 坐标系与姿态表示 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c2film.md).
   Content source: src/c2.js (verified numbers, readability-reviewed text, demo, quiz), tests_basics/c23/conv.js; template: src/films/c3.js.

   Two conventions meet in this chapter and are named wherever both appear:
     flat figures and formulas = ENU world (x east, y north, z up) + FLU body (x nose, y left, z up), the course / ROS convention,
       yaw psi anticlockwise from east, pitch theta + = nose DOWN, order yaw -> pitch -> roll (Z-Y-X);
     the 3D stage and the demo sliders = PX4: NED world (x north, y east, z down) + FRD body (x nose, y right, z down),
       heading psi' clockwise from north, pitch theta' + = nose UP.   psi' = 90 - psi, theta' = -theta, phi' = phi.
   Worked example (recomputed in node, see storyboards/c2film.md): ENU/FLU psi 30 deg, theta 15 deg, phi 0 = PX4 60, -15, 0;
   R columns (0.84, 0.50, -0.26) / (-0.50, 0.87, 0) / (0.22, 0.13, 0.97); T = m g / cos 15 = 27.83 N, world thrust (6.24, 3.60, 26.88) N,
   horizontal 7.20 N; q = (0.958, -0.034, 0.126, 0.257) = rotation of 33.5 deg about n = (-0.12, 0.44, 0.89); NED thrust (3.60, 6.24, -26.88) N. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;
  const M = 2.74, W = M * K.g;
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto${/\.svg$/.test(file) ? ';background:#fff;border-radius:8px;padding:6px' : ''}"><figcaption>${credit}</figcaption></figure>`;
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;

  /* ---------- rotation helpers (the same matrices the demo uses) ---------- */
  const mm = (A, B) => A.map(r => [0, 1, 2].map(j => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
  const rz = a => [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];
  const ry = a => [[Math.cos(a), 0, Math.sin(a)], [0, 1, 0], [-Math.sin(a), 0, Math.cos(a)]];
  const rx = a => [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
  const eulR = (y, p, r) => mm(mm(rz(K.rad(y)), ry(K.rad(p))), rx(K.rad(r)));
  const apR = (R, p) => [0, 1, 2].map(i => R[i][0] * p[0] + R[i][1] * p[1] + R[i][2] * p[2]);
  const col = (R, j) => [R[0][j], R[1][j], R[2][j]];
  const n2 = v => (Math.abs(v) < 0.005 ? 0 : v).toFixed(2);
  const eul = R => [K.deg(Math.atan2(R[1][0], R[0][0])), K.deg(-Math.asin(K.clamp(R[2][0], -1, 1))), K.deg(Math.atan2(R[2][1], R[2][2]))];
  const PNED = [[0, 1, 0], [1, 0, 0], [0, 0, -1]], DFRD = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
  const toPX4 = R => mm(mm(PNED, R), DFRD);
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

  /* ---------- the worked example ---------- */
  const R0 = eulR(30, 15, 0), I3 = eulR(0, 0, 0), Rz30 = eulR(30, 0, 0);
  const Tn = W / Math.cos(K.rad(15)), Fv = col(R0, 2).map(v => v * Tn), Fh = Math.hypot(Fv[0], Fv[1]);
  const Fned = [Fv[1], Fv[0], -Fv[2]], E4 = eul(toPX4(R0));
  const Q0 = wQ(R0), A0 = 2 * Math.acos(Q0[0]), N0 = Q0.slice(1).map(v => v / Math.sin(A0 / 2));
  const nAuthor = [N0[1], N0[0], N0[2]];              /* rotation axis n in the stage's [forward(north), right(east), up] frame */
  const EX = { yaw: E4[0], pitch: E4[1], roll: E4[2] };   /* PX4 angles of the example: 60, -15, 0 */

  /* ---------- 2D figures (K.S) ---------- */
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

  /* figure: world frame vs body frame (ENU / FLU) */
  const prW0 = P3(46, 268, 58), prD = P3(270, 130, 84), Rwb = eulR(30, 15, 10);
  const figWB = S.svg(440, 340,
    g('w-axes', worldAxes(prW0, 1.3) + `<circle cx="46" cy="268" r="4" class="sv-fill-ink"/>` + S.text(20, 298, '世界坐标：钉在地面', 'sv-s', 'start')) +
    g('p-arr', `<line x1="50" y1="264" x2="262" y2="136" class="sv-l-warn" stroke-dasharray="5 4" marker-end="url(#AH-warn)"/>` + S.text(150, 236, '位置 p', 'sv-s warn', 'start')) +
    g('body', quad3(prD, Rwb)) + g('b-axes', axes3(prD, Rwb, 1, ['x_b 机头', 'y_b 左', 'z_b 上'])) +
    g('imu', `<rect x="258" y="118" width="24" height="24" rx="4" class="sv-fill-acc" opacity=".85"/>` + S.text(270, 162, 'IMU', 'sv-s acc') +
      S.text(200, 298, '陀螺仪：绕机身轴转多快', 'sv-s acc', 'start') + S.text(200, 320, '加速度计：沿机身轴的分量', 'sv-s acc', 'start')),
    '世界坐标系固定在地面，机身坐标系固定在飞机上');

  /* figure: ENU vs NED top view, compact (two panels of 280 units), nose heading h (deg from north, clockwise) */
  function topFrame(cx, title, sub, ned, h, cls) {
    const sa = K.rad(h - 90), hx = cx + 70 * Math.cos(sa), hy = 140 + 70 * Math.sin(sa);
    const psiE = wrap180(90 - h), psiN = wrap180(h);
    let b = S.text(cx, 22, title, 'sv-t') + S.text(cx, 42, sub, 'sv-s');
    const H = (c, lab) => `<line x1="${cx}" y1="140" x2="${cx + 88}" y2="140" class="sv-l-${c}" marker-end="url(#AH-${c})"/>` + S.text(cx + 92, 144, lab, 'sv-s ' + (c === 'bad' ? 'bad' : ''), 'start');
    const V = (c, lab) => `<line x1="${cx}" y1="140" x2="${cx}" y2="64" class="sv-l-${c}" marker-end="url(#AH-${c})"/>` + S.text(cx + 8, 76, lab, 'sv-s ' + (c === 'bad' ? 'bad' : ''), 'start');
    b += ned ? V('bad', 'x 北') + H('ink', 'y 东') : H('bad', 'x 东') + V('ink', 'y 北');
    b += `<circle cx="${cx}" cy="140" r="9" class="sv-l-b" style="stroke-width:1.6"/>` +
      (ned ? `<path d="M${cx - 6} 134 L${cx + 6} 146 M${cx + 6} 134 L${cx - 6} 146" class="sv-l-b" style="stroke-width:1.6"/>` + S.text(cx - 124, 178, 'z 下（指向地里）', 'sv-s b', 'start')
           : `<circle cx="${cx}" cy="140" r="3" class="sv-fill-b"/>` + S.text(cx - 124, 178, 'z 上（指向你）', 'sv-s b', 'start'));
    b += ned ? arcP(cx, 140, 40, -90, -90 + psiN, 'sv-l-warn') : arcP(cx, 140, 50, 0, -psiE, 'sv-l-warn');
    b += `<line x1="${cx}" y1="140" x2="${hx.toFixed(1)}" y2="${hy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/>` +
      `<circle cx="${hx.toFixed(1)}" cy="${hy.toFixed(1)}" r="10" class="sv-fill-warn" opacity=".25"/>` +
      S.text(hx + 20 * Math.cos(sa), hy + 20 * Math.sin(sa) + 4, '机头', 'sv-s warn', Math.cos(sa) > 0.3 ? 'start' : Math.cos(sa) < -0.3 ? 'end' : 'middle');
    return g(cls || '', b + S.text(cx, 214, (ned ? 'ψ′ = ' + psiN.toFixed(0) : 'ψ = ' + psiE.toFixed(0)) + '°', 'sv-big') +
      S.text(cx, 238, ned ? '航向：从北量起，顺时针为正' : '偏航：从东量起，逆时针为正', 'sv-s'));
  }
  const stk = () => window.innerWidth < 700;   /* phone: stack the two panels (a 280-unit-wide figure keeps the text readable) */
  const enuSvg = (h, plain) => stk()
    ? S.svg(280, 500, topFrame(140, 'ENU：x 东、y 北、z 上', 'ROS、Gazebo、本课程的图', false, h, plain ? '' : 'pE') +
        `<g transform="translate(0,250)"><line x1="10" y1="0" x2="270" y2="0" class="sv-l-grid"/>` + topFrame(140, 'NED：x 北、y 东、z 下', 'PX4、航空、导航', true, h, plain ? '' : 'pN') + '</g>',
        '俯视图（地图北朝上）：同一个机头方向，ENU 和 NED 的偏航角')
    : S.svg(560, 250,
    topFrame(140, 'ENU：x 东、y 北、z 上', 'ROS、Gazebo、本课程的图', false, h, plain ? '' : 'pE') +
    `<line x1="280" y1="18" x2="280" y2="244" class="sv-l-grid"/>` +
    topFrame(420, 'NED：x 北、y 东、z 下', 'PX4、航空、导航', true, h, plain ? '' : 'pN'),
    '俯视图（地图北朝上）：同一个机头方向，ENU 和 NED 的偏航角');

  /* figure: the matrix with hover-able columns */
  const figMat = S.svg(400, 190, mat(80, 56, R0, { head: 1, groups: 1 }) +
    S.text(200, 160, 'ψ = 30°、θ = 15°、φ = 0（ENU / FLU）', 'sv-s') + S.text(200, 180, '每一列 = 机身一根轴在世界里的方向', 'sv-s'), '旋转矩阵的三列');

  /* figure: walkthrough (ENU / FLU), 560 wide: sketch left, matrix right */
  const prWk = P3(120, 176, 90);
  const wv = (R, lab, right) => S.svg(560, 250, worldAxes(prWk, 1.2) + quad3(prWk, R) + axes3(prWk, R, 1, lab) + right, '数字例子：R 的三列');
  const vec = (x, y, name, v, cls) => S.text(x, y, name + ' = (' + v.map(n2).join(', ') + ')', cls || 'sv-t');
  const WALK = [
    { svg: wv(I3, ['', '', ''], mat(335, 70, I3, { head: 1 }) + S.text(436, 190, '放平、机头朝东', 'sv-s') + S.text(436, 210, 'R = 单位矩阵', 'sv-s')),
      cap: '<b>起点</b>：放平、机头朝东（ENU 里偏航 0）。机身三根轴和世界三根轴重合，R 是<b>单位矩阵</b>：对角线是 1、其余是 0，意思是“没转”。' },
    { svg: wv(Rz30, ['x_b 机头', '', ''], mat(335, 70, Rz30, { head: 1, cols: [0] }) + vec(436, 200, '机头', col(Rz30, 0), 'sv-n')),
      cap: '<b>偏航 30°</b>：绕竖直轴转头。机头变成 (cos30°, sin30°, 0) = <b>(0.87, 0.50, 0)</b>，朝东偏北。这就是 R 的第一列。' },
    { svg: wv(R0, ['x_b 机头', '', 'z_b 上方'], mat(335, 70, R0, { head: 1, cols: [0, 2], hc: 2 }) + vec(436, 200, '机身上方', col(R0, 2), 'sv-n')),
      cap: '<b>俯仰 15°（低头）</b>：机头往下压，变成 <b>(0.84, 0.48, −0.26)</b>；机身正上方跟着往前倒，变成 <b>(0.22, 0.13, 0.97)</b>。竖直分量 0.97 就是 cos15°。' },
    { svg: wv(R0, ['x_b', 'y_b', 'z_b'], mat(335, 70, R0, { head: 1, hc: 2 }) + S.text(436, 200, '滚转 0：左侧轴只被偏航转过', 'sv-s') + S.text(436, 220, '(−0.50, 0.87, 0)', 'sv-s')),
      cap: '<b>整个 R</b>：三列分别是机头、左侧、机身上方。' },
  ];

  /* figure: where the conversion happens in a real system */
  const figReal = S.svg(340, 330,
    g('n-ros', S.box(40, 10, 260, 66, 'ROS 2 / 仿真', 'ENU / FLU', 'b')) +
    g('n-cv', S.box(40, 132, 260, 66, '在接口处换一次', '(x, y, z) → (y, x, −z)', 'hl')) +
    g('n-px4', S.box(40, 254, 260, 66, 'PX4', 'NED / FRD，姿态存成 q', 'px')) +
    g('a1', S.arrow(170, 76, 170, 130, { c: 'acc' })) + g('a2', S.arrow(170, 198, 170, 252, { c: 'acc' })),
    '坐标换算发生在接口处');

  /* figure: gimbal-lock jump plot */
  const jump = []; for (let p = 0; p <= 89; p += 1) jump.push([p, Math.abs(eul(mm(rx(K.rad(2)), eulR(0, p, 0)))[0])]);
  const J = p => jump[p][1];
  const PX = v => 44 + v / 90 * (560 - 52), PY = v => (250 - 26) - v / 70 * (250 - 26 - 26);
  const figJump = S.svg(560, 250, S.plot(0, 0, 560, 250, { title: '机身只转 2°，欧拉角里的偏航跳了多少', x: [0, 90], y: [0, 70], xu: '°', yt: [0, 20, 40, 60],
    series: [{ pts: jump, c: 'bad' }] }).replace(/(<polyline [^>]*class=")/, '$1trace ') +
    `<line class="jm-v sv-l-warn" x1="${PX(60)}" y1="26" x2="${PX(60)}" y2="224" stroke-dasharray="3 3"/><circle class="jm-c sv-fill-bad" cx="${PX(60)}" cy="${PY(J(60))}" r="6"/>`,
    '俯仰越接近 90°，同样一个 2° 的小转动，在欧拉角里变化越大');

  /* ---------- formulas ---------- */
  const T = s => K.tex(s, { display: true });
  const texPRD = T("R' = P\\,R\\,D,\\quad P=\\begin{bmatrix}0&1&0\\\\1&0&0\\\\0&0&-1\\end{bmatrix},\\; D=\\begin{bmatrix}1&0&0\\\\0&-1&0\\\\0&0&-1\\end{bmatrix}") +
    T("\\psi'=90^\\circ-\\psi,\\quad \\theta'=-\\theta,\\quad \\phi'=\\phi");
  const cR = (j, s) => `\\q{c${j}}{${s}}`;
  const texR = T('R=\\begin{bmatrix}' +
    [[`c_\\psi c_\\theta`, `c_\\psi s_\\theta s_\\phi - s_\\psi c_\\phi`, `c_\\psi s_\\theta c_\\phi + s_\\psi s_\\phi`],
     [`s_\\psi c_\\theta`, `s_\\psi s_\\theta s_\\phi + c_\\psi c_\\phi`, `s_\\psi s_\\theta c_\\phi - c_\\psi s_\\phi`],
     [`-s_\\theta`, `c_\\theta s_\\phi`, `c_\\theta c_\\phi`]].map(r => r.map((e, j) => cR(j, e)).join('&')).join('\\\\') + '\\end{bmatrix}');
  const texLock = T('\\theta=90^\\circ:\\quad R=\\begin{bmatrix}0&-\\sin(\\psi-\\phi)&\\cos(\\psi-\\phi)\\\\0&\\cos(\\psi-\\phi)&\\sin(\\psi-\\phi)\\\\-1&0&0\\end{bmatrix}');
  /* the "same R at pitch 90" numbers (ENU / FLU, theta = 90 deg) */
  const La = eulR(30, 90, 0), Lb = eulR(60, 90, 30), Lc = eulR(0, 90, -30);
  const lockErr = Math.max(...La.flat().map((v, i) => Math.abs(v - Lb.flat()[i])), ...La.flat().map((v, i) => Math.abs(v - Lc.flat()[i])));

  /* ---------- demo: ENU / NED, drag the nose ---------- */
  function enuDemo(box, api) {
    const d = K.demo(box, '动手', '拖动机头：同一个方向，两个角', '');
    const fig = K.h(`<figure class="svgfig">${enuSvg(60, 1)}<figcaption>拖动任一边的橙色机头（或用下面的滑块）：两边是同一个方向，数字不同。</figcaption></figure>`);
    d.appendChild(fig);
    const ctl = K.box(d, 'controls');
    let seen = new Set();
    const sH = K.slider(ctl, { id: 'c2-h', label: '机头方向（从北顺时针量）', min: 0, max: 359, step: 1, value: 60, fmt: v => v + '°', on: v => {
      fig.querySelector('svg').outerHTML = enuSvg(v, 1);
      seen.add(v < 5 ? 'N' : Math.abs(v - 90) < 5 ? 'E' : '');
      if (seen.has('N') && seen.has('E')) api.done('看到了：正北时 ENU 偏航 90°、NED 航向 0°；正东时 ENU 偏航 0°、NED 航向 90°。');
    } });
    let drag = false;
    const pick = e => { const sv = fig.querySelector('svg'), r = sv.getBoundingClientRect(), vb = sv.viewBox.baseVal, x = (e.clientX - r.left) / r.width * vb.width, y = (e.clientY - r.top) / r.height * vb.height;
      const cx = vb.width < 400 ? 140 : x < 280 ? 140 : 420, yy = vb.width < 400 && y > 250 ? y - 250 : y, h = Math.round((K.deg(Math.atan2(x - cx, -(yy - 140))) + 360) % 360); sH.set(h % 360); };
    fig.addEventListener('pointerdown', e => { drag = true; fig.setPointerCapture(e.pointerId); pick(e); });
    fig.addEventListener('pointermove', e => { if (drag) pick(e); });
    fig.addEventListener('pointerup', () => { drag = false; });
    fig.style.touchAction = 'none'; fig.style.cursor = 'grab';
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '正北', () => sH.set(0)); K.btn(br, '正东', () => sH.set(90)); K.btn(br, '正南', () => sH.set(180)); K.btn(br, '正西', () => sH.set(270));
    K.box(d, 'assume', '<b>简化：</b>只看水平面上的机头方向（俯视图），不管俯仰和滚转。</b>');
  }

  /* ---------- demo: gimbal-lock jump ---------- */
  function jumpDemo(box, api) {
    const d = K.demo(box, '动手', '机身只转 2°，欧拉角跳多少', '');
    const fig = K.h(`<figure class="svgfig">${figJump}<figcaption>横轴：飞机原来的俯仰角（度）；纵轴：机身再转 2° 后，欧拉角里的偏航变了多少度。</figcaption></figure>`); d.appendChild(fig);
    if (K.glow) K.glow(fig.querySelector('svg'));
    const rd = K.box(d, 'readout');
    let hit = false;
    const set = p => { const sv = fig.querySelector('svg'), v = sv.querySelector('.jm-v'), c = sv.querySelector('.jm-c');
      v.setAttribute('x1', PX(p)); v.setAttribute('x2', PX(p)); c.setAttribute('cx', PX(p)); c.setAttribute('cy', PY(J(p)));
      rd.innerHTML = `<span>起始俯仰 <b>${p}°</b></span><span>机身只转 <b>2°</b></span><span>欧拉角的偏航跳了 <b class="${J(p) > 10 ? 'hot' : ''}">${J(p).toFixed(1)}°</b></span>`;
      if (p >= 85 && !hit) { hit = true; api.done('看到了：俯仰 ' + p + '° 时，机身只转 2°，欧拉角的偏航就跳了 ' + J(p).toFixed(0) + '°。'); } };
    K.slider(K.box(d, 'controls'), { id: 'c2-jp', label: '起始俯仰', min: 0, max: 89, step: 1, value: 60, fmt: v => v + '°', on: set });
    set(60);
    K.box(d, 'assume', '<b>简化：</b>这里用的是本课程的 ENU / FLU 欧拉角（偏航 → 俯仰 → 滚转），机身绕东西方向的轴转 2°；只算几何，不涉及飞行。');
  }

  /* ---------- demo: turn the X500 (PX4 angles); own 3D viewer on the plate ---------- */
  function attDemo(box, api) {
    const d = K.demo(box, '动手', '转动 X500：三个角、R 和 q', '');
    const row = K.box(d, 'pn-row'); row.style.cssText = 'display:flex;flex-wrap:wrap;gap:10px;align-items:stretch';
    const v3box = K.box(row, 'pn-3d'); v3box.style.cssText = 'flex:3 1 260px;min-width:0';
    const v3 = K.drone3d(v3box, { model: 'x500', axes: true, world: true, arrows: false, ratio: '16 / 10', view: { az: -2.3, el: 0.45, dist: 1.3 } });
    const side = K.box(row, 'pn-side'); side.style.cssText = 'flex:1 1 130px;min-width:0;display:flex;flex-direction:column;gap:6px;align-items:center';
    const hz = K.horizon(side, { size: 130, heading: true });
    const lockLamp = K.h('<div class="lock-lamp" style="font:700 13px var(--f-mono);letter-spacing:.08em;padding:3px 10px;border-radius:6px;border:1.5px solid var(--bad);color:var(--bad);opacity:.18;transition:opacity .2s">万向锁</div>');
    side.appendChild(lockLamp);
    const ctl = K.box(d, 'controls');
    const sY = K.slider(ctl, { id: 'c2-y', label: '航向 ψ′（从北顺时针）', min: -180, max: 180, step: 1, value: 60, fmt: v => v + '°', on: upd });
    const sP = K.slider(ctl, { id: 'c2-p', label: '俯仰 θ′（正值机头向上）', min: -90, max: 90, step: 1, value: -15, fmt: v => v + '°', on: upd });
    const sR = K.slider(ctl, { id: 'c2-r', label: '滚转 φ′（正值右侧向下）', min: -180, max: 180, step: 1, value: 0, fmt: v => v + '°', on: upd });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '放平、机头朝北', () => { sY.set(0); sP.set(0); sR.set(0); });
    K.btn(br, '回到例子的姿态', () => { sY.set(60); sP.set(-15); sR.set(0); });
    K.btn(br, '俯仰 90°', () => sP.set(90), 'primary');
    const info = K.box(d, 'formula', ''); info.style.fontSize = '13px';
    K.box(d, 'legend', '<b>姿态仪</b>（上面的小圆表）：上半是天、下半是地，中间的线是地平线；飞机一歪，地平线就反着歪。下方的刻度带是航向。');
    const f2s = v => (v >= 0 ? '&nbsp;' : '') + v.toFixed(2);
    let doneL = false;
    function upd() {
      if (v3) v3.set({ yaw: sY.v, pitch: sP.v, roll: sR.v });
      hz.set(sR.v, sP.v, sY.v);
      const ye = wrap180(90 - sY.v), pe = -sP.v, re = sR.v, R = eulR(ye, pe, re), Q = quat(R);
      const lock = Math.abs(sP.v) >= 89;
      lockLamp.style.opacity = lock ? '1' : '.18';
      info.innerHTML = `<div style="color:var(--soft);font-family:var(--f-body)">同一个姿态，本课程的 ENU / FLU：偏航 ψ = ${ye.toFixed(0)}°，俯仰 θ = ${pe.toFixed(0)}°，滚转 φ = ${re.toFixed(0)}°。旋转矩阵 R：</div>
<div style="display:grid;grid-template-columns:repeat(3,auto);gap:2px 16px;justify-content:start;margin:6px 0 2px">
<span style="color:var(--bad)">x_b 机头</span><span>y_b 左</span><span style="color:var(--b)">z_b 推力</span>
${[0, 1, 2].map(i => [0, 1, 2].map(j => `<span>${f2s(R[i][j])}</span>`).join('')).join('')}</div>
<div style="margin-top:6px"><span style="color:var(--soft);font-family:var(--f-body)">四元数 q = (w, x, y, z)：</span>(${Q.map(f2s).join(', ')})</div>
${lock ? '<div style="margin-top:8px;color:var(--bad);font-family:var(--f-body);font-weight:600">万向锁：俯仰 +90° 时只有“航向 − 滚转”有意义，−90° 时只有“航向 + 滚转”有意义。</div>' : ''}`;
      if (lock && !doneL) { doneL = true; api.done('万向锁灯亮了：俯仰 90° 时，拖滚转和拖航向是同一个动作。'); }
    }
    upd();
    K.box(d, 'assume', '<b>简化：</b>只演示几何上的旋转怎么表示，没有任何动力学和控制。滑块是 PX4（NED / FRD）的欧拉角，顺序“航向 → 俯仰 → 滚转”；R 和 q 先换成本课程的 ENU / FLU（ψ = 90° − ψ′、θ = −θ′、φ = φ′）再算。三维模型是 PX4 仿真用的 x500，只用来看朝向。浏览器不支持 WebGL 时只显示数字。');
    return () => { try { v3 && v3.dispose && v3.dispose(); } catch (e) { /* already gone */ } };
  }

  /* swap the SVG of the current figure scene (walkthrough steps) */
  const swapFig = html => (ctx, inst) => { const sv = ctx.root.querySelector('.flm-fig svg'); if (sv) sv.outerHTML = html; };

  /* ---------------- the film ---------------- */
  const AX = { axW: 1, axB: 1, fa: PI };
  K.film({
    id: 'c2', num: 2, part: 1, title: '坐标系与姿态表示', sub: '世界坐标和机身坐标、ENU 和 NED、欧拉角、旋转矩阵、四元数、万向锁', minutes: 18,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c3', num: 3, title: '四旋翼为什么能飞' },
    state: { tot: Tn, totA: 0, wt: 0, comp: 0, axW: 1, axB: 1, fa: PI, nA: 0, qs: 0, gl: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.3, cdist: 2.9, cty: 0.05 }, side: { caz: PI / 2 + 0.25, cel: 0.12, cdist: 3.9, cty: 0.3 },
      wide: { caz: PI + 0.9, cel: 0.3, cdist: 4.2, cty: 0.3 }, rear: { caz: PI, cel: 0.2, cdist: 2.9, cty: 0 }, nax: { caz: PI + 0.8, cel: 0.3, cdist: 3.6, cty: 0.2 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        /* world axes (NED, soft, fixed) */
        { id: 'wN', dir: [1, 0, 0], len: 0.55, op: 'axW', color: 'soft', w: 0.006, label: '北 N', lpad: 0.05, legend: '世界轴：北、东、下（细）' },
        { id: 'wE', dir: [0, 1, 0], len: 0.55, op: 'axW', color: 'soft', w: 0.006, label: '东 E', lpad: 0.05 },
        { id: 'wD', dir: [0, 0, -1], len: 0.55, op: 'axW', color: 'soft', w: 0.006, label: '下 D', lpad: 0.05 },
        /* body axes: FRD at fa = PI, FLU at fa = 0 (y and z turn together about x_b) */
        { id: 'bx', frame: 'body', dir: [1, 0, 0], len: 0.34, op: 'axB', color: 'bad', w: 0.011, label: 'x_b', lpad: 0.05, legend: '机身 x：机头' },
        { id: 'by', frame: 'body', dir: s => [0, -Math.cos(s.fa), Math.sin(s.fa)], len: 0.34, op: 'axB', color: 'ink', w: 0.011, label: s => s.fa > PI / 2 ? 'y_b 右' : 'y_b 左', lpad: 0.05, legend: '机身 y：右（FRD）或左（FLU）' },
        { id: 'bz', frame: 'body', dir: s => [0, Math.sin(s.fa), Math.cos(s.fa)], len: 0.34, op: 'axB', color: 'b', w: 0.011, label: s => s.fa > PI / 2 ? 'z_b 下' : 'z_b 上', lpad: 0.05, legend: '机身 z：下（FRD）或上（FLU）' },
        /* rotation axis n of the quaternion (world frame) */
        { id: 'nax', dir: nAuthor, len: 0.5, op: 'nA', color: 'warn', w: 0.012, label: '转轴 n', lpad: 0.05, legend: '转轴 n（四元数）' },
        /* gimbal lock: the vertical (yaw) axis */
        { id: 'yawAx', dir: [0, 0, 1], len: 0.6, op: 'gl', color: 'warn', w: 0.009, label: '偏航轴（竖直）', lpad: 0.05, loff: [0, 0.2, 0], legend: '偏航轴（竖直）' },
        /* forces of the example (thrust always along the body "up") */
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, lpad: 0.06, legend: '总推力' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: s => s.tot * up(s)[2], op: s => s.comp * 0.95, color: 'b', w: 0.008, label: s => `竖直 ${f1(s.tot * up(s)[2])} N`, lpad: -0.25, loff: [0, -0.18, 0], legend: '竖直分量' },
        { id: 'horz', dir: s => { const u = up(s); return [u[0], u[1], 0]; }, N: s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); }, op: s => s.comp * 0.95, color: 'warn', w: 0.008, label: s => { const u = up(s); return `水平 ${f1(s.tot * Math.hypot(u[0], u[1]))} N`; }, lpad: 0.04, loff: [0, 0, -0.08], legend: '水平分量' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 2 章', say: '飞机朝哪？一把尺子钉在地上，一把钉在飞机上。', small: 1, toc: '飞机朝哪？两把尺子',
        sub: '这一章回答三个问题：① 世界坐标和机身坐标各钉在哪？IMU 的读数为什么要换算？② PX4 的 NED / FRD 和 ROS 的 ENU / FLU 差在哪，怎么换？③ 欧拉角、旋转矩阵、四元数各用在哪？万向锁是什么？',
        note: '先修：<a href="#c0">第 0 章</a>（五层的全貌，状态估计要算出飞机的<b>姿态</b>）、<a href="#c1">第 1 章</a>（IMU 装在飞控板上，跟着机身转）。这一章讲：姿态怎么用数字写下来。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, flow: 0, yaw: 0, pitch: 0, roll: 0 }, AX),
        beats: [{ at: 0.3, show: '.flm-note' },
          { at: 0.4, set: { yaw: 40, pitch: 10, roll: 16 }, dur: 4.5, e: 'io', amb: 1 }, { at: 5, set: { yaw: -35, pitch: -10, roll: -16 }, dur: 5.5, e: 'io', amb: 1 }, { at: 10.5, set: { yaw: 10, pitch: 6, roll: 8 }, dur: 5, e: 'io', amb: 1 }],
        more: [{ t: '三维模型说明', html: '<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放；电机比真机的 2216 大一号，只用来看朝向。机身三根轴按 PX4 的 FRD 画（x 前、y 右、z 下），灰色细轴是 NED 世界轴（北、东、下）。后面的小圆表叫“姿态仪”，飞行员看的就是它。</p>' }] },

      /* ---------- 两套坐标 ---------- */
      { sec: '两套坐标', id: 'ruler', kick: '先说尺子', say: '坐标系：一个原点，加三根互相垂直的轴。', toc: '坐标系 = 三把钉在一起的尺子',
        sub: '像三把钉在一起的尺子：用它们去量一个箭头，就得到三个数，叫这个箭头的<b>分量</b>。细灰色的这一套钉在地面（比如起飞点），三根轴不动，叫<b>世界坐标</b>，用来说位置和速度。',
        note: '三维图里世界轴按 PX4 的 NED 画：北、东、下。（ROS 用的是 ENU：东、北、上。下一节专门讲这两种。）',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axB: 0 }),
        beats: [{ at: 0.3, show: '.flm-note' }, { at: 0.4, set: { caz: PI + 1.5 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'body', kick: '再多一把尺子', say: '另一套钉在飞机上：飞机转，它也转。', toc: '机身坐标跟着飞机转',
        sub: '粗的三根轴（x 红、y 和文字同色、z 蓝）是<b>机身坐标</b>：原点在飞机重心附近，x 朝机头，y 朝右，z 朝下。飞机转，它们跟着转；细的世界轴不动。两套尺子之间差的那个“转动”，就是飞机的<b>姿态</b>（机身朝哪、歪了多少）。',
        note: '三维图的机身轴按 PX4 的 FRD 画：前、右、下。（本课程平面图用 FLU：前、左、上。）',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axB: 0 }),
        beats: [{ at: 0.3, set: { axB: 1 }, dur: 0.8 }, { at: 1.3, show: '.flm-note' },
          { at: 1.4, set: { yaw: 50, pitch: 8, roll: 14 }, dur: 3.5, e: 'io', amb: 1 }, { at: 5, set: { yaw: -30, pitch: -8, roll: -12 }, dur: 4.5, e: 'io', amb: 1 }] },
      { id: 'wb', kick: 'IMU 在哪', say: 'IMU 装在机身上，所以它测的是机身轴上的量。', small: 1, toc: 'IMU 测的是机身轴上的量',
        fig: figWB, figCap: '本图按 ENU / FLU 画：世界轴东 x、北 y、上 z（虚线），机身轴 x_b 机头、y_b 左、z_b 上（下一节讲）。橙色虚线 = 位置 p，从世界原点量到飞机；橙色两臂 = 机头一侧。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.w-axes'], focus: { t: '.w-axes', label: '世界坐标' }, cap: '<b>世界坐标</b>钉在地面（比如起飞点），三根轴不动。' },
          { click: true, on: ['.w-axes', '.p-arr'], focus: { t: '.p-arr', label: '位置 p' }, cap: '<b>位置 p</b>：从世界原点量到飞机。' },
          { click: true, on: ['.body', '.b-axes'], focus: { t: '.b-axes', label: '机身坐标' }, cap: '<b>机身坐标</b>钉在飞机上，飞机转，它也转。' },
          { click: true, on: ['.b-axes', '.imu'], focus: { t: '.imu', label: 'IMU' }, cap: '<b>IMU</b>（惯性测量单元，第 1 章讲过：陀螺仪测转得多快，加速度计测加速）装在机身上：读数都是机身轴上的分量，它自己不知道东南西北。' },
          { click: true, on: null, focus: null, cap: '所以 IMU 读数要变成世界里的量，必须知道姿态，下一幕给式子。' }] },
      { id: 'vwvb', kick: '换算的式子', type: 'formula', say: '世界里的箭头 = R × 机身里的箭头。', toc: '式子：v_W = R v_B',
        tex: '\\cb{\\mathbf v_W} = R\\,\\cbad{\\mathbf v_B}',
        sym: [['\\mathbf v_B', '同一根箭头（比如推力），用机身尺子量出的三个数（B = Body，机身）'], ['\\mathbf v_W', '同一根箭头，用世界尺子量出的三个数（W = World，世界）'], ['R', '3 × 3 的数表，叫<b>旋转矩阵</b>，把姿态写成数；后面专门讲']],
        sub: '<b>向量</b>就是有方向、有长短的箭头，写成沿三根轴的三个数。<b>矩阵</b>就是排成方阵的一组数。同一根箭头用两把尺子量，数不同；“乘上 R”就是从机身的数换成世界的数。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX),
        more: [{ t: '细说两套坐标', html: '<p><b>世界坐标系</b>原点通常取起飞点，三根轴不动，用来说位置和速度。<b>机身坐标系</b>原点在飞机重心附近，三根轴跟着机身转。IMU（惯性测量单元：陀螺仪 + 加速度计）焊在飞控板上，所以陀螺仪测“绕机身三根轴转多快”，加速度计测“沿机身三根轴的分量”。两套轴之间差的那个“转动”，就是姿态；有了它（写成矩阵 R），机身里的向量 v<sub>B</sub> 乘上 R 就成了世界里的 v<sub>W</sub>。</p>' }] },

      /* ---------- ENU 和 NED ---------- */
      { sec: 'ENU 和 NED', id: 'enu', kick: '世界轴有两种摆法', say: 'ROS 用 ENU，PX4 用 NED：同一个方向，两个数。', small: 1, toc: 'ENU 和 NED',
        fig: () => enuSvg(60), figCap: '俯视图，地图北朝上，同一个机头方向（橙色）。左：ENU，x 东、y 北、z 上（指向你）。右：NED，x 北、y 东、z 下（指向地里）。蓝色圆 = 垂直于纸面的 z 轴。',
        cap: 'ROS（机器人操作系统，机器人领域最常用的软件框架）、Gazebo（仿真软件）和本课程的平面图用 <b>ENU</b>：x 东、y 北、z 上。PX4 用 <b>NED</b>：x 北、y 东、z 下。<b>点一下</b>，看两边的角。',
        beats: [
          { click: true, on: ['.pE'], focus: { t: '.pE', label: 'ENU' }, cap: '<b>ENU</b>：机头方向叫<b>偏航角</b> ψ（读“普赛”），从东量起、逆时针为正。这里 ψ = 30°。' },
          { click: true, on: ['.pN'], focus: { t: '.pN', label: 'NED' }, cap: '<b>NED</b>：同一个方向叫<b>航向</b> ψ′，从北量起、顺时针为正。这里 ψ′ = 60°。' },
          { click: true, on: null, focus: null, cap: '30° 和 60° 是同一个方向，只是尺子不同：两个角加起来是 90°。' }],
        more: [{ t: '两套世界坐标的来历', html: '<p><b>ENU</b>（East-North-Up）是 ROS（机器人操作系统）的标准（REP 103），Gazebo 也这样摆。<b>NED</b>（North-East-Down）是航空导航和 PX4（跑在飞控板上的开源飞控软件，第 6 章细讲）的标准，偏航（航向）从正北量起、顺时针为正。ENU 本来指“地球表面某一点的切平面”上的东、北、上三根轴，见下图。读别人的代码或日志时，先查清它用哪一套。</p>' +
          img('commons_ECEF_ENU_Longitude_Latitude_relationships.svg', 'ECEF 与 ENU 坐标的关系', '图：Mike1024，public domain，via Wikimedia Commons', 380) }] },
      { id: 'psi', kick: '换算', type: 'formula', say: '航向 = 90° − 偏航；位置、速度的 x、y 对调，z 变号。', small: 1, toc: '式子：ENU → NED',
        tex: ["\\cwarn{\\psi'} = 90^\\circ - \\cwarn{\\psi}", "(x,\\,y,\\,z)_{\\text{ENU}} \\;\\to\\; (y,\\,x,\\,-z)_{\\text{NED}}"],
        sym: [['\\psi', '偏航角（ENU：从东量起，逆时针为正；读“普赛”）'], ["\\psi'", '航向（NED：从北量起，顺时针为正）'], ['(x, y, z)', '东、北、上三个分量（ENU）'], ['(y, x, -z)', '北、东、下三个分量（NED）：x、y 对调，z 变号']],
        sub: '例子：ENU 里机头朝正北，偏航是 90°；NED 里航向是 90° − 90° = 0°。一个向上的速度 2 m/s，在 NED 里 z 是 −2 m/s（“上”就是负的“下”）。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }) },
      { id: 'pred', kick: '停一下，想一想', say: '机头朝正东。ENU 里偏航是 0°，PX4 显示的航向是多少？', small: 1, type: 'pause', toc: '机头朝正东，航向多少',
        sub: '四个选项：0°、90°、−90°、180°。提示：PX4 的航向从正北量起、顺时针为正。',
        think: { a: '90°。', why: 'ψ′ = 90° − 0° = 90°。机头朝正东，从北顺时针转 90° 正好是东。' },
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX),
        beats: [{ click: true, reveal: 1 }, { at: 0.2, set: { yaw: 90 }, dur: 1.5, e: 'io', amb: 1 }] },
      { id: 'enudemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动机头，看两个角怎么变。', toc: '动手：拖动机头',
        task: '<ol><li>拖动任一边的橙色机头，或用下面的滑块：两边的箭头始终指向同一个方向。</li><li>点“正北”：ENU 偏航是 90°，NED 航向是 0°。点“正东”：ENU 偏航是 0°，NED 航向是 90°。</li><li>点“正南”和“正西”：两个角加起来总是 90°（差整圈 360° 时按 −180° 到 180° 取）。</li></ol>',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1 }, AX), mount: enuDemo },

      /* ---------- FLU 和 FRD ---------- */
      { sec: 'FLU 和 FRD', id: 'flip', kick: '机身轴也有两种', say: '机身轴：FLU 绕机头转半圈，就是 FRD。', toc: '机身轴 FLU 和 FRD',
        sub: '<b>FLU</b> = 前（Front）、左（Left）、上（Up），本课程平面图和 ROS 用它。<b>FRD</b> = 前、右（Right）、下（Down），PX4 用它（和 NED 一样 z 朝下）。看箭头：红色 x（机头）不动，y（和文字同色）和蓝色 z 一起绕它转半圈。',
        note: '三维图一直按 FRD 画；这里为了对比，先把它转回 FLU，再转回来。',
        st: Object.assign({ cam: 'rear', cdist: 2.4, cel: 0.28, h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axW: 0, fa: 0 }),
        beats: [{ at: 0.4, show: '.flm-note' }, { click: true, set: { fa: PI }, dur: 2.2, e: 'io' }, { click: true, set: { fa: 0 }, dur: 2.2, e: 'io' }, { click: true, set: { fa: PI }, dur: 2.2, e: 'io' }] },
      { id: 'flu', kick: '换算', type: 'formula', say: '机身里的数：x 不变，y 和 z 同时变号。', toc: '式子：FLU → FRD',
        tex: '(x,\\,y,\\,z)_{\\text{FLU}} \\;\\to\\; (x,\\,-y,\\,-z)_{\\text{FRD}}',
        sym: [['(x, y, z)_{FLU}', '前、左、上三个分量（本课程平面图）'], ['(x, -y, -z)_{FRD}', '前、右、下三个分量（PX4）：y 变成右，z 变成下，所以都反号']],
        sub: '转半圈后，x（机头）不变，y 和 z 都反了方向。例子：机身里的一个箭头“向左 1、向上 2”，在 FRD 里写成“向右 −1、向下 −2”，还是同一个箭头。',
        st: Object.assign({ cam: 'rear', cdist: 2.4, cel: 0.28, h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axW: 0 }),
        more: [{ t: '换算表和推导（含欧拉角，学完欧拉角再回来看）', html: `<div class="tblwrap"><table class="tbl">
<tr><th></th><th>本课程 / ROS</th><th>PX4</th><th>换算</th></tr>
<tr><td>世界</td><td>ENU</td><td>NED</td><td>(x, y, z) → (y, x, −z)</td></tr>
<tr><td>机身</td><td>FLU</td><td>FRD</td><td>(x, y, z) → (x, −y, −z)</td></tr>
<tr><td>偏航 / 俯仰 / 滚转</td><td>ψ, θ（+ 低头）, φ</td><td>ψ′, θ′（+ 抬头）, φ′</td><td>ψ′ = 90° − ψ，θ′ = −θ，φ′ = φ</td></tr>
</table></div>
<p>欧拉角（偏航 ψ、俯仰 θ、滚转 φ）后面讲；这里先把换算公式列全：</p>${texPRD}<p>把 ENU/FLU 下的旋转矩阵 R 换成 NED/FRD 下的 R′ = P·R·D：P 把世界坐标的 x、y 对调、z 变号，D 把机身的 y、z 变号。再按同样的“偏航 → 俯仰 → 滚转”顺序从 R′ 读出三个角，就得到上式（我们用 2000 个随机姿态在 node 里核对过，误差为 0）。滚转不变，是因为两套机身坐标的 x 轴都朝前，y、z 同时反号，“右侧向下”在两边都是正的。本课程的平面图和公式用 ENU / FLU，三维模型和“动手”用 PX4 的约定。</p>` }] },

      /* ---------- 欧拉角 ---------- */
      { sec: '欧拉角：依次转三次', id: 'eul3', kick: '最直观的写法', say: '先转头，再低头，最后左右歪。', toc: '欧拉角：依次转三次',
        sub: '从“放平、机头朝北”开始，依次转三次：<b>偏航</b> ψ′（转头）、<b>俯仰</b> θ′（低头或抬头，读“西塔”）、<b>滚转</b> φ′（左右歪，读“斐”）。这三个角合称<b>欧拉角</b>（Euler，数学家的名字）。',
        note: '这一幕的角度按 PX4 的约定：俯仰正值 = 抬头，所以低头写成 −15°。（本课程 ENU / FLU 里低头为正，后面的数字例子会用到。）',
        cap: '<b>点一下</b>，一次转一个角。',
        read: [ro('航向 ψ′', 0, 0, '°', 'warn', '', s => s.yaw), ro('俯仰 θ′', 0, 0, '°', 'b', '', s => s.pitch), ro('滚转 φ′', 0, 0, '°', 'bad', '', s => s.roll)],
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axW: 1 }),
        beats: [{ at: 0.4, show: '.r0, .r1, .r2, .flm-note' },
          { click: true, set: { yaw: 60 }, dur: 1.8, e: 'io', cap: '<b>① 偏航</b> 0 → 60°：转头，从上往下看机头转了 60°（顺时针）。' },
          { click: true, set: { pitch: -15 }, dur: 1.5, e: 'io', cap: '<b>② 俯仰</b> 0 → −15°：低头，机头往下压 15°。' },
          { click: true, set: { roll: 20 }, dur: 1.5, e: 'io', cap: '<b>③ 滚转</b> 0 → 20°：绕机头方向的轴，右侧向下歪 20°。' },
          { click: true, cap: '三次转完，就是这个姿态。<b>顺序也是约定</b>：先转哪个、后转哪个，换了顺序，同样三个数会得到不同的姿态。' }] },
      { id: 'eulf', kick: '写成式子', type: 'formula', say: '总的姿态 = 三次转动按顺序连乘。', toc: '式子：R = Rz Ry Rx',
        tex: 'R = \\cwarn{R_z(\\psi)}\\,\\cb{R_y(\\theta)}\\,\\cbad{R_x(\\phi)}',
        sym: [['R_z(\\psi)', '绕 z 轴（竖直轴）转 ψ：偏航'], ['R_y(\\theta)', '绕 y 轴（机身左右轴）转 θ：俯仰'], ['R_x(\\phi)', '绕 x 轴（机头方向）转 φ：滚转'], ['R', '总的姿态，3 × 3 的数表']],
        sub: '每一次转动都可以写成一个旋转矩阵（一张 3 × 3 的数表），按顺序乘起来就是总的姿态 R。“偏航 → 俯仰 → 滚转”是飞行器最常见的顺序，PX4 也是这样；式子里的角按本课程的 ENU / FLU。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }),
        more: [{ t: '转动顺序也是约定', html: '<p>先转哪个、后转哪个，以及角度从哪个方向算起，都是约定，不同软件可能不同。这里用飞行器最常见的“偏航 → 俯仰 → 滚转”（Z-Y-X）顺序，PX4 也是这个顺序。顺序换了，同样三个数会得到不同的姿态。下图是教科书常见的 z-y′-x″ 示意。</p>' +
          img('commons_Taitbrianzyx.svg', 'Tait-Bryan z-y′-x″ 转角示意', '图：Juansempere，CC BY 3.0，via Wikimedia Commons', 380) }] },

      /* ---------- 旋转矩阵 ---------- */
      { sec: '旋转矩阵：三列 = 三根轴', id: 'rmat', kick: '第二种写法', say: '旋转矩阵 R：机身三根轴在世界里的方向，竖着排成三列。', small: 1, toc: '旋转矩阵：三列 = 三根轴',
        fig: figMat, figCap: '例子：偏航 30°、俯仰 15°（低头，ENU / FLU）。红 = 机头，和文字同色 = 机身左侧，蓝 = 机身上方；每列三个数是东、北、上三个分量。',
        cap: '同一个姿态除了三个欧拉角，还有两种写法。先看<b>旋转矩阵</b> R。<b>点一下</b>，一列一列看。',
        beats: [
          { click: true, on: ['.mc0'], focus: { t: '.mc0', label: '机头朝哪' }, cap: '<b>第一列</b>：机头 x_b 在世界里朝哪：(0.84, 0.48, −0.26)，朝东偏北，略微向下。' },
          { click: true, on: ['.mc1'], focus: { t: '.mc1', label: '左侧朝哪' }, cap: '<b>第二列</b>：机身左侧 y_b 朝哪：(−0.50, 0.87, 0)。' },
          { click: true, on: ['.mc2'], focus: { t: '.mc2', label: '上方朝哪' }, cap: '<b>第三列</b>：机身上方 z_b 朝哪：(0.22, 0.13, 0.97)。推力就沿着它。' },
          { click: true, on: null, focus: null, cap: '“R 乘向量 v”的意思：用 v 的三个数当权重，把 R 的三列加起来。推力在机身里是 (0, 0, T)，乘上 R 就只剩“T × 第三列”：推力在世界里的方向和大小（第 3、4 章一直用）。' }],
        more: [{ t: 'R 的完整公式', html: `<p>把三次转动乘出来，R 的每一项都是 ψ、θ、φ 的正弦、余弦组合；c、s 是 cos、sin 的缩写（c<sub>ψ</sub> = cos ψ）。三列从左到右分别是机头、左侧、机身上方。这个展开式在 node 里和三个矩阵逐个相乘的结果核对过。</p><div class="formula">${texR}</div>` }] },

      /* ---------- 四元数 ---------- */
      { sec: '四元数：绕一根轴转一次', id: 'q', kick: '第三种写法', say: '任何姿态，都能绕一根轴一次转到位。', toc: '四元数：绕一根轴一次转到位',
        sub: `从放平、机头朝东开始，绕橙色轴 n 一次转 <b>${K.deg(A0).toFixed(1)}°</b>，就到了和前面一样的姿态。<b>四元数</b> q 就是把这根轴和这个角打包成 4 个数。`,
        note: '三维图里的转轴 n 按 NED 画；转的角度从 0 到 ' + K.deg(A0).toFixed(1) + '°，慢动作。',
        read: [ro('转过的角 α', K.deg(A0), 1, '°', 'warn', '', s => K.deg(A0) * s.qs)],
        link: s => { const e = eul(toPX4(rod(N0, A0 * s.qs))); s.yaw = e[0]; s.pitch = e[1]; s.roll = e[2]; },
        st: Object.assign({ cam: 'nax', h: 0, spin: 1, rot: 0, nA: 1, qs: 0 }, AX),
        beats: [{ at: 0.4, show: '.r0, .flm-note' }, { at: 0.8, set: { qs: 1 }, dur: 4, e: 'io' }] },
      { id: 'qf', kick: '四元数的式子', type: 'formula', say: 'q = （cos 半角，sin 半角 × 转轴）。', toc: '式子：四元数 q',
        tex: ['q=\\Big(\\cos\\tfrac{\\cwarn{\\alpha}}{2},\\ \\sin\\tfrac{\\cwarn{\\alpha}}{2}\\,\\cacc{\\mathbf n}\\Big),\\quad \\|q\\|=1', `\\cacc{\\mathbf n}=(${N0.map(v => v.toFixed(2)).join(',\\,')}),\\ \\cwarn{\\alpha}=${K.deg(A0).toFixed(1)}^\\circ\\ \\Rightarrow\\ q=(${Q0.map(v => v.toFixed(3)).join(',\\,')})`],
        sym: [['\\alpha', '转过的角（读“阿尔法”）'], ['\\mathbf n', '转轴方向（三个数，长度为 1）'], ['\\cos\\tfrac{\\alpha}{2},\\ \\sin\\tfrac{\\alpha}{2}', '角的一半的余弦、正弦（为什么用半角，入门时记住就行）'], ['\\|q\\| = 1', '四个数的平方和总是 1：0.96² + 0.03² + 0.13² + 0.26² = 1']],
        sub: 'q 的第一个数是 cos(α/2)，后三个是 sin(α/2) 乘 n。q 和 −q 表示同一个姿态（−q 等于多转一整圈），所以代码里常约定第一个数 w ≥ 0。',
        st: Object.assign({ cam: 'nax', h: 0, spin: 1, rot: 0, nA: 1, qs: 1 }, AX),
        more: [{ t: '四元数的细节', html: '<p>四元数只用 4 个数（矩阵要 9 个），没有万向锁，两个姿态之间也好插值（取中间的姿态）；缺点是人眼看不懂，所以显示给人看时再换成欧拉角。−q 对应“绕 n 转 α + 360°”，多转一整圈，结果一样。（注意：绕 −n 转 −α 得到的还是 q 本身，不是 −q。）四元数的排序也有两种：(w, x, y, z) 和 (x, y, z, w)，PX4、MuJoCo 用前者，ROS 消息和一些库用后者。上面的 q 按本课程的 ENU / FLU 算；三维图里的转轴 n 按 NED 画。</p>' }] },
      { id: 'three', kick: '三种写法，各管什么', say: '人看欧拉角，推导用矩阵，程序用四元数。', toc: '三种写法各用在哪',
        sub: '同一个姿态，三种写法，各有各的用处。',
        chipCols: 1, chips: [
          { t: '欧拉角 · 3 个数', s: '人看：遥控器、地面站、日志显示。有万向锁（下一节）。' },
          { t: '旋转矩阵 · 9 个数', s: '推导：把机身里的向量换到世界里（第 3、4 章）。没有万向锁。' },
          { t: '四元数 · 4 个数', s: '程序：PX4 内部计算、姿态估计（第 5 章）。没有万向锁。' }],
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }),
        beats: [{ at: 0.4, chip: 0 }, { at: 1.3, chip: 1 }, { at: 2.2, chip: 2 }] },

      /* ---------- 万向锁 ---------- */
      { sec: '万向锁：写法的毛病', id: 'rwlock', kick: '一个常见的想法', rw: { from: '欧拉角三个数就够了，没毛病？', to: '俯仰到 90° 时，偏航和滚转变成绕同一根轴转：三个数只剩两个有用。' }, toc: '欧拉角三个数就够了？',
        sub: '这叫<b>万向锁</b>。毛病出在这种写法上，不是飞机：飞机照样能往任何方向转。',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0 }, AX, { axW: 0 }),
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }] },
      { id: 'lock', kick: '为什么', say: '俯仰到 90°：机头朝上，偏航轴和滚转轴成了同一根。', small: 1, toc: '俯仰 90°：两根轴重合',
        sub: '<b>偏航</b>绕竖直的橙色轴转；<b>滚转</b>绕机头方向（红色 x_b）转。俯仰 0° 时，两根轴互相垂直；机头一路抬到 90°，红轴就和橙轴重合了：这时转偏航和转滚转，是同一个动作。',
        note: '三维图按 PX4：俯仰正值 = 抬头。',
        read: [ro('俯仰 θ′', 90, 0, '°', 'b', '', s => s.pitch)],
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 0, roll: 0, gl: 1 }, AX, { axW: 0 }),
        beats: [{ at: 0.4, show: '.r0, .flm-note' }, { at: 0.8, set: { pitch: 90 }, dur: 4, e: 'io' }],
        more: [{ t: '公式', html: `<p>俯仰 θ = 90° 时（ENU / FLU 约定，Z-Y-X 顺序），R 里的偏航 ψ 和滚转 φ 只以差 ψ − φ 的形式出现：</p><div class="formula">${texLock}</div><p>所以不同的 (ψ, φ) 会算出同一个 R，只有 ψ − φ 起作用。我们在 node 里逐项核对过。</p>` }] },
      { id: 'same', kick: '用数字说', type: 'count', say: '三组不同的角，算出完全一样的 R。', toc: '三组角，同一个 R',
        sub: '俯仰 = 90° 时（本课程的 ENU / FLU 约定），(偏航, 滚转) = (30°, 0°)、(60°, 30°)、(0°, −30°) 算出的 R 完全一样。三个数里只有“偏航 − 滚转”起作用，丢了一个自由度。',
        read: [ro('偏航 − 滚转，第一组', 30 - 0, 0, '°', 'warn', '30° − 0° ='), ro('第二组', 60 - 30, 0, '°', 'warn', '60° − 30° ='), ro('第三组', 0 - (-30), 0, '°', 'warn', '0° − (−30°) ='), ro('三个 R 之间最大的差', lockErr, 1, '', 'acc', '逐项相减')],
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0, yaw: 0, pitch: 90, roll: 0, gl: 1 }, AX, { axW: 0 }),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.1, show: '.r1' }, { at: 1.8, show: '.r2' }, { at: 2.5, show: '.r3' }] },
      { id: 'gimbal', kick: '万向节', say: '名字来自万向节：三个环套在一起。', toc: '万向节的由来',
        fig: img('gimbal_xyz.gif', '三个环的万向节转到两环重合', '万向节：三个套在一起的环，各绕一根轴转。中间那个环转到 90° 时，外环和内环的转轴重合了。图：Lars H. Rohwedder，public domain，via Wikimedia Commons', 260),
        figCap: '欧拉角的三次转动，就像三个套在一起的环（万向节）。中间的环转到 90° 时，另外两个环的转轴重合，这个姿态“被锁住”了一个自由度。',
        sub: '“万向锁”的名字就是这样来的。',
        st: { cam: 'side' } },
      { id: 'jump', kick: '动手', type: 'demo', place: 'plate', say: '附近转一点点，欧拉角就大跳。', toc: '动手：欧拉角的大跳',
        task: '<ol><li>把滑块拖到 0°：机身转 2°，偏航几乎不变（跳 0°）。</li><li>慢慢拖到 60°，再到 89°：同样转 2°，欧拉角里的偏航越跳越大，接近 90° 时跳到好几十度。</li><li>这不是飞机在乱动，是写法在乱跳：拿欧拉角做计算的程序会跟着跳。</li></ol>',
        st: { cam: 'side' }, mount: jumpDemo },
      { id: 'why', kick: '所以', say: '飞控内部用四元数或旋转矩阵。', toc: '飞控内部用四元数',
        sub: '平常悬停和巡航时，俯仰离 90° 很远，给人看欧拉角没问题；但程序拿欧拉角做计算，会在 90° 附近跟着乱跳，所以飞控内部用<b>四元数</b>（4 个数）或<b>旋转矩阵</b>（9 个数），它们没有万向锁。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }),
        more: [{ t: '万向锁示意：为什么丢了自由度', html: `<p>俯仰 0° 时偏航轴（竖直）和滚转轴（机头）互相垂直；俯仰 90° 时机头朝上，两根轴重合：“偏航 − 滚转”是唯一起作用的角，3 个数只剩 2 个有用。丢自由度的是这种写法，飞机照样能往任何方向转。</p><div class="formula">${texLock}</div><p>用同样的矩阵算：机身绕东西方向的轴只转 2°，从俯仰 89° 开始，欧拉角里的偏航和滚转各跳 ${J(89).toFixed(0)}°。上面的公式（ENU 约定、Z-Y-X 顺序）在 node 里和逐个矩阵相乘的结果核对过。</p>` }] },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'walk', kick: '第 1 / 3 部分 · R 的三列', say: '拿一个具体姿态，一步步算出 R。', toc: '走一遍 1：算出 R',
        fig: WALK[0].svg, figCap: '本图按 ENU / FLU：世界轴东 x、北 y、上 z（虚线），机身轴 x_b 机头（红）、y_b 左（和文字同色）、z_b 上（蓝）。右边的数表是 R，每一列是一根机身轴在世界里的方向。例子：偏航 30°、俯仰 15°（低头）、滚转 0，在 PX4 里写成航向 60°、俯仰 −15°、滚转 0。',
        cap: WALK[0].cap,
        beats: [
          { click: true, fn: swapFig(WALK[1].svg), cap: WALK[1].cap },
          { click: true, fn: swapFig(WALK[2].svg), cap: WALK[2].cap },
          { click: true, fn: swapFig(WALK[3].svg), cap: WALK[3].cap }] },
      { id: 'thrust', kick: '第 2 / 3 部分 · 机身 → 世界', type: 'count', say: '推力在机身里永远是 (0, 0, T)，乘 R 换到世界里。', small: 1, toc: '走一遍 2：推力换到世界里',
        sub: `现在换成 PX4 的三维图（航向 60°、俯仰 −15°，就是同一个姿态）。推力总是沿机身“上方”（第三列），想保持高度，竖直分量要等于重量 ${M} × 9.81 = ${f1(W)} N，所以 T = ${f1(W)} ÷ 0.97 = <b>${f1(Tn)} N</b>。乘上 R，世界里（东、北、上）是 <b>(${Fv.map(f1).join(', ')}) N</b>。IMU 的读数也是这样乘 R 换到世界里的。`,
        read: [ro('推力 T', Tn, 1, 'N', 'acc', f1(W) + ' ÷ cos15° ='), ro('竖直（上）', Fv[2], 1, 'N', 'b', 'T × 0.97 ='), ro('水平', Fh, 1, 'N', 'warn', '朝东偏北 30° ='), ro('R 第三列', 0.97, 2, '', 'ink', 'cos15° =')],
        st: Object.assign({ cam: 'wide', h: 0, spin: 1, rot: 0, totA: 0, wt: 0, comp: 0, tot: Tn }, EX, AX, { axW: 0, axB: 0 }),
        beats: [{ at: 0.4, set: { totA: 1, wt: 1 }, dur: 0.8 }, { at: 1.0, set: { comp: 1 }, dur: 0.6 }, { at: 1.2, show: '.r0' }, { at: 1.9, show: '.r1' }, { at: 2.6, show: '.r2' }, { at: 3.3, show: '.r3' }] },
      { id: 'qwalk', kick: '第 3 / 3 部分 · 换写法', type: 'count', say: '同一个姿态，换成四元数、换到 PX4。', toc: '走一遍 3：四元数和 PX4 的数',
        sub: `<b>四元数</b>：同一个姿态等于绕轴 (${N0.map(f2).join(', ')}) 转 ${K.deg(A0).toFixed(1)}°，q = (${Q0.map(v => v.toFixed(3)).join(', ')})，4 个数的平方和是 1。<b>换到 PX4 的 NED / FRD</b>：推力向量 x、y 对调、z 变号，成了 (${Fned.map(f2).join(', ')}) N（z 是负的，因为“向上”在 NED 里是 −z）；欧拉角变成航向 ${E4[0].toFixed(0)}°、俯仰 ${E4[1].toFixed(0)}°、滚转 0。在 PX4 的日志里你会看到的是这组数。飞机没动，只是换了一套尺子：数字变了，物理不变。`,
        read: [ro('四元数 w', Q0[0], 3, '', 'acc', 'cos(α/2) ='), ro('转轴 n', N0[2], 2, '', 'warn', 'n 的第三个分量（上）'), ro('NED 推力（北、东、下）', Fned[0], 2, 'N', 'b', '北 ='), ro('NED 推力的下分量', Fned[2], 2, 'N', 'bad', '下 ='), ro('PX4 航向', E4[0], 0, '°', 'warn', '90° − 30° =')],
        st: Object.assign({ cam: 'nax', h: 0, spin: 1, rot: 0, nA: 1, qs: 1 }, EX, AX),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, show: '.r2' }, { at: 2.2, show: '.r3' }, { at: 2.8, show: '.r4' }] },

      /* ---------- 动手 ---------- */
      { sec: '动手：转动 X500', id: 'demo', kick: '动手', type: 'demo', place: 'plate', say: '转动一架三维的 X500，看 R 和 q。', toc: '动手：转动 X500',
        task: '<ol><li>点“俯仰 90°”：“万向锁”灯会亮；再分别拖滚转和航向：机身是不是做了同一个动作？</li><li>点“回到例子的姿态”：下面的 R 和 q 应该和前面算的一样。</li><li>只拖航向，看姿态仪下方的航向带怎么走。</li></ol>',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 1 }), mount: attDemo },

      /* ---------- 真实系统 ---------- */
      { sec: '前后章与真实系统', id: 'real', kick: '真实系统里', say: '两套约定会碰头：在接口处换一次。', toc: '接 ROS 2 时：接口处换一次',
        fig: figReal, figCap: 'ROS 2 和仿真用 ENU / FLU，PX4 用 NED / FRD。<b>接口</b>就是两个程序交换数据的地方。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.n-ros'], focus: { t: '.n-ros', label: 'ROS 2 / 仿真' }, cap: '<b>ROS 2 / 仿真</b>：ENU / FLU。' },
          { click: true, on: ['.n-cv', '.a1'], focus: { t: '.n-cv', label: '换一次' }, cap: '<b>接口处</b>换一次：世界里的量 (x, y, z) → (y, x, −z)；机身里的量 (x, y, z) → (x, −y, −z)。' },
          { click: true, on: ['.n-px4', '.a2'], focus: { t: '.n-px4', label: 'PX4' }, cap: '<b>PX4</b>：内部全用 NED / FRD 和四元数，它不替你换。' },
          { click: true, on: null, focus: null, cap: '内部统一一套，只在接口换一次，最不容易出错。' }],
        more: [{ t: 'PX4 和真机上的细节', html: `<ul>
<li><b>PX4</b>：所有内部消息默认用 NED / FRD；姿态存成四元数（消息 <span class="mono">vehicle_attitude</span> 的 q，顺序 w, x, y, z，表示从 FRD 机身到 NED 世界的转动）。地面站 QGroundControl 显示的滚转、俯仰、航向是从 q 换算出来的欧拉角。</li>
<li><b>真机上的 IMU</b>：飞机放平静止时，PX4 的加速度计读数约为 (0, 0, −9.8) m/s²（FRD 的 z 朝下；加速度计测的是“除重力以外的力”造成的加速度，桌面向上托着它）。</li>
<li><b>和 ROS 2 对接</b>：ROS 2 用 ENU / FLU。PX4 官方文档要求 ROS 2 节点自己转换，并提供 <span class="mono">px4_ros_com</span> 里的 <span class="mono">frame_transforms</span> 库。用 Gazebo 或 MuJoCo 搭仿真再接 PX4 时，在接口处换一次、内部统一一套，最不容易出错。</li>
</ul>` + img('px4_arch_fc_companion.svg', '飞控板和伴随计算机的连接', '图：PX4 User Guide，CC BY 4.0', 560) }],
        st: { cam: 'hero' } },
      { id: 'chaps', kick: '和前后章的关系', say: '本章的 R 和 q，后面每一章都要用。', toc: '和前后章的关系',
        sub: '同一句“推力沿机身 z 轴”，后面每章都要用到 R。',
        chipCols: 2, chips: [
          { t: '第 1 章 硬件', s: 'IMU 在机身坐标里测' }, { t: '第 2 章（本章）', s: '机身 ↔ 世界：R 或 q' },
          { t: '第 3 章 为什么能飞', s: '推力沿 z_b：先歪再走' }, { t: '第 4 章 动力学', s: '用 R 写运动方程' },
          { t: '第 5 章 状态估计', s: '从 IMU 算出 q' }, { t: '第 6 章 PX4', s: '内部用 NED / FRD + q' }],
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }),
        beats: [{ at: 0.3, chip: 0 }, { at: 0.9, chip: 1 }, { at: 1.5, chip: 2 }, { at: 2.1, chip: 3 }, { at: 2.7, chip: 4 }, { at: 3.3, chip: 5 }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '飞机静止悬停、机身倾斜着，IMU 里的加速度计读到的三个数是在哪个坐标系里的分量？',
        o: ['世界坐标系（东、北、上）', '机身坐标系：沿机身三根轴的分量', '地面站的屏幕坐标', '取决于 GPS'], a: 1,
        e: 'IMU 焊在飞控板上，跟着机身一起转，所以读数天然是机身轴上的分量。它自己不知道东南西北，所以不是世界坐标；要变成世界里的量，得乘上姿态 R。',
        w: { 0: '加速度计跟着机身转，不知道东南西北，读数不会是世界坐标里的分量；要换到世界里得乘 R。', 2: '屏幕坐标是显示用的，和传感器无关。', 3: 'GPS 只管位置，不改变加速度计读数所在的坐标系。' },
        h: '回看@{wb}：IMU 装在哪？', st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }) },
      { type: 'quiz', q: '旋转矩阵 R 的第三列代表什么？',
        o: ['机头方向', '机身 z 轴在世界里的方向，也就是推力方向（FLU 约定）', '重力方向', '速度方向'], a: 1,
        e: '每一列是机身一根轴在世界坐标里的方向。机头方向是第一列，不是第三列。第三列是机身 z 轴；按 FLU 约定 z 朝上，推力就沿着它（PX4 的 FRD 里 z 朝下，推力沿 −z）。',
        w: { 0: '机头方向是第一列，不是第三列。', 2: '重力方向是世界坐标里的固定方向，不是 R 的某一列。', 3: '速度和姿态是两回事，R 的列不是速度方向。' },
        h: '回看@{rmat}：三列分别是机头、左侧、机身上方。', st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }) },
      { type: 'quiz', q: '一个速度在 ENU 里是 (东 3, 北 1, 上 2) m/s，PX4 的 NED 里写成什么？',
        o: ['(3, 1, 2)', '(1, 3, −2)', '(3, 1, −2)', '(−1, −3, 2)'], a: 1,
        e: 'NED 的 x 是北、y 是东、z 朝下：x、y 对调，z 变号，得到 (1, 3, −2)。(3, 1, −2) 只把 z 变了号，忘了 x、y 对调。',
        w: { 0: '这是原来的数，没做任何换算。', 2: '只把 z 变了号，忘了 x、y 要对调（NED 的 x 是北、y 是东）。', 3: '符号方向弄反了：北东的分量应该是正的，只有 z 变号。' },
        h: '回看@{psi}：x、y 对调，z 变号。', st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0 }, EX, AX, { axW: 0, axB: 0 }) },
      { type: 'quiz', q: '在 ENU 约定里机头朝东偏北 30°（偏航 30°）。PX4 显示的航向是多少？',
        o: ['30°', '60°', '−30°', '120°'], a: 1,
        e: 'PX4 的航向从正北量起、顺时针为正：ψ′ = 90° − 30° = 60°。答 30° 是忘了换算：ENU 的 30° 是从东往北量的。',
        w: { 0: '忘了换算：ENU 的 30° 是从东往北量的，PX4 从北顺时针量。', 2: '正负号弄反了：PX4 的航向顺时针为正，东偏北 30° 在北的右边，是正的。', 3: '90° + 30° 也是错的：公式是 90° − 偏航。' },
        h: '航向 = 90° − 偏航，见@{psi}。', st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 0, yaw: 60 }, AX, { axW: 0, axB: 0 }) },
      { type: 'quiz', q: '欧拉角的俯仰到 90° 时会出什么问题？',
        o: ['角度超出范围报错', '偏航和滚转变成绕同一根轴转，这种写法丢掉一个自由度（万向锁）', '四元数失效', '飞机就不能再转了'], a: 1,
        e: '这时三个角度只剩两个有用；附近机身稍微一转，角度数值就可能剧烈变化。丢自由度的是写法，不是飞机：飞机照样能往任何方向转，所以“不能再转”不对；飞控内部用四元数就没有这个问题。',
        w: { 0: '不会报错，是三个角里有一个失去了作用。', 2: '四元数没有万向锁，在 90° 时照样正常。', 3: '丢自由度的是写法，不是飞机：飞机照样能往任何方向转。' },
        h: '回看@{lock}：俯仰 90° 时红轴和橙轴重合。', st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0, pitch: 90, gl: 1 }, AX, { axW: 0 }) },
      { type: 'quiz', q: '四元数 q 和 −q 是什么关系？',
        o: ['方向相反的两个姿态', '同一个姿态', '一个是另一个的倒数', '没有关系'], a: 1,
        e: '−q 相当于绕 n 转 α + 360°，多转一整圈，姿态不变，所以不是“相反的姿态”。代码里常约定 w ≥ 0，避免两种写法来回跳。',
        w: { 0: '多转一整圈姿态不变，所以不是“相反的姿态”。', 2: '倒数是数字运算，这里 q 和 −q 只差一个负号，表示的是同一个姿态。', 3: '它们表示同一个姿态，当然有关系。' },
        h: '回看@{qf}：q 和 −q 表示同一个姿态。', st: Object.assign({ cam: 'nax', h: 0, spin: 1, rot: 0, nA: 1, qs: 1 }, EX, AX, { axW: 0, axB: 0 }) },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 2 章 · 完', say: '这一章，就这三件事。',
        take: ['姿态 = 两套坐标之间的转动：世界坐标钉在地上，机身坐标钉在飞机上；IMU 测的是机身轴上的量。', 'PX4 用 NED / FRD：(x, y, z) → (y, x, −z)，ψ′ = 90° − ψ，俯仰变号。', '欧拉角给人看（会万向锁），矩阵给推导（第三列 = 推力方向），四元数给程序（4 个数，没有万向锁）。'],
        st: Object.assign({ cam: 'wide', h: 0, spin: 1, rot: 0 }, EX, AX),
        beats: [{ at: 0.2, set: { caz: PI + 1.6 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>PX4 官方文档，ROS 2 User Guide：Frame conventions。<span class="mono">docs.px4.io/main/en/ros2/user_guide.html</span></li>
<li>T. Foote, M. Purvis，REP 103: Standard Units of Measure and Coordinate Conventions，ROS，2010。<span class="mono">ros.org/reps/rep-0103.html</span></li>
<li>J. Diebel，Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors，Stanford 技术报告，2006。</li>
<li>J. Solà，Quaternion kinematics for the error-state Kalman filter，arXiv:1711.02508，2017。</li>
<li>MuJoCo 官方文档，Modeling（坐标系与四元数 w, x, y, z 约定）。<span class="mono">mujoco.readthedocs.io</span></li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。ENU 示意图：Mike1024，public domain。万向节动图：Lars H. Rohwedder，public domain（缩小）。Tait-Bryan 示意：Juansempere，CC BY 3.0。飞控与伴随计算机示意：PX4 User Guide，CC BY 4.0。以上图片内容均未修改。</p>` }] },
    ],
  });
})();
