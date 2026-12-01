/* 第 4 章 · 动力学模型 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c4film.md).
   Content source: src/c4.js (verified numbers, readability-reviewed text, demos, quiz, K.more), storyboards/c4.md,
   tests_basics/c4/numbers.js.  Every number is recomputed by tests_visual/films/c4/numbers_c4.mjs.

   Physics: the course's demo aircraft (K.Quad side-view model): m = 2.74 kg, W = 26.88 N, T_max = 1.95 W = 52.41 N,
   side-view inertia 0.03 kg·m², lever 0.25 m (each side = two rotors), motor time constant τ = 30 ms.
   Step command 60 % = 31.45 N: + 4.57 N -> 1.67 m/s².  Lag: 29.77 N after τ (63 %), 95 % after 3τ.
   Torque: (14.44 − 12.44) × 0.25 = 0.5 N·m -> 16.7 rad/s² (19° in 0.2 s); gyro example 0.037 N·m (7 %).
   Ground effect (Cheeseman–Bennett, R = 12.7 cm): +6.7 % at 1 R, +1.6 % at 2 R, 0.7 % at 3 R.
   Explicit Euler on the motor: factor 1 − h/τ = 0.67 (10 ms), −0.5 (45 ms), −1.33 (70 ms); diverges for h > 2τ = 60 ms.
   Walkthrough h = 10 ms: 28.40 N (exact 28.17), 0.556 m/s², 0.0056 m/s, 2.00006 m; 1 s height error 1.7 / 8.3 / 41.7 mm
   for 2 / 10 / 50 ms (exact 2.785 m). */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, TAU = 0.03, IY = 0.03, ARM = 0.25;
  const TC = 0.6 * TMAX;                         /* 31.45 N: the step command of the number example, walkthrough and demo */
  const R_CM = 12.7;                             /* 10-inch (1045) propeller radius, cm */
  const HOV = W / 4;
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const ln = (x1, y1, x2, y2, c, w) => `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" class="sv-l-${c}"${w ? ` style="stroke-width:${w}"` : ''} marker-end="url(#AH-${c})"/>`;
  const LANDH = () => -1.02;                     /* body origin when standing (stage3d landH for the x500); only used for the oracle's ground */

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
  /* engine limit: a figure plate is as wide as its caption text (shrink-to-fit), so give each plate svg its own width */
  const wide = (svg, px) => svg.replace('<svg ', `<svg style="width:min(${px}px,calc(100vw - 48px))" `);
  const swapFig = (root, svg) => { const s = root.querySelector('.flm-plate .flm-fig svg'); if (!s) return; const w = s.getAttribute('style') || ''; s.outerHTML = svg; const n = root.querySelector('.flm-plate .flm-fig svg'); if (n) { if (w) n.setAttribute('style', w); if (K.glow) K.glow(n); } };

  /* ---------------- figures (K.S, all ≤ 540 units wide so text stays readable on a 400 px phone) ---------------- */
  /* translation: the four forces on a tilted body, then the resultant (arrows are schematic) */
  const th15 = 15, cx = 200, cy = 150, ths = K.rad(th15);
  const tipx = cx + 115 * Math.sin(ths), tipy = cy - 115 * Math.cos(ths);
  const figTrans = S.svg(420, 300,
    S.quad(cx, cy, th15, 85, {}) +
    g('f-W', ln(cx, cy + 14, cx, cy + 104, 'bad', 3) + S.text(cx + 14, cy + 96, '重力 m·g', 'sv-s bad', 'start')) +
    g('f-T', ln(cx, cy, tipx, tipy, 'acc', 3.5) + S.text(tipx + 8, tipy + 4, '推力 T', 'sv-n', 'start') + S.text(tipx + 8, tipy + 20, '沿机身 z 轴', 'sv-s', 'start')) +
    g('f-D', ln(cx - 20, cy + 30, cx - 100, cy + 30, 'ink', 3) + S.text(cx - 104, cy + 50, '阻力 D', 'sv-t', 'start') + S.text(cx - 104, cy + 66, '和速度反向', 'sv-s', 'start')) +
    `<line x1="${cx + 110}" y1="${cy + 40}" x2="${cx + 165}" y2="${cy + 40}" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(cx + 137, cy + 60, '速度 v', 'sv-s') +
    g('f-F', ln(20, 40, 80, 58, 'warn', 2.5) + S.text(20, 30, '扰动 F（风、碰撞）', 'sv-s warn', 'start')) +
    g('f-A', ln(cx, cy, cx + 70, cy - 30, 'b', 4) + S.text(cx + 76, cy - 34, 'a = 合力 ÷ m', 'sv-nb', 'start')) +
    S.text(210, 290, '箭头只表示方向，长短不按比例', 'sv-s'),
    '平动：重力、推力、阻力、扰动加起来，除以质量就是加速度 a');

  /* the chain inside a multirotor model */
  const figChain = S.svg(480, 320,
    g('c-cmd', S.box(10, 20, 140, 56, '油门指令', '4 个电机，0–1')) +
    g('c-mot', S.box(170, 20, 140, 56, '电机', '一阶延迟 τ', 'hl')) +
    g('c-prop', S.box(330, 20, 140, 56, '每个桨', '推力 T = k·ω²')) +
    g('a1', ln(150, 48, 168, 48, 'soft')) + g('a2', ln(310, 48, 328, 48, 'soft')) + g('a3', ln(400, 76, 400, 128, 'soft')) +
    g('c-sum', S.box(330, 130, 140, 56, '合力 + 合力矩', '第 3 章的混控')) +
    g('a4', ln(330, 158, 312, 158, 'acc')) +
    g('c-ne', S.box(170, 130, 140, 56, '牛顿–欧拉方程', '求出加速度', 'hl')) +
    g('c-int', ln(170, 158, 152, 158, 'acc') + S.text(161, 122, '积分 h', 'sv-s acc')) +
    g('c-new', S.box(10, 130, 140, 56, '新的状态', '位置 · 速度 · 姿态')) +
    g('c-ext', S.box(100, 250, 370, 56, '外力：重力、阻力、地面效应、扰动', '阻力看速度，地面效应看高度', 'b')) +
    g('a5', ln(400, 250, 400, 190, 'b')) +
    g('a7', `<polyline points="80,186 80,278 98,278" class="sv-l-soft" stroke-dasharray="5 4" style="fill:none" marker-end="url(#AH-soft)"/>` + S.text(74, 236, '速度、高度', 'sv-s', 'end')),
    '一个多旋翼模型里的环节：指令 → 电机 → 桨 → 合力 → 方程 → 积分 → 新状态，外力再依赖新状态');

  /* motor first-order lag; o.hide95: the 3τ marker starts invisible (revealed by the pause scene) */
  function figLag(tau, o) {
    o = o || {};
    const pts = []; for (let t = 0; t <= 0.15001; t += 0.002) pts.push([t, exact(t, tau, TC).T]);
    const pl = 44, pr = 412, pb = 224, pt = 26, lx = t => pl + t / 0.15 * (pr - pl), ly = v => pb - (v - 26) / (32.5 - 26) * (pb - pt);
    const T63 = W + 0.632 * (TC - W), T95 = W + 0.95 * (TC - W);
    const plot = S.plot(0, 0, 420, 250, { title: '推力（N），横轴：时间（秒）', x: [0, 0.15], y: [26, 32.5], xt: [0, 0.03, 0.06, 0.09, 0.12], yt: [27, 29, 31],
      series: [{ pts: [[0, 26], [0, 26]], c: 'warn', dash: 1, label: '指令' }, { pts, c: 'acc', label: '实际' }] })
      .replace(/<polyline points="([^"]*)" class="sv-l-acc"\/>/, '<g class="l-T"><polyline points="$1" class="sv-l-acc trace" style="stroke-width:2.5"/></g>');
    return S.svg(420, 250, plot +
      g('l-cmd', `<polyline points="${lx(0)},${ly(W)} ${lx(0)},${ly(TC)} ${lx(0.15)},${ly(TC)}" class="sv-l-warn" stroke-dasharray="6 4" style="fill:none"/>`) +
      (tau <= 0.15 ? g('l-tau', `<line x1="${lx(tau)}" y1="${ly(T63)}" x2="${lx(tau)}" y2="${pb}" class="sv-l-b" stroke-dasharray="3 3" style="stroke-width:1.5"/><circle cx="${lx(tau)}" cy="${ly(T63)}" r="5" class="sv-fill-b"/>` +
        S.text(lx(tau) + 8, ly(T63) + 18, `τ = ${Math.round(tau * 1000)} ms：走完 63%`, 'sv-s b', 'start')) : '') +
      (3 * tau <= 0.15 ? `<g class="l-95"${o.hide95 ? ' style="opacity:0"' : ''}><line x1="${lx(3 * tau)}" y1="${ly(T95)}" x2="${lx(3 * tau)}" y2="${pb}" class="sv-l-soft" stroke-dasharray="3 3" style="stroke-width:1"/><circle cx="${lx(3 * tau)}" cy="${ly(T95)}" r="4" class="sv-fill-soft"/>` +
        S.text(lx(3 * tau) + 6, ly(T95) + 34, '3τ：95%', 'sv-s', 'start') + '</g>' : ''),
      '一阶延迟：指令一步跳上去，推力按指数曲线追上去');
  }

  /* rotor drag: the arrow grows with airspeed (schematic length) */
  function figDrag(v) {
    const L = 14 + v * 11;
    return S.svg(320, 250,
      `<ellipse cx="170" cy="100" rx="100" ry="11" class="sv-fill-acc" opacity=".45"/>` + S.text(270, 124, '桨盘', 'sv-s acc', 'end') +
      `<line x1="170" y1="100" x2="170" y2="160" class="sv-l-ink" style="stroke-width:4"/>` +
      `<rect x="150" y="160" width="40" height="22" rx="4" class="sv-fill-ink"/>` +
      `<line x1="205" y1="176" x2="${205 + 10 + v * 8}" y2="176" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(205, 200, `机身速度 v = ${v} m/s`, 'sv-s', 'start') +
      (v > 0 ? `<line x1="165" y1="78" x2="${(165 - L).toFixed(1)}" y2="78" class="sv-l-b" style="stroke-width:3" marker-end="url(#AH-b)"/>` + S.text(Math.max(60, 165 - L / 2), 66, '转子阻力 D', 'sv-nb') : S.text(170, 66, '不动：没有转子阻力', 'sv-s')) +
      S.text(160, 236, 'D ≈ −c × 转速 × 速度', 'sv-t'),
      '桨盘在空气里横着走，转动的桨叶产生一个向后的力，飞得越快越大');
  }

  /* ground effect (Cheeseman & Bennett 1955, isolated rotor): rotor over a floor + the curve */
  const cb = zr => 1 / (1 - Math.pow(1 / (4 * Math.max(zr, 0.6)), 2));
  const gePts = []; for (let zr = 0.6; zr <= 5.0001; zr += 0.05) gePts.push([zr, cb(zr)]);
  const gx = v => 194 + (v - 0.5) / 4.5 * 218, gy = v => 224 - (v - 1) / 0.25 * 198;
  function figGround(hcm) {
    const zr = hcm / R_CM, r = cb(zr), FY = 226, ry = FY - hcm * 2.5, hw = R_CM * 2.5;
    let wash = '';
    [-0.8, -0.3, 0.3, 0.8].forEach(f => {
      const x0 = 70 + f * hw, x1 = 70 + f * hw * 1.8;
      wash += `<path d="M${x0.toFixed(1)} ${ry + 8} Q ${x0.toFixed(1)} ${FY - 6} ${x1.toFixed(1)} ${FY - 4}" class="sv-l-b" stroke-dasharray="4 5" style="fill:none;stroke-width:1.4;opacity:.7"/>`;
    });
    return S.svg(420, 250,
      `<line x1="6" y1="${FY}" x2="140" y2="${FY}" class="sv-l-ink" style="stroke-width:3"/>` + S.text(70, FY + 18, '地面', 'sv-s') + wash +
      `<ellipse cx="70" cy="${ry}" rx="${hw}" ry="6" class="sv-fill-acc" opacity=".55"/><rect x="62" y="${ry - 16}" width="16" height="16" rx="3" class="sv-fill-ink"/>` +
      `<line x1="128" y1="${ry}" x2="128" y2="${FY}" class="sv-l-warn" style="stroke-width:2"/>` + S.text(132, (ry + FY) / 2 + 4, 'z', 'sv-nw', 'start') +
      `<line x1="70" y1="${ry - 22}" x2="${70 + hw}" y2="${ry - 22}" class="sv-l-acc" style="stroke-width:2"/>` + S.text(70 + hw / 2, ry - 28, 'R', 'sv-n') +
      S.plot(150, 0, 270, 250, { title: 'T / T∞（横轴 z ÷ R）', x: [0.5, 5], y: [1, 1.25], xt: [1, 2, 3, 4, 5], yt: [1, 1.1, 1.2], series: [{ pts: gePts, c: 'acc' }] }) +
      `<line x1="${gx(zr)}" y1="26" x2="${gx(zr)}" y2="224" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1.2"/>` +
      `<circle cx="${gx(zr)}" cy="${gy(r)}" r="6" class="sv-fill-warn"/>` +
      S.text(gx(zr) + (zr > 3.4 ? -10 : 10), gy(r) - 10, '+' + ((r - 1) * 100).toFixed(1) + '%' + (zr < 0.6 ? '（公式下限）' : ''), 'sv-n', zr > 3.4 ? 'end' : 'start'),
      '地面效应：越贴近地面，同样转速推得越多；几个桨半径以外基本消失');
  }

  /* explicit Euler on the motor lag: each segment follows the slope at its start */
  function figEuler(hms) {
    const h = hms / 1000, s = simulate(h, TAU, TC, 0.2, 'euler'), W0 = 440, pl = 44, pr = W0 - 8, pt = 26, pb = 214, y0 = 18, y1 = 44;
    const X = t => pl + t / 0.2 * (pr - pl), Y = v => pb - (K.clamp(v, y0 - 30, y1 + 30) - y0) / (y1 - y0) * (pb - pt);
    const exPts = []; for (let t = 0; t <= 0.2001; t += 0.002) exPts.push([t, exact(t, TAU, TC).T]);
    const r = h / TAU, div = r > 2, osc = r > 1;
    let seg = '';
    for (let i = 0; i + 1 < s.length && s[i][0] < 0.2; i++)
      seg += `<line x1="${X(s[i][0]).toFixed(1)}" y1="${Y(s[i][1]).toFixed(1)}" x2="${X(s[i + 1][0]).toFixed(1)}" y2="${Y(s[i + 1][1]).toFixed(1)}" class="sv-l-acc trace" style="stroke-width:2.5"/>` +
        `<circle cx="${X(s[i][0]).toFixed(1)}" cy="${Y(s[i][1]).toFixed(1)}" r="4" class="sv-fill-acc"/>`;
    const hx0 = X(0.02), hx1 = X(0.02 + h);
    return S.svg(W0, 240,
      `<defs><clipPath id="c4-eclip${hms}"><rect x="${pl}" y="${pt}" width="${pr - pl}" height="${pb - pt}"/></clipPath></defs>` +
      S.plot(0, 0, W0, 240, { title: `推力（N），h = ${hms} ms（τ 的 ${r.toFixed(2)} 倍）`, x: [0, 0.2], y: [y0, y1], xt: [0, 0.05, 0.1, 0.15], xu: ' s', yt: [20, 27, 31, 40],
        series: [{ pts: exPts, c: 'warn', dash: 1, label: '精确解' }, { pts: [[0, 0], [0, 0]], c: 'acc', label: '仿真' }] }) +
      `<g clip-path="url(#c4-eclip${hms})">${seg}</g>` +
      `<line x1="${hx0}" y1="44" x2="${hx1}" y2="44" class="sv-l-warn" style="stroke-width:2.5"/><line x1="${hx0}" y1="38" x2="${hx0}" y2="50" class="sv-l-warn"/><line x1="${hx1}" y1="38" x2="${hx1}" y2="50" class="sv-l-warn"/>` +
      S.text(hx1 + 6, 49, '一步 h', 'sv-s warn', 'start') +
      (osc ? `<rect x="${pr - 130}" y="${pb - 44}" width="124" height="32" rx="6" class="sv-fill-bad" opacity=".9"/><text x="${pr - 68}" y="${pb - 23}" text-anchor="middle" class="sv-t" style="fill:#fff">${div ? '数值发散' : '来回跳（假象）'}</text>` : ''),
      '显式欧拉：每步沿起点的斜率走 h；步长越大越偏离精确解');
  }

  /* walkthrough ledger (h = 10 ms), rows w0..w3 */
  const H = 0.01, rows = simulate(H, TAU, TC, 0.03, 'euler');   /* [t, T, v, z, a] after each step */
  const ex10 = exact(H, TAU, TC).T;
  const LCOL = [18, 62, 128, 206, 286, 372];
  const figLedger = S.svg(420, 190,
    ['步', '时间', '推力 T', '加速度 a', '速度 v', '高度 z'].map((t, i) => S.text(LCOL[i], 24, t, 'sv-t')).join('') +
    ['', 'ms', 'N', 'm/s²', 'm/s', 'm'].map((t, i) => S.text(LCOL[i], 42, t, 'sv-s')).join('') + `<line x1="4" y1="52" x2="416" y2="52" class="sv-l-grid"/>` +
    rows.map((r, i) => { const y = 78 + i * 30;
      return g('w' + i, `<rect x="6" y="${y - 20}" width="412" height="28" rx="5" class="sv-fill-tint" opacity=".0"/>` + S.text(LCOL[0], y, String(i), 'sv-n') + S.text(LCOL[1], y, (r[0] * 1000).toFixed(0), 'sv-n') +
        S.text(LCOL[2], y, f2(r[1]), 'sv-n') + S.text(LCOL[3], y, r[4].toFixed(3), 'sv-n') + S.text(LCOL[4], y, r[2].toFixed(4), 'sv-n') + S.text(LCOL[5], y, r[3].toFixed(5), 'sv-n')); }).join(''),
    '逐步计算表：步长 10 ms');
  const rowsShow = (root, k) => { for (let i = 0; i < 4; i++) { const e = root.querySelector('.flm-plate .w' + i); if (e) e.style.opacity = i <= k ? '' : '0'; } };

  /* 1 s height error for three step sizes */
  const errs = [[0.002, '2 ms'], [0.01, '10 ms'], [0.05, '50 ms']].map(([h, l]) => {
    const s = simulate(h, TAU, TC, 1, 'euler'), z = s[s.length - 1][3]; return [l, z, (exact(1, TAU, TC).z - z) * 1000];
  });
  const zEx1 = exact(1, TAU, TC).z;
  const figErr = S.svg(420, 190,
    S.text(10, 24, `1 秒后的高度：精确解 ${zEx1.toFixed(3)} m`, 'sv-t', 'start') +
    errs.map((e, i) => { const y = 52 + i * 44, w = e[2] / 45 * 230;
      return g('e' + i, S.text(80, y + 16, e[0], 'sv-t', 'end') + `<rect x="90" y="${y}" width="${w.toFixed(1)}" height="22" rx="4" class="sv-fill-${i === 2 ? 'bad' : 'acc'}" opacity=".75"/>` +
        S.text(98 + w, y + 16, `差 ${e[2].toFixed(1)} mm`, i === 2 ? 'sv-s bad' : 'sv-n', 'start')); }).join('') +
    S.text(210, 182, '条越长，算出的高度比精确解低得越多（左边是步长）', 'sv-s'),
    '步长越大，误差越大');

  /* rotation step (drawer) */
  const figRotStep = S.svg(540, 200,
    S.quad(120, 130, 0, 90, { fl: 66, fr: 56 }) + S.text(30, 50, '左 14.44 N', 'sv-n', 'start') + S.text(210, 60, '右 12.44 N', 'sv-n', 'end') +
    S.text(250, 40, '力矩 = (14.44 − 12.44) × 0.25 = 0.5 N·m', 'sv-s', 'start') +
    S.text(250, 70, '角加速度 = 0.5 ÷ 0.03 = 16.7 rad/s²', 'sv-n', 'start') +
    S.text(250, 104, '一步（10 ms）后的角速度：', 'sv-s', 'start') +
    S.text(250, 128, '0 + 16.7 × 0.01 = 0.167 rad/s', 'sv-n', 'start') +
    S.text(250, 160, '角度这一步还不变（用步首的角速度 0）', 'sv-s', 'start'), '转动也一样逐步积分');

  /* ---------------- formulas ---------------- */
  const TX_TRANS = 'm\\,\\cb{\\mathbf a} = \\cbad{m\\mathbf g} + \\cacc{\\mathbf R\\,T\\,\\mathbf e_z} + \\cink{\\mathbf D} + \\cwarn{\\mathbf F}';
  const TX_ROT = 'J\\,\\dot{\\boldsymbol\\omega} + \\boldsymbol\\omega \\times J\\boldsymbol\\omega = \\cwarn{\\boldsymbol\\tau}';
  const TX_LAG = '\\cb{\\tau}\\,\\dot T = \\cwarn{T_{\\text{指令}}} - \\cacc{T}';
  const TX_DRAG = '\\mathbf D = -c\\,\\omega\\,\\mathbf v_\\perp';
  const TX_GE = '\\frac{T}{T_\\infty} = \\frac{1}{1 - \\left(R / 4z\\right)^2}';
  const TX_EUL = 'x_{k+1} = x_k + \\cwarn{h}\\cdot \\cacc{f(x_k)}';

  /* ---------------- demos ---------------- */
  /* 预言机: the K.Quad side-view model predicts 1.5 s; the 3D vehicle flies the prediction (y = sideways, h = height) */
  function oracle(box, api) {
    const HOR = 1.5, Y0 = -1.5;
    const d = K.demo(box, '动手', '预言机：给一个指令，看模型算出的 1.5 秒', '');
    const cvh = K.canvas(d, 0.34, 150), ctl = K.box(d, 'controls'), out = K.box(d, 'readout');
    let pred = null, play = -1, shown = false;
    const recompute = () => { pred = null; play = -1; };
    const sTi = K.slider(ctl, { id: 'f4-tilt', label: '指令：倾角（正值向右倒）', min: 0, max: 25, step: 1, value: 15, fmt: v => v + '°', on: recompute });
    const sTh = K.slider(ctl, { id: 'f4-thr', label: '指令：总推力（占最大值）', min: 45, max: 58, step: 0.5, value: 53, fmt: v => v.toFixed(1) + '%', on: recompute });
    const br = K.box(ctl, 'btnrow');
    const bGo = K.btn(br, '放飞 ▶', () => { if (!pred) pred = predict(); play = 0; }, 'primary');
    K.box(d, 'legend', '上图：从飞机后面看（格子每格 1 m）。橙色虚线和虚影 = 模型算出的将来（0.75 s 和 1.5 s 后的位置）。右边三维图里的“◆ 0.5 s / 1.0 s / 1.5 s”标出同一条预言；点“放飞”，三维飞机就沿着它飞。');
    K.box(d, 'assume', '<b>简化：</b>第 3 章的示例飞机侧视模型（2.74 kg，二维）；倾角由一个理想化的姿态控制器自动去追指令值（控制器怎么做，第二部分讲）；不计阻力和地面效应。“放飞”回放的就是模型算出的那条轨迹。');
    function predict() {
      const q = new K.Quad({ x: 0, z: 1.5 }), o = [[0, q.x, q.z, q.th, q.T]];
      for (let n = 1; n <= HOR / 0.002; n++) { q.step(0.002, sTh.v / 100 * q.Tmax, K.att(q, K.rad(sTi.v))); if (n % 5 === 0) o.push([n * 0.002, q.x, q.z, q.th, q.T]); }
      return o;
    }
    const at = t => pred[Math.min(pred.length - 1, Math.round(t / 0.01))];
    const H3 = z => z + LANDH();
    api.loop(dt => {
      if (!pred) pred = predict();
      if (play >= 0) play = Math.min(HOR, play + dt);
      const c = K.col(), o = cvh.fit(), ctx = o.ctx, v = K.view(o.w, o.h, -0.5, 4.5, -0.05, 3.2, 8);
      K.grid(ctx, v, c, 1);
      ctx.save(); ctx.strokeStyle = c.warn; ctx.lineWidth = 2; ctx.setLineDash([6, 5]); ctx.beginPath();
      pred.forEach((p, i) => i ? ctx.lineTo(v.X(p[1]), v.Y(p[2])) : ctx.moveTo(v.X(p[1]), v.Y(p[2]))); ctx.stroke(); ctx.restore();
      [0.75, 1.5].forEach(t => { const p = at(t);
        K.drawQuad(ctx, v.X(p[1]), v.Y(p[2]), p[3], v.s * 2, { alpha: 0.3, color: c.warn });
        K.text(ctx, t + ' s 后', v.X(p[1]) + v.s * 0.3, v.Y(p[2]) - v.s * 0.75, c.warn, '600 12px "Noto Sans SC", sans-serif', 'center'); });
      const cur = play >= 0 ? at(play) : pred[0];
      K.drawQuad(ctx, v.X(cur[1]), v.Y(cur[2]), cur[3], v.s * 2, { thrust: [cur[4] / TMAX, cur[4] / TMAX] });
      const end = pred[pred.length - 1], p1 = at(0.5), p2 = at(1.0);
      bGo.textContent = play >= HOR ? '再放一次 ▶' : '放飞 ▶';
      out.innerHTML = `<span>指令：倾角 <b>${sTi.v}°</b>，推力 <b>${sTh.v.toFixed(1)}%</b></span><span>预言 1.5 秒后：往右 <b>${end[1].toFixed(2)} m</b>，高度 <b>${end[2].toFixed(2)} m</b>（起点 1.5 m）</span>` +
        (play >= 0 ? `<span>已飞 <b>${play.toFixed(2)} s</b></span>` : '');
      api.set({ y: Y0 + cur[1], h: H3(cur[2]), roll: K.deg(cur[3]), tot: cur[4], f1: cur[4] / 4, f2: cur[4] / 4, f3: cur[4] / 4, f4: cur[4] / 4,
        g1y: Y0 + p1[1], g1h: H3(p1[2]), g2y: Y0 + p2[1], g2h: H3(p2[2]), g3y: Y0 + end[1], g3h: H3(end[2]), gp: 1 });
      if (play >= HOR && !shown) { shown = true; api.done(`预言成真：飞机正好落在 1.5 s 的虚影上（往右 ${end[1].toFixed(2)} m）。`); }
    });
    return () => api.set({ gp: 0 });
  }

  /* thrust difference -> torque -> angular acceleration, on the shared stage (rear view, side-view model) */
  function torque(box, api) {
    const d = K.demo(box, '动手', '推力差 → 力矩 → 角加速度', '');
    const tl = K.telemetry(d, [{ key: 'L', label: '左侧', unit: 'N', fmt: v => v.toFixed(2) }, { key: 'R', label: '右侧', unit: 'N', fmt: v => v.toFixed(2) },
      { key: 't', label: '力矩', unit: 'N·m', fmt: v => v.toFixed(3) }, { key: 'a', label: '角加速度', unit: 'rad/s²', fmt: v => v.toFixed(1) }, { key: 'th', label: '0.2 s 转过', unit: '°', fmt: v => v.toFixed(0) }]);
    const ctl = K.box(d, 'controls');
    let seen0 = false, seen4 = false, T = 0;
    const s = K.slider(ctl, { id: 'f4-dF', label: '左右推力差（左边多推）', min: 0, max: 4, step: 0.1, value: 2, fmt: v => v.toFixed(1) + ' N', on: () => { T = 0; } });
    K.box(d, 'legend', '读数：力矩 = 推力差 × 0.25 m；角加速度 = 力矩 ÷ 0.03 kg·m²。右边三维图循环播放“从静止开始 0.2 s 内转过的角度”（½ × 角加速度 × 0.2²）。青色箭头 = 每个桨的推力，“快 / 慢”标出多推和少推的一侧。');
    K.box(d, 'assume', '<b>简化：</b>第 3 章“侧面飞一飞”的侧视模型：左右两侧各代表两个桨，力臂 0.25 m，转动惯量 0.03 kg·m²（真机力臂是 0.174 m）。只看转动，不管平移；电机延迟不计。');
    api.loop(dt => {
      const dF = s.v, L = W / 2 + dF / 2, R = W / 2 - dF / 2, tq = dF * ARM, al = tq / IY, th = K.deg(0.5 * al * 0.04);
      if (dF < 0.05) seen0 = true; if (dF > 3.95) seen4 = true;
      T = (T + dt) % 1.8;
      const ang = T < 0.6 ? th * Math.min(1, T / 0.6) * Math.min(1, T / 0.6) : T < 1.4 ? th : th * (1 - (T - 1.4) / 0.4);
      api.set({ f2: L / 2, f3: L / 2, f1: R / 2, f4: R / 2, roll: ang });
      tl.set({ L, R, t: tq, a: al, th });
      if (seen0 && seen4) api.done('看到了：推力差为 0 时不转；4 N 时力矩和角加速度都是 2 N 时的两倍。');
    });
  }

  /* motor lag with a tau slider */
  function lagDemo(box, api) {
    const d = K.demo(box, '动手', '电机时间常数 τ', '');
    const fg = K.h('<div></div>'); d.appendChild(fg);
    let lo = false, hi = false;
    const draw = v => { fg.innerHTML = K.fig(figLag(v / 1000), ''); if (K.glow) K.glow(fg.querySelector('svg'));
      if (v <= 10) lo = true; if (v >= 50) hi = true; if (lo && hi) api.done('τ 越小，推力追得越快；τ 越大，曲线越平缓。蓝点永远在 63% 的高度。'); };
    K.box(d, 'legend', '橙色虚线：指令（0 时刻从 26.88 N 跳到 31.45 N）；蓝绿曲线：实际推力；蓝点：1 个 τ（走完 63%）；灰虚线：3 个 τ（95%）。横轴：时间（秒），纵轴：推力（N）。');
    K.slider(K.box(d, 'controls'), { id: 'f4-ltau', label: '电机时间常数 τ', min: 10, max: 50, step: 5, value: 30, fmt: v => v + ' ms', on: draw });
    draw(30);
    K.box(d, 'assume', '<b>简化：</b>严格说一阶延迟的是电机转速，推力随转速变；这里直接把推力写成一阶延迟，方便看。示例飞机取 τ = 30 ms。');
  }

  /* ground effect with a height slider */
  function groundDemo(box, api) {
    const d = K.demo(box, '动手', '地面效应：桨离地越近，推得越多', '');
    const fg = K.h('<div></div>'); d.appendChild(fg);
    const tl = K.telemetry(d, [{ key: 'z', label: '离地', unit: 'cm', fmt: v => v.toFixed(1) }, { key: 'r', label: '几个桨半径', unit: 'R', fmt: v => v.toFixed(2) }, { key: 'p', label: '推力多出', unit: '%', fmt: v => v.toFixed(1) }]);
    const draw = v => { fg.innerHTML = K.fig(figGround(v), ''); const zr = v / R_CM; tl.set({ z: v, r: zr, p: (cb(zr) - 1) * 100 });
      if (zr >= 3) api.done(`离地 ${(zr).toFixed(1)} 个桨半径，只多 ${((cb(zr) - 1) * 100).toFixed(1)}%：地面效应只在贴地时明显。`); };
    K.box(d, 'legend', '左：侧视，青色椭圆是桨盘，z 是桨盘离地的高度，R 是桨半径（10 英寸桨 12.7 cm），蓝色虚线是被地面挡住的气流。右：纵轴 T / T<sub>∞</sub> = 离地 z 处的推力 ÷ 远离地面时同样转速的推力（∞ 读作“无穷远”）；横轴 z ÷ R = 离地高度是桨半径的几倍。橙点是现在的高度。');
    K.slider(K.box(d, 'controls'), { id: 'f4-gz', label: '桨盘离地高度', min: 6, max: 63, step: 0.1, value: R_CM, fmt: v => v.toFixed(1) + ' cm', on: draw });
    draw(R_CM);
    K.box(d, 'assume', '<b>简化：</b>单个旋翼的公式（Cheeseman &amp; Bennett 1955）；离地小于约 0.6 R 时不再适用（图里在 0.6 R 以下保持不变）。整架四旋翼的实测值和单桨不完全一样。');
  }

  /* step size: explicit Euler vs exact, with h, tau and the motor method */
  function stepDemo(box, api) {
    const d = K.demo(box, '动手', '拖步长、改 τ、换算法', '');
    const cv = K.canvas(d, 0.42, 200); if (K.glow) K.glow(cv);
    const tl = K.telemetry(d, [
      { key: 'r', label: 'h / τ', unit: '', fmt: v => v.toFixed(2), bar: [0, 3], warn: v => v > 2 ? 'bad' : v > 1 ? 'warn' : 'ok' },
      { key: 'st', label: '电机这一环', unit: '' },
      { key: 'err', label: '1 秒时高度误差', unit: 'mm', fmt: v => typeof v === 'number' && Math.abs(v) < 1e4 ? v.toFixed(1) : '—', warn: v => Math.abs(v) > 30 ? 'warn' : '' }]);
    const ctl = K.box(d, 'controls');
    let cache = null, sawDiv = false;
    const dirty = () => { cache = null; };
    const sH = K.slider(ctl, { id: 'f4-h', label: '仿真步长 h', min: 1, max: 80, step: 1, value: 10, fmt: v => v + ' ms', on: dirty });
    const sTau = K.slider(ctl, { id: 'f4-tau', label: '电机时间常数 τ', min: 10, max: 60, step: 5, value: 30, fmt: v => v + ' ms', on: dirty });
    const meth = K.seg(ctl, { label: '电机这一环怎么算', options: [['euler', '显式欧拉'], ['exp', '精确解（指数）']], value: 'euler', on: dirty });
    K.btn(K.box(ctl, 'btnrow'), '恢复默认', () => { sH.set(10); sTau.set(30); meth.set('euler'); }, 'primary');
    K.box(d, 'legend', '同一个情景：悬停中推力指令突然跳到 60%（31.45 N）。左图：电机推力（横轴毫秒）；右图：仿真算出的高度比精确解低多少毫米（横轴秒）。橙色虚线 = 精确解，蓝绿点 = 仿真每一步的结果。');
    K.box(d, 'assume', '<b>简化：</b>只看竖直方向，机身一直保持水平；没有控制器，推力指令是固定的一次阶跃；电机用一阶延迟（示例飞机 τ = 30 ms，可调）；不计阻力和地面效应；为了看清数值发散，推力不做 0 到最大值的限幅。“精确解”是这组方程用公式直接解出的答案，不是真实飞机的测量。高度这一环始终用显式欧拉。');
    function compute() {
      const h = sH.v / 1000, tau = sTau.v / 1000, sim = simulate(h, tau, TC, 1.2, meth.v), ex = [];
      for (let t = 0; t <= 1.2001; t += 0.004) { const e = exact(t, tau, TC); ex.push([t, e.T, e.v, e.z]); }
      sim.forEach(p => p.push((exact(p[0], tau, TC).z - p[3]) * 1000));
      let emax = 0; sim.forEach(p => { if (p[0] <= 1.2 && isFinite(p[5])) emax = Math.max(emax, Math.abs(p[5])); });
      let zEnd = null; for (const p of sim) if (p[0] <= 1.0000001) zEnd = p;
      const div = sim.some(p => !isFinite(p[1]) || Math.abs(p[1] - TC) > 15);
      return { h, tau, sim, ex, ymax: Math.min(200, Math.max(10, Math.ceil(emax * 1.25 / 5) * 5)), zErr: zEnd ? (exact(zEnd[0], tau, TC).z - zEnd[3]) * 1000 : NaN, div };
    }
    api.loop(() => {
      if (!cache) cache = compute();
      const C = cache, c = K.col(), o = cv.fit(), ctx = o.ctx, w2 = o.w / 2;
      const pA = K.plot(ctx, 0, 0, w2, o.h, { title: '电机推力', unit: 'N', x: [0, 0.3], y: [20, 42], xfmt: x => (x * 1000).toFixed(0) + 'ms',
        series: [{ pts: C.ex, i: 1, color: c.warn, dash: [6, 4], label: '精确解' }, { pts: C.sim, i: 1, color: c.acc, label: '仿真' }], hl: [{ v: TC, color: c.soft, label: '指令' }] });
      const pB = K.plot(ctx, w2, 0, w2, o.h, { title: '高度比精确解低', unit: 'mm', x: [0, 1.2], y: [-C.ymax * 0.1, C.ymax], xfmt: x => x.toFixed(1) + 's',
        series: [{ pts: [[0, 0], [1.2, 0]], color: c.warn, dash: [6, 4], label: '精确解' }, { pts: C.sim, i: 5, color: c.acc, label: '仿真' }] });
      ctx.fillStyle = c.acc;
      [[pA, 1, 0.3]].concat(C.h >= 0.02 ? [[pB, 5, 1.2]] : []).forEach(([p, i, tmax]) => C.sim.forEach(s => {
        if (s[0] > tmax || !isFinite(s[i])) return; ctx.beginPath(); ctx.arc(p.X(s[0]), p.Y(s[i]), 3, 0, 7); ctx.fill();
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
      tl.set({ r, st: verdict, err: isFinite(C.zErr) ? C.zErr : NaN });
      if (C.div) sawDiv = true;
      if (sawDiv && meth.v === 'exp' && r > 2) api.done('同样的大步长，电机这一环换成精确解就不发散了：发散是算法的问题，不是物理。');
    });
  }

  /* ---------------- the film ---------------- */
  const gLab = (k, t) => ({ id: 'g' + k, at: s => [-s.x, s['g' + k + 'y'] - s.y, s['g' + k + 'h'] - (typeof s.h === 'number' ? s.h : 0)], text: '◆ ' + t, op: 'gp', color: 'warn' });
  K.film({
    id: 'c4', num: 4, part: 1, title: '动力学模型', sub: '力和力矩怎样变成运动，仿真器怎样一步一步算出来', minutes: 20,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c5', num: 5, title: '传感器与状态估计' },
    state: { tot: W, totA: 0, wt: 0, resA: 0, gp: 0, g1y: 0, g1h: 0, g2y: 0, g2h: 0, g3y: 0, g3h: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      rear: { caz: PI, cel: 0.16, cdist: 1.7, cty: 0 }, side: { caz: PI / 2, cel: 0.14, cdist: 2.6, cty: 0.1 },
      far: { caz: PI, cel: 0.14, cdist: 7.0, cty: 0.25, cfol: 0.5 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f2(s.tot)} N`, legend: '总推力（粗）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f2(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'res', at: [0.42, 0, 0], dir: [0, 0, 1], N: s => Math.max(0, s.tot - W), op: 'resA', color: 'b', w: 0.012, label: s => `合力 ${f2(Math.max(0, s.tot - W))} N`, lpad: 0.05, legend: '合力（推力 − 重量）' },
      ],
      labels: [gLab(1, '0.5 s'), gLab(2, '1.0 s'), gLab(3, '1.5 s')],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 4 章', say: '给我现在，我算出将来。', toc: '给我现在，我算出将来', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 飞机下一瞬间会怎么动？“牛顿–欧拉方程”说的是什么？② 真实的电机、空气、地面让理想模型差在哪里？③ 仿真器怎样一步步“算”出运动？步长为什么不能太大？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 1 章（电机与桨）、第 2 章（机体坐标系、旋转矩阵）、第 3 章（推力和力矩）。',
        st: { cam: 'low', h: 'land', spin: 0, rot: 0 },
        beats: [{ at: 0.3, set: { spin: 1 }, dur: 1.0 }, { at: 0.8, set: { h: 0 }, dur: 2.6 }, { at: 0.2, set: { caz: PI + 1.15, cel: 0.22, cdist: 1.9 }, dur: 8, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放；它展示的是布局，不是真机套件的精确外形。${K.ours('', '')}所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。机身的动作是示意，按本章的示例模型摆出来，不是完整的仿真。</p>` }] },
      { id: 'oracle0', kick: '动力学模型', say: '动力学模型是一台预言机。', toc: '动力学模型 = 预言机',
        sub: '给它<b>现在</b>：位置、速度和<b>姿态</b>（第 2 章讲过：机身的三个转角），这几样合称<b>状态</b>；再给它<b>指令</b>：推力和力矩（第 3 章）。它就算出<b>下一刻</b>的状态。一刻接一刻算下去，就是将来。下面四格依次亮起。',
        chips: [{ t: '现在', s: '位置 · 速度 · 姿态' }, { t: '+ 指令', s: '推力 · 力矩' }, { t: '→ 模型', s: '本章的方程' }, { t: '→ 将来', s: '下一刻的状态' }],
        note: '仿真器、状态估计（第 5 章）、控制器设计（第二部分）都要用这台预言机。',
        st: { cam: 'hero' },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: [0, 1] }, { at: 2.2, chip: [0, 1, 2] }, { at: 3.0, chip: [0, 1, 2, 3] }, { at: 3.4, show: '.flm-note' }] },
      { id: 'oracle', kick: '动手', type: 'demo', say: '先玩一下：给一个指令，看模型算出的 1.5 秒。', toc: '动手：预言机',
        task: '<ol><li>把倾角调到 0°、推力调到 51.5%（第 3 章：悬停约需最大推力的 51%）：橙色虚线几乎缩成一点，飞机原地悬停。</li><li>把倾角拉大：预言的终点往右移得更远；推力不加，终点就比起点低。</li><li>每改一次，虚影立刻重算。点“放飞”，看三维里的飞机沿着“◆”标记飞过去。</li></ol>',
        st: { cam: 'far', roll: 0, lab: 0, rot: 0.5, flow: 0.2 },
        mount: oracle },

      /* ---------- 平动 ---------- */
      { sec: '力决定加速度', id: 'forces', kick: '平动', say: '所有力加起来，除以质量，就是加速度。', small: 1, toc: '所有力加起来 ÷ 质量 = 加速度',
        fig: wide(figTrans, 480), figCap: '侧视示意图，机身倾斜 15°。箭头只表示方向，长短不按比例。蓝色箭头 = 加速度 a。',
        cap: '飞机身上有四种力（<b>力</b>的单位是牛顿 N）。<b>点一下</b>，一个一个加上去。',
        beats: [
          { click: true, on: ['.f-W'], cap: '<b>重力</b>（红）：质量 × 9.81 m/s²，永远竖直向下。' },
          { click: true, on: ['.f-W', '.f-T'], cap: '<b>推力</b>（青）：四个桨的总和，只能沿机身 z 轴，也就是机身的“头顶”方向（第 3 章）。' },
          { click: true, on: ['.f-W', '.f-T', '.f-D'], cap: '<b>阻力</b>（和文字同色）：和速度方向相反，飞得越快越大。' },
          { click: true, on: ['.f-W', '.f-T', '.f-D', '.f-F'], cap: '<b>扰动</b>（橙）：风、碰撞、挂上去的东西。' },
          { click: true, on: ['.f-A', '.f-W', '.f-T', '.f-D', '.f-F'], cap: '<b>四个力加起来，再 ÷ 质量</b> = 加速度 a（蓝）。加速度 = 速度每秒变多少，单位 m/s²。' }] },
      { id: 'numbers', type: 'count', kick: '数字例子', say: '推力 31.45 N，重量 26.88 N：多出 4.57 N。', small: 1, toc: '数字例子：1.67 m/s²',
        sub: '机身水平，推力朝上、重量朝下，两个一减就是“合力”。这 4.57 N 推着 2.74 kg 的飞机，每秒往上多 1.67 m/s 的速度。',
        read: [ro('推力', TC, 2, 'N', 'acc'), ro('重量', W, 2, 'N', 'bad', '2.74 × 9.81 ='), ro('合力', TC - W, 2, 'N', 'b', '31.45 − 26.88 ='), ro('加速度', (TC - W) / M, 2, 'm/s²', 'b', '4.57 ÷ 2.74 =')],
        note: '31.45 N 是最大推力 52.4 N 的 60%，后面“用数字走一遍”还会用它。',
        st: { cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.8, cty: 0.1, h: 0, totA: 1, wt: 1, tot: W, rot: 0.25 },
        beats: [{ at: 0.4, show: '.r0, .r1' }, { at: 1.0, set: { tot: TC }, dur: 0.6 }, { at: 1.6, set: { resA: 1 }, dur: 0.5, show: '.r2' }, { at: 2.4, show: '.r3' }, { at: 2.6, set: { h: 0.35 }, dur: 2.2, e: 'in' }, { at: 3.4, show: '.flm-note' }] },
      { id: 'newton', type: 'formula', kick: '写成式子', say: '质量 × 加速度 = 所有力加起来。', toc: '式子：m a = 所有力之和',
        tex: TX_TRANS,
        sym: [['m', '质量 2.74 kg'], ['\\mathbf a', '加速度（m/s²）'], ['\\mathbf g', '重力加速度：竖直向下 9.81 m/s²'], ['T', '四个桨推力的总和（一个数，N）'], ['\\mathbf e_z', '沿机身 z 轴、长度为 1 的箭头'],
          ['\\mathbf R', '旋转矩阵（第 2 章：把机身上的方向换算成世界里的方向）'], ['\\mathbf D', '阻力'], ['\\mathbf F', '扰动']],
        sub: '粗体字母是<b>矢量</b>：既有大小又有方向的量，就是图里的箭头。所以 <b>R</b>·T·<b>e</b><sub>z</sub> 读作“沿机身 z 轴、大小为 T 的推力箭头”。这条就是牛顿第二定律，管“位置怎么变”，叫<b>平动</b>。颜色和图里的箭头一一对应。',
        fig: wide(figTrans, 440), figCap: '颜色和左边式子一一对应：红 = 重力，青 = 推力，和文字同色 = 阻力，橙 = 扰动，蓝 = 加速度。',
        more: [{ t: '坐标系', html: '<p>这里世界坐标的 z 轴朝上（第 2 章的 ENU / FLU：东–北–天，前–左–上），所以重力是 −9.81 m/s² 的 z 分量。PX4 内部用 NED（北–东–地，z 朝下），写法不同，物理一样。</p>' }] },

      /* ---------- 转动 ---------- */
      { sec: '力矩决定角加速度', id: 'torque0', type: 'count', kick: '转动', say: '两边推力不一样，机身就开始转。', toc: '两边推力不一样 → 转',
        sub: '第 3 章讲过：<b>力矩</b> = 力 × 力臂，是让东西转起来的“劲”。从后面看，左右两侧各代表两个桨，力臂取 0.25 m（第 3 章“侧面飞一飞”的模型）。左边多推 1 N、右边少推 1 N。',
        read: [ro('左侧', W / 2 + 1, 2, 'N', 'acc', '13.44 + 1 ='), ro('右侧', W / 2 - 1, 2, 'N', 'acc', '13.44 − 1 ='), ro('力矩', 2 * ARM, 2, 'N·m', 'warn', '(14.44 − 12.44) × 0.25 =')],
        note: '慢动作：机身转起来的过程放慢了。',
        st: { cam: 'rear', lab: 1, lt: 'fs' },
        beats: [{ at: 0.4, show: '.r0, .r1', set: { f2: (W / 2 + 1) / 2, f3: (W / 2 + 1) / 2, f1: (W / 2 - 1) / 2, f4: (W / 2 - 1) / 2 }, dur: 0.4 }, { at: 1.4, show: '.r2' }, { at: 1.6, set: { roll: 19 }, dur: 3, e: 'in' }, { at: 4.0, show: '.flm-note' }] },
      { id: 'inertia', type: 'count', kick: '转得多快', say: '力矩 ÷ 转动惯量 = 角加速度。', toc: '力矩 ÷ 转动惯量 = 角加速度',
        sub: '<b>转动惯量</b> J 说的是“转起来有多费劲”，相当于转动里的质量（单位 kg·m²）。<b>角加速度</b> = 角速度每秒增加多少；角速度用 rad/s（弧度每秒，1 rad ≈ 57°）。和“力 ÷ 质量 = 加速度”一模一样。',
        read: [ro('力矩', 2 * ARM, 2, 'N·m', 'warn'), ro('转动惯量 J', IY, 2, 'kg·m²', 'ink'), ro('角加速度', 2 * ARM / IY, 1, 'rad/s²', 'b', '0.5 ÷ 0.03 =')],
        st: { cam: 'rear', lab: 1, lt: 'fs', f2: (W / 2 + 1) / 2, f3: (W / 2 + 1) / 2, f1: (W / 2 - 1) / 2, f4: (W / 2 - 1) / 2, roll: 19 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2' }] },
      { id: 'dF', kick: '动手', type: 'demo', say: '拖一下推力差，看机身转得多快。', toc: '动手：推力差',
        task: '<ol><li>默认 2 N：力矩 0.5 N·m，角加速度 16.7 rad/s²，0.2 s 转过约 19°。</li><li>把推力差拖到 0：力矩为 0，机身不再转。</li><li>拖到 4 N：力矩和角加速度都变成 2 N 时的两倍，0.2 s 转过约 38°。</li></ol>',
        st: { cam: 'rear', cdist: 1.9, lab: 1, lt: 'fs' },
        mount: torque },
      { id: 'eulereq', type: 'formula', kick: '写成式子', say: '转动惯量 × 角加速度 = 力矩。', toc: '式子：J ω̇ = τ',
        tex: TX_ROT,
        sym: [['J', '转动惯量（kg·m²）'], ['\\boldsymbol\\omega', '角速度（rad/s；ω 读“欧米伽”）'], ['\\dot{\\boldsymbol\\omega}', 'ω 头上加一点：ω 每秒变多少，就是角加速度（rad/s²）'], ['\\boldsymbol\\tau', '力矩（N·m；τ 读“套”）'], ['\\boldsymbol\\omega\\times J\\boldsymbol\\omega', '陀螺项：平常只有力矩的几个百分点，入门先不管']],
        sub: '先看左边第一项和右边：<b>J × 角加速度 = 力矩</b>，和“m × a = 力”一模一样，只是换成了转动（这条叫<b>欧拉方程</b>）。本课程里字母头上的点都读作“每秒变多少”。中间的 × 是两个箭头之间的一种乘法（叉乘），这一项只在机身同时绕两根轴转时才出现。',
        st: { cam: 'rear', lab: 0, roll: 0 },
        more: [{ t: '陀螺项有多大；侧视模型的数', html: `<p>J 其实是三个方向各一个数（绕前后、左右、上下三根轴各有一个转动惯量）。ω × (J·ω) 叫<b>陀螺项</b>：机身同时绕两个轴转时，三个方向的惯量不一样，会互相“拐”一下。举个数：取 PX4 的 Gazebo x500 仿真模型里机身的惯量 J = diag(0.0217, 0.0217, 0.040) kg·m²（diag = 三根轴各自的数），同时以 1 rad/s 滚转、2 rad/s 偏航，ω × (J·ω) 只在俯仰方向有 0.037 N·m，约是 0.5 N·m 的 7%。一般飞行时角速度更小，所以入门推导常先略掉它；大角速度机动时要算上。</p>
<p>前几幕用的是本课程示例飞机的侧视模型：每侧代表两个桨，力臂 0.25 m，转动惯量取 0.03 kg·m²。14.44 N / 12.44 N 是第 3 章的例子。</p>` }] },
      { id: 'ne', kick: '合起来', say: '两条合起来，叫牛顿–欧拉方程。', toc: '牛顿–欧拉方程',
        sub: '把整架飞机看成一块不会变形的<b>刚体</b>：力决定它怎么移动（<b>平动</b>，牛顿第二定律），力矩决定它怎么转（<b>转动</b>，欧拉方程）。这两条就是预言机的核心。',
        chips: [{ t: '力 ÷ 质量', s: '= 加速度 → 速度 → 位置' }, { t: '力矩 ÷ 转动惯量', s: '= 角加速度 → 角速度 → 姿态' }], chipCols: 2,
        st: { cam: 'hero', roll: 0, tot: W, totA: 0 },
        beats: [{ at: 0.6, chip: 0, set: { y: 0.3 }, dur: 1.4 }, { at: 2.2, chip: [0, 1], set: { yaw: 30 }, dur: 1.6 }, { at: 4.0, set: { y: 0, yaw: 0 }, dur: 1.2 }] },

      /* ---------- 链 ---------- */
      { sec: '模型是一条链', id: 'chain', kick: '全貌', say: '指令要先过电机、桨、外力几关，才变成运动。', small: 1, toc: '模型是一条链',
        fig: wide(figChain, 520), figCap: 'ω：桨的转速；k：推力系数。蓝框：外力。虚线：新的状态又反过来影响外力。',
        cap: '前面的方程只管“力 → 加速度”。真实飞机里，力本身也不是想要多少就有多少。<b>点一下</b>，跟着一条指令走一遍。',
        beats: [
          { click: true, on: ['.c-cmd', '.c-mot', '.a1'], focus: { t: '.c-mot', label: '电机' }, cap: '<b>油门 → 电机</b>：电机要几十毫秒才转到位（@{lag}细讲）。' },
          { click: true, on: ['.c-mot', '.c-prop', '.a2'], focus: { t: '.c-prop', label: '桨' }, cap: '<b>电机 → 桨</b>：转速 ω 变成推力 T = k·ω² 和反扭矩（k 叫推力系数；第 1 章：推力和转速的平方成正比）。' },
          { click: true, on: ['.c-prop', '.c-sum', '.c-ext', '.a3', '.a5'], focus: { t: '.c-sum', label: '合力' }, cap: '<b>合力</b>：桨的力加上外力（重力、阻力、地面效应、扰动）。' },
          { click: true, on: ['.c-ne', '.c-int', '.c-new', '.a4'], focus: { t: '.c-int', label: '积分' }, cap: '<b>方程 → 积分</b>：牛顿–欧拉方程给出加速度。<b>积分</b>：知道一个量每秒变多少，就一小段一小段地把变化加上去，得到新的速度和位置；h 是每一小段的时长（@{euler}细讲）。' },
          { click: true, on: ['.c-new', '.c-ext', '.a7'], focus: { t: '.c-ext', label: '外力' }, cap: '<b>再回到外力</b>：阻力看速度，地面效应看高度，所以外力也跟着新状态变。接下来三节逐个看：电机、空气和地面、积分。' }] },

      /* ---------- 电机 ---------- */
      { sec: '电机要几十毫秒才跟上', id: 'rw1', kick: '第一个直觉', rw: { from: '给了推力指令，推力立刻就到？', to: '电机带着桨有惯性：推力要追几十毫秒。' }, toc: '推力不会立刻到位',
        sub: '桨转得越快推力越大（第 1 章），可转速不能瞬间改变：电机得先把桨“拧”快。',
        st: { cam: 'hero' },
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }, { at: 2.0, set: { f1: TC / 4, f2: TC / 4, f3: TC / 4, f4: TC / 4 }, dur: 2.4, e: 'out' }] },
      { id: 'lag', kick: '慢动作', say: '指令一步跳上去，推力按曲线追上去。', small: 1, toc: '一阶延迟：推力追上指令',
        fig: wide(figLag(TAU, { hide95: 1 }), 520), figCap: '横轴：时间（秒）；纵轴：推力（N）。橙色虚线 = 指令，蓝绿曲线 = 实际推力，蓝点 = 1 个 τ。', glow: 1,
        cap: '<b>阶跃</b>：指令在某一刻突然从一个值跳到另一个值，像台阶一样。<b>点一下</b>，一条一条看。',
        beats: [
          { click: true, on: ['.l-cmd'], focus: { t: '.l-cmd', label: '指令' }, cap: '<b>指令</b>（橙色虚线）：0 时刻从 26.88 N 一步跳到 31.45 N（最大推力的 60%）。' },
          { click: true, on: ['.l-cmd', '.l-T'], focus: { t: '.l-T', label: '实际推力' }, cap: '<b>实际推力</b>（蓝绿）：差得多时追得快，快追上时越追越慢。' },
          { click: true, on: ['.l-cmd', '.l-T', '.l-tau'], cap: `过了 <b>τ = 30 ms</b>，走完差值的 <b>63%</b>（${f2(exact(TAU, TAU, TC).T)} N）。τ 叫<b>时间常数</b>（τ 读“套”），越大追得越慢。` }] },
      { id: 'lag3', type: 'pause', kick: '停一下，想一想', say: '那 90 ms（3 个 τ）后，走完多少？', toc: '3 个 τ 后走完多少？',
        sub: '提示：越接近指令追得越慢。每过一个 τ，剩下的差值只剩 37%。',
        think: { a: '约 95%：还差一点点。', why: '37% × 37% × 37% ≈ 5%，所以只剩约 5%。理论上永远差一点点；它不会停住，也不会冲过头（曲线只会越来越平）。' },
        fig: wide(figLag(TAU, { hide95: 1 }), 500), figCap: '灰色虚线（点开答案后出现）= 3 个 τ。', glow: 1,
        beats: [{ click: true, reveal: 1, on: ['.l-95', '.l-T'], fn: ctx => { const e = ctx.root.querySelector('.flm-plate .l-95'); if (e) e.style.opacity = ''; } }] },
      { id: 'lagf', type: 'formula', kick: '写成式子', say: '推力每秒变多少 = (指令 − 现在的推力) ÷ τ。', toc: '式子：一阶延迟',
        tex: TX_LAG,
        sym: [['T', '实际推力（N）'], ['\\dot T', 'T 每秒变多少（头上一点）'], ['T_{\\text{指令}}', '控制器要的推力（N）'], ['\\tau', '时间常数（秒；示例飞机 30 ms）']],
        sub: '差得多就追得快，快追上时就追得慢，所以永远是一条越来越平的曲线。这种环节叫<b>一阶延迟</b>。规律：过 1 个 τ 走完 63%，过 3 个 τ 走完 95%。',
        fig: wide(figLag(TAU), 440), figCap: '颜色和式子对应：橙 = 指令，青 = 实际推力，蓝 = τ。', glow: 1,
        more: [{ t: '严格地说；对控制的后果', html: '<p>严格说一阶延迟的是电机转速，推力随转速变；这里直接写成推力，方便看。63% 和 95% 来自这条方程的解：走完的比例 = 1 − e<sup>−t/τ</sup>，t = τ 时是 1 − e<sup>−1</sup> ≈ 0.63，t = 3τ 时 ≈ 0.95（e ≈ 2.718）。</p><p>后果：控制器下令之后，力要过几十毫秒才到位。内环越快（第 6 章的角速度环每秒几百次），这个延迟越显眼，PX4 和控制器设计都要考虑它。</p>' }] },
      { id: 'tau', kick: '动手', type: 'demo', place: 'plate', say: '拖动 τ，看推力追得多快。', toc: '动手：电机时间常数',
        task: '<ol><li>把 τ 拖到 10 ms：曲线很快就贴上指令，蓝点（63%）移到最左边。</li><li>拖到 50 ms：曲线平缓得多，150 ms 时还没完全追上。</li><li>回到 30 ms（示例飞机的值）。</li></ol>',
        mount: lagDemo },

      /* ---------- 空气和地面 ---------- */
      { sec: '空气和地面也会推一把', id: 'drag', kick: '转子阻力', say: '飞得越快，桨“拖”得越多。', toc: '转子阻力',
        fig: wide(figDrag(0), 400), figCap: '侧视示意：青色 = 桨盘，虚线箭头 = 机身速度，蓝箭头 = 转子阻力（只表示和速度成正比，不按真实大小）。',
        sub: '<b>桨盘</b>：桨转起来扫过的那个圆盘。桨盘横着在空气里走，会产生一个向后的力，叫<b>转子阻力</b>：转速越高、飞得越快越大。几米每秒以后就看得见：同样倾角飞不了那么快，刹车时又帮你减速。',
        beats: [{ at: 1.2, fn: ctx => swapFig(ctx.root, figDrag(5)) }, { at: 2.6, fn: ctx => swapFig(ctx.root, figDrag(10)) }],
        more: [{ t: '公式：转子阻力', html: `${K.tex(TX_DRAG, { display: true })}<p>D：每个桨的转子阻力；c：阻力系数；ω：桨的转速；v<sub>⊥</sub>：桨相对空气、在桨盘平面内的速度分量；负号：和速度反向。原因：桨盘横着穿过空气时，前进那一侧的桨叶迎风更强。机身本身也有阻力（和速度平方成正比）。低速时这些力都不大。</p>` }] },
      { id: 'ge', type: 'pause', kick: '停一下，想一想', say: '桨离地只有一个桨半径，同样转速，推力会？', small: 1, toc: '贴地时推力会怎样？',
        sub: '10 英寸桨，半径 R = 12.7 cm。提示：桨往下吹的气流，这时被地面挡住了。',
        think: { a: '变大几个百分点：约 +6.7%。', why: '气流被地面挡住，像垫了一层气垫，这叫“地面效应”。离地 2 个桨半径时只剩 +1.6%。所以起飞、降落、贴地悬停时，飞机像被“托”了一下。' },
        st: { cam: 'low', cdist: 2.1, h: -0.9, flow: 1, rot: 0.4 } },
      { id: 'ground', kick: '动手', type: 'demo', place: 'plate', say: '拖动高度，看地面效应有多大。', toc: '动手：地面效应',
        task: '<ol><li>默认 12.7 cm（1 个桨半径）：推力多出 6.7%。</li><li>拖到 25.4 cm（2 个桨半径）：只剩 +1.6%。</li><li>拖到 38 cm 以上（3 个桨半径）：不到 1%。所以只有起降、贴地时才明显。</li></ol>',
        mount: groundDemo,
        more: [{ t: '公式：地面效应', html: `${K.tex(TX_GE, { display: true })}<p>T：离地 z 处的推力；T<sub>∞</sub>：远离地面时同样转速的推力；R：桨半径（10 英寸桨 12.7 cm）；z：桨盘离地高度。公式来自直升机研究（Cheeseman &amp; Bennett 1955，单个旋翼），z 小于约 0.6 R 时不再适用；整架四旋翼的实测值和单桨不完全一样（Sanchez-Cuevas 等 2017）。后果：起飞、降落、贴地悬停时飞机像被“托”了一下，高度控制容易轻微抖动；贴近天花板时会被“吸”上去（天花板效应）。</p>` }] },

      /* ---------- 仿真器 ---------- */
      { sec: '仿真器一步一步算', id: 'euler', kick: '积分', say: '把时间切成小步，每步沿“现在的斜率”走一小段。', small: 1, toc: '把时间切成小步',
        fig: wide(figEuler(10), 500), figCap: '横轴：时间（秒）；纵轴：电机推力（N）。橙色虚线 = 精确解，蓝绿折线 = 仿真，每段沿起点的斜率走 h = 10 ms。', glow: 1,
        sub: '方程只告诉我们“每秒变多少”，计算机没法连续地算。它把时间切成一小段一小段（每段长 h，叫<b>步长</b>），每段假设变化率不变，往前推一步。<b>斜率</b> = 曲线在这一点有多陡，也就是这个量现在每秒变多少。橙色虚线是<b>精确解</b>：用数学公式直接解出的准确答案，用来检查仿真算得对不对。' },
      { id: 'eulf', type: 'formula', kick: '写成式子', say: '下一步的值 = 这一步的值 + 步长 × 这一步的变化率。', toc: '式子：显式欧拉法',
        tex: TX_EUL,
        sym: [['x', '任何一个随时间变的量（推力、速度、高度、角度……，统称状态）'], ['x_k', '第 k 步的值（下标 k = 第几步）'], ['h', '步长：每一步的时长（秒）'], ['f(x_k)', 'x 现在每秒变多少，也就是斜率']],
        sub: '只用这一步<b>开头</b>的斜率，这种做法叫<b>显式欧拉法</b>，是最简单的积分方法。所有仿真器做的都是这件事，只是更讲究。',
        fig: wide(figEuler(10), 440), figCap: '橙色 = 步长 h，青色 = 每段的斜率。', glow: 1 },
      { id: 'h45', type: 'pause', kick: '停一下，想一想', say: '步长 45 ms（τ 的 1.5 倍），仿真出的推力会怎样？', small: 1, toc: '步长 45 ms 会怎样？',
        sub: '电机这一环：每走一步，“离指令还差多少”就乘上 (1 − h/τ)。h = 10 ms 时这个数是 0.67，差值一步步变小。h = 45 ms 时，它是 1 − 1.5 = <b>−0.5</b>。',
        think: { a: '越过指令，来回跳。', why: '乘 −0.5：差值的正负每步翻一次（冲过指令、又退回来），大小每步减半，所以来回跳着慢慢收敛。这种“跳”是算法造成的假象，真实电机不会这样。' },
        st: { cam: 'hero' } },
      { id: 'hsteps', kick: '换个步长', say: '步长越大，偏得越多；超过 2τ 就发散。', small: 1, toc: '步长 10 / 45 / 70 ms',
        fig: wide(figEuler(10), 500), figCap: '橙色虚线 = 精确解；蓝绿 = 仿真（每个点是一步）。', glow: 1,
        cap: '<b>h = 10 ms</b>：每步差值乘 1 − 10/30 = 0.67，一步步变小，贴着精确解。<b>点一下</b>，换成 45 ms。',
        beats: [
          { click: true, fn: ctx => swapFig(ctx.root, figEuler(45)), cap: '<b>h = 45 ms</b>：乘数 −0.5，冲过指令、退回来，来回跳着慢慢收敛。<b>点一下</b>，换成 70 ms。' },
          { click: true, fn: ctx => swapFig(ctx.root, figEuler(70)), cap: '<b>h = 70 ms</b>（大于 2τ = 60 ms）：乘数 −1.33，比 −1 还小，差值越乘越大，冲向无穷大，这叫<b>数值发散</b>。这是算法出的错，不是物理。' }] },
      { id: 'rw2', kick: '第二个直觉', rw: { from: '仿真步长随便取？', to: '显式欧拉：步长超过 2τ（60 ms）就会发散。' }, toc: '步长不能随便取',
        sub: '经验：步长要比模型里最快的时间常数小很多（例如十分之一以下）。MuJoCo、Gazebo 这类物理引擎每步通常是 1–4 ms。' + K.ours('', ''),
        st: { cam: 'hero' },
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }],
        more: [{ t: '步长怎么选、别的积分方法', html: '<p>经验：步长要比模型里最快的时间常数小很多（例如十分之一以下）。</p><p>常见的改进：<b>半隐式欧拉</b>（先更新速度，再用新速度更新位置；本课程的演示飞机就是这样算的），<b>龙格–库塔法</b>（RK4，一步里多算几次斜率取平均，更准），<b>隐式方法</b>（用这一步结尾的值，最稳，但每步要解方程）。对一阶延迟这种简单环节，还可以直接用它的精确解：每步走完差值的 1 − e<sup>−h/τ</sup>，无论步长多大都不会发散。</p>' }] },
      { id: 'walk', kick: '用数字走一遍', say: '悬停在 2 m，推力指令突然加到 60%，步长 10 ms。', small: 1, toc: '用数字走一遍',
        fig: wide(figLedger, 500), figCap: '每一行是一步之后的值。推力 → 加速度 → 速度 → 高度，每一环晚一步。',
        cap: `<b>准备</b>（第 0 行）：高度 2 m、速度 0，推力等于重量 <b>${f2(W)} N</b>。指令一下加到 <b>${f2(TC)} N</b>（0.6 × 52.4）。每次往前算 h = 10 ms。<b>点一下</b>，算第 1 步。`,
        beats: [
          { at: 0, fn: (ctx, inst) => { if (!inst) rowsShow(ctx.root, 0); } },
          { click: true, fn: ctx => rowsShow(ctx.root, 1), on: ['.w1'], cap: `<b>第 1 步</b>：电机追上差值的 h/τ = 10/30 = 1/3：${f2(W)} + (${f2(TC)} − ${f2(W)}) ÷ 3 = <b>${f2(rows[1][1])} N</b>（精确解 ${f2(ex10)} N）。加速度用这一步<b>开头</b>的推力，所以还是 0。` },
          { click: true, fn: ctx => rowsShow(ctx.root, 2), on: ['.w2'], cap: `<b>第 2 步</b>：多出 ${f2(rows[1][1] - W)} N，÷ 2.74 kg = 加速度 <b>${rows[1][4].toFixed(3)} m/s²</b>；速度 = 0 + ${rows[1][4].toFixed(3)} × 0.01 = <b>${rows[2][2].toFixed(4)} m/s</b>。` },
          { click: true, fn: ctx => rowsShow(ctx.root, 3), on: ['.w3'], cap: `<b>第 3 步</b>：高度第一次动了：2 + ${rows[2][2].toFixed(4)} × 0.01 = <b>${rows[3][3].toFixed(5)} m</b>。推力 → 加速度 → 速度 → 高度，每一环晚一步。` }],
        more: [{ t: '转动也一样逐步积分', html: K.fig(figRotStep, '左右推力差 2 N，力臂 0.25 m，转动惯量 0.03 kg·m²（侧视模型）。') + '<p>转动和推力、速度、高度是同一个套路：力矩 ÷ 转动惯量 = 角加速度，一步后角速度 = 0 + 16.7 × 0.01 = 0.167 rad/s；角度要再晚一步才动。</p>' }] },
      { id: 'err', type: 'count', kick: '一直算下去', say: '1 秒 = 100 步。步长越大，误差越大。', small: 1, toc: '误差随步长变大',
        fig: wide(figErr, 480), figCap: '1 秒后的高度：精确解 vs 三种步长的仿真。',
        sub: `步长 10 ms 差 <b>${errs[1][2].toFixed(1)} mm</b>，2 ms 差 <b>${errs[0][2].toFixed(1)} mm</b>，50 ms 差 <b>${errs[2][2].toFixed(1)} mm</b>。步长越小越准，但要算的步数越多（2 ms 时 1 秒要算 500 步）。`,
        beats: [{ at: 0.5, on: ['.e1'] }, { at: 1.6, on: ['.e1', '.e0'] }, { at: 2.7, on: ['.e0', '.e1', '.e2'] }] },
      { id: 'steps', kick: '动手', type: 'demo', place: 'plate', say: '拖步长、改 τ、换算法。', toc: '动手：步长太大会怎样',
        task: '<ol><li>默认 h = 10 ms：蓝绿点贴着橙色虚线。</li><li>把 h 拉到 45 ms：推力来回跳。</li><li>拉到 60 ms 以上：出现红字“数值发散”。</li><li>把“电机这一环怎么算”切到“精确解（指数）”：每步直接用精确公式算电机，h 再大也不发散。</li></ol>',
        mount: stepDemo },

      /* ---------- 参数和关系 ---------- */
      { sec: '参数从哪里来', id: 'params', kick: '参数', say: '模型里的每个数，都要测出来。', toc: '参数从哪里来',
        sub: '常用的办法是<b>拟合</b>：先测一批数据（比如不同转速下的推力），再找一组参数，让公式算出的曲线和测到的点贴得最近。下面四格依次亮起。',
        chips: [{ t: '称重 → 2.74 kg', s: '质量 m：带电池、带负载称' }, { t: 'CAD / 吊起来摆 → 0.03 kg·m²', s: '转动惯量 J（侧视模型取值）' },
          { t: '推力台 → 52.4 N、30 ms', s: '电机加桨固定在测力计上，扫一遍油门：推力曲线、最大推力；给阶跃测 τ' }, { t: '系统辨识', s: '让飞机飞一段专门的动作，用记录下的数据把上面的数一起拟合出来' }], chipCols: 2,
        st: { cam: 'hero' },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: [0, 1] }, { at: 2.2, chip: [0, 1, 2] }, { at: 3.0, chip: [0, 1, 2, 3] }],
        more: [
          { t: '每个参数怎么测（表）', html: `<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>怎么得到</th><th>示例飞机的数</th></tr>
<tr><td>质量 m</td><td>带电池、带负载直接称重</td><td>2.74 kg</td></tr>
<tr><td>转动惯量 J</td><td>CAD 模型里按零件质量算；或把飞机吊起来做双线摆、三线摆，量摆动周期反推</td><td>侧视模型取 0.03 kg·m²</td></tr>
<tr><td>推力系数 k、反扭矩系数、最大推力</td><td><b>推力台</b>：电机加桨固定在测力计上，扫一遍油门，记录推力、扭矩、转速，拟合 T = k·ω²</td><td>最大推力 = 1.95 × 重量 = 52.4 N</td></tr>
<tr><td>电机时间常数 τ</td><td>推力台上给阶跃指令，看转速多久走完 63%；或看飞行日志里电调回传的转速</td><td>30 ms</td></tr>
<tr><td>阻力系数、地面效应</td><td>风洞、推力台贴近平板，或从飞行数据拟合</td><td>示例模型里不计</td></tr>
<tr><td>整机</td><td><b>系统辨识</b>：飞一段专门的激励动作，记录输入和响应，反过来拟合上面的参数</td><td>—</td></tr>
</table></div>` },
          { t: 'PX4 和真机上能看到的', html: '<p>PX4（第 6 章）本身<b>不跑</b>完整的动力学模型，只用其中几个数：<span class="mono">MPC_THR_HOVER</span>（悬停油门的初始猜测，飞行中由悬停推力估计器修正）、<span class="mono">CA_ROTOR*_PX / PY / KM</span>（每个桨的位置和反扭矩系数，用于第 3 章的混控）、<span class="mono">THR_MDL_FAC</span>（油门和推力之间的非线性）。真机上：起降时离地十几厘米内会被地面效应“托”一下；电机延迟表现为角速度跟踪总慢一拍；快速平飞时要比理想模型多歪一点才能保持速度。</p>' },
          { t: K.ours('', '一个公开的参考：PX4 Gazebo x500 仿真模型'), html: K.ours('', '<p>PX4 的 Gazebo x500 仿真模型用的正是这一章的结构：推力 T = k·ω²、反扭矩和推力成正比、电机一阶延迟（加速 12.5 ms、减速 25 ms）、转子阻力 −c·ω·v<sub>⊥</sub>（c = 8.06×10⁻⁵），机身惯量 diag(0.0217, 0.0217, 0.040) kg·m²。MuJoCo、Gazebo 这类物理引擎每步的步长通常是 1–4 ms。</p>') }] },
      { id: 'where', kick: '承上启下', say: '上游给出力，下游用模型做预测、设计控制器。', small: 1, toc: '和前后章的关系',
        list: ['第 2 章：旋转矩阵 R，把机身上的方向换到世界里。', '第 3 章：四个转速 → 总推力 + 三个力矩。', '<b>第 4 章（本章）：力 → 加速度 → 一步步积分出运动。</b>', '第 5 章：模型预测 + 传感器纠正 = 状态估计。', '第二部分：照着模型设计控制器，在仿真里先试。'],
        st: { cam: 'hero' },
        beats: [{ at: 0.4, show: '.k0' }, { at: 0.9, show: '.k1' }, { at: 1.4, show: '.k2' }, { at: 1.9, show: '.k3' }, { at: 2.4, show: '.k4' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '示例飞机（2.74 kg）机身水平，四个桨总推力稳定在 31.45 N，不计阻力，它的竖直加速度大约是多少？',
        o: ['0', '1.67 m/s² 向上', '11.5 m/s² 向上', '9.81 m/s² 向下'], a: 1,
        e: 'm·a = T − m·g = 31.45 − 26.88 = 4.57 N，a = 4.57 ÷ 2.74 ≈ 1.67 m/s²，向上。容易选的 11.5 m/s² 是忘了减重力（31.45 ÷ 2.74）；9.81 m/s² 向下是忘了推力；0 是把推力当成刚好等于重量。',
        w: { 0: '推力 31.45 N 比重量 26.88 N 多了 4.57 N，不是刚好相等，所以会往上加速。', 2: '11.5 = 31.45 ÷ 2.74，忘了减掉往下拉的重量。', 3: '只有推力为 0、自由落体时才是 9.81 m/s² 向下。' },
        h: '先把推力和重力加起来（注意方向），再除以质量（@{numbers}）。', st: { cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.8, cty: 0.1, totA: 1, wt: 1, tot: TC, resA: 1, rot: 0.25 } },
      { type: 'quiz', q: '说“电机时间常数 τ = 30 ms”，意思是？',
        o: ['30 ms 后推力正好到达指令', '指令阶跃后，30 ms 时走完变化量的约 63%', '电机每 30 ms 才能接收一次指令', '推力最多每 30 ms 翻一倍'], a: 1,
        e: '一阶延迟越接近越慢：1 个 τ 时走完 63%，3 个 τ 时 95%，理论上永远差一点点。容易选的“30 ms 后正好到达”不对：那时还差 37%。τ 也和指令多久来一次无关。',
        w: { 0: '30 ms 时只走完 63%，还差 37%；理论上永远差一点点。', 2: 'τ 说的是推力追得多快，和指令多久来一次无关。', 3: '推力不会翻倍：它只会从现在的值追向指令，越追越慢。' },
        h: '回想@{lag}：过了一个 τ，蓝点在多高？', st: { cam: 'hero' } },
      { type: 'quiz', q: '用显式欧拉法算 τ = 30 ms 的电机，下面哪个步长会让推力越算越离谱（发散）？',
        o: ['2 ms', '10 ms', '30 ms', '70 ms'], a: 3,
        e: '每步“离指令还差多少”乘以 (1 − h/τ)。h = 70 ms 时这个数是 −1.33，比 −1 还小，差值越乘越大。容易选的 30 ms：这个数是 0，一步正好到位，不发散；10 ms、2 ms 都在 0 和 1 之间，稳定。',
        w: { 0: '2 ms：乘数 1 − 2/30 = 0.93，在 0 和 1 之间，稳定，而且很准。', 1: '10 ms：乘数 0.67，在 0 和 1 之间，稳定。', 2: '30 ms：乘数 1 − 30/30 = 0，一步正好到位，不会发散（只是很粗）。' },
        h: '每步差值乘 (1 − h/τ)；这个数比 −1 还小，差值才会越乘越大（@{hsteps}）。', st: { cam: 'hero' } },
      { type: 'quiz', q: '一架四旋翼贴着地面（离地约一个桨半径）悬停，和在高空相比？',
        o: ['同样转速推力更小', '同样转速推力更大，约多几个百分点', '推力不变，只是噪声更大', '会被地面吸下去'], a: 1,
        e: '桨往下吹的气流被地面挡住，推力变大；单桨公式在离地 1 个桨半径时约 +6.7%，所以起降时飞机会被“托”一下。容易选的“被吸下去”说反了：贴近天花板时才会被往上吸。',
        w: { 0: '说反了：气流被地面挡住，像垫了一层气垫，推力变大。', 2: '推力会变：离地 1 个桨半径时约 +6.7%。', 3: '说反了：贴地时是被往上“托”；贴近天花板时才会被“吸”上去。' },
        h: '吹下去的气流被地面挡住了，像什么？（@{ge}）', st: { cam: 'low', cdist: 2.1, h: -0.9, flow: 1, rot: 0.4 } },
      { type: 'quiz', q: '想得到电机加桨的推力系数 k（T = k·ω²），最直接的办法是？',
        o: ['称整机重量', '在推力台上扫油门，同时记录推力和转速，再拟合', '看 CAD 模型', '让飞机悬停，读出悬停时的油门'], a: 1,
        e: '推力台直接测力和转速，再拟合出 k。称重只得到质量；CAD 主要给转动惯量；容易选的“读悬停油门”只告诉你“悬停时要多大油门”这一个点，得不到整条推力曲线。',
        w: { 0: '称重只得到质量 m，没有推力和转速的关系。', 2: 'CAD 模型主要给转动惯量，没有推力和转速的关系。', 3: '悬停油门只是一个点（悬停时要多大油门），得不到整条“推力随转速”的曲线。' },
        h: 'k 连着推力和转速：哪种办法能同时量这两个？（@{params}）', st: { cam: 'hero' } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 4 章 · 完', say: '这一章，就这三件事。',
        take: ['力 ÷ 质量 = 加速度，推力沿机身 z 轴；力矩 ÷ 转动惯量 = 角加速度。两条合起来是<b>牛顿–欧拉方程</b>。', '电机慢一拍（τ = 30 ms：1 个 τ 走完 63%，3 个 τ 95%）；还有转子阻力、贴地时的地面效应。', '仿真一小步一小步积分：步长 h 要远小于 τ，显式欧拉超过 2τ 会<b>发散</b>。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与素材来源', html: `<ul>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. —— 四旋翼牛顿–欧拉模型的标准入门。</li>
<li>F. Furrer, M. Burri, M. Achtelik, R. Siegwart, 2016. RotorS — A Modular Gazebo MAV Simulator Framework. In <i>Robot Operating System (ROS): The Complete Reference (Vol. 1)</i>, Springer. —— 电机一阶延迟 + 转子阻力的仿真模型（PX4 Gazebo 电机模型的来源）。</li>
<li>M. Faessler, A. Franchi, D. Scaramuzza, 2018. Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag for Accurate Tracking of High-Speed Trajectories. <i>IEEE Robotics and Automation Letters</i> 3(2):620–626. —— 转子阻力怎么建模、高速时有多重要。</li>
<li>P. J. Sanchez-Cuevas, G. Heredia, A. Ollero, 2017. Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control. <i>International Journal of Aerospace Engineering</i>, 1823056. —— 四旋翼地面效应的实测和公式（单桨公式出自 Cheeseman &amp; Bennett 1955, ARC R&amp;M 3021）。</li>
<li>MuJoCo 官方文档：Computation → Numerical integration，<span class="mono">mujoco.readthedocs.io/en/stable/computation/index.html</span>。—— 仿真器里的积分器和步长。</li></ul>
<p><b>素材来源：</b>X500 三维模型：PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause（桨缩放到 10 英寸）。${K.ours('', '')}公式排版：KaTeX（MIT）。本章的图都是课程自己画的。</p>` }] },
    ],
  });
})();
