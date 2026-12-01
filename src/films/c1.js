/* 第 1 章 · 硬件组成 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c1film.md).
   Content source: src/c1.js (verified numbers, readability-reviewed text, demos, quiz), storyboards/c1.md, tests_basics/c01/numbers.js.

   Numbers (recomputed in node, see storyboards/c1film.md): W = 2.74 × 9.81 = 26.88 N, per motor 6.72 N = 685 g; max thrust 4 × 13.1 = 52.4 N,
   T/W = 1.95, hover 51.3 %; datasheet interpolation (685 g) -> 62.8 % throttle, 6.27 A, 7073 rpm; 4 × 6.27 = 25.1 A, ~401 W at 16 V;
   endurance 0.8 × 5 Ah / 25.1 A = 9.6 min; full throttle 4 × 16.37 = 65.5 A = 13.1 C for 5 Ah; 500 / sqrt2 = 354 mm > 254 mm prop.
   Sources: Holybro X500 V2 kit page, AIR2216II KV920 + T1045 datasheet (16 V), PX4 Pixhawk 6C page. Unverified (said so on the page):
   the all-up mass of the stock kit, and whether Holybro's own motor curve equals the LigPower one. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const M0 = 2.74, G = K.g, W = M0 * G, TR = 13.1, TMAX = 4 * TR, HOV = W / 4, GPN = 9.80665e-3;   /* GPN: N per gram-force */
  const f0 = v => v.toFixed(0), f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto"><figcaption>${credit}</figcaption></figure>`;
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;

  /* datasheet rows: [throttle %, thrust g, current A, rpm] (per motor, 16 V; LigPower / T-Motor AIR2216II KV920 + T1045) */
  const DS = [[30, 210, 1.44, 4042], [35, 259, 1.87, 4469], [40, 309, 2.29, 4855], [45, 373, 2.86, 5301], [50, 447, 3.60, 5780],
    [55, 536, 4.53, 6298], [60, 628, 5.61, 6800], [65, 729, 6.78, 7281], [70, 814, 7.92, 7679], [75, 906, 9.20, 8096],
    [80, 993, 10.59, 8468], [85, 1087, 12.11, 8867], [90, 1191, 13.81, 9257], [95, 1289, 15.68, 9675], [100, 1332, 16.37, 9857]];
  const atG = gm => {   /* linear interpolation at a per-motor thrust in grams; null outside the table */
    for (let i = 0; i < DS.length - 1; i++) { const a = DS[i], b = DS[i + 1]; if (gm >= a[1] && gm <= b[1]) { const f = (gm - a[1]) / (b[1] - a[1]); return a.map((v, k) => v + f * (b[k] - v)); } }
    return null;
  };
  const atThr = u => { for (let i = 0; i < DS.length - 1; i++) { const a = DS[i], b = DS[i + 1]; if (u >= a[0] && u <= b[0]) { const f = (u - a[0]) / (b[0] - a[0]); return a.map((v, k) => v + f * (b[k] - v)); } } return DS[DS.length - 1]; };
  const calc = (m, mah, use) => {
    const w = m * G, per = w / 4, gm = per / GPN, r = atG(gm), tw = TMAX / w;
    const I = r ? 4 * r[2] : NaN, min = r ? (mah / 1000 * use) / I * 60 : NaN;
    return { W: w, per, g: gm, r, tw, hov: per / TR, I, P: I * 16, min, C: 4 * 16.37 / (mah / 1000) };
  };
  const H = calc(M0, 5000, 0.8);   /* 26.88 N, 685 g, 62.8 %, 6.27 A, 25.1 A, 401 W, 9.6 min, 13.1 C */
  const HR = H.r;

  /* ---------------- figure: the kit photo with leader-line callouts (photo coordinates 960 x 720) ---------------- */
  const call = (px, py, lx, ly, t, k) => g('k' + k, `<circle cx="${px}" cy="${py}" r="9" class="sv-fill-acc"/>` +
    `<line x1="${px}" y1="${py}" x2="${lx}" y2="${ly}" class="sv-l-acc" style="stroke-width:3"/>` +
    `<rect x="${lx - (lx > px ? 0 : 190)}" y="${ly - 26}" width="190" height="44" rx="10" class="sv-box"/>` + S.text(lx + (lx > px ? 95 : -95), ly + 6, t, 'sv-t'));
  const figPhoto = `<svg viewBox="0 0 960 720" role="img" aria-label="Holybro X500 V2 开发套件照片，标出 GPS、电机、机臂和起落架">` +
    `<image href="${IMG}x500v2_kit.jpg" x="0" y="0" width="960" height="720"/>` +
    call(405, 135, 560, 70, 'GPS 模块（支杆上）', 0) + call(183, 300, 175, 205, '电机 2216', 1) + call(788, 290, 785, 205, '电机 2216', 2) +
    call(320, 328, 230, 440, '碳管机臂', 3) + call(330, 605, 180, 670, '起落架', 4) + '</svg>';

  /* ---------------- figure: top view of the X500 V2; every part is a <g> the tour can light up ---------------- */
  const cx = 250, cy = 205, d = 99, pr = 71;
  const MOT = [[cx + d, cy - d], [cx - d, cy - d], [cx - d, cy + d], [cx + d, cy + d]];
  const figTop = S.svg(500, 404,
    g('pr', MOT.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="${pr}" class="sv-fill-soft" opacity=".18"/><circle cx="${x}" cy="${y}" r="${pr}" class="sv-l-soft" fill="none" stroke-dasharray="4 4"/>`).join('')) +
    g('fr', `<line x1="${MOT[1][0]}" y1="${MOT[1][1]}" x2="${MOT[3][0]}" y2="${MOT[3][1]}" class="sv-l-ink" style="stroke-width:6"/>` +
      `<line x1="${MOT[0][0]}" y1="${MOT[0][1]}" x2="${MOT[2][0]}" y2="${MOT[2][1]}" class="sv-l-ink" style="stroke-width:6"/>` +
      `<rect x="${cx - 40}" y="${cy - 40}" width="80" height="80" rx="6" class="sv-box"/>` + S.text(MOT[1][0] - 6, MOT[1][1] - 20, '对角 500 mm', 'sv-n', 'end')) +
    g('mo', MOT.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="13" class="sv-fill-ink"/>`).join('')) +
    g('esc', MOT.map(([x, y]) => { const ex = cx + 0.55 * (x - cx), ey = cy + 0.55 * (y - cy); return `<rect x="${ex - 9}" y="${ey - 6}" width="18" height="12" rx="2" class="sv-fill-acc"/>`; }).join('')) +
    g('fc', `<rect x="${cx - 24}" y="${cy - 14}" width="48" height="26" rx="4" class="sv-fill-warn"/>`) +
    g('gps', `<circle cx="${cx}" cy="${cy + 30}" r="8" class="sv-fill-b"/>`) +
    g('bat', `<rect x="${cx - 34}" y="${cy - 30}" width="68" height="60" rx="5" class="sv-l-warn" fill="none" stroke-dasharray="6 4"/>`) +
    `<path d="M${cx} ${cy - 175} l-9 14 h18 z" class="sv-fill-warn"/>` + S.text(cx + 14, cy - 162, '机头（前）', 'sv-s warn', 'start') +
    S.text(250, 394, '俯视示意：只有轴距和中心板按比例', 'sv-s'),
    'Holybro X500 V2 俯视示意图，标出各部件');

  /* ---------------- figure: power and signal wiring ---------------- */
  const figWire = S.svg(480, 380,
    g('b-bat', S.box(10, 20, 120, 60, '电池 4S', '14.8 V 标称')) +
    g('b-pm', S.box(175, 20, 130, 60, '电源模块', '分出 5 V')) +
    g('b-esc', S.box(350, 20, 120, 60, '电调 × 4', '持续 20 A')) +
    g('b-mot', S.box(340, 280, 130, 60, '电机 + 桨 × 4', '转速 → 推力')) +
    g('b-fc', S.box(175, 150, 130, 90, '飞控板', 'Pixhawk 6C + PX4', 'px')) +
    g('pw', `<line x1="130" y1="50" x2="173" y2="50" class="sv-l-ink" style="stroke-width:5"/>` +
      `<line x1="305" y1="50" x2="348" y2="50" class="sv-l-ink" style="stroke-width:5"/>` +
      `<line x1="445" y1="82" x2="445" y2="278" class="sv-l-ink" style="stroke-width:5"/>` + S.text(437, 190, '三相电', 'sv-s', 'end')) +
    g('v5', S.path([[240, 82], [240, 148]], { c: 'soft' }) + S.text(248, 112, '5 V 供电 + 读数', 'sv-s', 'start')) +
    g('thr', S.path([[305, 195], [395, 195], [395, 84]], { c: 'acc' }) + S.text(312, 188, '油门', 'sv-s acc', 'start') + S.text(388, 130, 'PWM / DShot', 'sv-s acc', 'end')) +
    g('b-in', [['GPS 模块', 'M8N'], ['遥控接收机', '摇杆指令'], ['数传电台', 'SiK，连地面站'], ['伴随计算机', '可选：感知、规划']].map(([t, sub], i) =>
      S.box(10, 140 + i * 58, 135, 48, t, sub, 'b')).join('')) +
    g('dat', [0, 1, 2, 3].map(i => `<line x1="145" y1="${164 + i * 58}" x2="173" y2="${168 + i * 18}" class="sv-l-b" marker-end="url(#AH-b)"/>`).join('')),
    '动力电和信号怎么连');

  /* ---------------- figure: datasheet curves with a throttle cursor ---------------- */
  const thrPts = DS.map(r => [r[0], r[1]]), curPts = DS.map(r => [r[0], r[2]]);
  /* two plots stacked (K.S.plot: left pad 44, right pad 8, top pad 26, bottom pad 26) */
  const PXU = u => 44 + (u - 30) / 70 * (480 - 52);
  const PYV = (y0, v, vmax) => y0 + 26 + (1 - v / vmax) * (210 - 52);
  /* wide (side by side) for the demo plate, stacked for the narrow figure plate */
  const curveWide = u => {
    const r = atThr(u), px = (x0, w) => x0 + 44 + (u - 30) / 70 * (w - 52), py = (v, vmax) => 26 + (1 - v / vmax) * (244 - 52);
    return S.svg(820, 250,
      S.plot(0, 0, 395, 244, { title: '每个电机的推力（克力）随油门变化', x: [30, 100], y: [0, 1400], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 685, 1332],
        series: [{ pts: thrPts, c: 'acc' }], hl: [{ v: H.g, label: '悬停要 685 g', c: 'warn' }, { v: 1332, label: '满油门 1332 g', c: 'soft' }] }) +
      S.plot(410, 0, 390, 244, { title: '每个电机的电流（A）随油门变化', x: [30, 100], y: [0, 18], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 5, 10, 15],
        series: [{ pts: curPts, c: 'b' }], hl: [{ v: HR[2], label: '悬停 6.3 A', c: 'warn' }] }) +
      `<line x1="${px(0, 395)}" y1="26" x2="${px(0, 395)}" y2="218" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${px(0, 395)}" cy="${py(r[1], 1400)}" r="6" class="sv-fill-acc"/>` +
      `<line x1="${px(410, 390)}" y1="26" x2="${px(410, 390)}" y2="218" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${px(410, 390)}" cy="${py(r[2], 18)}" r="6" class="sv-fill-b"/>`,
      '电机数据表：推力和电流随油门变化，竖线是你选的油门');
  };
  const curveSvg = u => {
    const r = atThr(u), xa = PXU(u);
    return S.svg(480, 430,
      S.plot(0, 0, 480, 210, { title: '每个电机的推力（克力）随油门变化', x: [30, 100], y: [0, 1400], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 685, 1332],
        series: [{ pts: thrPts, c: 'acc' }], hl: [{ v: H.g, label: '悬停要 685 g', c: 'warn' }, { v: 1332, label: '满油门 1332 g', c: 'soft' }] }) +
      S.plot(0, 220, 480, 210, { title: '每个电机的电流（A）随油门变化', x: [30, 100], y: [0, 18], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 5, 10, 15],
        series: [{ pts: curPts, c: 'b' }], hl: [{ v: HR[2], label: '悬停 6.3 A', c: 'warn' }] }) +
      `<line x1="${xa}" y1="26" x2="${xa}" y2="184" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${xa}" cy="${PYV(0, r[1], 1400)}" r="5" class="sv-fill-acc"/>` +
      `<line x1="${xa}" y1="246" x2="${xa}" y2="404" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${xa}" cy="${PYV(220, r[2], 18)}" r="5" class="sv-fill-b"/>`,
      '电机数据表：推力和电流随油门变化，竖线是你选的油门');
  };

  /* ---------------- figures: type-code decoder (one small drawing per code) ---------------- */
  const CODES = {
    '2216': ['2216', '定子直径 22 mm、高 16 mm', '定子 = 电机里不转的线圈部分。',
      `<rect x="300" y="40" width="220" height="160" rx="12" class="sv-box"/><rect x="340" y="70" width="140" height="100" rx="8" class="sv-fill-tint" style="stroke:var(--accent);stroke-width:2"/>` + S.text(410, 125, '定子', 'sv-t') +
      `<line x1="340" y1="190" x2="480" y2="190" class="sv-l-warn" marker-end="url(#AH-warn)" marker-start="url(#AH-warn)"/>` + S.text(410, 214, '直径 22 mm', 'sv-nw') +
      `<line x1="540" y1="70" x2="540" y2="170" class="sv-l-b" marker-end="url(#AH-b)" marker-start="url(#AH-b)"/>` + S.text(552, 125, '高 16 mm', 'sv-nb', 'start')],
    'KV920': ['KV920', '每伏每分钟 920 转（空载）', '16 V 空载：920 × 16 = 14 720 转/分；装上桨、满油门只有 9857 转/分（数据表）。',
      S.text(410, 100, '920 × 16 V', 'sv-big') + S.text(410, 150, '= 14 720 转/分（不装桨）', 'sv-n') + S.text(410, 182, '装桨满油门：9857 转/分，只有 67%', 'sv-s')],
    '1045': ['1045', '直径 10 英寸、螺距 4.5 英寸', '直径 254 mm；螺距 = 转一圈理论上往前“拧”的距离。每个 13 g。',
      `<ellipse cx="410" cy="110" rx="190" ry="26" class="sv-fill-soft" opacity=".35"/><line x1="220" y1="110" x2="600" y2="110" class="sv-l-ink" style="stroke-width:5"/>` +
      `<line x1="220" y1="160" x2="600" y2="160" class="sv-l-warn" marker-end="url(#AH-warn)" marker-start="url(#AH-warn)"/>` + S.text(410, 186, '10 英寸 = 254 mm', 'sv-nw')],
    '4S': ['4S', '4 节电芯串联', '每节标称 3.7 V、充满 4.2 V：4S 标称 14.8 V，充满 16.8 V。',
      [0, 1, 2, 3].map(i => `<rect x="${230 + i * 92}" y="70" width="80" height="60" rx="8" class="sv-box hl"/>` + S.text(270 + i * 92, 106, '3.7 V', 'sv-n')).join('') + S.text(410, 170, '4 × 3.7 = 14.8 V', 'sv-big')],
    '5000 mAh': ['5000 mAh', '容量：5 A 能放 1 小时', 'mAh = 毫安时，5000 mAh = 5 Ah（安时）。能量 ≈ 5 Ah × 14.8 V = 74 Wh（瓦时）。',
      S.text(410, 100, '5 A × 1 h', 'sv-big') + S.text(410, 150, '= 5000 mAh；× 14.8 V ≈ 74 Wh', 'sv-n')],
    '25C': ['25C', '放电倍率（举例）', '电池能持续放出的最大电流 = C 数 × 容量：25 × 5 Ah = 125 A。',
      S.text(410, 100, '25 × 5 Ah = 125 A', 'sv-big') + S.text(410, 150, '示例飞机满油门 65.5 A → 至少 13C', 'sv-n')],
    '20A': ['20A', '电调持续电流', '每个电调能持续通过 20 A；满油门每个电机约 16.4 A，在范围内。',
      S.text(410, 100, '16.4 A < 20 A ✓', 'sv-big') + S.text(410, 150, '满油门每个电机的电流（数据表）', 'sv-s')],
  };
  const codeFig = k => S.svg(820, 230, CODES[k][3], CODES[k][0] + '：' + CODES[k][1]).replace('viewBox="0 0 820 230"', 'viewBox="205 25 410 205"');
  const codeCap = k => `<b>${CODES[k][0]}</b>：${CODES[k][1]}。${CODES[k][2]}`;

  /* ---------------- figures: calculation cards for the walkthrough ---------------- */
  const card = (title, rows, bar) => S.svg(440, 270,
    S.text(20, 32, title, 'sv-t', 'start') + rows.map((r, i) => S.text(20, 68 + i * 26, r[0], r[1] || 'sv-n', 'start')).join('') +
    (bar ? `<rect x="20" y="200" width="400" height="26" rx="5" class="sv-box"/><rect x="20" y="200" width="${(400 * Math.min(1, bar.f)).toFixed(1)}" height="26" rx="5" class="sv-fill-${bar.c || 'acc'}" opacity=".75"/>` +
      S.text(20, 192, bar.t, 'sv-s', 'start') + S.text(420, 192, bar.s || '', 'sv-n', 'end') : ''), title);

  /* ---------------- demos ---------------- */
  /* the eight parts: [name, kind, what it does, where it is used later, 3D part for highlight() or null, icon] */
  const PARTS = [
    ['电机', '2216 KV920 无刷电机 × 4（型号数字后面讲）', '满油门每个能托起约 1332 g（厂家测试表，16 V）', '第 3、4 章', 'motors', 'engine'],
    ['桨', '1045 × 4：直径 254 mm', '相邻两个桨反着转：桨转时会把机身往反方向扭，两两反转正好抵消', '第 3 章', 'props', 'propeller'],
    ['电调', '电子调速器 × 4（型号 BLHeli S 20A）', '把飞控的油门信号变成电机电流；能持续过 20 A，满油门每个约 16.4 A', '本章', null, 'bolt'],
    ['飞控板', 'Pixhawk 6C，59.3 g', '一颗小处理器 + 两颗 IMU（测加速度和转动）+ 气压计（测高度）+ 磁力计（测朝向），跑 PX4', '第 5、6 章', 'fc', 'cpu'],
    ['GPS', 'M8N 模块', '给出位置，室外用', '第 5 章', 'gps', 'gps'],
    ['电池', '4S 锂聚合物电池（LiPo），2000–5000 mAh（套件不含）', '标称 14.8 V，充满 16.8 V（型号数字后面讲）', '本章', 'battery', 'battery-4'],
    ['机架', '碳纤维板 + 碳管机臂，轴距 500 mm', '中心板 144 × 144 mm，机架约 610 g', '第 2 章', 'frame', 'drone'],
    ['数传', '数传电台 SiK V3，433 / 915 MHz（无线电频段）', '和地面站（地上电脑里的监控软件）无线通话', '第 6 章', null, 'antenna-bars-5'],
  ];
  /* explorer on the plate: the real 3D X500 (K.drone3d) with highlight(part) and explode(t), a spec card per part */
  function explorer(box, api) {
    const d = K.demo(box, '动手', '点一个零件，3D 里亮起它', '');
    const hold = K.box(d, 'pn-cv'); hold.style.cssText = 'width:100%;max-width:420px;margin:0 auto';
    let v3 = null;
    try { v3 = K.drone3d ? K.drone3d(hold, { model: 'x500', arrows: false, spin: 6, ratio: '16 / 9' }) : null; } catch (e) { v3 = null; }
    const ctl = K.box(d, 'controls'), card = K.box(d, 'readout');
    let cur = 0, exploded = false;
    const show = (k, hl) => {
      cur = +k; const P = PARTS[cur];
      card.innerHTML = `<span>${K.icon ? K.icon(P[5], { size: 18 }) : ''} <b>${P[0]}</b></span><span>${P[1]}</span><span>${P[2]}</span><span>→ ${P[3]}</span>` + (P[4] ? '' : '<span>（3D 模型里没有单独画出）</span>');
      if (v3 && hl !== false) v3.highlight(P[4]);
    };
    const seg = K.seg(ctl, { label: '点一个零件', options: PARTS.map((P, i) => [i, P[0]]), value: 0, on: show });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '下一个零件 ›', () => { const n = (cur + 1) % PARTS.length; if (seg && seg.set) seg.set(n); else show(n); }, 'primary');
    K.btn(br, '拆开 / 合上', () => { exploded = !exploded; if (v3) v3.explode(exploded ? 0.8 : 0); });
    K.btn(br, '全部显示', () => { if (v3) v3.highlight(null); });
    K.box(d, 'assume', '<b>简化：</b>3D 模型是 PX4 仿真用的 x500 机身（NXP HoverGames 碳纤维机架、5010 电机，桨缩到 10 英寸），电池和 GPS 是示意的方块和圆盘；它展示的是布局，不是 X500 V2 每个零件的精确外形。');
    show(0, false);   /* the whole vehicle at first; a click lights one part */
    if (!v3) box.appendChild(K.h('<p class="flm-sub">这个浏览器没能打开 3D，下面的规格卡片照常可用。</p>'));
    return () => { try { if (v3 && v3.dispose) v3.dispose(); } catch (e) { /* already gone */ } };
  }

  /* the datasheet with a throttle cursor */
  function cursor(box, api) {
    const d = K.demo(box, '动手', '拖动油门，读数据表', '');
    const fg = K.h('<div></div>'); d.appendChild(fg);
    const tel = K.telemetry(d, [{ key: 'u', label: '油门', unit: '%' }, { key: 'g', label: '每个推力', unit: 'g' }, { key: 'i', label: '每个电流', unit: 'A' }, { key: 'n', label: '转速', unit: '转/分' }]);
    const c = K.box(d, 'controls');
    let near = false;
    const draw = u => {
      fg.innerHTML = K.fig(curveWide(u), '橙线：2.74 kg 示例飞机悬停时每个电机要 685 g、6.3 A。电流涨得比推力快。');
      const q = atThr(u); tel.set({ u, g: Math.round(q[1]), i: +q[2].toFixed(2), n: Math.round(q[3]) });
      if (Math.abs(u - 63) <= 1) near = true;
      if (near && u >= 99) api.done('油门 63% → 100%：推力约 2 倍（685 → 1332 g），电流约 2.6 倍（6.3 → 16.4 A）。');
    };
    K.slider(c, { id: 'c1-thr', label: '拖动油门', min: 30, max: 100, step: 0.5, value: 62.8, fmt: v => v.toFixed(1) + '%', on: draw });
    draw(62.8);
    K.box(d, 'assume', '<b>简化：</b>数据表是 16 V 恒压下的台架数据（LigPower AIR2216II KV920 + T1045），表里 15 个点之间按直线连。套件实际用 Holybro 自家 2216 KV920，曲线未核实是否完全相同。');
  }

  /* thrust-to-weight / hover throttle / endurance calculator */
  function calculator(box, api) {
    const dm = K.demo(box, '动手', '推重比、悬停油门和续航计算器', '拖动质量和电池容量，看推重比、油门和续航。');
    const fig = K.h('<div class="figrow"></div>'); dm.appendChild(fig);
    const ctl = K.box(dm, 'controls');
    const tl = K.telemetry(dm, [{ key: 'g', label: '每个电机', unit: 'g' }, { key: 'thr', label: '悬停油门', unit: '%' }, { key: 'n', label: '转速', unit: '转/分' },
      { key: 'I', label: '悬停电流', unit: 'A' }, { key: 'P', label: '功率', unit: 'W' }, { key: 'min', label: '续航', unit: 'min', warn: v => typeof v === 'number' && v < 6 ? 'warn' : '' },
      { key: 'C', label: '电池至少要', unit: 'C' }]);
    let sM, sC, sU;
    const upd = () => {
      if (!sM || !sC || !sU) return;
      const c = calc(sM.v, sC.v, sU.v / 100), ok = !!c.r;
      const plot = S.plot(0, 0, 470, 250, { title: '每个电机：推力随油门变化（数据表）', x: [30, 100], y: [0, 1400], xu: '%', xt: [30, 50, 70, 100], yt: [0, 700, 1332],
        series: [{ pts: thrPts, c: 'acc' }], hl: [{ v: c.g, label: '悬停要 ' + f0(c.g) + ' g', c: ok ? 'warn' : 'bad' }] });
      const px = ok ? 44 + (c.r[0] - 30) / 70 * (470 - 52) : 0, py = 26 + (1 - c.g / 1400) * (250 - 52);
      const bw = 300, x0 = 500, hf = Math.min(1, c.hov);
      const bars = S.text(x0, 40, '四个电机合计（N）', 'sv-t', 'start') +
        `<rect x="${x0}" y="56" width="${bw}" height="28" rx="5" class="sv-box"/><rect x="${x0}" y="56" width="${(bw * hf).toFixed(1)}" height="28" rx="5" class="sv-fill-${c.hov < 1 ? 'acc' : 'bad'}" opacity=".75"/>` +
        S.text(x0, 104, '悬停 ' + f1(c.W) + ' N', 'sv-n', 'start') + S.text(x0 + bw, 104, '最大 52.4 N', 'sv-s', 'end') +
        S.text(x0, 150, '推重比', 'sv-s', 'start') + S.text(x0 + 70, 150, f2(c.tw), c.tw < 1.5 ? 'sv-s bad' : 'sv-n', 'start') +
        S.text(x0, 178, '悬停推力', 'sv-s', 'start') + S.text(x0 + 70, 178, f1(c.hov * 100) + '% 最大值', 'sv-n', 'start') +
        S.text(x0, 206, '续航', 'sv-s', 'start') + S.text(x0 + 70, 206, ok ? f1(c.min) + ' min' : '飞不起来', ok ? 'sv-nb' : 'sv-s bad', 'start') +
        S.text(x0, 234, c.tw < 1.5 ? (ok ? '推重比 < 1.5：机动和抗风余量很小（经验值）' : '每个电机要托的超过满油门推力') : '', 'sv-s bad', 'start');
      fig.innerHTML = K.fig(S.svg(820, 256, plot + (ok ? `<circle cx="${px.toFixed(1)}" cy="${py.toFixed(1)}" r="6" class="sv-fill-warn"/>` : '') + bars, '计算器结果'), '');
      tl.set(ok ? { g: Math.round(c.g), thr: +c.r[0].toFixed(1), n: Math.round(c.r[3]), I: +c.I.toFixed(1), P: Math.round(c.P), min: +c.min.toFixed(1), C: +c.C.toFixed(1) }
        : { g: Math.round(c.g), thr: '—', n: '—', I: '—', P: '—', min: '飞不起来', C: '—' });
      if (!ok) api.done('看到“飞不起来”了：这样的质量，每个电机满油门也托不动。');
    };
    sM = K.slider(ctl, { id: 'c1-m', label: '起飞总质量（含电池）', min: 1.2, max: 5.6, step: 0.01, value: M0, fmt: v => v.toFixed(2) + ' kg', on: upd });
    sC = K.slider(ctl, { id: 'c1-c', label: '电池容量（4S）', min: 2000, max: 6000, step: 100, value: 5000, fmt: v => v.toFixed(0) + ' mAh', on: upd });
    sU = K.slider(ctl, { id: 'c1-u', label: '电池用到多少就降落', min: 60, max: 95, step: 1, value: 80, fmt: v => v.toFixed(0) + '%', on: upd });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '示例飞机 2.74 kg', () => { sM.set(M0); sC.set(5000); sU.set(80); }, 'primary');
    K.btn(br, '2.0 kg（PX4 仿真里 X500 的质量）', () => sM.set(2.0));
    upd();
    K.box(dm, 'assume', '<b>简化：</b>推力、电流、转速来自 LigPower AIR2216II KV920 + T1045 在恒定 16 V 下的台架数据，在表中两行之间线性插值；套件实际用 Holybro 自家 2216 KV920，曲线未核实是否完全相同。只算悬停（无风、不前飞、四个电机平分重量）。电压下降、温度、飞控和伴随计算机自身的耗电（几瓦到十几瓦）都没算，所以续航偏乐观。“电池用到多少”是假设（常见做法是不把 LiPo 放到底，80% 是经验值）。质量滑块是含电池的总质量，换电池容量时质量不会自动变（真实的大电池更重）。最大推力用每个电机 13.1 N；推重比 1.5 的警示线是经验值，不是标准。');
  }

  K.film({
    id: 'c1', num: 1, part: 1, title: '硬件组成', sub: '机架、电机、电调、桨、电池、飞控板、传感器和通信：以 Holybro X500 V2 为例', minutes: 22,
    model: 'x500',
    phys: { m: M0, twr: 1.95 }, kf: 0.028,
    next: { id: 'c2', num: 2, title: '坐标系与姿态表示' },
    state: { tot: W, totA: 0, wt: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      top: { caz: PI, cel: 1.36, cdist: 1.45, cty: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（粗）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 1 章', say: '一架无人机，由哪些零件组成？', toc: '一架无人机，由哪些零件组成？', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① “2216 KV920”“1045”“4S 5000 mAh”这些型号上的数字，分别是什么意思？② 知道质量和电机数据表，怎么算推重比和悬停要多少油门？③ 一块电池大概能悬停多久？为什么多带一点重量，续航就掉很多？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：<a href="#c0">第 0 章</a>（“电调 + 电机”和“飞控板”在整张图里的位置）。',
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.2, cdist: 1.75 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，NXP HoverGames 碳纤维机架、5010 电机，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放，电机比真机大一号；电机位置 ±0.174 m 与 PX4 参数一致。它展示的是布局，不是 X500 V2 每个零件的精确外形；电池和 GPS 是示意的方块和圆盘。${K.ours('', '')}</p>` }] },
      { kick: '先说清四个词', say: '先把四个词对上号。', toc: '四个词：轴距、悬停、推重比、示例飞机',
        sub: '后面每一幕都会用到它们。点击一下，亮一个。',
        chips: [{ t: '轴距', s: '对角两个电机中心的距离，X500 是 500 mm' }, { t: '悬停', s: '停在空中不动' },
          { t: '推重比', s: '四个桨合起来的最大推力 ÷ 飞机的重量；1.95 = 最多能托起 1.95 倍自重' },
          { t: '示例飞机', s: '本课程统一用的一架 2.74 kg 的飞机（X500 V2 机架装上电池和额外设备后的重量），第 3 章起都用它算' }],
        chipCols: 2,
        st: { cam: 'hero', caz: PI + 0.7, h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.8, chip: 1 }, { at: 3.0, chip: 2 }, { at: 4.4, chip: 3 }, { at: 6.0, chip: [0, 1, 2, 3] }] },

      /* ---------- 零件和摆法 ---------- */
      { sec: '零件和摆法', id: 'photo', kick: '真机长这样', say: '先看实物：一台 X500 V2 开发套件。', toc: '真机照片',
        sub: '<b>开发套件</b> = 厂家配齐零件、拿来做二次开发的成品机。',
        cap: '<b>点一下</b>，亮一个零件。',
        fig: figPhoto, figCap: 'PX4 文档里的 X500 V2 开发套件照片（未装桨；这台还加装了别的设备）。图：PX4 User Guide，CC BY 4.0。',
        beats: [
          { click: true, on: ['.k0'], cap: '<b>GPS 模块</b>（M8N）在一根支杆上：给出位置，室外用。' },
          { click: true, on: ['.k1', '.k2'], cap: '<b>电机</b>：2216 KV920 无刷电机，一共 4 个（型号数字后面讲）。' },
          { click: true, on: ['.k3'], cap: '<b>碳管机臂</b>：把电机撑到机身外面。' },
          { click: true, on: ['.k4'], cap: '<b>起落架</b>：降落时撑住机身。' },
          { click: true, on: null, cap: '电机、机臂、GPS、起落架都看到了。下一幕把零件摆到俯视图上。' }] },
      { id: 'layout', kick: '零件怎么摆', say: '电机在机臂末端，飞控在正中，电池挂在下面。', small: 1, toc: '零件怎么摆（俯视图）',
        sub: '从机架开始，一个零件一个零件装上去。<b>电调</b>（ESC，电子调速器）是给电机配电的小板，每个电机一个。',
        cap: '<b>点一下</b>，装一个零件。',
        fig: figTop, figCap: '俯视图：机头朝上。橙色实心 = 飞控板，蓝色圆点 = GPS，橙色虚线框 = 电池（挂在机身下方），虚线圈 = 桨转过的范围。只有轴距和中心板按比例。',
        beats: [
          { click: true, on: ['.fr'], cap: '<b>机架</b>：X 形碳管机臂，对角两个电机中心相距 500 mm（这叫<b>轴距</b>）。' },
          { click: true, on: ['.mo'], cap: '<b>电机</b>：四个，在机臂末端。' },
          { click: true, on: ['.pr'], cap: '<b>桨</b>：直径 254 mm（虚线圈）。' },
          { click: true, on: ['.esc'], cap: '<b>电调</b>（蓝绿小块）：每个电机一个，在机臂上。' },
          { click: true, on: ['.fc', '.gps'], cap: '<b>飞控板</b>（橙）和 <b>GPS</b>（蓝）：在正中。' },
          { click: true, on: ['.bat'], cap: '<b>电池</b>（橙色虚线框）：4S 锂聚合物电池（后面讲“4S”），挂在机身下方。' },
          { click: true, on: null, cap: '全部装好：动力在四周，大脑在中间，能量在下面。' }],
        more: [{ t: '打个比方：无人机像一个人', html: '<p>机架是<b>骨架</b>；电池是<b>胃</b>，存着全部能量；电机和桨是<b>肌肉</b>；电调是把“用力”指令变成肌肉电流的<b>神经末梢</b>；飞控板是<b>小脑</b>，负责平衡；它上面的 IMU（测加速度和转动的芯片）是<b>内耳</b>；伴随计算机是<b>大脑</b>，负责看和想；遥控器和数传电台是和外界通话的<b>电话</b>。</p>' }] },
      { id: 'spacing', kick: '桨会不会打到一起', type: 'formula', say: '相邻两个电机的间距 = 轴距 ÷ √2，比桨的直径大。', toc: '相邻电机间距 354 mm',
        tex: '\\text{相邻电机间距}=\\frac{\\cacc{500}}{\\sqrt2}=354\\,\\text{mm}\\;>\\;\\text{桨径 }254\\,\\text{mm}',
        sym: [['500 mm', '轴距：对角两个电机中心的距离'], ['\\sqrt2', '根号二，约 1.414：正方形的对角线是边长的 1.414 倍'], ['254 mm', '桨的直径（10 英寸）']],
        sub: '四个电机围成一个正方形，轴距是它的对角线，相邻两个电机的距离是它的边。边长 = 对角线 ÷ √2：500 ÷ 1.414 ≈ 354 mm，比桨径 254 mm 大 100 mm，所以桨打不到一起。',
        st: { cam: 'top', cel: 1.3, cdist: 1.7, h: 0, spin: 1, rot: 0, lab: 0 }, v2: 'top' },
      { id: 'explore', kick: '动手', type: 'demo', place: 'plate', say: '3D 里点一个零件，看它在哪、做什么。', toc: '动手：3D 零件导览',
        task: '<ol><li>点上面一排按钮里的“电机”“桨”“飞控板”：3D 里只亮这个零件，其他变成淡淡的影子；下面的卡片写它的规格。</li><li>点“拆开 / 合上”：桨和电机向上、电池向下分开，看清谁在谁的上面。</li><li>点“下一个零件 ›”把八个零件过一遍；用鼠标拖动 3D 可以转着看。</li></ol>',
        mount: explorer },

      /* ---------- 型号数字 ---------- */
      { sec: '型号数字会说话', kick: '读型号', say: '零件上印的数字，都有物理意义。', toc: '读型号：电机、桨、电池、电调',
        sub: '这里的电机是<b>无刷电机</b>：没有会磨损的电刷，寿命长、效率高；它的线圈要按转到的位置轮流通电，这件事由<b>电调</b>做。电流单位 A（安培），电压单位 V（伏特）。下面一个数字一个数字读。',
        st: { cam: 'hero', caz: PI + 0.6, h: 'land', spin: 0, rot: 0, lab: 0 },
        more: [{ t: '所有型号数字一览；无刷电机和电调', html: `<div class="tblwrap"><table class="tbl">
<tr><th>写法</th><th>意思</th><th>X500 V2 上的值</th></tr>
<tr><td>电机 2216</td><td>定子（电机里不转的线圈部分）直径 22 mm、高 16 mm，越大一般越有劲</td><td>2216</td></tr>
<tr><td>KV920</td><td>每加 1 V 电压，空载（不装桨）每分钟多转 920 转</td><td>16 V 空载约 14 720 转/分</td></tr>
<tr><td>桨 1045</td><td>直径 10 英寸、螺距 4.5 英寸（转一圈理论上往前“拧”4.5 英寸）</td><td>254 mm 直径，每个 13 g</td></tr>
<tr><td>电调 20 A</td><td>能持续通过的最大电流</td><td>BLHeli S 20A × 4</td></tr>
<tr><td>4S</td><td>4 节锂聚合物（LiPo）电芯串联，每节标称 3.7 V、充满 4.2 V</td><td>14.8 V 标称</td></tr>
<tr><td>5000 mAh</td><td>容量：5 A 能放 1 小时</td><td>推荐 2000–5000 mAh</td></tr>
<tr><td>25C（举例）</td><td>放电倍率：最大持续电流 = C × 容量（Ah），25C × 5 Ah = 125 A</td><td>套件不含电池，按需选</td></tr>
</table></div>
<p><b>无刷电机</b>：外壳上的磁铁跟着线圈里旋转的磁场转。线圈的电流要按转子位置不停切换，这件事由<b>电调</b>（ESC，电子调速器）做：它从飞控收到“油门”，自己决定怎么给三根线通电。</p>` }] },
      { id: 'c2216', kick: '电机 · 2216', say: '2216：电机线圈部分，直径 22 mm、高 16 mm。', small: 1, toc: '2216：电机尺寸',
        sub: '<b>定子</b> = 电机里不转的线圈部分。尺寸越大，一般越有劲。',
        fig: codeFig('2216'), figCap: codeCap('2216') },
      { id: 'kv', kick: '电机 · KV920', type: 'count', say: 'KV920：每加 1 V 电压，空载多转 920 转/分。', small: 1, toc: 'KV920：每伏转多快',
        sub: '<b>KV</b> = 每伏每分钟转数。<b>空载</b> = 不装桨。接 16 V（4S 电池满电）：920 × 16 = 14 720 转/分。',
        read: [ro('空载转速', 920 * 16, 0, '转/分', 'acc', '920 × 16 V =')],
        fig: codeFig('KV920'), figCap: codeCap('KV920'),
        beats: [{ at: 0.6, show: '.r0' }] },
      { id: 'rwkv', kick: '一个常见的误会', type: 'rewrite', toc: '空载转速 ≠ 飞行转速',
        rw: { from: '14 720 转/分，就是飞行时的转速？', to: '装上桨以后，满油门只有 9857 转/分。' },
        sub: '9857 ÷ 14 720 = 67%：桨要推开空气，空气的阻力拖住了电机。所以 KV 只能粗估，真实的转速要看带桨的数据表。',
        st: { cam: 'hero', caz: PI + 0.8, cel: 0.3, spin: 0, h: 'land', rot: 0, lab: 0 },
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }] },
      { id: 'c1045', kick: '桨 · 1045', say: '1045：桨直径 10 英寸，螺距 4.5 英寸。', small: 1, toc: '1045：桨的尺寸',
        sub: '10 英寸 = 254 mm。<b>螺距</b> = 桨转一圈，理论上往前“拧”的距离（像螺丝）。每个桨 13 g。',
        fig: codeFig('1045'), figCap: codeCap('1045') },
      { id: 'c4s', kick: '电池 · 4S', type: 'count', say: '4S：4 节电芯串联，标称 14.8 V。', small: 1, toc: '4S：电池电压',
        sub: '<b>串联</b> = 首尾相接，电压相加。锂聚合物电池（LiPo）每节标称 3.7 V、充满 4.2 V。',
        read: [ro('标称电压', 4 * 3.7, 1, 'V', 'acc', '4 × 3.7 ='), ro('充满电', 4 * 4.2, 1, 'V', 'warn', '4 × 4.2 =')],
        fig: codeFig('4S'), figCap: codeCap('4S'),
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.4, show: '.r1' }] },
      { id: 'cmah', kick: '电池 · 5000 mAh', type: 'count', say: '5000 mAh：5 A 能放 1 小时。', small: 1, toc: '5000 mAh：电池容量',
        sub: 'mAh = 毫安时，5000 mAh = 5 Ah（安时）。电压乘容量，就是电池里存的<b>能量</b>，单位 Wh（瓦时）。',
        read: [ro('电池能量', 5 * 14.8, 0, 'Wh', 'acc', '5 Ah × 14.8 V =')],
        fig: codeFig('5000 mAh'), figCap: codeCap('5000 mAh'),
        beats: [{ at: 0.6, show: '.r0' }] },
      { id: 'c25', kick: '电池 · 25C', type: 'count', say: '25C（举例）：最大持续电流 = 25 × 5 Ah = 125 A。', small: 1, toc: '25C：放电倍率',
        sub: '<b>C 数</b>（放电倍率）= 电池能持续放出的最大电流是容量的多少倍。电池放不出所需电流，就会发热、掉电压。示例飞机满油门约 65.5 A，所以后面算出来：电池至少要 13C。',
        read: [ro('25C 的上限', 25 * 5, 0, 'A', 'acc', '25 × 5 Ah =')],
        fig: codeFig('25C'), figCap: codeCap('25C'),
        beats: [{ at: 0.6, show: '.r0' }] },
      { id: 'c20a', kick: '电调 · 20A', say: '20A：电调能持续通过的电流。', toc: '20A：电调的电流上限',
        sub: '每个电调持续最多 20 A。满油门时每个电机约 16.4 A（数据表），在范围内；超过它，电调会过热烧坏。',
        fig: codeFig('20A'), figCap: codeCap('20A') },

      /* ---------- 线怎么接 ---------- */
      { sec: '线怎么接', id: 'wiring', kick: '大电流的路', say: '大电流：电池 → 电调 → 电机；飞控板只发油门信号。', small: 1, toc: '线怎么接：四种线',
        cap: '<b>点一下</b>，一种线一种线看。',
        fig: figWire, figCap: '粗线（和文字同色）= 大电流；蓝绿线 = 控制信号；蓝线 = 数据。方框 = 零件。',
        beats: [
          { click: true, on: ['.pw', '.b-bat', '.b-pm', '.b-esc', '.b-mot'], cap: '<b>动力电</b>：电池 → 电源模块 → 电调 → 电机，粗线走大电流。电调到电机是三根线（“三相电”）。' },
          { click: true, on: ['.v5', '.b-pm', '.b-fc'], cap: '<b>5 V 和电量读数</b>：电源模块给飞控供电，并报告电池的电压和电流。' },
          { click: true, on: ['.thr', '.b-fc', '.b-esc'], cap: '<b>油门信号</b>：飞控只发“出多大力”，不供电。PWM、DShot 是两种告诉电调“出多大力”的信号格式。' },
          { click: true, on: ['.dat', '.b-in', '.b-fc'], cap: '<b>数据</b>：GPS、遥控接收机（收遥控器的摇杆指令）、数传电台、伴随计算机都把数据送进飞控。' },
          { click: true, on: null, cap: '记住：大电流只走一条路，飞控板不直接给电机供电。' }],
        more: [{ t: '每条线的细节', html: '<p>电池的大电流只走“电池 → 电源模块 → 电调 → 电机”这条路。飞控板不直接给电机供电，它只发油门信号（PWM 或 DShot）。电源模块分出 5 V 给飞控板供电，并测电池电压和电流。GPS、遥控接收机、数传电台、伴随计算机都把数据送进飞控板。</p>' }] },
      { id: 'fcb', kick: '飞控板', say: '飞控板 = 一块小电脑，加几颗传感器。', toc: '飞控板 Pixhawk 6C',
        sub: '这块板子叫 Pixhawk 6C，跑 PX4 飞控软件（第 6 章细讲）。它上面有：一颗<b>处理器</b>，两颗 <b>IMU</b>（测加速度和转动的芯片，互为备份），一颗<b>气压计</b>（测高度变化），一颗<b>磁力计</b>（测朝向，像指南针）。这些传感器各有什么毛病、怎么融合，在第 5 章讲。',
        fig: `<img src="${IMG}pixhawk6c.png" alt="Pixhawk 6C 飞控板照片" style="max-height:calc(100vh - 260px);width:auto;margin:0 auto">`, figCap: 'Pixhawk 6C 飞控板，59.3 g。图：PX4 User Guide，CC BY 4.0（缩小了尺寸）。',
        more: [{ t: 'Pixhawk 6C 里有什么', html: `<ul>
<li>处理器：STM32H743，480 MHz（一块单片机，不是电脑，没有操作系统桌面）。</li>
<li>IMU：两颗（ICM-42688-P 和 BMI055），互为备份，测加速度和角速度。</li>
<li>气压计 MS5611（测高度变化）、磁力计 IST8310（测朝向，像指南针）。</li>
<li>重 59.3 g，84.8 × 44 × 12.4 mm；16 路 PWM 输出（来源：PX4 官方文档 Pixhawk 6C 页）。</li></ul>` }] },

      /* ---------- 数据表 ---------- */
      { sec: '数据表', id: 'sheet', kick: '数据表是一切的起点', say: '电机装上桨放在台架上，一档档测，列成数据表。', small: 1, toc: '数据表：推力和电流',
        sub: '<b>数据表</b> = 厂家把电机装上桨放在测试台上，从 30% 到 100% 油门一档档测出来的推力、电流、转速。后面的推重比、悬停油门、续航全从它算。<b>油门</b> = 飞控让电机出多少力，0–100%。推力用<b>克力</b>（g）：1 克力 = 托起 1 克东西的力 ≈ 0.0098 N。',
        fig: curveSvg(62.8), figCap: '左：每个电机的推力（克力）；右：每个电机的电流（A）；横轴都是油门（%）。橙线 = 示例飞机悬停时每个电机要 685 g、6.3 A。电流涨得比推力快。',
        beats: [{ at: 0.4, cap: '示例飞机 2.74 kg，四个电机平分，每个要托起 <b>685 g</b>（橙线）。' }] },
      { id: 'predthr', type: 'pause', kick: '停一下，想一想', say: '悬停只要最大推力的 51%。油门要给到大约几成？', toc: '预测：悬停油门',
        sub: '51% 来自 1 ÷ 推重比 1.95。选项：约 51%，约 63%，约 90%。提示：推力不和油门成正比，转得快一点，推力涨得更多。',
        think: { a: '约 63%。', why: '推力大约跟转速的平方走：转速到满转速的 72% 时，推力是 0.72 × 0.72 ≈ 0.51，也就是 51%（反过来：√0.51 ≈ 0.72）。所以转速和油门都要给到七成上下。下一幕拖动油门看看。' },
        fig: curveSvg(62.8), figCap: '橙线标出悬停点：685 g。' },
      { id: 'cursor', kick: '动手', type: 'demo', place: 'plate', say: '拖动油门，读推力、电流和转速。', toc: '动手：拖动油门读数据表',
        task: '<ol><li>先把油门停在 63%（悬停）：记下推力 685 g、电流 6.3 A。</li><li>再拖到 100%：推力约变成 2 倍（1332 g），电流却变成约 2.6 倍（16.4 A）。油门越高，同样的推力越费电。</li></ol>',
        mount: cursor },

      /* ---------- 算到续航 ---------- */
      { sec: '算到续航', id: 'wt', kick: '第 1 步 · 重量摊到每个电机', type: 'count', say: '悬停：每个电机托 6.72 N，也就是 685 g。', toc: '重量摊到每个电机',
        sub: '<b>N</b>（牛顿）是力的单位：1 kg 的东西大约重 9.8 N。悬停时四个电机平分重量；数据表用克力，所以换算一下：6.72 N ÷ 0.0098 N/g ≈ 685 g。',
        read: [ro('重量', W, 1, 'N', 'bad', '2.74 × 9.81 ='), ro('每个电机', HOV, 2, 'N', 'acc', '26.9 ÷ 4 ='), ro('换成克力', HOV / GPN, 0, 'g', 'ink', '6.72 ÷ 0.0098 =')],
        st: { cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.6, cty: 0, flow: 0.5, h: 0, spin: 1 },
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.0, set: { wt: 1 }, dur: 0.6 }, { at: 1.8, show: '.r1' }, { at: 2.8, show: '.r2' }, { at: 3.0, set: { totA: 1, tot: W, rot: 0.3 }, dur: 0.9 }] },
      { id: 'tw', kick: '第 2 步 · 推重比', type: 'formula', say: '推重比 = 最大推力 ÷ 重量。', toc: '推重比 1.95',
        tex: ['\\text{推重比}=\\frac{\\cacc{4\\times 13.1}\\ \\text{N}}{26.9\\ \\text{N}}=1.95', '\\text{悬停用的推力}=\\frac{1}{1.95}\\approx 51\\%'],
        sym: [['4 × 13.1 N', '四个电机满油门的推力合计 52.4 N（数据表 1332 g ≈ 13.1 N）'], ['26.9 N', '重量 2.74 × 9.81'], ['1.95', '推重比（T/W，推力 thrust ÷ 重量 weight）']],
        sub: '半透明的长箭头 = 每个桨开到最大时的推力。经验上推重比 2 左右比较舒服；太小，就没有余量做动作和抗风。',
        st: { cam: 'hero', caz: PI + 0.8, cel: 0.3, cdist: 2.4, h: 0, spin: 1, flow: 0.4, totA: 1, tot: W, wt: 1, rot: 0.3 },
        beats: [{ at: 0.5, set: { ghost: 1 }, dur: 0.8 }] },
      { id: 'hovthr', kick: '第 3 步 · 悬停油门', type: 'count', say: '悬停油门：685 g 在表里夹在 60% 和 65% 之间，约 62.8%。', small: 1, toc: '悬停油门 62.8%',
        sub: '685 g 夹在 60%（628 g）和 65%（729 g）两行之间，按比例取中间的值，这叫<b>插值</b>。推力 51% ≠ 油门 51%：推力大约和转速的平方成正比，所以转速（和油门）要给得更多。',
        read: [ro('悬停油门', HR[0], 1, '%', 'warn', '插值 ='), ro('转速', HR[3], 0, '转/分', 'acc', '插值 ='), ro('粗算对照', Math.sqrt(0.513) * 9857, 0, '转/分', 'ink', '√0.513 × 9857 =')],
        fig: card('悬停要多少油门', [['表里 60% 油门：628 g'], ['表里 65% 油门：729 g'], ['685 g 在中间 → 约 ' + f1(HR[0]) + '% 油门'], ['≈ ' + f0(HR[3]) + ' 转/分']], { f: HR[0] / 100, t: '悬停油门（占满油门）', s: f1(HR[0]) + '%', c: 'warn' }),
        figCap: '橙条 = 悬停油门占满油门的比例。',
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }, { at: 2.1, show: '.r2' }] },
      { id: 'current', kick: '第 4 步 · 电流和功率', type: 'count', say: '悬停电流：每个电机约 6.27 A，四个合计 25.1 A。', small: 1, toc: '悬停电流 25.1 A',
        sub: '同样在两行之间插值：60% 油门 5.61 A，65% 油门 6.78 A。<b>功率</b> = 电压 × 电流，单位 W（瓦）。约 401 W，相当于一台小电暖器。',
        read: [ro('每个电机', HR[2], 2, 'A', 'acc', '插值 ='), ro('四个合计', H.I, 1, 'A', 'acc', '4 × 6.27 ='), ro('功率', H.P, 0, 'W', 'warn', '25.1 A × 16 V ≈')],
        fig: card('悬停电流和功率', [['60% 油门：5.61 A；65% 油门：6.78 A'], ['插值：每个电机约 ' + f2(HR[2]) + ' A'], ['四个：' + f1(H.I) + ' A'], ['功率 ≈ ' + f1(H.I) + ' A × 16 V ≈ ' + f0(H.P) + ' W']], { f: H.I / 65.5, t: '悬停电流占满油门电流（65.5 A）', s: f1(H.I) + ' A', c: 'b' }),
        figCap: '蓝条 = 悬停电流占满油门总电流的比例。数据表的电压是 16 V。',
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }, { at: 2.1, show: '.r2' }] },
      { id: 'endur', kick: '第 5 步 · 续航', type: 'formula', say: '续航 = 能用的电量 ÷ 每小时用掉的电流。', toc: '续航 9.6 min',
        tex: '\\cacc{t}=\\frac{0.8\\times 5\\ \\text{Ah}}{25.1\\ \\text{A}}=0.159\\ \\text{h}\\approx 9.6\\ \\text{min}',
        sym: [['t', '悬停能飞多久'], ['0.8 × 5 Ah', '电池一般不放光，只用 80%（经验值）：4.0 Ah'], ['25.1 A', '四个电机悬停时的总电流'], ['0.159 h', '× 60 = 9.6 分钟']],
        sub: '厂家标的约 18 min 是不带额外载荷的；' + K.ours('', '示例飞机比裸机重') + '，而电流涨得比重量还快（油门越高，效率越低）。',
        st: { cam: 'hero', caz: PI + 0.9, cel: 0.25, cdist: 2.6, h: 0, spin: 1, flow: 0.4, rot: 0.3 } },
      { id: 'crate', kick: '第 6 步 · 放电倍率', type: 'count', say: '电池放得出 65.5 A 吗？至少要 13C。', small: 1, toc: '电池至少 13C',
        sub: '四个电机满油门共 4 × 16.37 = 65.5 A。C 数 = 电流 ÷ 容量：65.5 ÷ 5 Ah = 13.1C。选电池时标称 C 数要比这大，留出余量；每个电调 16.4 A 也在 20 A 以内。',
        read: [ro('满油门总电流', 4 * 16.37, 1, 'A', 'acc', '4 × 16.37 ='), ro('至少要', H.C, 1, 'C', 'warn', '65.5 ÷ 5 Ah =')],
        fig: card('电池放得出这么大电流吗', [['满油门：4 × 16.37 A = 65.5 A'], ['C = 电流 ÷ 容量 = 65.5 ÷ 5 = 13.1 C'], ['选电池：持续放电要明显高于 13C'], ['电调每个 16.4 A < 持续 20 A ✓']], { f: 13.1 / 25, t: '至少 13.1C（对比举例的 25C）', s: '13.1 C', c: 'warn' }),
        figCap: '橙条 = 至少需要的 13.1C，占举例电池 25C 的一半多。满油门是最坏情况。',
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }] },

      /* ---------- 动手 ---------- */
      { sec: '动手：推重比和续航', id: 'predmass', type: 'pause', kick: '停一下，想一想', say: '起飞质量从 2.74 kg 减到 2.0 kg，续航会怎样？', toc: '预测：轻四分之一，续航多多少',
        sub: '少约四分之一的重量。选项：几乎不变，多约 1 分钟，多约 5 分钟。提示：轻了，每个电机油门更低、效率更高，电流降得比重量还多。',
        think: { a: '多约 5 分钟：9.6 → 14.4 min（用 80% 电量）。', why: '重量少 27%，悬停电流从 25.1 A 降到 16.6 A（少 34%）。下一幕自己拖。' },
        st: { cam: 'hero', caz: PI + 0.9, h: 'land', spin: 0, rot: 0, lab: 0 } },
      { id: 'calc', kick: '动手', type: 'demo', place: 'plate', say: '推重比、悬停油门和续航计算器。', toc: '动手：计算器',
        task: '<ol><li>点“2.0 kg”按钮：续航从 9.6 min 变成约 14 min。</li><li>把质量慢慢拖到 3.6 kg 以上：推重比掉到 1.5 以下，出现红字警示。</li><li>拖到 5.4 kg 以上：每个电机满油门也托不动，显示“飞不起来”。</li><li>回到示例飞机，把电池容量拖到 6000 mAh：续航变长，但真实的大电池更重（这里质量不会自动变）。</li></ol>',
        mount: calculator },

      /* ---------- 前后章与真机 ---------- */
      { sec: '前后章与真机', id: 'rel', kick: '和前后章的关系', say: '这一章的数，后面每章都要用。', toc: '和前后章的关系',
        sub: '点击一下，亮一个。',
        chips: [{ t: '轴距、电机位置', s: '第 2 章：用坐标系描述它们的位置和朝向' }, { t: '2.74 kg · 52.4 N · 51%', s: '第 3 章：为什么能飞、能歪多少度' },
          { t: '推力 ∝ 转速²、电机变速要时间', s: '第 4 章：动力学模型里的推力系数和电机延迟' }, { t: 'IMU · GPS · 气压计 · 磁力计', s: '第 5 章：传感器与状态估计' }, { t: 'Pixhawk 6C', s: '第 6 章：它上面跑的 PX4' }],
        chipCols: 3,
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 12, e: 'io', amb: 1 }, { at: 0.6, chip: 0 }, { at: 1.6, chip: 1 }, { at: 2.6, chip: 2 }, { at: 3.6, chip: 3 }, { at: 4.6, chip: 4 }, { at: 6.0, chip: [0, 1, 2, 3, 4] }],
        more: [{ t: '对照表', html: `<div class="tblwrap"><table class="tbl">
<tr><th>这一章的东西</th><th>在哪里用到</th></tr>
<tr><td>“电调 + 电机”和“飞控板”</td><td>第 0 章那张图的最底层和中间两层</td></tr>
<tr><td>机架的轴距、电机在哪</td><td>第 2 章用坐标系描述它们的位置和朝向</td></tr>
<tr><td>质量 2.74 kg、最大推力 52.4 N、悬停 51%</td><td>第 3 章：为什么能飞、能歪多少度</td></tr>
<tr><td>推力和转速的关系、电机要时间才能加速</td><td>第 4 章：动力学模型里的推力系数和电机延迟</td></tr>
<tr><td>IMU、GPS、气压计、磁力计</td><td>第 5 章：传感器与状态估计</td></tr>
<tr><td>Pixhawk 6C</td><td>第 6 章：它上面跑的 PX4</td></tr>
</table></div>` }] },
      { id: 'real', kick: '在真实系统里', say: '厂家给了大部分规格；整机重量和电机曲线还要自己核实。', small: 1, toc: '在真实系统里：哪些核实了',
        sub: '✓ = 厂家官方写了；⚠ = 官方没给，或者用的是同级产品的数据。整机重量厂家没给，所以本课程用 2.74 kg 的示例飞机。',
        chips: [{ t: '✓ 轴距', s: '500 mm' }, { t: '✓ 电机 / 桨 / 电调', s: '2216 KV920 · 1045 · 20A' }, { t: '✓ 飞控 / GPS', s: 'Pixhawk 6C · M8N' }, { t: '✓ 续航（厂家）', s: '约 18 min（5000 mAh，无载荷）' },
          { t: '⚠ 整机重量', s: '官方未给', no: 1 }, { t: '⚠ 电机曲线', s: '同级数据表 AIR2216II', no: 1 }],
        chipCols: 3,
        st: { cam: 'hero', caz: PI + 0.7, h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.5, chip: [0, 1, 2, 3] }, { at: 2.6, chip: [4, 5] }],
        more: [
          { t: 'X500 V2 规格表（每一项的来源）', html: `<div class="tblwrap"><table class="tbl">
<tr><th>Holybro X500 V2（PX4 开发套件）</th><th>值</th><th>来源 / 是否核实</th></tr>
<tr><td>轴距</td><td>500 mm</td><td>Holybro 官方页 ✓</td></tr>
<tr><td>电机 / 桨 / 电调</td><td>2216 KV920 / 1045 / BLHeli S 20A，各 4 个</td><td>Holybro 官方页 ✓</td></tr>
<tr><td>飞控板 / GPS / 数传</td><td>Pixhawk 6C / M8N / SiK V3（433 或 915 MHz）</td><td>Holybro 官方页 ✓</td></tr>
<tr><td>电池</td><td>4S 2000–5000 mAh LiPo，不含</td><td>Holybro 官方页 ✓</td></tr>
<tr><td>续航</td><td>约 18 min 悬停（5000 mAh，无额外载荷）</td><td>Holybro 官方页 ✓（厂家数，未实测）</td></tr>
<tr><td>载荷</td><td>最多约 1 kg（4S 5000 mAh，约 70% 油门）</td><td>Holybro 官方页 ✓</td></tr>
<tr><td>机架重量</td><td>610 g（只是机架）</td><td>Holybro 页写“610 g”，零售商注明仅机架</td></tr>
<tr><td>整机起飞重量</td><td>官方未给</td><td><b>未核实</b>；PX4 的 X500 仿真模型用 2.0 kg</td></tr>
<tr><td>电机曲线</td><td>上面的推力/电流表</td><td>来自同级的 LigPower AIR2216II KV920 + T1045 数据表；套件里是 Holybro 自家 2216 KV920，曲线<b>未核实</b>是否完全相同</td></tr>
</table></div>` },
          { t: 'PX4 里和硬件相关的参数', html: '<p>PX4 里和硬件相关的几个参数（v1.18 出厂值）：<b>BAT1_N_CELLS</b>（电池节数，出厂 0，必须设成 4）、<b>BAT1_V_CHARGED</b> 4.05 V 和 <b>BAT1_V_EMPTY</b> 3.6 V（每节“满”和“空”的电压，用来估算剩余电量）、<b>BAT_LOW_THR</b> 15% / <b>BAT_CRIT_THR</b> 7% / <b>BAT_EMERGEN_THR</b> 5%（低电量报警和保护的门槛）、<b>MPC_THR_HOVER</b> 0.5（悬停推力的初始猜测，飞行中 PX4 会自己估计并修正）。</p>' },
          { t: K.ours('', '仿真模型的参数从哪来'), html: K.ours('', '<p>研究里常见的做法：仿真模型的推力系数用电机数据表拟合（推力 = k × 转速²），质量和转动惯量用称重和 CAD 得到；电机加速的时间常数数据表通常不给，要另外测或沿用仿真器的默认值。</p>') }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: 'KV920 的电机接 16 V，不装桨时大约每分钟转多少圈？',
        o: ['920', '约 14 700', '约 9 900', '约 1 000'], a: 1,
        e: 'KV 是“每伏每分钟转数”，920 × 16 = 14 720。容易选的“约 9 900”是装上桨、满油门时的转速（数据表 9857 转/分），题目问的是不装桨，桨的空气阻力还没拖住电机。',
        w: { 0: '920 是“每伏”的转数，还要乘电压 16 V。', 2: '约 9 900 是装上桨、满油门的转速（9857 转/分）；题目问的是不装桨。', 3: '1 000 没有依据：KV 乘电压才是转速。' },
        h: '回看@{kv}：KV = 每伏每分钟转数，再乘电压。', st: { cam: 'hero', caz: PI + 0.8, h: 'land', spin: 0, rot: 0, lab: 0 } },
      { type: 'quiz', q: '推重比 1.95 的飞机悬停时，用了最大总推力的大约多少？',
        o: ['约 25%', '约 51%', '约 95%', '100%'], a: 1,
        e: '悬停推力 = 重量，最大推力 = 1.95 × 重量，所以比例是 1 ÷ 1.95 ≈ 51%。容易选的“约 95%”是把推重比的小数部分 0.95 误当成了比例。',
        w: { 0: '25% 没有依据：推重比 1.95 意味着悬停只用约一半。', 2: '95% 把推重比的小数部分 0.95 误当成了比例；悬停推力 = 重量，是最大推力的 1 ÷ 1.95。', 3: '100% 是满推力，那时推力是重量的 1.95 倍，飞机会往上冲，不是悬停。' },
        h: '悬停推力 = 重量；最大推力 = 1.95 × 重量（@{tw}）。', st: { cam: 'hero', caz: PI + 0.8, cel: 0.3, cdist: 2.4, h: 0, spin: 1, totA: 1, tot: W, wt: 1, rot: 0.3, ghost: 1 } },
      { type: 'quiz', q: '示例飞机悬停推力只要 51%，数据表上的油门却要约 63%。主要原因是？',
        o: ['数据表测错了', '推力大约和转速的平方成正比，推力占一半时转速（油门）要给到七成左右', '电池电压太高', '电调效率太低'], a: 1,
        e: '推力大约和转速的平方成正比（∝ 读作“正比于”），√0.51 ≈ 0.72：转速要到满转速的约 72%。数据表里悬停点约 7070 转/分，正好是 9857 的 72%。容易选的“数据表测错了”不对：数据表是台架实测；电池电压、电调效率影响的是耗电多少，解释不了“推力一半、转速要七成”。',
        w: { 0: '数据表是台架实测，不是测错了：推力和转速的关系本来就不是一次函数。', 2: '电池电压影响耗电多少，解释不了“推力一半、转速要七成”这个差别。', 3: '电调效率影响耗电多少，不决定“推力—转速”的关系。' },
        h: '看@{hovthr}：推力约跟转速的平方走，√0.51 是多少？', st: { cam: 'hero', caz: PI + 0.8, h: 'land', spin: 0, rot: 0, lab: 0 } },
      { type: 'quiz', q: '四个电机满油门总电流 65.5 A，电池 5000 mAh。电池的放电倍率至少要多少？',
        o: ['约 1.3C', '约 13C', '约 65C', '和容量无关'], a: 1,
        e: 'C = 电流 ÷ 容量（Ah）= 65.5 ÷ 5 ≈ 13C。容易选的“约 1.3C”是把 5000 mAh 当成 50 Ah 算错了数量级；C 数本来就是按容量折算的，所以不会“和容量无关”。实际选的电池标称值要比 13C 更大，留出余量。',
        w: { 0: '1.3C 把 5000 mAh 当成了 50 Ah，数量级错了：5000 mAh = 5 Ah。', 2: '65C 是把 65.5 A 直接当成 C 数，没有除以容量 5 Ah。', 3: 'C 数就是“电流是容量的多少倍”，容量变了 C 数就变。' },
        h: '回看@{crate}：C = 电流 ÷ 容量（单位 Ah，不是 mAh）。', st: { cam: 'hero', caz: PI + 0.8, h: 'land', spin: 0, rot: 0, lab: 0 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 1 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>动力链</b>：电池 → 电调 → 无刷电机 → 桨；飞控板只发油门信号。型号数字（2216 · KV920 · 1045 · 4S · mAh · C）都能读出物理意义。',
          '<b>推重比</b> = 最大推力 ÷ 重量 = 1.95；悬停用约 51% 的推力，对应约 63% 的油门（推力约跟转速平方走）。',
          '<b>续航</b> ≈ 可用电量 ÷ 悬停电流 = 4.0 Ah ÷ 25.1 A ≈ 9.6 min；越重，电流涨得比重量还快。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>Holybro, X500 V2 PX4 Development Kit 规格页：<span class="mono">docs.holybro.com/drone-development-kit/px4-development-kit-x500v2</span></li>
<li>PX4 官方文档，Pixhawk 6C：<span class="mono">docs.px4.io/main/en/flight_controller/pixhawk6c.html</span></li>
<li>PX4 官方文档，Battery Estimation Tuning（BAT1_* 参数怎么设）：<span class="mono">docs.px4.io/main/en/config/battery.html</span></li>
<li>LigPower / T-Motor, AIR Gear 450II 动力套装数据表（AIR2216II KV920 + T1045，“Test Data” 表）。</li>
<li>R. Mahony, V. Kumar, P. Corke，Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor，IEEE Robotics &amp; Automation Magazine，19(3)，2012。（多旋翼建模、估计、控制的入门综述）</li></ul>
<p><b>图片与模型来源：</b>3D 机身：PX4 x500 仿真模型（PX4-gazebo-models x500_base），BSD-3-Clause，Copyright (c) 2022, Rudis Laboratories；课程做了格式转换、简化、桨缩到 10 英寸，见 assets/LICENSES.md。${K.ours('', '')}X500 V2 开发套件照片、Pixhawk 6C 照片：PX4 User Guide，CC BY 4.0（课程缩小了尺寸）。图标：Tabler Icons，MIT。</p>` }] },
    ],
  });
})();
