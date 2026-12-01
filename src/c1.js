K.add({ id: 'c1', num: 1, title: '硬件组成', sub: '机架、电机、电调、桨、电池、飞控板、传感器和通信：以 Holybro X500 V2 为例', render(el) {
const S = K.S;
/* Sources of the numbers in this chapter
   - Holybro X500 V2 PX4 development kit page (docs.holybro.com/drone-development-kit/px4-development-kit-x500v2):
     wheelbase 500 mm, 2216 KV920 motors, 1045 props, BLHeli S 20A ESCs, Pixhawk 6C, M8N GPS, SiK telemetry V3
     433/915 MHz, 4S 2000-5000 mAh LiPo (not included), ~18 min hover with 5000 mAh and no payload, ~1 kg payload,
     frame body 144 x 144 mm, "Weight 610 g" (retailers: frame only).  All-up take-off mass of the stock kit: not given.
   - Motor/prop bench data: LigPower/T-Motor AIR2216II KV920 + T1045 at 16 V (AIR Gear 450II datasheet 'Test Data');
     the same curve the repo fits (simulation/aerial_manipulator/model/aerial_manipulator_so101.json, x500.motor).
     The kit's motor is Holybro's own 2216 KV920: same size/KV class, curve not verified to be identical.
   - Demo aircraft (same as chapter 3): m = 2.74 kg, max thrust 4 x 13.1 N (repo fit k w_max^2 = 13.100 N; datasheet
     1332 g = 13.06 N) -> T/W 1.95, hover 51.3 %.
   - Pixhawk 6C (docs.px4.io flight_controller/pixhawk6c): STM32H743 480 MHz, ICM-42688-P + BMI055, MS5611, IST8310, 59.3 g.
   Walkthrough numbers recomputed in tests_basics/c01/numbers.js. */
const G = K.g, M0 = 2.74, TR = 13.1, GPN = 9.80665e-3;        /* N per gram-force */
/* datasheet rows: [throttle %, thrust g, current A, rpm] (per motor, 16 V) */
const DS = [[30, 210, 1.44, 4042], [35, 259, 1.87, 4469], [40, 309, 2.29, 4855], [45, 373, 2.86, 5301], [50, 447, 3.60, 5780],
  [55, 536, 4.53, 6298], [60, 628, 5.61, 6800], [65, 729, 6.78, 7281], [70, 814, 7.92, 7679], [75, 906, 9.20, 8096],
  [80, 993, 10.59, 8468], [85, 1087, 12.11, 8867], [90, 1191, 13.81, 9257], [95, 1289, 15.68, 9675], [100, 1332, 16.37, 9857]];
const atG = g => {   /* linear interpolation of the table at a per-motor thrust in grams; null outside the table */
  for (let i = 0; i < DS.length - 1; i++) { const a = DS[i], b = DS[i + 1]; if (g >= a[1] && g <= b[1]) { const f = (g - a[1]) / (b[1] - a[1]); return a.map((v, k) => v + f * (b[k] - v)); } }
  return null;
};
const calc = (m, mah, use) => {
  const W = m * G, per = W / 4, g = per / GPN, r = atG(g), tw = 4 * TR / W;
  const I = r ? 4 * r[2] : NaN, min = r ? (mah / 1000 * use) / I * 60 : NaN;
  return { W, per, g, r, tw, hov: per / TR, I, P: I * 16, min, C: 4 * 16.37 / (mah / 1000) };
};
const H = calc(M0, 5000, 0.8);   /* W 26.88 N, 685 g, 62.8 %, 6.27 A, 25.1 A, 401 W, 9.6 min, 13.1 C */
const f0 = v => v.toFixed(0), f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);

/* motion helpers (CSS hooks .pop / .draw run when the page opens) */
const pop = (x, d) => `<g class="pop" style="--d:${d}s">${x}</g>`;
/* make the coloured lines / polylines of an svg draw themselves in (lines that already carry a style get the delay appended) */
const drawLines = (svg, d) => svg.replace(/<(polyline|line) ([^>]*?)class="sv-l-(acc|b|ink)"([^>]*?)(\/?)>/g, (m, tag, a, c, b, sl) =>
  /style="/.test(a + b) ? `<${tag} pathLength="1" ${a}class="draw sv-l-${c}"${b.replace('style="', `style="--d:${d}s;`)}${sl}>`.replace(a, a.replace('style="', `style="--d:${d}s;`))
    : `<${tag} pathLength="1" style="--d:${d}s" ${a}class="draw sv-l-${c}"${b}${sl}>`);

/* ---------- figure: top view of the X500 V2; every part is a <g> the stage can light up ---------- */
const cx = 250, cy = 205, d = 99, pr = 71;
const MOT = [[cx + d, cy - d], [cx - d, cy - d], [cx - d, cy + d], [cx + d, cy + d]];
const figTop = S.svg(500, 404,
  `<g class="pr">` + MOT.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="${pr}" class="sv-fill-soft" opacity=".18"/><circle cx="${x}" cy="${y}" r="${pr}" class="sv-l-soft" fill="none" stroke-dasharray="4 4"/>`).join('') + '</g>' +
  `<g class="fr"><line x1="${MOT[1][0]}" y1="${MOT[1][1]}" x2="${MOT[3][0]}" y2="${MOT[3][1]}" class="sv-l-ink" style="stroke-width:6"/>` +
    `<line x1="${MOT[0][0]}" y1="${MOT[0][1]}" x2="${MOT[2][0]}" y2="${MOT[2][1]}" class="sv-l-ink" style="stroke-width:6"/>` +
    `<rect x="${cx - 40}" y="${cy - 40}" width="80" height="80" rx="6" class="sv-box"/>` +
    S.text(MOT[1][0] - 6, MOT[1][1] - 20, '对角 500 mm', 'sv-n', 'end') + '</g>' +
  `<g class="mo">` + MOT.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="13" class="sv-fill-ink"/>`).join('') + '</g>' +
  `<g class="esc">` + MOT.map(([x, y]) => { const ex = cx + 0.55 * (x - cx), ey = cy + 0.55 * (y - cy); return `<rect x="${ex - 9}" y="${ey - 6}" width="18" height="12" rx="2" class="sv-fill-acc"/>`; }).join('') + '</g>' +
  `<g class="fc"><rect x="${cx - 24}" y="${cy - 14}" width="48" height="26" rx="4" class="sv-fill-warn"/>` + '</g>' +
  `<g class="gps"><circle cx="${cx}" cy="${cy + 30}" r="8" class="sv-fill-b"/>` + '</g>' +
  `<g class="bat"><rect x="${cx - 34}" y="${cy - 30}" width="68" height="60" rx="5" class="sv-l-warn" fill="none" stroke-dasharray="6 4"/>` + '</g>' +
  `<path d="M${cx} ${cy - 175} l-9 14 h18 z" class="sv-fill-warn"/>` + S.text(cx + 14, cy - 162, '机头（前）', 'sv-s warn', 'start') +
  S.text(250, 394, '俯视示意：只有轴距和中心板按比例', 'sv-s'),
  'Holybro X500 V2 俯视示意图，标出各部件');

/* ---------- figure: the PX4 docs kit photo with leader-line callouts (photo coordinates 960 x 720) ---------- */
const call = (px, py, lx, ly, t, k) => `<g class="pop" style="--d:${0.3 + 0.2 * k}s"><circle cx="${px}" cy="${py}" r="7" class="sv-fill-acc"/>` +
  `<line x1="${px}" y1="${py}" x2="${lx}" y2="${ly}" class="sv-l-acc" style="stroke-width:2"/>` +
  `<rect x="${lx - (lx > px ? 0 : 150)}" y="${ly - 20}" width="150" height="34" rx="8" class="sv-box"/>` + S.text(lx + (lx > px ? 75 : -75), ly + 3, t, 'sv-t') + '</g>';
const figPhoto = `<svg viewBox="0 0 960 720" role="img" aria-label="Holybro X500 V2 开发套件照片，标出 GPS、电机、机臂和起落架">` +
  `<image href="assets/img/x500v2_kit.jpg" x="0" y="0" width="960" height="720"/>` +
  call(405, 135, 560, 70, 'GPS 模块（支杆上）', 0) + call(183, 300, 175, 205, '电机 2216', 1) + call(788, 290, 785, 205, '电机 2216', 2) +
  call(320, 328, 230, 440, '碳管机臂', 3) + call(330, 605, 180, 670, '起落架', 4) + '</svg>';

/* ---------- figure: power and signal wiring; groups for the stage ---------- */
const figWire = S.svg(820, 330,
  S.text(20, 20, '粗黑线 = 大电流（动力电）    蓝绿线 = 控制信号    蓝线 = 数据', 'sv-s', 'start') +
  `<g class="b-bat">${S.box(20, 40, 130, 64, '电池 4S', '14.8 V 标称')}</g>` +
  `<g class="b-pm">${S.box(200, 40, 150, 64, '电源模块', '分出 5 V，测电压电流')}</g>` +
  `<g class="b-esc">${S.box(410, 40, 150, 64, '电调 × 4', '持续 20 A')}</g>` +
  `<g class="b-mot">${S.box(630, 40, 170, 64, '电机 + 桨 × 4', '转速 → 推力')}</g>` +
  `<g class="b-fc">${S.box(410, 190, 150, 76, '飞控板', 'Pixhawk 6C + PX4', 'px')}</g>` +
  `<g class="pw"><line x1="150" y1="72" x2="198" y2="72" class="sv-l-ink" style="stroke-width:5"/>` +
    `<line x1="350" y1="72" x2="408" y2="72" class="sv-l-ink" style="stroke-width:5"/>` +
    `<line x1="560" y1="72" x2="628" y2="72" class="sv-l-ink" style="stroke-width:5"/>` + S.text(594, 62, '三相电', 'sv-s') + '</g>' +
  `<g class="v5">` + S.path([[275, 104], [275, 228], [408, 228]], { c: 'soft' }) + S.text(283, 160, '5 V 供电', 'sv-s', 'start') + S.text(283, 178, '+ 电压/电流读数', 'sv-s', 'start') + '</g>' +
  `<g class="thr">` + S.arrow(485, 188, 485, 106, { c: 'acc', label: '油门（PWM / DShot）', side: 'right' }) + '</g>' +
  `<g class="b-in">` + [['GPS 模块', 'M8N'], ['遥控接收机', '人的摇杆指令'], ['数传电台', 'SiK，连地面站'], ['伴随计算机', '可选：感知、规划']].map(([t, sub], i) =>
    S.box(640, 128 + i * 50, 160, 44, t, sub, 'b')).join('') + '</g>' +
  `<g class="dat">` + [0, 1, 2, 3].map(i => `<line x1="640" y1="${150 + i * 50}" x2="562" y2="${206 + i * 14}" class="sv-l-b" marker-end="url(#AH-b)"/>`).join('') + '</g>',
  '动力电和信号怎么连');

/* ---------- figure: the datasheet curves with a movable throttle cursor ---------- */
const thrPts = DS.map(r => [r[0], r[1]]), curPts = DS.map(r => [r[0], r[2]]);
const atThr = u => { for (let i = 0; i < DS.length - 1; i++) { const a = DS[i], b = DS[i + 1]; if (u >= a[0] && u <= b[0]) { const f = (u - a[0]) / (b[0] - a[0]); return a.map((v, k) => v + f * (b[k] - v)); } } return DS[DS.length - 1]; };
const PX = (x0, w) => u => x0 + 44 + (u - 30) / 70 * (w - 52);   /* the x mapping of K.S.plot */
const curveSvg = u => {
  const r = atThr(u), xa = PX(0, 395)(u), xb = PX(410, 390)(u), ya = 26 + (1 - r[1] / 1400) * (244 - 52), yb = 26 + (1 - r[2] / 18) * (244 - 52);
  return S.svg(820, 250,
    S.plot(0, 0, 395, 244, { title: '每个电机的推力（克力）随油门变化', x: [30, 100], y: [0, 1400], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 685, 1332],
      series: [{ pts: thrPts, c: 'acc' }], hl: [{ v: H.g, label: '悬停要 685 g', c: 'warn' }, { v: 1332, label: '满油门 1332 g', c: 'soft' }] }) +
    S.plot(410, 0, 390, 244, { title: '每个电机的电流（A）随油门变化', x: [30, 100], y: [0, 18], xu: '%', xt: [30, 50, 63, 80, 100], yt: [0, 5, 10, 15],
      series: [{ pts: curPts, c: 'b' }], hl: [{ v: H.r[2], label: '悬停 6.3 A', c: 'warn' }] }) +
    `<line x1="${xa}" y1="26" x2="${xa}" y2="218" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${xa}" cy="${ya}" r="6" class="sv-fill-acc"/>` +
    `<line x1="${xb}" y1="26" x2="${xb}" y2="218" class="sv-l-ink" style="stroke-width:1.2" stroke-dasharray="3 3"/><circle cx="${xb}" cy="${yb}" r="6" class="sv-fill-b"/>`,
    '电机数据表：推力和电流随油门变化，竖线是你选的油门');
};

/* ---------- figure: type-code decoder (one small drawing per code) ---------- */
const CODES = [
  ['2216', '定子直径 22 mm、高 16 mm', '电机里不转的线圈部分的尺寸；越大一般越有劲。',
    `<rect x="300" y="40" width="220" height="160" rx="12" class="sv-box"/><rect x="340" y="70" width="140" height="100" rx="8" class="sv-fill-tint" style="stroke:var(--accent);stroke-width:2"/>` + S.text(410, 125, '定子', 'sv-t') +
    `<line x1="340" y1="190" x2="480" y2="190" class="sv-l-warn" marker-end="url(#AH-warn)" marker-start="url(#AH-warn)"/>` + S.text(410, 214, '直径 22 mm', 'sv-nw') +
    `<line x1="540" y1="70" x2="540" y2="170" class="sv-l-b" marker-end="url(#AH-b)" marker-start="url(#AH-b)"/>` + S.text(552, 125, '高 16 mm', 'sv-nb', 'start')],
  ['KV920', '每伏每分钟 920 转（空载）', '16 V 空载：920 × 16 = 14 720 转/分；装上桨、满油门只有 9857 转/分（数据表）。',
    S.text(410, 100, '920 × 16 V', 'sv-big') + S.text(410, 150, '= 14 720 转/分（不装桨）', 'sv-n') + S.text(410, 182, '装桨满油门：9857 转/分，只有 67%', 'sv-s')],
  ['1045', '直径 10 英寸、螺距 4.5 英寸', '直径 254 mm；螺距 = 转一圈理论上往前“拧”的距离。每个 13 g。',
    `<ellipse cx="410" cy="110" rx="190" ry="26" class="sv-fill-soft" opacity=".35"/><line x1="220" y1="110" x2="600" y2="110" class="sv-l-ink" style="stroke-width:5"/>` +
    `<line x1="220" y1="160" x2="600" y2="160" class="sv-l-warn" marker-end="url(#AH-warn)" marker-start="url(#AH-warn)"/>` + S.text(410, 186, '10 英寸 = 254 mm', 'sv-nw')],
  ['4S', '4 节电芯串联', '每节标称 3.7 V、充满 4.2 V：4S 标称 14.8 V，充满 16.8 V。',
    [0, 1, 2, 3].map(i => `<g class="pop" style="--d:${0.1 + 0.15 * i}s"><rect x="${230 + i * 92}" y="70" width="80" height="60" rx="8" class="sv-box hl"/>` + S.text(270 + i * 92, 106, '3.7 V', 'sv-n') + '</g>').join('') + S.text(410, 170, '4 × 3.7 = 14.8 V', 'sv-big')],
  ['5000 mAh', '容量：5 A 能放 1 小时', 'mAh = 毫安时，5000 mAh = 5 Ah（安时）。能量 ≈ 5 Ah × 14.8 V = 74 Wh（瓦时）。悬停 25 A 时，用 80% 约 9.6 分钟（后面算）。',
    S.text(410, 100, '5 A × 1 h', 'sv-big') + S.text(410, 150, '= 5000 mAh；× 14.8 V ≈ 74 Wh', 'sv-n')],
  ['25C', '放电倍率（举例）', '电池能持续放出的最大电流 = C 数 × 容量：25 × 5 Ah = 125 A。示例飞机四个电机满油门约 65.5 A，所以电池至少要 13C。',
    S.text(410, 100, '25 × 5 Ah = 125 A', 'sv-big') + S.text(410, 150, '满油门 65.5 A → 至少 13C', 'sv-n')],
  ['20A', '电调持续电流', '每个电调能持续通过 20 A；满油门每个电机约 16.4 A，在范围内。',
    S.text(410, 100, '16.4 A < 20 A ✓', 'sv-big') + S.text(410, 150, '满油门每个电机的电流（数据表）', 'sv-s')],
];
const codeSvg = k => S.svg(820, 230, CODES[k][3], CODES[k][0] + '：' + CODES[k][1]);

/* ---------- walkthrough figures ---------- */
const card = (title, rows, bar) => S.svg(820, 220,
  S.text(30, 34, title, 'sv-t', 'start') + rows.map((r, i) => S.text(30, 68 + i * 26, r[0], r[1] || 'sv-s', 'start')).join('') +
  (bar ? `<rect x="520" y="${bar.y || 90}" width="270" height="26" rx="5" class="sv-box"/><rect x="520" y="${bar.y || 90}" width="${(270 * Math.min(1, bar.f)).toFixed(1)}" height="26" rx="5" class="sv-fill-${bar.c || 'acc'}" opacity=".75"/>` +
    S.text(655, (bar.y || 90) - 8, bar.t, 'sv-s') + S.text(655, (bar.y || 90) + 46, bar.s || '', 'sv-n') : ''), title);
const cells = S.svg(820, 220,
  S.text(30, 34, '电池：4S = 4 节电芯串联', 'sv-t', 'start') +
  [0, 1, 2, 3].map(i => `<rect x="${40 + i * 92}" y="64" width="80" height="44" rx="6" class="sv-box hl"/>` + S.text(80 + i * 92, 91, '3.7 V', 'sv-n')).join('') +
  S.text(204, 136, '标称 4 × 3.7 = 14.8 V；充满 4 × 4.2 = 16.8 V', 'sv-n') +
  S.text(204, 164, '数据表测试用 16 V', 'sv-s') +
  S.text(450, 80, '能量 ≈ 容量 × 电压', 'sv-t', 'start') + S.text(450, 108, '5000 mAh × 14.8 V = 74 Wh', 'sv-n', 'start') +
  S.text(450, 136, 'mAh = 毫安时：5000 mAh 能以 5 A 放 1 小时', 'sv-s', 'start'), '4S 电池');

el.innerHTML = `
<div id="hook"></div>
<div id="parts"></div>
${K.more('展开：这个 3D 模型和真机的差别', '<p>3D 模型是 PX4 官方仿真用的 x500 机身（PX4-gazebo-models x500_base，NXP HoverGames 碳纤维机架、5010 电机），课程把桨缩到 10 英寸以符合 X500 V2；电机位置 ±0.174 m 与 PX4 参数一致。它展示的是布局，不是 X500 V2 每个零件的精确外形；电池和 GPS 是示意的方块和圆盘。</p>')}
<div class="idea"><h3>学完这一章，你能回答</h3><ol>
<li>“2216 KV920”“1045”“4S 5000 mAh”这些型号上的数字分别是什么意思？</li>
<li>知道质量和电机数据表，怎么算推重比和悬停要多少油门？</li>
<li>一块电池大概能悬停多久？为什么多带一点重量，续航就掉很多？</li>
</ol></div>
<p class="assume"><b>先说清几个词：</b><b>轴距</b> = 对角两个电机中心的距离。<b>悬停</b> = 停在空中不动。<b>推重比</b> = 四个桨合起来的最大推力 ÷ 飞机的重量；1.95 就是最多能托起 1.95 倍自重。<b>示例飞机</b> = 本课程统一用的一架 2.74 kg 的飞机（X500 V2 机架装上电池和额外设备后的重量），第 3 章起都用它算。</p>
<p class="try"><b>先修：</b><a href="#c0">第 0 章</a>（“电调 + 电机”和“飞控板”在整张图里的位置）。</p>

<h2>真机长这样</h2>
<p class="lead1">先看实物：一台 X500 V2 开发套件（拿来二次开发的成品机）。下一页再把每个零件摆到图上。</p>
${K.fig(figPhoto, 'PX4 文档里的 X500 V2 开发套件照片（未装桨；这台还加装了别的设备）。图：PX4 User Guide，CC BY 4.0。')}

<h2>零件怎么摆</h2>
<p class="lead1">电机在 X 形机臂末端，飞控在正中，电池挂在下面。</p>
<div id="stTop"></div>
<p><b>桨会不会打到一起？</b><b>轴距</b> 500 mm 是对角两个电机中心的距离。四个电机围成正方形，正方形的边长 = 对角线 ÷ √2，所以相邻两个电机相距 354 mm，比桨的直径 254 mm 大，打不到：</p>
<div class="formula">${K.tex('\\text{相邻电机间距}=\\frac{500}{\\sqrt2}=354\\,\\text{mm}\\;>\\;\\text{桨径 }254\\,\\text{mm}', { display: true })}</div>
${K.more('展开：打个比方——无人机像一个人', '<p>机架是<b>骨架</b>；电池是<b>胃</b>，存着全部能量；电机和桨是<b>肌肉</b>；电调是把“用力”指令变成肌肉电流的<b>神经末梢</b>；飞控板是<b>小脑</b>，负责平衡；它上面的 IMU（测加速度和转动的芯片）是<b>内耳</b>；伴随计算机是<b>大脑</b>，负责看和想；遥控器和数传电台是和外界通话的<b>电话</b>。</p>')}

<h2>型号数字会说话</h2>
<p class="lead1">零件上印的数字不是编号，都有物理意义。点一个型号数字，看它说了什么。</p>
<p class="assume">先知道两件事：这里的电机是<b>无刷电机</b>（没有会磨损的电刷，寿命长），它的三根线要按转到的位置轮流通电，这件事由<b>电调</b>来做。电流单位 A（安培），电压单位 V（伏特）。</p>
<div id="codes"></div>
${K.more('展开：所有型号数字一览；无刷电机和电调', `<div class="tblwrap"><table class="tbl">
<tr><th>写法</th><th>意思</th><th>X500 V2 上的值</th></tr>
<tr><td>电机 2216</td><td>定子（电机里不转的线圈部分）直径 22 mm、高 16 mm，越大一般越有劲</td><td>2216</td></tr>
<tr><td>KV920</td><td>每加 1 V 电压，空载（不装桨）每分钟多转 920 转</td><td>16 V 空载约 14 720 转/分</td></tr>
<tr><td>桨 1045</td><td>直径 10 英寸、螺距 4.5 英寸（转一圈理论上往前“拧”4.5 英寸）</td><td>254 mm 直径，每个 13 g</td></tr>
<tr><td>电调 20 A</td><td>能持续通过的最大电流</td><td>BLHeli S 20A × 4</td></tr>
<tr><td>4S</td><td>4 节锂聚合物（LiPo）电芯串联，每节标称 3.7 V、充满 4.2 V</td><td>14.8 V 标称</td></tr>
<tr><td>5000 mAh</td><td>容量：5 A 能放 1 小时</td><td>推荐 2000–5000 mAh</td></tr>
<tr><td>25C（举例）</td><td>放电倍率：最大持续电流 = C × 容量（Ah），25C × 5 Ah = 125 A</td><td>套件不含电池，按需选</td></tr>
</table></div>
<p><b>无刷电机</b>：外壳上的磁铁跟着线圈里旋转的磁场转，没有会磨损的电刷，寿命长、效率高。线圈的电流要按转子位置不停切换，这件事由<b>电调</b>（ESC，电子调速器）做：它从飞控收到“油门”，自己决定怎么给三根线通电。</p>`)}

<h2>大电流只走一条路</h2>
<p class="lead1">电池 → 电调 → 电机走大电流；飞控板只发“油门”信号。</p>
<div id="stWire"></div>
${K.more('展开：每条线的细节', '<p>电池的大电流只走“电池 → 电源模块 → 电调 → 电机”这条路。飞控板不直接给电机供电，它只发油门信号（PWM 或 DShot，两种告诉电调“出多大力”的信号格式）。电源模块分出 5 V 给飞控板供电，并测电池电压和电流。GPS、遥控接收机、数传电台、伴随计算机都把数据送进飞控板。</p>')}
${K.more('展开：飞控板 Pixhawk 6C 里有什么', `<ul>
<li>处理器：STM32H743，480 MHz（一块单片机，不是电脑，没有操作系统桌面）。</li>
<li>IMU：两颗（ICM-42688-P 和 BMI055），互为备份，测加速度和角速度。</li>
<li>气压计 MS5611（测高度变化）、磁力计 IST8310（测朝向，像指南针）。</li>
<li>重 59.3 g，84.8 × 44 × 12.4 mm；16 路 PWM 输出（来源：PX4 官方文档 Pixhawk 6C 页）。</li>
<li>这些传感器各有什么毛病、怎么融合，在第 5 章讲。</li>
</ul>`)}

<h2>数据表是一切的起点</h2>
<p class="lead1">电机厂家把电机装上桨放在测试台上，从 30% 到 100% 油门一档档测推力、电流、转速，列成一张表，叫<b>数据表</b>。后面的推重比、悬停油门、续航全从它算。</p>
<p class="assume"><b>油门</b> = 飞控让电机出多少力，0–100%。数据表的推力用<b>克力</b>（g）表示：1 克力 = 托起 1 克东西的力 ≈ 0.0098 N（牛顿）。示例飞机 2.74 kg，四个电机分，每个要托 685 g。</p>
<div id="pCurve"></div>
<div id="curve"></div>

<h2>一步一步算到续航</h2>
<div id="walk"></div>

<h2>动手：推重比和续航</h2>
<div id="pDemo"></div>
<div id="demo"></div>

<h2>和前后章的关系</h2>
<p class="lead1">这一章的数，后面每章都要用。</p>
<div id="rel"></div>
${K.more('展开：对照表', `<div class="tblwrap"><table class="tbl">
<tr><th>这一章的东西</th><th>在哪里用到</th></tr>
<tr><td>“电调 + 电机”和“飞控板”</td><td>第 0 章那张图的最底层和中间两层</td></tr>
<tr><td>机架的轴距、电机在哪</td><td>第 2 章用坐标系描述它们的位置和朝向</td></tr>
<tr><td>质量 2.74 kg、最大推力 52.4 N、悬停 51%</td><td>第 3 章：为什么能飞、能歪多少度</td></tr>
<tr><td>推力和转速的关系、电机要时间才能加速</td><td>第 4 章：动力学模型里的推力系数和电机延迟</td></tr>
<tr><td>IMU、GPS、气压计、磁力计</td><td>第 5 章：传感器与状态估计</td></tr>
<tr><td>Pixhawk 6C</td><td>第 6 章：它上面跑的 PX4</td></tr>
</table></div>`)}

<h2>在真实系统里</h2>
<p class="lead1">厂家给了大部分规格；整机重量和电机曲线还要自己核实。✓ = 厂家官方写了；⚠ = 官方没给，或者用的是同级产品的数据。整机重量没给，所以本课程用 2.74 kg 的示例飞机。</p>
<div id="spec"></div>
${K.more('展开：X500 V2 规格表（每一项的来源）', `<div class="tblwrap"><table class="tbl">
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
</table></div>`)}
${K.more('展开：PX4 里和硬件相关的参数', `<p>PX4 里和硬件相关的几个参数（v1.18 出厂值）：<b>BAT1_N_CELLS</b>（电池节数，出厂 0，必须设成 4）、<b>BAT1_V_CHARGED</b> 4.05 V 和 <b>BAT1_V_EMPTY</b> 3.6 V（每节“满”和“空”的电压，用来估算剩余电量）、<b>BAT_LOW_THR</b> 15% / <b>BAT_CRIT_THR</b> 7% / <b>BAT_EMERGEN_THR</b> 5%（低电量报警和保护的门槛）、<b>MPC_THR_HOVER</b> 0.5（悬停推力的初始猜测，飞行中 PX4 会自己估计并修正）。</p>`)}
${K.more(K.ours('', '展开：仿真模型的参数从哪来'), K.ours('', '<p>研究里常见的做法：仿真模型的推力系数用电机数据表拟合（推力 = k × 转速²），质量和转动惯量用称重和 CAD 得到；电机加速的时间常数数据表通常不给，要另外测或沿用仿真器的默认值。</p>'))}

<h2>记住三件事</h2>
<div id="key1"></div>

<h2>小测验</h2><div id="q1"></div>

<h2>延伸阅读</h2>
<ul>
<li>Holybro, X500 V2 PX4 Development Kit 规格页. https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2</li>
<li>PX4 官方文档：Pixhawk 6C. https://docs.px4.io/main/en/flight_controller/pixhawk6c.html</li>
<li>PX4 官方文档：Battery Estimation Tuning（BAT1_* 参数怎么设）. https://docs.px4.io/main/en/config/battery.html</li>
<li>LigPower / T-Motor, AIR Gear 450II 动力套装数据表（AIR2216II KV920 + T1045，“Test Data” 表）. https://cdn.robotshop.com/media/T/Tmo/RB-Tmo-266/pdf/ligpower_airgear_450ii_combo_set_multi_rotor_uav_p_datasheet.pdf</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3).（多旋翼建模、估计、控制的入门综述）</li>
</ul>
${K.more('展开：图片与模型来源', `<ul>
<li>3D 机身：PX4 x500 仿真模型（PX4-gazebo-models x500_base），BSD-3-Clause，Copyright (c) 2022, Rudis Laboratories；课程做了格式转换、简化、桨缩到 10 英寸，见 assets/LICENSES.md。</li>
${K.ours('', '')}
<li>X500 V2 开发套件照片、Pixhawk 6C 照片：PX4 User Guide，CC BY 4.0（课程缩小了尺寸）。</li>
<li>图标：Tabler Icons，MIT。</li>
</ul>`)}`;

/* ---------- hook: the X500 in 3D + a spec card per part (facts: Holybro kit page, datasheet, PX4 docs) ---------- */
const PARTS = [
  ['电机', '2216 KV920 无刷电机 × 4（型号数字后面讲）', '满油门每个能托起约 1332 g（厂家测试表，16 V）', '第 3、4 章'],
  ['桨', '1045 × 4：直径 254 mm', '相邻两个桨反着转：桨转时会把机身往反方向扭，两两反转正好抵消', '第 3 章'],
  ['电调', '电子调速器 × 4（型号 BLHeli S 20A）', '把飞控的油门信号变成电机电流；能持续过 20 A，满油门每个约 16.4 A', '本章'],
  ['飞控板', 'Pixhawk 6C，59.3 g', '一颗小处理器 + 两颗 IMU（测加速度和转动）+ 气压计（测高度）+ 磁力计（测朝向），跑 PX4', '第 5、6 章'],
  ['GPS', 'M8N 模块', '给出位置，室外用', '第 5 章'],
  ['电池', '4S 锂聚合物电池（LiPo），2000–5000 mAh（套件不含）', '标称 14.8 V，充满 16.8 V（型号数字后面讲）', '本章'],
  ['机架', '碳纤维板 + 碳管机臂，轴距 500 mm', '中心板 144 × 144 mm，机架约 610 g', '第 2 章'],
  ['数传', '数传电台 SiK V3，433 / 915 MHz（无线电频段）', '和地面站（地上电脑里的监控软件）无线通话', '第 6 章'],
];
const PART3D = ['motors', 'props', null, 'fc', 'gps', 'battery', 'frame', null];
const hk = K.hook(el.querySelector('#hook'), { lead: '一架 X500 V2：四个桨能托起自己 1.95 倍的重量。',
  stats: [{ v: 500, unit: 'mm', label: '轴距' }, { v: 1.95, dec: 2, label: '推重比（示例飞机）' }, { v: 51, unit: '%', label: '悬停用的推力' }],
  visual: 'x500', model3d: { arrows: false, spin: 6 } });
const v3 = hk.viewer;
const pbox = el.querySelector('#parts'), hctl = K.box(pbox, 'controls'), pcard = K.box(pbox, 'readout');
let exploded = false;
const showPart = (k, hl) => {
  const P = PARTS[+k];
  pcard.innerHTML = `<span>${K.icon(['engine', 'propeller', 'bolt', 'cpu', 'gps', 'battery-4', 'drone', 'antenna-bars-5'][+k], { size: 18 })} <b>${P[0]}</b></span><span>${P[1]}</span><span>${P[2]}</span><span>→ ${P[3]}</span>` +
    (PART3D[+k] ? '' : '<span>（3D 模型里没有单独画出）</span>');
  if (v3 && hl !== false) v3.highlight(PART3D[+k]);
};
K.seg(hctl, { label: '点一个零件：3D 里高亮它，下面显示规格', options: PARTS.map((P, i) => [i, P[0]]), value: 0, on: showPart });
const xb = K.box(hctl, 'btnrow');
K.btn(xb, '拆开 / 合上', () => { exploded = !exploded; if (v3) v3.explode(exploded ? 0.8 : 0); }, 'primary');
K.btn(xb, '全部显示', () => { if (v3) v3.highlight(null); });
showPart(0, false);   /* the whole vehicle at first; a click highlights one part */

/* ---------- top view, part by part ---------- */
K.stage(el.querySelector('#stTop'), { svg: figTop, title: '从机架开始装', steps: [
  { t: '<b>机架</b>：X 形碳管机臂，对角两个电机中心相距 500 mm（这叫<b>轴距</b>）', on: '.fr' },
  { t: '<b>电机</b>：四个，在机臂末端', on: '.mo' },
  { t: '<b>桨</b>：直径 254 mm；相邻两桨中心 354 mm，打不到', on: '.pr' },
  { t: '<b>电调</b>（蓝绿小块，电子调速器）：每个电机一个，在机臂上', on: '.esc' },
  { t: '<b>飞控板</b>（橙）<b>+ GPS</b>（蓝）：在正中', on: ['.fc', '.gps'] },
  { t: '<b>电池</b>（橙色虚线框）：4S 锂聚合物电池（下一页讲“4S”），挂在机身下方', on: '.bat' },
] });

/* ---------- type-code decoder ---------- */
const cdBox = el.querySelector('#codes'), cdFig = K.h('<div></div>'), cdCtl = K.box(cdBox, 'controls');
cdBox.insertBefore(cdFig, cdCtl);
const showCode = k => { cdFig.innerHTML = K.fig(codeSvg(+k), `<b>${CODES[+k][0]}</b>：${CODES[+k][1]}。${CODES[+k][2]}`); };
K.seg(cdCtl, { label: '型号数字', options: CODES.map((c, i) => [i, c[0]]), value: 0, on: showCode });
showCode(0);

/* ---------- wiring, path by path ---------- */
K.stage(el.querySelector('#stWire'), { svg: figWire, title: '四种线', steps: [
  { t: '<b>动力电</b>：电池 → 电源模块 → 电调 → 电机，粗线走大电流。电调到电机是三根线（“三相电”）', on: ['.pw', '.b-bat', '.b-pm', '.b-esc', '.b-mot'], dot: '.pw line' },
  { t: '<b>5 V 和电量读数</b>：电源模块给飞控供电，并报告电压电流', on: ['.v5', '.b-pm', '.b-fc'], dot: '.v5 polyline' },
  { t: '<b>油门信号</b>：飞控只发“出多大力”，不供电。PWM、DShot 是两种信号格式', on: ['.thr', '.b-fc', '.b-esc'], dot: '.thr line' },
  { t: '<b>数据</b>：GPS、遥控接收机（收遥控器的摇杆指令）、数传电台、伴随计算机都把数据送进飞控', on: ['.dat', '.b-in', '.b-fc'], dot: '.dat line' },
] });

/* ---------- datasheet: predict, then a throttle cursor ---------- */
K.predict(el.querySelector('#pCurve'), { q: '示例飞机悬停只要最大推力的 51%。油门要给到大约几成？', options: ['约 51%', '约 63%', '约 90%'], answer: 1,
  hint: '推力不和油门成正比：转得快一点，推力涨得更多。（51% 来自封面：1 ÷ 推重比 1.95）',
  reveal: '<p>约 <b>63%</b>。推力大约跟转速的平方走：转速到满转速的 72% 时，推力是 0.72 × 0.72 ≈ 0.51，也就是 51%（反过来就是 ' + K.tex('\\sqrt{0.51}\\approx 0.72') + '）。所以转速和油门都要给到七成上下。下面拖动油门看看。</p>' });
const cvBox = el.querySelector('#curve'), cvFig = K.h('<div></div>'); cvBox.appendChild(cvFig);
const cvCtl = K.box(cvBox, 'controls');
const cvT = K.telemetry(cvBox, [{ key: 'u', label: '油门', unit: '%' }, { key: 'g', label: '每个推力', unit: 'g' }, { key: 'i', label: '每个电流', unit: 'A' }, { key: 'n', label: '转速', unit: '转/分' }]);
const drawCurve = u => { cvFig.innerHTML = K.fig(curveSvg(u), '橙线：2.74 kg 示例飞机悬停时每个电机要 685 g、6.3 A。电流涨得比推力快。'); const q = atThr(u); cvT.set({ u, g: Math.round(q[1]), i: +q[2].toFixed(2), n: Math.round(q[3]) }); };
K.slider(cvCtl, { id: 'c1-thr', label: '拖动油门', min: 30, max: 100, step: 0.5, value: 62.8, fmt: v => v.toFixed(1) + '%', on: drawCurve });
drawCurve(62.8);
K.box(cvBox, 'try', '<b>试一试</b>油门停在 63%（悬停）时记下推力 685 g、电流 6.3 A；再拖到 100%：推力约变成 2 倍（1332 g），电流却变成约 2.6 倍（16.4 A）。油门越高，同样的推力越费电。');

/* ---------- relations: link tiles ---------- */
K.tiles(el.querySelector('#rel'), [
  { icon: 'weight', title: '2.74 kg · 52.4 N · 51%', text: '第 3 章：为什么能飞、能歪多少度。', href: '#c3', go: '去第 3 章' },
  { icon: 'engine', title: '推力 ∝ 转速²、电机变速要时间', text: '第 4 章：动力学模型（运动方程）。', href: '#c4', go: '去第 4 章' },
  { icon: 'gps', title: 'IMU · GPS · 气压计 · 磁力计', text: '第 5 章：传感器与状态估计。', href: '#c5', go: '去第 5 章' },
  { icon: 'cpu', title: 'Pixhawk 6C', text: '第 6 章：它上面跑的 PX4。', href: '#c6', go: '去第 6 章' },
]);

/* ---------- spec sheet with source badges ---------- */
K.telemetry(el.querySelector('#spec'), [
  { key: 'a', label: '轴距 ✓' }, { key: 'b', label: '电机 / 桨 / 电调 ✓' }, { key: 'c', label: '飞控 / GPS ✓' }, { key: 'd', label: '续航（厂家）✓' },
  { key: 'e', label: '整机重量 ⚠ 未核实', warn: () => 'warn' }, { key: 'f', label: '电机曲线 ⚠ 同级数据表', warn: () => 'warn' },
]).set({ a: '500 mm', b: '2216 KV920 · 1045 · 20A', c: 'Pixhawk 6C · M8N', d: '≈ 18 min', e: '官方未给', f: 'AIR2216II' });

/* ---------- key points ---------- */
K.tiles(el.querySelector('#key1'), [
  { icon: 'bolt', title: '动力链', text: '电池 → 电调 → 无刷电机 → 桨；飞控板只发油门信号。' },
  { icon: 'gauge', stat: { v: 1.95, unit: '' }, title: '推重比', text: '悬停 51% 推力 ≈ 63% 油门（推力约跟转速平方走）。' },
  { icon: 'battery-4', stat: { v: 9.6, unit: 'min' }, title: '续航 ≈ 可用容量 ÷ 悬停电流', text: '4.0 Ah ÷ 25.1 A；越重，电流涨得比重量还快。' },
  { icon: 'list-check', title: '型号数字会说话', text: '2216 · KV920 · 1045 · 4S · mAh · C 都能读出物理意义。' },
  { icon: 'arrow-right', title: '下一章：它在哪、朝哪', text: '坐标系与姿态表示。', href: '#c2', go: '去第 2 章' },
]);

/* ---------- walkthrough ---------- */
const r = H.r;
K.steps(el.querySelector('#walk'), { title: '从电池和电机数据表算到续航（示例飞机 2.74 kg，4S 5000 mAh）', steps: [
  { svg: cells, t: '<b>电池</b>：4S 是 4 节电芯串联，标称 <b>14.8 V</b>，充满 16.8 V。5000 mAh 能以 5 A 放 1 小时，存了约 <b>74 Wh</b> 的能量。' },
  { svg: card('电机：KV920', [['空载：920 转/分/V × 16 V = 14 720 转/分', 'sv-n'], ['装上 1045 桨、满油门：9857 转/分（数据表）', 'sv-n'], ['只有空载的 67%：桨的空气阻力拖住了电机', 'sv-s']], { f: 9857 / 14720, t: '满油门转速 / 空载转速', s: '67%', c: 'b' }),
    t: '<b>KV</b>：每伏多少转。16 V 空载能到 <b>14 720 转/分</b>，装上桨后满油门只有 <b>9857 转/分</b>。所以 KV 只能粗估，真实的数要看带桨的数据表。' },
  { svg: card('重量摊到每个电机', [['重量 = 2.74 kg × 9.81 = 26.9 N', 'sv-n'], ['每个电机 26.9 ÷ 4 = 6.72 N', 'sv-n'], ['1 克力 = 0.0098 N → 6.72 N ≈ 685 g', 'sv-s'], ['数据表用“克”（g，克力）表示推力', 'sv-s']]),
    t: '<b>重量摊到四个电机</b>：悬停时四个电机平分重量，每个 <b>6.72 N</b>，也就是要托起 <b>685 g</b>。' },
  { svg: card('最大推力和推重比', [['满油门：1332 g ≈ 13.1 N / 个', 'sv-n'], ['四个：4 × 13.1 = 52.4 N', 'sv-n'], ['推重比 = 52.4 ÷ 26.9 = 1.95', 'sv-n'], ['经验上 2 左右比较舒服，太小就没余量机动和抗风', 'sv-s']], { f: 1 / 1.95, t: '悬停推力 / 最大推力', s: '51%' }),
    t: '<b>推重比</b> = 最大推力 ÷ 重量（T/W，推力 thrust ÷ 重量 weight）：$\\text{T/W}=\\frac{4\\times 13.1}{26.9}=$ <b>1.95</b>；悬停只用 $1/1.95=$ <b>51%</b> 的最大推力（第 3 章会用到）。' },
  { svg: card('悬停要多少油门', [['表里 60% 油门 628 g，65% 油门 729 g', 'sv-s'], ['685 g 在中间 → 约 ' + f1(r[0]) + '% 油门，' + f0(r[3]) + ' 转/分', 'sv-n'], ['推力 51%，油门却要 63%：推力大约跟转速平方走', 'sv-s'], ['粗算：√0.513 = 0.716，× 9857 ≈ 7060 转/分，和查表差不多 ✓', 'sv-n']], { f: r[0] / 100, t: '悬停油门', s: f1(r[0]) + '%', c: 'warn' }),
    t: '<b>悬停油门</b>：685 g 在表里 60%（628 g）和 65%（729 g）两行之间，按比例取中间的值（这叫<b>插值</b>），得到约 <b>' + f1(r[0]) + '% 油门</b>、约 7070 转/分。推力 51% ≠ 油门 51%：推力大约和转速的平方成正比，所以转速（和油门）要给得更多。' },
  { svg: card('悬停电流和功率', [['表里 60% 油门 5.61 A，65% 油门 6.78 A', 'sv-s'], ['插值：每个电机约 ' + f2(r[2]) + ' A', 'sv-n'], ['四个：' + f1(H.I) + ' A', 'sv-n'], ['功率 ≈ ' + f1(H.I) + ' A × 16 V ≈ ' + f0(H.P) + ' W', 'sv-n']]),
    t: '<b>悬停电流</b>：同样在两行之间插值，每个电机约 <b>' + f2(r[2]) + ' A</b>，四个合计 <b>' + f1(H.I) + ' A</b>，约 ' + f0(H.P) + ' W——相当于一台小电暖器。' },
  { svg: card('能悬停多久', [['不把电池放光：只用 80% → 5 Ah × 0.8 = 4.0 Ah', 'sv-s'], ['4.0 Ah ÷ ' + f1(H.I) + ' A = ' + (4 / H.I).toFixed(3) + ' h', 'sv-n'], ['≈ ' + f1(H.min) + ' 分钟', 'sv-n'], ['厂家说不带载荷约 18 min：机器更轻，电流小很多', 'sv-s']], { f: H.min / 18, t: '续航 / 厂家标的 18 min', s: f1(H.min) + ' min', c: 'b' }),
    t: '<b>续航</b> = 能用的电量 ÷ 每小时用掉的电流。电池一般不放光，只用 80%：$t=\\frac{0.8\\times 5\\,\\text{Ah}}{' + f1(H.I) + '\\,\\text{A}}$ ≈ <b>' + f1(H.min) + ' min</b>。厂家标的约 18 min 是不带额外载荷的；' + K.ours('', '示例飞机比裸机重') + '，而电流涨得比重量还快（油门越高效率越低）。' },
  { svg: card('电池放得出这么大电流吗', [['满油门：4 × 16.37 A = 65.5 A', 'sv-n'], ['C = 电流 ÷ 容量 = 65.5 ÷ 5 = 13.1 C', 'sv-n'], ['所以电池的持续放电倍率要明显高于 13C', 'sv-s'], ['电调每个 16.4 A < 持续 20 A ✓', 'sv-s']]),
    t: '<b>放电倍率</b>：四个电机满油门共 <b>65.5 A</b>，对 5000 mAh 电池是 <b>13C</b>。选电池时标称 C 数要比这大，留出余量；每个电调 16.4 A 也在 20 A 以内。' },
] });

/* ---------- demo: thrust-to-weight / hover throttle / endurance calculator ---------- */
K.predict(el.querySelector('#pDemo'), { q: '把起飞质量从 2.74 kg 减到 2.0 kg（少约四分之一），续航会怎样？', options: ['几乎不变', '多约 1 分钟', '多约 5 分钟'], answer: 2,
  hint: '轻了，每个电机油门更低、效率更高，电流降得比重量还多。',
  reveal: '<p>9.6 → <b>14.4 min</b>（用 80% 电量）：重量少 27%，悬停电流从 25.1 A 降到 16.6 A。下面自己拖。</p>' });
const wk = el.querySelector('#walk .steps');
/* the walkthrough re-renders its text on every step: typeset the $…$ formulas each time it changes */
if (wk && window.MutationObserver) { const stx = wk.querySelector('.steps-text'); new MutationObserver(() => { if (/\$/.test(stx.textContent)) K.texAll(stx); }).observe(stx, { childList: true }); }
const dm = K.demo(el.querySelector('#demo'), '动手', '推重比、悬停油门和续航计算器', '拖动质量和电池容量，看推重比、油门和续航。');
const fig = K.h('<div class="figrow"></div>'); dm.appendChild(fig);
const ctl = K.box(dm, 'controls');
const tl = K.telemetry(dm, [{ key: 'g', label: '每个电机', unit: 'g' }, { key: 'thr', label: '悬停油门', unit: '%' }, { key: 'n', label: '转速', unit: '转/分' },
  { key: 'I', label: '悬停电流', unit: 'A' }, { key: 'P', label: '功率', unit: 'W' }, { key: 'min', label: '续航', unit: 'min', warn: v => typeof v === 'number' && v < 6 ? 'warn' : '' },
  { key: 'C', label: '电池至少要', unit: 'C' }]);
const upd = () => {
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
};
const sM = K.slider(ctl, { id: 'c1-m', label: '起飞总质量（含电池）', min: 1.2, max: 5.6, step: 0.01, value: M0, fmt: v => v.toFixed(2) + ' kg', on: upd });
const sC = K.slider(ctl, { id: 'c1-c', label: '电池容量（4S）', min: 2000, max: 6000, step: 100, value: 5000, fmt: v => v.toFixed(0) + ' mAh', on: upd });
const sU = K.slider(ctl, { id: 'c1-u', label: '电池用到多少就降落', min: 60, max: 95, step: 1, value: 80, fmt: v => v.toFixed(0) + '%', on: upd });
const br = K.box(ctl, 'btnrow');
K.btn(br, '示例飞机 2.74 kg', () => { sM.set(M0); sC.set(5000); sU.set(80); }, 'primary');
K.btn(br, '2.0 kg（PX4 仿真里 X500 的质量）', () => sM.set(2.0));
upd();
K.box(dm, 'try', '<b>试一试</b>① 点“2.0 kg”按钮：续航从 9.6 min 变成约 14 min。② 把质量慢慢拖到 3.6 kg 以上：推重比掉到 1.5 以下，出现红字警示。③ 拖过 5.3 kg：每个电机满油门也托不动，显示“飞不起来”。④ 回到示例飞机，把电池容量拖到 6000 mAh：续航变长，但真实的大电池更重（这里质量不会自动变）。');
K.box(dm, 'assume', '<b>这个计算器做了哪些假设：</b>推力、电流、转速来自 LigPower AIR2216II KV920 + T1045 在恒定 16 V 下的台架数据，在表中两行之间线性插值；套件实际用 Holybro 自家 2216 KV920，曲线未核实是否完全相同。只算悬停（无风、不前飞、四个电机平分重量）。电压下降、温度、飞控和伴随计算机自身的耗电（几瓦到十几瓦）都没算，所以续航偏乐观。“电池用到多少”是假设（常见做法是不把 LiPo 放到底，80% 是经验值）。质量滑块是含电池的总质量，换电池容量时质量不会自动变（真实的大电池更重）。最大推力用每个电机 13.1 N；推重比 1.5 的警示线是经验值，不是标准。');

K.quiz(el.querySelector('#q1'), 'c1', [
  { q: 'KV920 的电机接 16 V，不装桨时大约每分钟转多少圈？', o: ['920', '约 14 700', '约 9 900', '约 1 000'], a: 1,
    e: 'KV 是“每伏每分钟转数”，920 × 16 = 14 720。“约 9 900”是装上桨、满油门时的转速（数据表 9857 转/分），题目问的是不装桨，桨的空气阻力还没拖住电机。' },
  { q: '推重比 1.95 的飞机悬停时，用了最大总推力的大约多少？', o: ['约 25%', '约 51%', '约 95%', '100%'], a: 1,
    e: '悬停推力 = 重量，最大推力 = 1.95 × 重量，所以比例是 1 ÷ 1.95 ≈ 51%。95% 是把推重比的小数部分误当成了比例。' },
  { q: '示例飞机悬停推力只要 51%，数据表上的油门却要约 63%。主要原因是？', o: ['数据表测错了', '推力大约和转速的平方成正比，推力占一半时转速（油门）要给到七成左右', '电池电压太高', '电调效率太低'], a: 1,
    e: '推力大约和转速的平方成正比（∝ 读作“正比于”），√0.51 ≈ 0.72：转速要到满转速的约 72%。数据表里悬停点约 7070 转/分，正好是 9857 的 72%。数据表是台架实测，没有测错；电池电压、电调效率影响的是耗电多少，解释不了“推力一半、转速要七成”这个差别。' },
  { q: '四个电机满油门总电流 65.5 A，电池 5000 mAh。电池的放电倍率至少要多少？', o: ['约 1.3C', '约 13C', '约 65C', '和容量无关'], a: 1,
    e: 'C = 电流 ÷ 容量（Ah）= 65.5 ÷ 5 ≈ 13C。1.3C 是把 5000 mAh 当成 50 Ah 算错了单位；C 数本来就是按容量折算的，所以不会“和容量无关”。实际选的电池标称值要比 13C 更大，留出余量。' },
]);
K.texAll(el);
} });
