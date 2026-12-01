/* Component showcase (hidden lesson, route #ui; only in `build.py --ui` builds and previews). One page per component, with
   realistic X500 numbers, so chapter authors can copy the calls. API: UI_GUIDE.md. The other component files have their own
   showcases: #uitex (ui_demo_tex.js), #uiquiz (ui_demo_quiz.js), #uipanel (ui_demo_panel.js). */
K.add({ id: 'ui', num: '—', title: '组件样板', sub: '给各章作者看的组件展示页', hidden: true, render(el) {
const S = K.S;
/* X500 example numbers (same model as the chapters: m = 2.74 kg, thrust-to-weight 1.95) */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, ROTOR = TMAX / 4;        // 26.88 N, 52.41 N, 13.10 N
const f2 = v => v.toFixed(2), f1 = v => v.toFixed(1);

el.innerHTML = `
<div id="u-hook"></div>
<p class="try"><b>这是什么：</b>组件样板页（不在目录里，地址 <span class="mono">#ui</span>）。每一页演示一个组件，调用方法见 <span class="mono">UI_GUIDE.md</span>。其他组件：<a href="#uitex">公式</a> · <a href="#uiquiz">先猜再看 / 测验 / 要点砖块</a> · <a href="#uipanel">仪表盘</a>。</p>

<h2>封面：K.hook</h2>
<p class="lead1">每章第 0 页：一句话 + 3–4 个会跳动的数字 + 一个模型。</p>
<div id="u-hook2"></div>

<h2>机制图：K.stage</h2>
<p class="lead1">一张图，分几步点亮：信号沿着回路走一圈。</p>
<div id="u-stage"></div>

<h2>一步一步看：数字会滚动</h2>
<p class="lead1">倾斜越多，要托住同样的重量，推力就得越大。</p>
<div id="u-steps"></div>

<h2>大数字：K.count</h2>
<div id="u-count"></div>

<h2>图标：K.icon</h2>
<p class="lead1">Tabler 线性图标（MIT），颜色跟随文字。</p>
<div class="icgrid" id="u-icons"></div>
`;

/* ---------- page 0 + page 1: chapter covers ---------- */
K.hook(el.querySelector('#u-hook'), {
  title: '第 3 章 · 四旋翼为什么能飞',
  lead: '四个桨只能改转速，却能悬停、倾斜、转头。',
  stats: [{ v: 2.74, unit: 'kg', label: '起飞质量（示例）' }, { v: 1.95, unit: '×', label: '推重比' },
    { v: 51, unit: '%', label: '悬停用掉的推力' }, { v: 500, unit: 'mm', label: '轴距' }],
  visual: 'x500' });
/* custom-visual variant: an inline SVG instead of the 3D model */
const bars = S.svg(420, 260,
  S.text(20, 30, '每个桨的推力', 'sv-t', 'start') +
  [['悬停', W / 4, 'acc'], ['最大', ROTOR, 'warn']].map(([lab, f, c], i) => {
    const y = 70 + i * 80, w = f / ROTOR * 300;
    return `<rect x="90" y="${y}" width="300" height="34" rx="6" class="sv-box"/><rect x="90" y="${y}" width="${w.toFixed(1)}" height="34" rx="6" class="sv-fill-${c}" opacity=".85"/>` +
      S.text(80, y + 23, lab, 'sv-t', 'end') + S.text(90 + w - 8, y + 23, f2(f) + ' N', 'sv-big', 'end');
  }).join('') + S.text(90, 240, '悬停只用了一半左右：剩下的余量用来加速和转身', 'sv-s', 'start'),
  '每个桨悬停 6.72 N，最大 13.1 N');
K.hook(el.querySelector('#u-hook2'), {
  lead: '悬停时，每个桨只用了一半力气。',
  stats: [{ v: 6.72, unit: 'N', label: '悬停时每个桨' }, { v: 13.1, unit: 'N', label: '每个桨最大' }],
  visual: bars });

/* ---------- page 2: staged mechanism figure ---------- */
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const loop = S.svg(460, 240,
  g('n-sp', S.box(10, 40, 100, 56, '目标姿态', '横滚 10°', 'px')) +
  g('a-sp', S.arrow(110, 68, 130, 68, { c: 'warn' })) +
  g('n-sum', `<circle cx="148" cy="68" r="17" class="sv-box"/>` + S.text(148, 73, '−', 'sv-t')) +
  g('a-e', S.arrow(165, 68, 184, 68, { c: 'acc' })) +
  g('n-ctl', S.box(185, 40, 120, 56, '姿态控制器', '误差 → 力矩')) +
  g('a-u', S.arrow(305, 68, 344, 68, { c: 'acc' })) +
  g('n-mix', S.box(345, 40, 105, 56, '混控', '分给 4 个电机')) +
  g('a-m', S.arrow(397, 96, 397, 168, { c: 'acc' })) +
  g('n-mot', S.box(345, 170, 105, 56, '4 个电机', '每个 ≤ 13.1 N')) +
  g('a-f', S.arrow(345, 198, 306, 198, { c: 'acc' })) +
  g('n-body', S.box(185, 170, 120, 56, '机身', '转起来')) +
  g('a-fb', S.arrow(185, 198, 131, 198, { c: 'b' }) + S.path([[70, 170], [70, 130], [148, 130], [148, 87]], { c: 'b', label: '测量值', lx: 109, ly: 123 })) +
  g('n-imu', S.box(10, 170, 120, 56, 'IMU', '测角度')),
  '姿态回路：目标 → 误差 → 控制器 → 混控 → 电机 → 机身 → IMU → 回到比较点');
K.stage(el.querySelector('#u-stage'), {
  title: '姿态回路走一圈',
  svg: loop,
  steps: [
    { t: '<b>目标</b>：想让机身向右横滚 10°。', on: ['.n-sp', '.a-sp'] },
    { t: '<b>比较</b>：目标减去测量值得到误差，控制器把误差变成一个“拧”的力矩。', on: ['.n-sum', '.a-e', '.n-ctl'], dot: ['.a-sp line', '.a-e line'] },
    { t: '<b>分配</b>：混控把力矩分给 4 个电机。悬停时每个 6.72 N，最多 13.1 N。', on: ['.n-mix', '.a-u', '.a-m', '.n-mot'], dot: ['.a-u line', '.a-m line'] },
    { t: '<b>反馈</b>：机身转动，IMU 测出新角度，送回比较点。回路一直这样转下去。', on: ['.n-body', '.a-f', '.a-fb', '.n-imu'], draw: '.a-fb polyline', dot: ['.a-f line', '.a-fb line', '.a-fb polyline'] },
  ] });

/* ---------- page 3: walkthrough with counting numbers ---------- */
const tiltFig = th => {
  const T = W / Math.cos(K.rad(th)), L = T / TMAX * 150, pct = T / TMAX;
  const r = K.rad(th), cx = 200, cy = 170, ex = cx + Math.sin(r) * (L + 30), ey = cy - Math.cos(r) * (L + 30);
  return S.svg(720, 280,
    `<line x1="40" y1="250" x2="380" y2="250" class="sv-l-soft"/>` +
    S.quad(cx, cy, th, 70) +
    `<line x1="${cx + Math.sin(r) * 30}" y1="${cy - Math.cos(r) * 30}" x2="${ex.toFixed(1)}" y2="${ey.toFixed(1)}" class="sv-l-acc" style="stroke-width:3.5" marker-end="url(#AH-acc)"/>` +
    S.text(ex + 10, ey, '推力 ' + f2(T) + ' N', 'sv-n', 'start') +
    `<line x1="${cx}" y1="${cy + 14}" x2="${cx}" y2="${cy + 74}" class="sv-l-bad" marker-end="url(#AH-bad)"/>` + S.text(cx + 8, cy + 66, '重力 26.88 N', 'sv-s bad', 'start') +
    S.text(470, 40, '油门（占最大推力）', 'sv-s', 'start') +
    `<rect x="470" y="56" width="220" height="26" rx="5" class="sv-box"/><rect x="470" y="56" width="${(220 * pct).toFixed(1)}" height="26" rx="5" class="sv-fill-${pct > 0.95 ? 'bad' : 'acc'}" opacity=".85"/>` +
    S.text(690, 104, f1(pct * 100) + ' %', 'sv-big', 'end') +
    S.text(470, 150, '倾角', 'sv-s', 'start') + S.text(690, 150, th + '°', 'sv-big', 'end'),
    `倾斜 ${th}° 时保持高度需要的推力`);
};
const walk = [0, 20, 30, 59].map((th, k) => {
  const T = W / Math.cos(K.rad(th));
  const lead = ['<b class="x">悬停</b>（不倾斜）', '倾斜 20° 并保持高度', '倾斜 30° 并保持高度', '倾斜 59°：几乎满油门'][k];
  return { svg: tiltFig(th), t: `${lead}：总推力 <b>${f2(T)} N</b>，每个桨 <b>${f2(T / 4)} N</b>，油门 <b>${f1(T / TMAX * 100)} %</b>。` +
    (k === 3 ? '再多倾一点就托不住了（推重比 1.95 → 最大约 59°）。' : '') };
});
K.steps(el.querySelector('#u-steps'), { title: '倾斜时推力要加多少（X500，2.74 kg）', steps: walk });

/* ---------- page 4: big animated number ---------- */
const cb = el.querySelector('#u-count');
cb.innerHTML = `<p class="lead1">每个桨最多能推 <span class="bignum" id="u-big">13.1</span> <span class="mono">N</span>，四个加起来 <span class="bignum" id="u-big2">52.4</span> <span class="mono">N</span>。</p>`;
const run = () => { K.count(cb.querySelector('#u-big'), 13.1, { dur: 1200 }); K.count(cb.querySelector('#u-big2'), 52.4, { dur: 1400, delay: 200 }); };
K.onVisible(cb, run);
K.btn(K.box(cb, 'btnrow'), '重播', run);

/* ---------- page 5: icon gallery ---------- */
el.querySelector('#u-icons').innerHTML = K.icons.map(n => `<span>${K.icon(n, { size: 26 })}${n}</span>`).join('');

} });
