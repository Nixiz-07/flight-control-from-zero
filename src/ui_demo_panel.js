'use strict';
/* Showcase for src/ui_panel.js (hidden lesson #uipanel; only in `build.py --ui` / tools/preview.py builds). */
K.add({ id: 'uipanel', num: '—', title: '组件：仪表', render(el) {
el.innerHTML = `
<p class="lede">仪表盘组件：姿态仪 K.horizon、遥测条 K.telemetry、示波器式曲线 K.glow，以及所有“动手”卡片的仪表外观。</p>
<p class="try"><b>先修：</b>无。这一行是现有的 .try 写法，开头的粗体变成标签。</p>
<p class="try" data-chip="试一试">把横滚拉到 60°，看保持高度要的推力超过最大推力的一半以上；再加上俯仰。</p>
<h3>姿态仪 + 遥测</h3>
<div id="pn-d"></div>
<h3>示波器曲线（SVG）</h3>
<div id="pn-svg"></div>`;

const M = 2.74, HOLD = 26.9, TMAX = 52.4;   // N: weight-supporting thrust at level hover, maximum total thrust
const d = K.demo(el.querySelector('#pn-d'), '动手', '倾斜之后，要多少推力才能不掉高度',
  '拖动横滚和俯仰。姿态仪里的地平线朝反方向转；遥测条里的“保持高度要的推力” = 26.9 N ÷ (cos 横滚 · cos 俯仰)。');
const row = K.box(d, 'pn-row');
row.style.cssText = 'display:flex;flex-wrap:wrap;gap:16px;align-items:center';
const hz = K.horizon(row, { size: 250, heading: true });
const side = K.box(row, 'pn-side'); side.style.cssText = 'flex:1 1 260px;min-width:0;display:flex;flex-direction:column;gap:10px';
const tl = K.telemetry(side, [
  { key: 'roll', label: '横滚 roll', unit: '°', fmt: v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1), warn: v => Math.abs(v) > 45 ? 'warn' : '' },
  { key: 'pitch', label: '俯仰 pitch', unit: '°', fmt: v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1), warn: v => Math.abs(v) > 35 ? 'warn' : '' },
  { key: 'T', label: '保持高度要的推力', unit: 'N', fmt: v => v.toFixed(1), warn: v => v > TMAX ? 'bad' : v > 0.8 * TMAX ? 'warn' : 'ok' },
  { key: 'pct', label: '占最大推力 52.4 N', unit: '%', fmt: v => v.toFixed(0), bar: [0, 100], warn: v => v > 100 ? 'bad' : v > 80 ? 'warn' : 'ok' },
]);
const cv = K.canvas(side, 0.42, 150);
K.glow(cv);
const ctl = K.box(d, 'controls'), ro = K.box(d, 'readout');
const sR = K.slider(ctl, { id: 'pn-r', label: '横滚（右侧向下为正）', min: -60, max: 60, step: 1, value: 20, fmt: v => v + '°' });
const sP = K.slider(ctl, { id: 'pn-p', label: '俯仰（抬头为正）', min: -45, max: 45, step: 1, value: 10, fmt: v => v + '°' });
const sY = K.slider(ctl, { id: 'pn-y', label: '航向（机头向右为正）', min: 0, max: 359, step: 1, value: 30, fmt: v => v + '°' });
const br = K.box(ctl, 'btnrow'); K.btn(br, '回到水平', () => { sR.set(0); sP.set(0); }, 'primary');
const a = { r: sR.v, p: sP.v, y: sY.v }, buf = K.buf(8); let t = 0;
const frame = dt => {
  const k = 1 - Math.exp(-dt / 0.25);
  a.r += (sR.v - a.r) * k; a.p += (sP.v - a.p) * k;
  let dy = ((sY.v - a.y + 540) % 360) - 180; a.y = (a.y + dy * k + 360) % 360;
  t += dt;
  const cc = Math.cos(K.rad(a.r)) * Math.cos(K.rad(a.p)), T = HOLD / Math.max(cc, 1e-3), pct = T / TMAX * 100;
  buf.push(t, a.r, a.p, T);
  hz.set(a.r, a.p, a.y);
  tl.set({ roll: a.r, pitch: a.p, T, pct });
  const o = cv.fit(), c = K.col();
  K.plot(o.ctx, 0, 0, o.w, o.h, { title: '姿态', unit: '°', x: K.win(t, 8), y: [-60, 60], xfmt: x => x.toFixed(0) + 's',
    series: [{ buf, i: 1, color: c.acc, label: '横滚' }, { buf, i: 2, color: c.b, label: '俯仰' }] });
  ro.innerHTML = `<span>竖直分量 / 重量 <b class="${pct > 100 ? 'hot' : 'good'}">${pct > 100 ? '掉高度' : '100%'}</b></span><span>cos 横滚 · cos 俯仰 <b>${cc.toFixed(3)}</b></span><span>质量 <b>${M} kg</b></span>`;
};
frame(1); K.loop(frame);
K.box(d, 'assume', '<b>这个演示做了哪些简化：</b>姿态用一阶延迟（0.25 s）去追滑条；推力只算“竖直分量托住重量”所需的总推力，不计阻力和机械臂。');

/* SVG plot, glowing */
const box = el.querySelector('#pn-svg');
const curve = (p) => { const pts = []; for (let r = 0; r <= 70; r += 1) pts.push([r, HOLD / (Math.cos(K.rad(r)) * Math.cos(K.rad(p)))]); return pts; };
box.innerHTML = K.fig(K.S.svg(560, 250, K.S.plot(0, 0, 560, 250, { x: [0, 70], y: [20, 70], xu: '°', title: '保持高度要的推力（N）',
  series: [{ pts: curve(0), c: 'acc', label: '俯仰 0°' }, { pts: curve(30), c: 'b', label: '俯仰 30°' }, { pts: curve(45), c: 'bad', label: '俯仰 45°' }],
  hl: [{ v: TMAX, c: 'warn', label: '最大推力 52.4 N' }] }), '推力需求曲线'), '横轴：横滚角。曲线越过虚线就托不住了。K.glow(figure) 给曲线加辉光和示波器网格。');
K.glow(box);
} });
