'use strict';
/* Hidden showcase of src/ui_tex.js (route #uitex). Included only by `build.py --ui` / tools/preview.py, never published. */
K.add({ id: 'uitex', num: '—', title: '组件：公式', sub: 'K.tex · K.texAll · K.link', render(el) {
const S = K.S;
/* side view: body tilted 20°, thrust along the body axis (acc), weight straight down (warn), the sum (b) */
const th = K.rad(20), cx = 170, cy = 120, L = 70;
const tx = cx + Math.sin(th) * L, ty = cy - Math.cos(th) * L;
const fig = S.svg(340, 240,
  `<g transform="rotate(20 ${cx} ${cy})"><rect x="${cx - 60}" y="${cy - 5}" width="120" height="10" rx="5" class="sv-box"/>
     <rect x="${cx - 70}" y="${cy - 12}" width="30" height="5" rx="2" class="sv-fill-soft"/><rect x="${cx + 40}" y="${cy - 12}" width="30" height="5" rx="2" class="sv-fill-soft"/></g>
   <g class="fig-T">${S.arrow(cx, cy, tx, ty, { c: 'acc' })}${S.text(tx + 8, ty, 'T', 'sv-n', 'start')}</g>
   <g class="fig-W">${S.arrow(cx, cy, cx, cy + 62, { c: 'warn' })}${S.text(cx + 8, cy + 60, 'mg', 'sv-nw', 'start')}</g>
   <g class="fig-A">${S.arrow(cx, cy, tx, cy + 0.5, { c: 'b', dash: true })}${S.text(tx + 6, cy + 16, 'ma', 'sv-nb', 'start')}</g>`,
  '侧视图：推力、重力和它们的合力');

el.innerHTML = `
<p class="eyebrow">组件展示 · 不发布</p>
<h1>公式组件 K.tex</h1>
<p class="lede">KaTeX 排版；量的颜色和图里箭头一致；把鼠标放在公式里的 <b>T</b> 或图里的青色箭头上，两边一起亮。</p>
<div class="figrow" id="tx-link">
  <div class="formula" id="tx-f1">${K.tex('\\qc{acc}{b}{m\\,\\mathbf a} = \\qc{weight}{warn}{m\\,\\mathbf g} + \\mathbf R\\,\\qc{thrust}{acc}{T}\\,\\mathbf e_z', { display: true })}
    <div class="where">悬停 / 轻触任一项：$\\cacc{T}$ 总推力，$\\cwarn{m\\mathbf g}$ 重力，$\\cb{m\\mathbf a}$ 合力（质量 × 加速度）。$\\mathbf R$ 把机体系的 $\\mathbf e_z$ 转到世界系。</div></div>
  ${K.fig(fig, '图和公式用同一套颜色 token，深浅主题自动跟随。')}
</div>
<h3>转动方程</h3>
<div class="formula">${K.tex('J\\,\\dot{\\boldsymbol\\omega} + \\boldsymbol\\omega \\times (J\\,\\boldsymbol\\omega) = \\cacc{\\boldsymbol\\tau}', { display: true })}
  <div class="where">$J$ 转动惯量；$\\boldsymbol\\omega$ 角速度；$\\cacc{\\boldsymbol\\tau}$ 四个桨产生的力矩。</div></div>
<h3>电机一阶滞后</h3>
<div class="formula">${K.tex('\\tau_m\\,\\dot T = \\cwarn{T_{\\text{指令}}} - T \\quad\\Rightarrow\\quad T(t) = \\cwarn{T_{\\text{指令}}}\\left(1 - e^{-t/\\tau_m}\\right)', { display: true })}</div>
<h3>行内公式（K.texAll）</h3>
<p id="tx-inline">悬停时 $\\cacc{T} = m g$，倾斜 $\\theta$ 后竖直分量只剩 $\\cacc{T}\\cos\\theta$，所以要多给 $1/\\cos\\theta$ 倍推力；美元符号写成 \\$5 不会被当成公式。</p>
<h3>很长的公式：手机上在自己的框里横向滚动</h3>
<div class="formula">${K.tex('\\mathbf F = \\mathbf R\\begin{bmatrix}0\\\\0\\\\-\\cacc{T}\\end{bmatrix} + m\\begin{bmatrix}0\\\\0\\\\g\\end{bmatrix} - \\begin{bmatrix}c_x & 0 & 0\\\\0 & c_y & 0\\\\0 & 0 & c_z\\end{bmatrix}\\mathbf R^{\\top}\\mathbf v + \\cbad{\\mathbf F_{\\text{扰动}}} + \\cb{\\mathbf F_{\\text{机械臂}}}', { display: true })}</div>
<h3>两种主题并排（局部覆盖 token）</h3>
<div class="figrow">
  <div class="formula" style="--bg:#EEF2F5;--panel:#FFFFFF;--ink:#121C27;--soft:#566375;--line:#D3DAE2;--accent:#0B7880;--b:#3157C9;--warn:#C46E16;--bad:#C2433A;--ok:#2E8452;background:var(--panel);color:var(--ink)">
    ${K.tex('\\cb{m\\mathbf a} = \\cwarn{m\\mathbf g} + \\mathbf R\\,\\cacc{T}\\,\\mathbf e_z + \\cbad{\\mathbf D}', { display: true })}<div class="where">浅色</div></div>
  <div class="formula" style="--bg:#0A1016;--panel:#101921;--ink:#E2E9F0;--soft:#8D9DAE;--line:#223140;--accent:#39C3C6;--b:#86A6FF;--warn:#F1A54B;--bad:#FF7B6C;--ok:#5ACF8E;background:var(--panel);color:var(--ink)">
    ${K.tex('\\cb{m\\mathbf a} = \\cwarn{m\\mathbf g} + \\mathbf R\\,\\cacc{T}\\,\\mathbf e_z + \\cbad{\\mathbf D}', { display: true })}<div class="where">深色</div></div>
</div>
<h3>KaTeX 到达之前的纯文本版本</h3>
<div class="formula" style="font-family:var(--f-mono)">${K.texPlain('\\qc{weight}{warn}{m\\,\\mathbf g} + \\mathbf R\\,\\cacc{T}\\,\\mathbf e_z')}<br>${K.texPlain('J\\,\\dot{\\boldsymbol\\omega} + \\boldsymbol\\omega \\times (J\\,\\boldsymbol\\omega) = \\boldsymbol\\tau')}<br>${K.texPlain('\\tau_m\\,\\dot T = T_{\\text{指令}} - T')}</div>
<p class="assume" id="tx-mode">渲染方式：加载中…</p>`;
K.texAll(el);
K.link(el.querySelector('#tx-link'), { thrust: '.fig-T', weight: '.fig-W', acc: '.fig-A' });
K.texReady.then(m => { const p = el.querySelector('#tx-mode'); if (p) p.textContent = '渲染方式：' + ({ html: 'KaTeX HTML + 内嵌字体', mathml: '浏览器 MathML', none: '纯文本（KaTeX 没加载到）' }[m] || m); });
} });
