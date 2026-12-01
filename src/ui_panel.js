'use strict';
/* Instrument panel (loaded after kit.js). API doc: UI_GUIDE.md "Instrument panel (ui_panel.js)"; showcase: #uipanel (--ui build).

   restyle   every K.demo card (.demo) as a cockpit panel: header strip like an instrument label plate, LED on the tag,
             sliders (.ctl input[type=range]) as instrument controls with tick marks and a mono value window,
             .readout as a telemetry strip, .try as a task card whose leading <b> is a chip (data-chip="试一试" adds one).
             Same DOM as before; CSS only, plus a K.slider wrapper that keeps the filled part of the track in sync.
   K.telemetry(el, fields) -> {el, set(values)}       live mono readouts; flash on big jumps; warn / bad colours
   K.horizon(el, o)        -> {el, set(roll, pitch, yaw?)}  artificial horizon (roll + = right wing down, pitch + = nose up)
   K.glow(target, o)       -> target   oscilloscope look for K.S.plot SVGs and canvas plots (soft glow + faint graticule)
   Colours come only from the shell tokens; dark-first, light kept; under reduced motion nothing animates (the shell's
   global rule) and every element is fully visible at rest. */
(function () {
  const esc = s => String(s == null ? '' : s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const dark = () => {
    if (K.isDark) return K.isDark();
    const m = /#?([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})/i.exec(K.col().bg || '');
    return !m || (parseInt(m[1], 16) * 0.3 + parseInt(m[2], 16) * 0.59 + parseInt(m[3], 16) * 0.11) < 110;
  };
  const mix = (v, p, w) => `color-mix(in srgb, var(${v}) ${p}%, ${w || 'transparent'})`;
  const LIGHT = (rules) => `@media (prefers-color-scheme: light) { :root:not([data-theme="dark"]) ${rules.split('\n').filter(Boolean).join('\n:root:not([data-theme="dark"]) ')} }\n` +
    `:root[data-theme="light"] ${rules.split('\n').filter(Boolean).join('\n:root[data-theme="light"] ')}`;

  /* ---------------- CSS ---------------- */
  const css = `
/* demo card = instrument panel */
.demo { position: relative; background: linear-gradient(180deg, ${mix('--accent', 5, 'var(--panel)')}, var(--panel) 140px);
  border-color: ${mix('--accent', 24, 'var(--line)')};
  box-shadow: 0 0 0 1px var(--glow), 0 0 28px -8px var(--glow), inset 0 1px 0 ${mix('--ink', 7)} }
.demo > .demo-head { margin: -18px -18px 0; padding: 12px 18px 14px; border-radius: 12px 12px 0 0;
  background: linear-gradient(180deg, ${mix('--accent', 9, 'var(--panel)')}, ${mix('--accent', 4, 'var(--panel)')});
  border-bottom: 1px solid ${mix('--accent', 22, 'var(--line)')}; position: relative }
/* tick ruler along the bottom edge of the header strip */
.demo > .demo-head::after { content: ""; position: absolute; left: 18px; right: 18px; bottom: 0; height: 5px; pointer-events: none;
  background: repeating-linear-gradient(90deg, ${mix('--accent', 45)} 0 1px, transparent 1px 12px) bottom / 100% 5px no-repeat,
              repeating-linear-gradient(90deg, ${mix('--accent', 22)} 0 1px, transparent 1px 4px) bottom / 100% 2px no-repeat; opacity: .8 }
.demo > .demo-head .tag { display: inline-flex; align-items: center; gap: 7px; align-self: flex-start; padding: 1px 9px 1px 7px;
  border: 1px solid ${mix('--warn', 45, 'var(--line)')}; border-radius: 4px; background: ${mix('--warn', 10, 'var(--panel)')}; line-height: 1.6 }
.demo > .demo-head .tag::before { content: ""; display: inline-block; width: 7px; height: 7px; border-radius: 50%; flex: none;
  background: var(--ok); box-shadow: 0 0 0 2px ${mix('--ok', 22)}, 0 0 8px var(--ok); animation: pn-led 2.6s ease-in-out infinite }
@keyframes pn-led { 0%, 100% { opacity: 1 } 50% { opacity: .45 } }
.demo > .demo-head h3 { letter-spacing: .01em }

/* slider = instrument control: tick-marked track, filled to the value, knob with a centre line, value in a mono window */
.ctl input[type=range] { -webkit-appearance: none; appearance: none; height: 26px; margin: 2px 0 0; background: transparent; cursor: pointer;
  --f: .5; --z: -1; --pn-x: calc(7px + var(--f) * (100% - 14px)); --pn-zx: calc(7px + var(--z) * (100% - 14px)) }
.ctl input[type=range]::-webkit-slider-runnable-track { height: 14px; border-radius: 3px; border: 1px solid var(--line);
  background:
    linear-gradient(90deg, transparent calc(var(--pn-zx) - 1px), var(--soft) calc(var(--pn-zx) - 1px) calc(var(--pn-zx) + 1px), transparent calc(var(--pn-zx) + 1px)),
    repeating-linear-gradient(90deg, ${mix('--soft', 75)} 0 1px, transparent 1px calc((100% - 1px) / 10)) 7px 100% / calc(100% - 13px) 6px no-repeat,
    repeating-linear-gradient(90deg, ${mix('--soft', 40)} 0 1px, transparent 1px calc((100% - 1px) / 20)) 7px 100% / calc(100% - 13px) 3px no-repeat,
    linear-gradient(90deg, ${mix('--accent', 30)} var(--pn-x), transparent var(--pn-x)),
    var(--bg) }
.ctl input[type=range]::-webkit-slider-thumb { -webkit-appearance: none; appearance: none; width: 14px; height: 24px; margin-top: -6px; border-radius: 3px;
  background: linear-gradient(90deg, transparent 6px, var(--accent) 6px 8px, transparent 8px), linear-gradient(180deg, ${mix('--ink', 10, 'var(--panel)')}, var(--panel));
  border: 1.5px solid var(--accent); box-shadow: 0 0 0 3px var(--glow), 0 0 10px var(--glow), 0 2px 4px rgba(0, 0, 0, .25) }
.ctl input[type=range]::-moz-range-track { height: 12px; border-radius: 3px; border: 1px solid var(--line);
  background: repeating-linear-gradient(90deg, ${mix('--soft', 75)} 0 1px, transparent 1px 10%) 0 100% / 100% 6px no-repeat, var(--bg) }
.ctl input[type=range]::-moz-range-progress { height: 12px; border-radius: 3px 0 0 3px; background: ${mix('--accent', 30)} }
.ctl input[type=range]::-moz-range-thumb { width: 12px; height: 22px; border-radius: 3px; background: var(--panel); border: 1.5px solid var(--accent); box-shadow: 0 0 0 3px var(--glow) }
.ctl input[type=range]:hover::-webkit-slider-thumb { box-shadow: 0 0 0 4px var(--glow), 0 0 14px ${mix('--accent', 45)} }
.ctl input[type=range]:focus-visible { outline-offset: 3px }
.ctl output { background: var(--bg); border: 1px solid var(--line); border-radius: 4px; padding: 0 7px; min-width: 4.6em; text-align: right;
  color: var(--accent); line-height: 1.6; box-shadow: inset 0 1px 3px rgba(0, 0, 0, .18); white-space: nowrap; align-self: flex-end }
.ctl label, .ctl .lab { align-items: flex-end }

/* readout = telemetry strip (cells separated by 1-px rules; each cell is one existing <span>) */
.readout { background: var(--line); border: 1px solid var(--line); border-radius: 8px; gap: 1px; overflow: hidden; font-size: 13px; line-height: 1.5 }
.readout > * { background: var(--bg); padding: 7px 12px; flex: 1 1 auto; min-width: 0 }
.readout:not(:has(> *)) { background: var(--bg); padding: 7px 12px }
.readout:empty { display: none }
.readout b { font: 600 14.5px var(--f-mono); color: var(--ink); font-variant-numeric: tabular-nums; letter-spacing: -.01em }
.readout .hot { color: var(--bad); text-shadow: 0 0 8px ${mix('--bad', 45)} }
.readout .good { color: var(--ok); text-shadow: 0 0 8px ${mix('--ok', 35)} }

/* .try = task card; its leading <b> (e.g. 先修：) becomes a chip; data-chip="试一试" prepends one */
.try { background: ${mix('--warn', 7, 'var(--panel)')}; border: 1px solid ${mix('--warn', 30, 'var(--line)')}; border-left: 3px solid var(--warn);
  border-radius: 8px; padding: 9px 14px }
.try > b:first-child, .try[data-chip]::before { display: inline-block; font: 600 12px/1.7 var(--f-mono); letter-spacing: .04em; color: var(--warn);
  background: var(--warnbg); border: 1px solid ${mix('--warn', 45, 'var(--line)')}; border-radius: 999px; padding: 0 10px; margin-right: 8px; vertical-align: 1px }
.try[data-chip]::before { content: "▸ " attr(data-chip) }
.demo .try { max-width: none }

/* K.telemetry */
.tlm { display: grid; grid-template-columns: repeat(auto-fit, minmax(128px, 1fr)); gap: 1px; background: var(--line); border: 1px solid var(--line);
  border-radius: 8px; overflow: hidden; font-variant-numeric: tabular-nums }
.tlm-f { background: var(--bg); padding: 7px 12px 8px; display: flex; flex-direction: column; gap: 1px; min-width: 0; position: relative }
.tlm-l { font: 600 11px/1.4 var(--f-mono); letter-spacing: .07em; color: var(--soft); text-transform: uppercase; white-space: nowrap; overflow: hidden; text-overflow: ellipsis }
.tlm-v { display: flex; align-items: baseline; gap: 5px; white-space: nowrap }
.tlm-v b { font: 600 20px/1.25 var(--f-mono); color: var(--accent); letter-spacing: -.02em; text-shadow: 0 0 10px var(--glow) }
.tlm-v i { font: 500 12px var(--f-mono); color: var(--soft); font-style: normal }
.tlm-bar { height: 3px; border-radius: 2px; background: var(--grid); margin-top: 4px; overflow: hidden }
.tlm-bar span { display: block; height: 100%; width: 0; background: var(--accent); box-shadow: 0 0 6px var(--accent) }
.tlm-f[data-s="ok"] b { color: var(--ok) } .tlm-f[data-s="ok"] .tlm-bar span { background: var(--ok); box-shadow: 0 0 6px var(--ok) }
.tlm-f[data-s="warn"] { background: ${mix('--warn', 9, 'var(--bg)')} } .tlm-f[data-s="warn"] b { color: var(--warn) }
.tlm-f[data-s="warn"] .tlm-bar span { background: var(--warn); box-shadow: 0 0 6px var(--warn) }
.tlm-f[data-s="bad"] { background: ${mix('--bad', 12, 'var(--bg)')} } .tlm-f[data-s="bad"] b { color: var(--bad) }
.tlm-f[data-s="bad"] .tlm-bar span { background: var(--bad); box-shadow: 0 0 6px var(--bad) }
.tlm-f[data-s="warn"]::before, .tlm-f[data-s="bad"]::before { content: ""; position: absolute; left: 0; top: 0; bottom: 0; width: 2px; background: var(--warn) }
.tlm-f[data-s="bad"]::before { background: var(--bad) }
.tlm-f.flash b { animation: pn-flash .6s ease-out }
@keyframes pn-flash { 0% { color: var(--ink); text-shadow: 0 0 14px var(--accent), 0 0 4px var(--accent) } 100% { } }

/* K.horizon */
.hz { width: min(100%, var(--hz-size, 240px)); flex: none; display: flex; flex-direction: column; gap: 6px }
.hz svg { width: 100%; height: auto; display: block; overflow: visible }
.hz-sky { fill: ${mix('--b', 42, 'var(--panel)')} }
.hz-gnd { fill: ${mix('--warn', 36, 'var(--panel)')} }
.hz-hl { stroke: var(--ink); stroke-width: 1.6 }
.hz-lad { stroke: var(--ink); stroke-width: 1.3; opacity: .9 }
.hz-lad.minor { opacity: .6 }
.hz-num { fill: var(--ink); font: 600 8.5px var(--f-mono); opacity: .9 }
.hz-bezel { fill: none; stroke: var(--line); stroke-width: 7 }
.hz-ring { fill: none; stroke: ${mix('--accent', 45)}; stroke-width: 1 }
.hz-face { fill: var(--bg) }
.hz-tick { stroke: var(--ink); stroke-width: 1.5 }
.hz-tick.minor { stroke-width: 1; opacity: .65 }
.hz-ptr { fill: var(--accent); filter: drop-shadow(0 0 3px var(--accent)) }
.hz-zero { fill: var(--ink) }
.hz-ac { stroke: var(--warn); stroke-width: 3.2; fill: none; stroke-linecap: round; stroke-linejoin: round; filter: drop-shadow(0 0 3px ${mix('--warn', 60)}) }
.hz-acdot { fill: var(--warn) }
.hz-lbl { fill: var(--soft); font: 600 7.5px var(--f-mono); letter-spacing: .08em }
.hz-val { fill: var(--accent); font: 600 10px var(--f-mono) }
.hz-tape-bg { fill: var(--bg); stroke: var(--line) }
.hz-tape-t { stroke: var(--soft); stroke-width: 1 }
.hz-tape-n { fill: var(--ink); font: 600 8px var(--f-mono) }
.hz-tape-n.card { fill: var(--accent) }
.hz-tape-m { fill: var(--warn) }
.hz-tape-box { fill: var(--panel); stroke: var(--warn); stroke-width: 1 }
.hz-tape-v { fill: var(--warn); font: 600 9px var(--f-mono) }

/* K.glow: oscilloscope traces */
svg.scope { --pn-tc: var(--accent) }
svg.scope .trace { filter: drop-shadow(0 0 2.5px var(--pn-tc, var(--accent))) drop-shadow(0 0 1px var(--pn-tc, var(--accent))) }
svg.scope .trace[stroke-dasharray] { filter: none }
svg.scope .sv-l-acc.trace { --pn-tc: var(--accent) } svg.scope .sv-l-warn.trace { --pn-tc: var(--warn) } svg.scope .sv-l-b.trace { --pn-tc: var(--b) }
svg.scope .sv-l-bad.trace { --pn-tc: var(--bad) } svg.scope .sv-l-soft.trace { --pn-tc: var(--soft) } svg.scope .sv-l-ink.trace { --pn-tc: var(--ink) }
svg.scope .trace { stroke-linejoin: round; stroke-linecap: round }
svg.scope .pn-area { fill: ${mix('--bg', 70, 'var(--panel)')} }
svg.scope .pn-grid line { stroke: ${mix("--accent", 20)}; stroke-width: 1 }
svg.scope .pn-grid line.mid { stroke: ${mix("--accent", 34)}; stroke-dasharray: 2 3 }
.cv.scope { position: relative }
.cv.scope::after { content: ""; position: absolute; inset: 0; pointer-events: none; border-radius: inherit;
  background-image: linear-gradient(${mix('--accent', 9)} 1px, transparent 1px), linear-gradient(90deg, ${mix('--accent', 9)} 1px, transparent 1px);
  background-size: 24px 24px; box-shadow: inset 0 0 24px ${mix('--accent', 8)} }
` + LIGHT(`
.hz-ac { filter: none }
.hz-ptr { filter: none }
.tlm-v b { text-shadow: none }
svg.scope .trace { filter: drop-shadow(0 0 1.4px ${mix('--pn-tc', 55)}) }
svg.scope .pn-area { fill: var(--panel) }
.readout .hot { text-shadow: none }
.readout .good { text-shadow: none }
.ctl input[type=range]::-webkit-slider-thumb { box-shadow: 0 0 0 3px var(--glow), 0 1px 3px rgba(0, 0, 0, .2) }
`) + `
@media (max-width: 560px) {
  .demo > .demo-head { padding: 10px 14px 12px }
  .tlm { grid-template-columns: repeat(2, minmax(0, 1fr)) }
  .tlm-v b { font-size: 17px }
}`;
  if (typeof document !== 'undefined' && !document.getElementById('ui-panel-css')) {
    const st = document.createElement('style'); st.id = 'ui-panel-css'; st.textContent = css;
    /* after the shell's <style> so equal-specificity rules here win */
    (document.body || document.head).appendChild(st);
  }

  /* ---------------- sliders: keep the filled part of the track and the zero tick in sync ---------------- */
  const paintRange = inp => {
    const a = +inp.min || 0, b = inp.max === '' ? 100 : +inp.max, v = +inp.value;
    if (!(b > a)) return;
    inp.style.setProperty('--f', ((v - a) / (b - a)).toFixed(4));
    if (a < 0 && b > 0) inp.style.setProperty('--z', ((0 - a) / (b - a)).toFixed(4));
  };
  K.paintRange = paintRange;
  if (K.slider && !K.slider.__panel) {
    const orig = K.slider;
    K.slider = function (parent, o) {
      const api = orig(parent, o), inp = api.el.querySelector('input[type=range]');
      if (inp) {
        paintRange(inp); inp.addEventListener('input', () => paintRange(inp));
        const set = api.set; api.set = v => { set(v); paintRange(inp); };
      }
      return api;
    };
    K.slider.__panel = true;
  }
  /* hand-built sliders (e.g. the home hero) are caught here */
  if (typeof document !== 'undefined') {
    document.addEventListener('input', e => { const t = e.target; if (t && t.type === 'range') paintRange(t); }, true);
    const sweep = root => root.querySelectorAll && root.querySelectorAll('.ctl input[type=range]').forEach(paintRange);
    if (window.MutationObserver) new MutationObserver(ms => ms.forEach(m => m.addedNodes.forEach(n => n.nodeType === 1 && sweep(n)))).observe(document.documentElement, { childList: true, subtree: true });
  }

  /* ---------------- K.telemetry ----------------
     fields: [{key, label, unit, fmt?: v => string, warn?: v => ''|'ok'|'warn'|'bad', bar?: [min, max], jump?: number}]
     set({key: value, …}) updates the given keys only. A value that jumps by more than `jump` (default 8 % of its size,
     at least 1e-6) flashes briefly. Non-numbers are shown as text. */
  K.telemetry = function (el, fields) {
    const w = K.h(`<div class="tlm" role="group" aria-label="遥测读数"></div>`);
    const F = {};
    fields.forEach(f => {
      const c = K.h(`<div class="tlm-f" data-k="${esc(f.key)}"><span class="tlm-l">${f.label}</span><span class="tlm-v"><b>—</b>${f.unit ? `<i>${f.unit}</i>` : ''}</span>${f.bar ? '<div class="tlm-bar"><span></span></div>' : ''}</div>`);
      w.appendChild(c);
      F[f.key] = { f, c, b: c.querySelector('b'), bar: c.querySelector('.tlm-bar span'), prev: null, s: '', t: 0 };
    });
    el.appendChild(w);
    const api = { el: w, fields: F };
    api.set = function (vals) {
      for (const k in vals) {
        const R = F[k]; if (!R) continue;
        const v = vals[k], f = R.f, num = typeof v === 'number' && isFinite(v);
        const txt = num ? (f.fmt ? f.fmt(v) : K.nf(v)) : String(v == null ? '—' : v);
        if (R.b.textContent !== txt) R.b.textContent = txt;
        const s = f.warn ? (f.warn(v) || '') : '';
        if (s !== R.s) { R.s = s; if (s) R.c.dataset.s = s; else delete R.c.dataset.s; }
        if (R.bar && num) R.bar.style.width = (K.clamp((v - f.bar[0]) / (f.bar[1] - f.bar[0]), 0, 1) * 100).toFixed(1) + '%';
        if (num && R.prev != null) {
          const th = f.jump != null ? f.jump : Math.max(1e-6, 0.08 * Math.max(Math.abs(R.prev), Math.abs(v)));
          if (Math.abs(v - R.prev) > th) {
            R.c.classList.remove('flash'); void R.c.offsetWidth; R.c.classList.add('flash');
            clearTimeout(R.t); R.t = setTimeout(() => R.c.classList.remove('flash'), 650);
          }
        }
        if (num) R.prev = v;
      }
      return api;
    };
    return api;
  };

  /* ---------------- K.horizon ----------------
     o: {size = 240 (px, max width), heading = false (adds a heading tape below), label}
     set(rollDeg, pitchDeg, yawDeg?): roll + = right wing down -> the horizon turns the other way (anticlockwise on screen);
     pitch + = nose up -> the horizon moves down; yaw + = nose right -> heading numbers grow (0 = N, 90 = E). */
  let hid = 0;
  K.horizon = function (el, o) {
    o = o || {};
    const id = 'hz' + (++hid), PX = 2.1;   // px per degree of pitch (viewBox units)
    let lad = '';
    for (let p = -60; p <= 60; p += 5) {
      if (!p) continue;
      const y = -p * PX, maj = p % 10 === 0, hw = maj ? 22 : 10;
      lad += `<line x1="${-hw}" y1="${y}" x2="${hw}" y2="${y}" class="hz-lad${maj ? '' : ' minor'}"${p < 0 ? ' stroke-dasharray="4 3"' : ''}/>`;
      if (maj) lad += `<text x="${-hw - 4}" y="${y + 3}" text-anchor="end" class="hz-num">${Math.abs(p)}</text><text x="${hw + 4}" y="${y + 3}" class="hz-num">${Math.abs(p)}</text>`;
    }
    const R = 78;
    let ticks = '';
    [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60].forEach(a => {
      const big = a % 30 === 0, r0 = R + 1, r1 = R + (big ? 9 : 5), t = a * Math.PI / 180;
      ticks += `<line x1="${(r0 * Math.sin(t)).toFixed(2)}" y1="${(-r0 * Math.cos(t)).toFixed(2)}" x2="${(r1 * Math.sin(t)).toFixed(2)}" y2="${(-r1 * Math.cos(t)).toFixed(2)}" class="hz-tick${big || a % 45 === 0 ? '' : ' minor'}"/>`;
    });
    const tapeH = o.heading ? 34 : 0, H = 200 + tapeH;
    const w = K.h(`<div class="hz" style="--hz-size:${o.size || 240}px"><svg viewBox="-100 -100 200 ${H}" role="img" aria-label="${esc(o.label || '姿态仪：横滚、俯仰' + (o.heading ? '和航向' : ''))}">
      <defs><clipPath id="${id}-c"><circle r="${R}"/></clipPath><clipPath id="${id}-t"><rect x="-90" y="${104}" width="180" height="26" rx="4"/></clipPath></defs>
      <circle r="96" class="hz-face"/>
      <g clip-path="url(#${id}-c)"><g class="hz-mov">
        <rect x="-300" y="-600" width="600" height="600" class="hz-sky"/><rect x="-300" y="0" width="600" height="600" class="hz-gnd"/>
        <line x1="-300" y1="0" x2="300" y2="0" class="hz-hl"/>${lad}
      </g></g>
      <circle r="${R}" class="hz-ring"/><circle r="${R + 6}" class="hz-bezel" style="stroke-width:12;opacity:.55"/>
      ${ticks}<path d="M0,${-R - 1} l-4.5,-8 h9 z" class="hz-zero"/>
      <g class="hz-roll"><path d="M0,${-R + 2} l-5,9 h10 z" class="hz-ptr"/></g>
      <path d="M-56,0 H-20 l8,9 M56,0 H20 l-8,9" class="hz-ac"/><path d="M-12,9 L0,0 L12,9" class="hz-ac" style="stroke-width:2.4"/><circle r="2.6" class="hz-acdot"/>
      <text x="-96" y="-86" class="hz-lbl">ROLL</text><text x="-96" y="-75" class="hz-val hz-rv">+0.0°</text>
      <text x="96" y="-86" text-anchor="end" class="hz-lbl">PITCH</text><text x="96" y="-75" text-anchor="end" class="hz-val hz-pv">+0.0°</text>
      ${o.heading ? `<rect x="-90" y="104" width="180" height="26" rx="4" class="hz-tape-bg"/><g clip-path="url(#${id}-t)"><g class="hz-tape"></g></g>
        <path d="M0,104 l-4,-6 h8 z" class="hz-tape-m"/><line x1="0" y1="104" x2="0" y2="112" class="hz-tape-t" style="stroke:var(--warn);stroke-width:2"/>` : ''}
    </svg></div>`);
    el.appendChild(w);
    const mov = w.querySelector('.hz-mov'), roll = w.querySelector('.hz-roll'), rv = w.querySelector('.hz-rv'), pv = w.querySelector('.hz-pv'), tape = w.querySelector('.hz-tape');
    const sg = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1) + '°';
    const CARD = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }, TS = 1.6;   // tape: viewBox units per degree
    const api = { el: w, roll: 0, pitch: 0, yaw: 0 };
    api.set = function (r, p, y) {
      r = +r || 0; p = +p || 0; api.roll = r; api.pitch = p;
      const pc = K.clamp(p, -60, 60);
      mov.setAttribute('transform', `rotate(${(-r).toFixed(2)}) translate(0 ${(pc * PX).toFixed(2)})`);
      roll.setAttribute('transform', `rotate(${(-r).toFixed(2)})`);
      rv.textContent = sg(r); pv.textContent = sg(p);
      if (tape) {
        y = ((+y || 0) % 360 + 360) % 360; api.yaw = y;
        let s = '';
        const lo = Math.floor((y - 60) / 5) * 5;
        for (let a = lo; a <= y + 60; a += 5) {
          const x = (a - y) * TS, n = ((a % 360) + 360) % 360, big = n % 10 === 0;
          s += `<line x1="${x.toFixed(1)}" y1="${130}" x2="${x.toFixed(1)}" y2="${big ? 123 : 126}" class="hz-tape-t"/>`;
          if (n % 30 === 0) s += `<text x="${x.toFixed(1)}" y="${119}" text-anchor="middle" class="hz-tape-n${CARD[n] ? ' card' : ''}">${CARD[n] || String(n / 10)}</text>`;
        }
        s += `<rect x="-17" y="${105}" width="34" height="13" rx="2" class="hz-tape-box"/><text x="0" y="${115}" text-anchor="middle" class="hz-tape-v">${String(Math.round(y) % 360).padStart(3, '0')}°</text>`;
        tape.innerHTML = s;
      }
      return api;
    };
    api.set(0, 0, 0);
    return api;
  };

  /* ---------------- K.glow ----------------
     target: an <svg> / element containing SVGs (K.S.plot figures), a <canvas>, a K.canvas object {cv, wrap, ctx}, or an
     element containing .cv canvases.  o: {grid = true}.
     SVG: adds class "scope" (traces = polylines with class "trace" get a soft glow in their own colour; the plot area gets a
     faint 10 × 8 graticule). Traces = polylines without marker-end, tagged class "trace".  Canvas: adds class "scope" to the .cv wrap (faint graticule overlay) and makes solid strokes of
     width ≥ 1.5 glow in their own colour (K.plot already glows in dark theme; this adds a lighter glow in light theme). */
  const NS = 'http://www.w3.org/2000/svg';
  const glowSvg = (svg, o) => {
    svg.classList.add('scope');
    /* plot series = polylines without an arrow head (K.S.plot series; K.S.path arrows carry marker-end) */
    svg.querySelectorAll('polyline:not([marker-end])').forEach(p => p.classList.add('trace'));
    if (o.grid === false || svg.querySelector('.pn-grid')) return;
    const traces = svg.querySelectorAll('.trace'); if (!traces.length) return;
    svg.querySelectorAll('rect.sv-box').forEach(r => {
      if (r.hasAttribute('rx')) return;   // K.S.box boxes have rx; the K.S.plot area does not
      const x = +r.getAttribute('x'), y = +r.getAttribute('y'), W = +r.getAttribute('width'), H = +r.getAttribute('height');
      if (!(W > 0 && H > 0)) return;
      r.classList.add('pn-area');
      const g = document.createElementNS(NS, 'g'); g.setAttribute('class', 'pn-grid');
      const ln = (x1, y1, x2, y2, mid) => { const l = document.createElementNS(NS, 'line'); l.setAttribute('x1', x1); l.setAttribute('y1', y1); l.setAttribute('x2', x2); l.setAttribute('y2', y2); if (mid) l.setAttribute('class', 'mid'); g.appendChild(l); };
      for (let i = 1; i < 10; i++) ln(x + W * i / 10, y, x + W * i / 10, y + H, i === 5);
      for (let j = 1; j < 8; j++) ln(x, y + H * j / 8, x + W, y + H * j / 8, j === 4);
      r.after(g);
    });
  };
  const glowCtx = ctx => {
    if (!ctx || ctx.__pnGlow) return; ctx.__pnGlow = true;
    const stroke = ctx.stroke;
    ctx.stroke = function () {
      if (this.shadowBlur === 0 && this.lineWidth >= 1.5 && !this.getLineDash().length && this.globalAlpha > 0.5 && typeof this.strokeStyle === 'string') {
        this.save(); this.shadowColor = this.strokeStyle; this.shadowBlur = dark() ? 7 : 3;
        stroke.apply(this, arguments); this.restore();
      } else stroke.apply(this, arguments);
    };
  };
  K.glow = function (t, o) {
    o = o || {};
    if (!t) return t;
    if (t.cv && t.ctx) { if (t.wrap) t.wrap.classList.add('scope'); glowCtx(t.ctx); return t; }
    if (t instanceof HTMLCanvasElement) { if (t.parentNode && t.parentNode.classList.contains('cv')) t.parentNode.classList.add('scope'); glowCtx(t.getContext('2d')); return t; }
    if (t instanceof SVGSVGElement) { glowSvg(t, o); return t; }
    if (t.querySelectorAll) {
      t.querySelectorAll('svg').forEach(s => glowSvg(s, o));
      t.querySelectorAll('.cv canvas').forEach(c => { c.parentNode.classList.add('scope'); glowCtx(c.getContext('2d')); });
    }
    return t;
  };
})();
