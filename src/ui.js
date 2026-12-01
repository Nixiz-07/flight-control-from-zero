'use strict';
/* Shared visual components (loaded after kit.js and d3.js, before the chapters). API doc: UI_GUIDE.md; live showcase: #ui.

   helpers   K.RM()  K.isDark()  K.icon(name, o)  K.icons  K.onVisible(el, fn, o)  K.count(el, to, o)  K.decs(v)  K.from(targets, vars)
   pages     K.hook(el, o)    chapter cover: char-reveal lead, counting stats, 3D model / custom visual
             K.stage(el, o)   mechanism figure + step cards (figure pinned left on wide screens, ◀ ▶ on phones)
   (K.steps lives in kit.js and uses K.count; formulas, predict/quiz/tiles and the instrument panel live in src/ui_*.js.)
   Library: GSAP 3.13.0 (shell.html), optional — without it the CSS entrance animations still run.
   Reduced motion: every animation jumps to its final state.
   Rule kept everywhere: the resting DOM is the final state (numbers show their value, figures are fully drawn); animations
   only play *from* a start state, so nothing stays hidden if an animation never runs. */
(function () {
  const RMQ = window.matchMedia ? matchMedia('(prefers-reduced-motion: reduce)') : { matches: false };
  K.RM = () => RMQ.matches;
  K.isDark = () => { const m = /#?([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})/i.exec(K.col().bg || ''); if (!m) return true; return (parseInt(m[1], 16) * 0.3 + parseInt(m[2], 16) * 0.59 + parseInt(m[3], 16) * 0.11) < 110; };
  const esc = s => String(s == null ? '' : s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  let uid = 0;

  /* ---------- icons: Tabler outline (MIT, © Paweł Kuna), 24×24, stroke = currentColor ---------- */
  const ICONS = {
    "adjustments": "<path d=\"M4 10a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M6 4v4M6 12v8M10 16a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M12 4v10M12 18v2M16 7a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M18 4v1M18 9v11\"/>",
    "alert-triangle": "<path d=\"M12 9v4M10.363 3.591l-8.106 13.534a1.914 1.914 0 0 0 1.636 2.871h16.214a1.914 1.914 0 0 0 1.636 -2.87l-8.106 -13.536a1.914 1.914 0 0 0 -3.274 0zM12 16h.01\"/>",
    "antenna-bars-5": "<path d=\"M6 18l0 -3M10 18l0 -6M14 18l0 -9M18 18l0 -12\"/>",
    "arrow-right": "<path d=\"M5 12l14 0M13 18l6 -6M13 6l6 6\"/>",
    "arrows-move": "<path d=\"M18 9l3 3l-3 3M15 12h6M6 9l-3 3l3 3M3 12h6M9 18l3 3l3 -3M12 15v6M15 6l-3 -3l-3 3M12 3v6\"/>",
    "axis-x": "<path d=\"M4 13v.01M4 9v.01M4 5v.01M17 20l3 -3l-3 -3M4 17h16\"/>",
    "battery-4": "<path d=\"M6 7h11a2 2 0 0 1 2 2v.5a.5 .5 0 0 0 .5 .5a.5 .5 0 0 1 .5 .5v3a.5 .5 0 0 1 -.5 .5a.5 .5 0 0 0 -.5 .5v.5a2 2 0 0 1 -2 2h-11a2 2 0 0 1 -2 -2v-6a2 2 0 0 1 2 -2M7 10l0 4M10 10l0 4M13 10l0 4M16 10l0 4\"/>",
    "bolt": "<path d=\"M13 3l0 7l6 0l-8 11l0 -7l-6 0l8 -11\"/>",
    "book": "<path d=\"M3 19a9 9 0 0 1 9 0a9 9 0 0 1 9 0M3 6a9 9 0 0 1 9 0a9 9 0 0 1 9 0M3 6l0 13M12 6l0 13M21 6l0 13\"/>",
    "brain": "<path d=\"M15.5 13a3.5 3.5 0 0 0 -3.5 3.5v1a3.5 3.5 0 0 0 7 0v-1.8M8.5 13a3.5 3.5 0 0 1 3.5 3.5v1a3.5 3.5 0 0 1 -7 0v-1.8M17.5 16a3.5 3.5 0 0 0 0 -7h-.5M19 9.3v-2.8a3.5 3.5 0 0 0 -7 0M6.5 16a3.5 3.5 0 0 1 0 -7h.5M5 9.3v-2.8a3.5 3.5 0 0 1 7 0v10\"/>",
    "bulb": "<path d=\"M3 12h1m8 -9v1m8 8h1m-15.4 -6.4l.7 .7m12.1 -.7l-.7 .7M9 16a5 5 0 1 1 6 0a3.5 3.5 0 0 0 -1 3a2 2 0 0 1 -4 0a3.5 3.5 0 0 0 -1 -3M9.7 17l4.6 0\"/>",
    "chart-line": "<path d=\"M4 19l16 0M4 15l4 -6l4 2l4 -5l4 4\"/>",
    "check": "<path d=\"M5 12l5 5l10 -10\"/>",
    "chevron-left": "<path d=\"M15 6l-6 6l6 6\"/>",
    "chevron-right": "<path d=\"M9 6l6 6l-6 6\"/>",
    "clock": "<path d=\"M3 12a9 9 0 1 0 18 0a9 9 0 0 0 -18 0M12 7v5l3 3\"/>",
    "compass": "<path d=\"M8 16l2 -6l6 -2l-2 6l-6 2M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0M12 3l0 2M12 19l0 2M3 12l2 0M19 12l2 0\"/>",
    "cpu": "<path d=\"M5 5m0 1a1 1 0 0 1 1 -1h12a1 1 0 0 1 1 1v12a1 1 0 0 1 -1 1h-12a1 1 0 0 1 -1 -1zM9 9h6v6h-6zM3 10h2M3 14h2M10 3v2M14 3v2M21 10h-2M21 14h-2M14 21v-2M10 21v-2\"/>",
    "drone": "<path d=\"M10 10h4v4h-4zM10 10l-3.5 -3.5M9.96 6a3.5 3.5 0 1 0 -3.96 3.96M14 10l3.5 -3.5M18 9.96a3.5 3.5 0 1 0 -3.96 -3.96M14 14l3.5 3.5M14.04 18a3.5 3.5 0 1 0 3.96 -3.96M10 14l-3.5 3.5M6 14.04a3.5 3.5 0 1 0 3.96 3.96\"/>",
    "engine": "<path d=\"M3 10v6M12 5v3M10 5h4M5 13h-2M6 10h2l2 -2h3.382a1 1 0 0 1 .894 .553l1.448 2.894a1 1 0 0 0 .894 .553h1.382v-2h2a1 1 0 0 1 1 1v6a1 1 0 0 1 -1 1h-2v-2h-3v2a1 1 0 0 1 -1 1h-3.465a1 1 0 0 1 -.832 -.445l-1.703 -2.555h-2v-6z\"/>",
    "eye": "<path d=\"M10 12a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M21 12c-2.4 4 -5.4 6 -9 6c-3.6 0 -6.6 -2 -9 -6c2.4 -4 5.4 -6 9 -6c3.6 0 6.6 2 9 6\"/>",
    "flag": "<path d=\"M5 5a5 5 0 0 1 7 0a5 5 0 0 0 7 0v9a5 5 0 0 1 -7 0a5 5 0 0 0 -7 0v-9zM5 21v-7\"/>",
    "focus-2": "<path d=\"M12 12m-7 0a7 7 0 1 0 14 0a7 7 0 1 0 -14 0M12 3l0 2M3 12l2 0M12 19l0 2M19 12l2 0\"/><circle cx=\"12\" cy=\"12\" r=\".5\" fill=\"currentColor\"/>",
    "gauge": "<path d=\"M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0M12 12m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M13.41 10.59l2.59 -2.59M7 12a5 5 0 0 1 5 -5\"/>",
    "gps": "<path d=\"M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0M12 17l-1 -4l-4 -1l9 -4z\"/>",
    "hand-click": "<path d=\"M8 13v-8.5a1.5 1.5 0 0 1 3 0v7.5M11 11.5v-2a1.5 1.5 0 0 1 3 0v2.5M14 10.5a1.5 1.5 0 0 1 3 0v1.5M17 11.5a1.5 1.5 0 0 1 3 0v4.5a6 6 0 0 1 -6 6h-2h.208a6 6 0 0 1 -5.012 -2.7l-.196 -.3c-.312 -.479 -1.407 -2.388 -3.286 -5.728a1.5 1.5 0 0 1 .536 -2.022a1.867 1.867 0 0 1 2.28 .28l1.47 1.47M5 3l-1 -1M4 7h-1M14 3l1 -1M15 6h1\"/>",
    "home": "<path d=\"M5 12l-2 0l9 -9l9 9l-2 0M5 12v7a2 2 0 0 0 2 2h10a2 2 0 0 0 2 -2v-7M9 21v-6a2 2 0 0 1 2 -2h2a2 2 0 0 1 2 2v6\"/>",
    "info-circle": "<path d=\"M3 12a9 9 0 1 0 18 0a9 9 0 0 0 -18 0M12 9h.01M11 12h1v4h1\"/>",
    "list-check": "<path d=\"M3.5 5.5l1.5 1.5l2.5 -2.5M3.5 11.5l1.5 1.5l2.5 -2.5M3.5 17.5l1.5 1.5l2.5 -2.5M11 6l9 0M11 12l9 0M11 18l9 0\"/>",
    "lock-open": "<path d=\"M5 11m0 2a2 2 0 0 1 2 -2h10a2 2 0 0 1 2 2v6a2 2 0 0 1 -2 2h-10a2 2 0 0 1 -2 -2zM12 16m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M8 11v-5a4 4 0 0 1 8 0\"/>",
    "map-pin": "<path d=\"M9 11a3 3 0 1 0 6 0a3 3 0 0 0 -6 0M17.657 16.657l-4.243 4.243a2 2 0 0 1 -2.827 0l-4.244 -4.243a8 8 0 1 1 11.314 0z\"/>",
    "math-function": "<path d=\"M3 19a2 2 0 0 0 2 2c2 0 2 -4 3 -9s1 -9 3 -9a2 2 0 0 1 2 2M5 12h6M15 12l6 6M15 18l6 -6\"/>",
    "player-play": "<path d=\"M7 4v16l13 -8z\"/>",
    "propeller": "<path d=\"M12 13m-3 0a3 3 0 1 0 6 0a3 3 0 1 0 -6 0M14.167 10.5c.722 -1.538 1.156 -3.043 1.303 -4.514c.22 -1.63 -.762 -2.986 -3.47 -2.986s-3.69 1.357 -3.47 2.986c.147 1.471 .581 2.976 1.303 4.514M13.169 16.751c.97 1.395 2.057 2.523 3.257 3.386c1.3 1 2.967 .833 4.321 -1.512c1.354 -2.345 .67 -3.874 -.85 -4.498c-1.348 -.608 -2.868 -.985 -4.562 -1.128M8.664 13c-1.693 .143 -3.213 .52 -4.56 1.128c-1.522 .623 -2.206 2.153 -.852 4.498s3.02 2.517 4.321 1.512c1.2 -.863 2.287 -1.991 3.258 -3.386\"/>",
    "radar-2": "<path d=\"M12 12m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M15.51 15.56a5 5 0 1 0 -3.51 1.44M18.832 17.86a9 9 0 1 0 -6.832 3.14M12 12v9\"/>",
    "refresh": "<path d=\"M20 11a8.1 8.1 0 0 0 -15.5 -2m-.5 -4v4h4M4 13a8.1 8.1 0 0 0 15.5 2m.5 4v-4h-4\"/>",
    "robot": "<path d=\"M6 4m0 2a2 2 0 0 1 2 -2h8a2 2 0 0 1 2 2v4a2 2 0 0 1 -2 2h-8a2 2 0 0 1 -2 -2zM12 2v2M9 12v9M15 12v9M5 16l4 -2M15 14l4 2M9 18h6M10 8v.01M14 8v.01\"/>",
    "rocket": "<path d=\"M4 13a8 8 0 0 1 7 7a6 6 0 0 0 3 -5a9 9 0 0 0 6 -8a3 3 0 0 0 -3 -3a9 9 0 0 0 -8 6a6 6 0 0 0 -5 3M7 14a6 6 0 0 0 -3 6a6 6 0 0 0 6 -3M15 9m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0\"/>",
    "rotate-360": "<path d=\"M12 16h4v4M19.458 11.042c.86 -2.366 .722 -4.58 -.6 -5.9c-2.272 -2.274 -7.185 -1.045 -10.973 2.743c-3.788 3.788 -5.017 8.701 -2.744 10.974c2.227 2.226 6.987 1.093 10.74 -2.515\"/>",
    "route": "<path d=\"M3 19a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M19 7a2 2 0 1 0 0 -4a2 2 0 0 0 0 4zM11 19h5.5a3.5 3.5 0 0 0 0 -7h-8a3.5 3.5 0 0 1 0 -7h4.5\"/>",
    "ruler-measure": "<path d=\"M19.875 12c.621 0 1.125 .512 1.125 1.143v5.714c0 .631 -.504 1.143 -1.125 1.143h-15.875a1 1 0 0 1 -1 -1v-5.857c0 -.631 .504 -1.143 1.125 -1.143h15.75zM9 12v2M6 12v3M12 12v3M18 12v3M15 12v2M3 3v4M3 5h18M21 3v4\"/>",
    "satellite": "<path d=\"M3.707 6.293l2.586 -2.586a1 1 0 0 1 1.414 0l5.586 5.586a1 1 0 0 1 0 1.414l-2.586 2.586a1 1 0 0 1 -1.414 0l-5.586 -5.586a1 1 0 0 1 0 -1.414zM6 10l-3 3l3 3l3 -3M10 6l3 -3l3 3l-3 3M12 12l1.5 1.5M14.5 17a2.5 2.5 0 0 0 2.5 -2.5M15 21a6 6 0 0 0 6 -6\"/>",
    "scale": "<path d=\"M7 20l10 0M6 6l6 -1l6 1M12 3l0 17M9 12l-3 -6l-3 6a3 3 0 0 0 6 0M21 12l-3 -6l-3 6a3 3 0 0 0 6 0\"/>",
    "school": "<path d=\"M22 9l-10 -4l-10 4l10 4l10 -4v6M6 10.6v5.4a6 3 0 0 0 12 0v-5.4\"/>",
    "sparkles": "<path d=\"M16 18a2 2 0 0 1 2 2a2 2 0 0 1 2 -2a2 2 0 0 1 -2 -2a2 2 0 0 1 -2 2zm0 -12a2 2 0 0 1 2 2a2 2 0 0 1 2 -2a2 2 0 0 1 -2 -2a2 2 0 0 1 -2 2zm-7 12a6 6 0 0 1 6 -6a6 6 0 0 1 -6 -6a6 6 0 0 1 -6 6a6 6 0 0 1 6 6z\"/>",
    "stack-2": "<path d=\"M12 4l-8 4l8 4l8 -4l-8 -4M4 12l8 4l8 -4M4 16l8 4l8 -4\"/>",
    "target": "<path d=\"M12 12m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M12 12m-5 0a5 5 0 1 0 10 0a5 5 0 1 0 -10 0M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0\"/>",
    "tool": "<path d=\"M7 10h3v-3l-3.5 -3.5a6 6 0 0 1 8 8l6 6a2 2 0 0 1 -3 3l-6 -6a6 6 0 0 1 -8 -8l3.5 3.5\"/>",
    "topology-star-3": "<path d=\"M10 19a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM18 5a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM10 5a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM6 12a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM18 19a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM14 12a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM22 12a2 2 0 1 0 -4 0a2 2 0 0 0 4 0zM6 12h4M14 12h4M15 7l-2 3M9 7l2 3M11 14l-2 3M13 14l2 3\"/>",
    "wave-sine": "<path d=\"M21 12h-2c-.894 0 -1.662 -.857 -1.761 -2c-.296 -3.45 -.749 -6 -2.749 -6s-2.5 3.582 -2.5 8s-.5 8 -2.5 8s-2.452 -2.547 -2.749 -6c-.1 -1.147 -.867 -2 -1.763 -2h-2\"/>",
    "weight": "<path d=\"M12 6m-3 0a3 3 0 1 0 6 0a3 3 0 1 0 -6 0M6.835 9h10.33a1 1 0 0 1 .984 .821l1.637 9a1 1 0 0 1 -.984 1.179h-13.604a1 1 0 0 1 -.984 -1.179l1.637 -9a1 1 0 0 1 .984 -.821z\"/>",
    "wind": "<path d=\"M5 8h8.5a2.5 2.5 0 1 0 -2.34 -3.24M3 12h15.5a2.5 2.5 0 1 1 -2.34 3.24M4 16h5.5a2.5 2.5 0 1 1 -2.34 3.24\"/>",
    "x": "<path d=\"M18 6l-12 12M6 6l12 12\"/>"
  };
  K.icons = Object.keys(ICONS);
  /* K.icon(name, {size, cls, label}) -> inline <svg> string (unknown name -> empty string) */
  K.icon = function (name, o) {
    o = o || {}; const p = ICONS[name]; if (!p) return '';
    const s = o.size || 20;
    return `<svg class="ic ${o.cls || ''}" width="${s}" height="${s}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="${o.stroke || 2}" stroke-linecap="round" stroke-linejoin="round" ${o.label ? `role="img" aria-label="${esc(o.label)}"` : 'aria-hidden="true"'}>${p}</svg>`;
  };

  /* ---------- run fn each time el scrolls / pages into view (IntersectionObserver; falls back to running once now) ---------- */
  K.onVisible = function (el, fn, o) {
    o = o || {};
    if (!('IntersectionObserver' in window)) { fn(); return { stop() {} }; }
    let was = false;
    const io = new IntersectionObserver(es => es.forEach(e => {
      if (e.isIntersecting && !was) { was = true; fn(); if (o.once) io.disconnect(); }
      else if (!e.isIntersecting) was = false;
    }), { threshold: o.threshold == null ? 0.2 : o.threshold });
    io.observe(el); return { stop: () => io.disconnect() };
  };

  /* ---------- animated numbers ----------
     K.count(el, to, {from=0, dur=900 ms, dec, fmt, delay}) — tweens the first number inside el's text (the rest of the text,
     e.g. a unit, is kept). dec = decimals (default: as many as `to` has). fmt(v) overrides the formatting.
     Reduced motion: jumps to `to`. Returns {stop}. */
  const NUM = /[-−]?\d+(?:\.\d+)?/;
  K.decs = v => { const s = String(v); const i = s.indexOf('.'); return i < 0 ? 0 : s.length - i - 1; };
  K.count = function (el, to, o) {
    o = o || {};
    const dec = o.dec != null ? o.dec : K.decs(to);
    const txt = el.textContent, m = NUM.exec(txt);
    const minus = m && m[0][0] === '−' ? '−' : '-';
    const fmt = o.fmt || (v => { const s = Math.abs(v).toFixed(dec); return (v < 0 && +s !== 0 ? minus : '') + s; });
    const put = v => { if (o.fmt || !m) el.textContent = fmt(v); else el.textContent = txt.slice(0, m.index) + fmt(v) + txt.slice(m.index + m[0].length); };
    let raf = 0, tmo = 0, on = true;
    if (K.RM() || !(o.dur !== 0)) { put(to); return { stop() {} }; }
    const from = o.from != null ? o.from : 0, dur = o.dur || 900;
    const run = () => {
      const t0 = performance.now();
      const f = now => {
        if (!on) return;
        const u = Math.min(1, (now - t0) / dur), e = 1 - Math.pow(1 - u, 3);
        put(from + (to - from) * e);
        if (u < 1) raf = requestAnimationFrame(f); else put(to);
      };
      put(from); raf = requestAnimationFrame(f);
    };
    if (o.delay) tmo = setTimeout(run, o.delay); else run();
    return { stop() { on = false; cancelAnimationFrame(raf); clearTimeout(tmo); put(to); } };
  };
  /* K.from(targets, vars) — GSAP entrance tween *from* vars to the element's resting state (so the rest state is always the
     visible final state). No-op without GSAP or under reduced motion. Returns the tween or null. */
  K.from = function (targets, vars) {
    const g = window.gsap; if (!g || K.RM()) return null;
    try { return g.from(targets, Object.assign({ duration: 0.8, ease: 'power3.out', clearProps: 'transform,opacity' }, vars)); } catch (e) { return null; }
  };

  /* split the text nodes of el into <span class="ch" style="--i:n"> per character (CJK) / per word (Latin) */
  function splitChars(el) {
    let i = 0;
    const walk = n => {
      Array.from(n.childNodes).forEach(c => {
        if (c.nodeType === 3) {
          const parts = c.textContent.match(/[A-Za-z0-9.,%°+\-−×÷=/]+|\s+|./gu) || [];
          const frag = document.createDocumentFragment();
          parts.forEach(p => {
            if (/^\s+$/.test(p)) { frag.appendChild(document.createTextNode(p)); return; }
            const s = document.createElement('span'); s.className = 'ch'; s.style.setProperty('--i', i++); s.textContent = p; frag.appendChild(s);
          });
          c.replaceWith(frag);
        } else if (c.nodeType === 1 && !c.classList.contains('katex')) walk(c);
      });
    };
    walk(el); el.style.setProperty('--n', i); return i;
  }

  /* ---------- chapter cover ----------
     K.hook(el, {title?, lead, stats:[{v, unit, label, dec?}], visual: 'x500'|'x500arm'|'ingenuity'|HTMLElement|'<svg…>', model3d?: {…extra K.drone3d opts}})
     Use on page 0 of every chapter (before the first <h2>). Returns {el, viewer}. */
  K.hook = function (el, o) {
    o = o || {};
    const w = K.h(`<section class="hook${o.visual ? '' : ' novis'}">
      <div class="hook-copy">${o.title ? `<p class="hook-title">${o.title}</p>` : ''}<p class="hook-lead">${o.lead || ''}</p>
      <div class="hook-stats">${(o.stats || []).map(s => `<div class="stat"><b class="stat-v"><span class="stat-n" data-to="${+s.v}"${s.dec != null ? ` data-dec="${s.dec}"` : ''}>${s.dec != null ? (+s.v).toFixed(s.dec) : s.v}</span>${s.unit ? `<small>${s.unit}</small>` : ''}</b><span class="stat-l">${s.label || ''}</span></div>`).join('')}</div></div>
      <div class="hook-vis"></div></section>`);
    el.appendChild(w);
    const ns = (o.stats || []).length; w.style.setProperty('--sc', ns === 4 ? 2 : Math.max(1, Math.min(3, ns)));
    const n = splitChars(w.querySelector('.hook-lead'));
    const vis = w.querySelector('.hook-vis');
    let viewer = null;
    const v = o.visual;
    if (typeof v === 'string' && /^\s*</.test(v)) vis.innerHTML = v;
    else if (v && v.nodeType === 1) vis.appendChild(v);
    else if (typeof v === 'string') {
      viewer = typeof K.drone3d === 'function' ? K.drone3d(vis, Object.assign({ model: v, axes: false, world: false, arrows: false, numbers: false, bob: true, spin: 9, ratio: '4 / 3', hint: '拖动旋转视角' }, o.model3d || {})) : null;
      if (!viewer) vis.innerHTML = `<div class="hook-fallback">${K.icon('drone', { size: 160, stroke: 1 })}</div>`;
    }
    /* entrance: lead chars reveal (CSS), stats count after the lead (JS); replays each time the page is shown */
    const lead = w.querySelector('.hook-lead');
    const statDelay = Math.min(1400, 300 + n * 22);
    K.onVisible(w, () => {
      lead.classList.remove('go'); void lead.offsetWidth; lead.classList.add('go');
      w.querySelectorAll('.stat').forEach((s, i) => { s.style.setProperty('--sd', (statDelay + i * 140) / 1000 + 's'); s.classList.remove('go'); void s.offsetWidth; s.classList.add('go'); });
      K.from(vis, { opacity: 0, scale: 0.9, y: 18, duration: 1.1, delay: 0.15 });
      w.querySelectorAll('.stat-n').forEach((s, i) => K.count(s, +s.dataset.to, { dur: 1200, delay: statDelay + i * 140, dec: s.dataset.dec != null ? +s.dataset.dec : undefined }));
    });
    return { el: w, viewer };
  };

  /* ---------- staged mechanism figure ----------
     K.stage(el, {svg, title?, steps:[{t, on, draw, dot, dur?}], start?, onStep?(i)})
       svg  : figure markup (K.S.svg(...)); give the parts you want to address classes or ids.
       on   : selector string | array of selectors → those parts are highlighted, the other *addressed* parts dim;
              or fn(svgRoot, i) → may return a cleanup fn (called when the step is left).
       draw : selector(s) of strokes drawn in when the step opens (they are faint before their first step).
       dot  : selector(s) of path/line/polyline elements: a signal dot travels along them in order, looping while the step is shown.
     Keyboard: ←/→ when the stage has focus (at the ends the key falls through to the page turn). Returns {el, go(i), get i}. */
  K.stage = function (el, o) {
    const id = ++uid, steps = o.steps || [];
    const w = K.h(`<div class="stage" tabindex="0" aria-roledescription="分步图解" aria-label="${esc(o.title || '分步图解')}：用左右方向键切换">
      <div class="stage-fig">${o.svg || ''}</div>
      <div class="stage-side">${o.title ? `<p class="stage-title">${o.title}</p>` : ''}
        <ol class="stage-cards">${steps.map((s, k) => `<li><button type="button" class="stage-card" aria-pressed="false"><span class="stage-k">${String(k + 1).padStart(2, '0')}</span><span class="stage-t">${s.t}</span></button></li>`).join('')}</ol>
        <div class="stage-nav"><button type="button" class="btn sbtn" aria-label="上一步">${K.icon('chevron-left', { size: 18 })}</button><span class="stage-count mono"></span><button type="button" class="btn sbtn primary" aria-label="下一步">${K.icon('chevron-right', { size: 18 })}</button></div>
      </div></div>`);
    el.appendChild(w);
    const svg = w.querySelector('.stage-fig svg'), cards = Array.from(w.querySelectorAll('.stage-card'));
    const [bp, bn] = w.querySelectorAll('.stage-nav button'), cnt = w.querySelector('.stage-count');
    const arr = x => x == null ? [] : Array.isArray(x) ? x : [x];
    const q = s => svg ? Array.from(svg.querySelectorAll(s)) : [];
    /* every part named by some step's `on` selectors dims when another step highlights something else */
    const parts = new Set(); steps.forEach(s => { if (typeof s.on !== 'function') arr(s.on).forEach(sel => q(sel).forEach(n => parts.add(n))); });
    parts.forEach(n => n.classList.add('st-part'));
    /* draw-in targets: faint until their first step */
    const firstDraw = new Map();
    steps.forEach((s, k) => arr(s.draw).forEach(sel => q(sel).forEach(n => { if (!firstDraw.has(n)) firstDraw.set(n, k); if (!n.getAttribute('pathLength')) n.setAttribute('pathLength', '1'); })));
    let dotEl = null, dotLoop = null, cleanup = null, i = -1;
    if (svg) { dotEl = document.createElementNS('http://www.w3.org/2000/svg', 'circle'); dotEl.setAttribute('r', '6'); dotEl.setAttribute('class', 'st-dot'); dotEl.style.display = 'none'; svg.appendChild(dotEl); }
    function runDot(sel) {
      if (dotLoop) { dotLoop.stop(); dotLoop = null; }
      const paths = arr(sel).flatMap(q).filter(p => typeof p.getTotalLength === 'function');
      if (!dotEl || !paths.length) { if (dotEl) dotEl.style.display = 'none'; return; }
      let lens; try { lens = paths.map(p => p.getTotalLength()); } catch (e) { return; }
      const total = lens.reduce((a, b) => a + b, 0) || 1, speed = 220;   // px per second
      const at = s => { let k = 0; while (k < paths.length - 1 && s > lens[k]) { s -= lens[k]; k++; } const p = paths[k].getPointAtLength(Math.min(s, lens[k])); dotEl.setAttribute('cx', p.x); dotEl.setAttribute('cy', p.y); };
      dotEl.style.display = '';
      if (K.RM()) { at(total * 0.5); return; }
      let s = 0;
      dotLoop = K.loop(dt => { if (!w.offsetParent) return; s = (s + dt * speed) % (total + 60); dotEl.style.opacity = s > total ? 0 : 1; at(Math.min(s, total)); });
    }
    function go(k, focusCard) {
      k = K.clamp(k, 0, steps.length - 1); if (k === i) return; i = k;
      const st = steps[k];
      if (cleanup) { try { cleanup(); } catch (e) { } cleanup = null; }
      cards.forEach((c, j) => { c.setAttribute('aria-pressed', String(j === k)); c.classList.toggle('past', j < k); });
      cnt.textContent = `${k + 1} / ${steps.length}`;
      bp.disabled = k === 0; bn.disabled = k === steps.length - 1;
      if (svg) {
        svg.querySelectorAll('.st-hl').forEach(n => n.classList.remove('st-hl'));
        const hl = typeof st.on === 'function' ? [] : arr(st.on).flatMap(q);
        hl.forEach(n => n.classList.add('st-hl'));
        svg.classList.toggle('st-focus', hl.length > 0);
        firstDraw.forEach((k0, n) => n.classList.toggle('st-pend', k < k0));
        arr(st.draw).flatMap(q).forEach(n => {
          if (K.RM() || !n.animate) return;
          n.animate([{ strokeDasharray: '1 1', strokeDashoffset: 1 }, { strokeDasharray: '1 1', strokeDashoffset: 0 }], { duration: st.dur || 900, easing: 'cubic-bezier(.4,0,.2,1)' });
        });
        if (typeof st.on === 'function') { const r = st.on(svg, k); if (typeof r === 'function') cleanup = r; }
        runDot(st.dot);
      }
      if (o.onStep) o.onStep(k);
      if (focusCard) cards[k].focus({ preventScroll: true });
    }
    cards.forEach((c, j) => c.addEventListener('click', () => go(j)));
    bp.addEventListener('click', () => go(i - 1));
    bn.addEventListener('click', () => go(i + 1));
    w.addEventListener('keydown', e => {
      if (e.altKey || e.ctrlKey || e.metaKey) return;
      if (e.key === 'ArrowRight' && i < steps.length - 1) { e.preventDefault(); e.stopPropagation(); go(i + 1); }
      if (e.key === 'ArrowLeft' && i > 0) { e.preventDefault(); e.stopPropagation(); go(i - 1); }
    });
    go(o.start || 0);
    return { el: w, go, get i() { return i; } };
  };
})();
