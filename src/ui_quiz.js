'use strict';
/* Learner-feedback components (loaded after kit.js / ui.js, before the chapters). API doc: UI_GUIDE.md § "Predict, quiz, tiles".

   K.predict(el, {q, options, answer, reveal, hint, label?, onReveal?})  answer first, then the result is revealed
   K.quiz(parent, lid, qs)          same signature as kit.js; wrapped here to add check / shake animations, a segmented
                                    progress ring per quiz and a celebratory end state (confetti once)
   K.tiles(el, items)               key-takeaway bento grid; the border glow follows the pointer
   K.ICON_TILE                      the few Tabler icons used here (fallback when ui.js's K.icon is absent)
   K.confetti(el, o)                small canvas-confetti burst from el (off under reduced motion / if the CDN fails)

   Colours come only from the shell's CSS tokens. Resting DOM = final state; animations only play from a start state.
   Reduced motion: no shake, no draw-on, no confetti (the shell's global rule also stops every CSS animation). */
(function () {
  const RMQ = window.matchMedia ? matchMedia('(prefers-reduced-motion: reduce)') : { matches: false };
  const rm = () => (K.RM ? K.RM() : RMQ.matches);
  let uid = 0;

  /* ---------- icons: Tabler outline (MIT, © Paweł Kuna), 24×24, stroke = currentColor ---------- */
  K.ICON_TILE = {
    'arrow-back-up': '<path d="M9 14l-4 -4l4 -4M5 10h11a4 4 0 1 1 0 8h-1"/>',
    'arrow-right': '<path d="M5 12l14 0M13 18l6 -6M13 6l6 6"/>',
    'bolt': '<path d="M13 3l0 7l6 0l-8 11l0 -7l-6 0l8 -11"/>',
    'bulb': '<path d="M3 12h1m8 -9v1m8 8h1m-15.4 -6.4l.7 .7m12.1 -.7l-.7 .7M9 16a5 5 0 1 1 6 0a3.5 3.5 0 0 0 -1 3a2 2 0 0 1 -4 0a3.5 3.5 0 0 0 -1 -3M9.7 17l4.6 0"/>',
    'check': '<path d="M5 12l5 5l10 -10"/>',
    'drone': '<path d="M10 10h4v4h-4zM10 10l-3.5 -3.5M9.96 6a3.5 3.5 0 1 0 -3.96 3.96M14 10l3.5 -3.5M18 9.96a3.5 3.5 0 1 0 -3.96 -3.96M14 14l3.5 3.5M14.04 18a3.5 3.5 0 1 0 3.96 -3.96M10 14l-3.5 3.5M6 14.04a3.5 3.5 0 1 0 3.96 3.96"/>',
    'eye': '<path d="M10 12a2 2 0 1 0 4 0a2 2 0 0 0 -4 0M21 12c-2.4 4 -5.4 6 -9 6c-3.6 0 -6.6 -2 -9 -6c2.4 -4 5.4 -6 9 -6c3.6 0 6.6 2 9 6"/>',
    'gauge': '<path d="M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0M12 12m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M13.41 10.59l2.59 -2.59M7 12a5 5 0 0 1 5 -5"/>',
    'propeller': '<path d="M12 13m-3 0a3 3 0 1 0 6 0a3 3 0 1 0 -6 0M14.167 10.5c.722 -1.538 1.156 -3.043 1.303 -4.514c.22 -1.63 -.762 -2.986 -3.47 -2.986s-3.69 1.357 -3.47 2.986c.147 1.471 .581 2.976 1.303 4.514M13.169 16.751c.97 1.395 2.057 2.523 3.257 3.386c1.3 1 2.967 .833 4.321 -1.512c1.354 -2.345 .67 -3.874 -.85 -4.498c-1.348 -.608 -2.868 -.985 -4.562 -1.128M8.664 13c-1.693 .143 -3.213 .52 -4.56 1.128c-1.522 .623 -2.206 2.153 -.852 4.498s3.02 2.517 4.321 1.512c1.2 -.863 2.287 -1.991 3.258 -3.386"/>',
    'target': '<path d="M12 12m-1 0a1 1 0 1 0 2 0a1 1 0 1 0 -2 0M12 12m-5 0a5 5 0 1 0 10 0a5 5 0 1 0 -10 0M12 12m-9 0a9 9 0 1 0 18 0a9 9 0 1 0 -18 0"/>',
    'trophy': '<path d="M8 21l8 0M12 17l0 4M7 4l10 0M17 4v8a5 5 0 0 1 -10 0v-8M5 9m-2 0a2 2 0 1 0 4 0a2 2 0 1 0 -4 0M19 9m-2 0a2 2 0 1 0 4 0a2 2 0 1 0 -4 0"/>',
    'x': '<path d="M18 6l-12 12M6 6l12 12"/>',
  };
  /* name or raw '<svg…>' string -> svg markup; prefers ui.js's K.icon, falls back to K.ICON_TILE */
  const icon = (name, size) => {
    if (!name) return '';
    if (/^\s*</.test(name)) return name;
    const viaKit = K.icon ? K.icon(name, { size: size || 20 }) : '';
    if (viaKit) return viaKit;
    const p = K.ICON_TILE[name]; if (!p) return '';
    const s = size || 20;
    return `<svg class="ic" width="${s}" height="${s}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${p}</svg>`;
  };
  const checkSvg = () => '<svg class="uq-ck" viewBox="0 0 24 24" width="18" height="18" aria-hidden="true"><path d="M5 12l5 5l10 -10" pathLength="1"/></svg>';

  /* ---------- micro-feedback: shake, confetti ---------- */
  const shake = el => { if (rm()) return; el.classList.remove('uq-shake'); void el.offsetWidth; el.classList.add('uq-shake');
    el.addEventListener('animationend', () => el.classList.remove('uq-shake'), { once: true }); };
  let confettiP = null;
  const getConfetti = () => {
    if (window.confetti) return Promise.resolve(window.confetti);
    if (!confettiP) confettiP = new Promise(res => {
      const s = document.createElement('script');
      s.src = 'https://cdn.jsdelivr.net/npm/canvas-confetti@1.9.3/dist/confetti.browser.min.js';
      s.onload = () => res(window.confetti || null); s.onerror = () => res(null);
      document.head.appendChild(s);
    });
    return confettiP;
  };
  K.confetti = function (el, o) {
    o = o || {};
    if (rm() || !el || !el.getBoundingClientRect) return;
    getConfetti().then(fire => {
      if (!fire) return;
      const r = el.getBoundingClientRect(), c = K.col();
      try {
        fire({ particleCount: o.n || 36, spread: o.spread || 60, startVelocity: o.v || 26, ticks: 120, gravity: 1.1, scalar: .8,
          origin: { x: (r.left + r.width / 2) / innerWidth, y: (r.top + r.height / 2) / innerHeight },
          colors: [c.acc, c.ok, c.warn, c.b].filter(Boolean), disableForReducedMotion: true, zIndex: 50 });
      } catch (e) { }
    });
  };

  /* ---------- CSS (tokens only) ---------- */
  const CSS = `
.uq-pd { background: var(--panel); border: 1px solid var(--line); border-left: 3px solid var(--warn); border-radius: 12px; padding: 16px 18px;
  display: flex; flex-direction: column; gap: 12px; max-width: 72ch }
.uq-pd.done { border-left-color: var(--ok) }
.uq-pd [hidden], .uq-trophy[hidden] { display: none !important }
.uq-pd-head { display: flex; flex-direction: column; gap: 6px }
.uq-chip { display: inline-flex; align-items: center; gap: 5px; align-self: flex-start; font: 600 12px var(--f-mono); letter-spacing: .06em;
  color: var(--warn); background: var(--warnbg); border-radius: 999px; padding: 2px 10px 2px 8px }
.uq-pd.done .uq-chip { color: var(--ok); background: color-mix(in srgb, var(--ok) 14%, var(--panel)) }
.uq-pd-q { margin: 0; font: 600 16.5px/1.6 var(--f-body) }
.uq-opts { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 130px), 1fr)); gap: 8px }
.uq-opt { display: flex; align-items: center; gap: 10px; text-align: left; font: 15px/1.45 var(--f-body); color: var(--ink); background: var(--bg);
  border: 1.5px solid var(--line); border-radius: 9px; padding: 9px 12px; cursor: pointer; transition: border-color .15s, background-color .15s, transform .15s }
.uq-opt:hover:not([aria-disabled="true"]) { border-color: var(--accent); transform: translateY(-1px) }
.uq-opt .uq-l { flex: none; display: grid; place-items: center; width: 24px; height: 24px; border-radius: 6px; font: 600 12.5px var(--f-mono);
  color: var(--soft); border: 1px solid var(--line) }
.uq-opt .uq-tx { flex: 1; min-width: 0 }
.uq-opt[aria-disabled="true"] { cursor: default }
.uq-opt.right, .opt.right { border-color: var(--ok); background: color-mix(in srgb, var(--ok) 14%, var(--panel)) }
.uq-opt.right .uq-l { color: var(--ok); border-color: var(--ok) }
.uq-opt.wrong { border-color: var(--bad); background: color-mix(in srgb, var(--bad) 12%, var(--panel)) }
.uq-opt.wrong .uq-l { color: var(--bad); border-color: var(--bad) }
.uq-opt.dim { opacity: .55 }
.uq-ck { flex: none; fill: none; stroke: var(--ok); stroke-width: 3; stroke-linecap: round; stroke-linejoin: round; margin-left: auto }
.uq-ck path { animation: uq-draw .45s cubic-bezier(.4, 0, .2, 1) .05s both }
.opt.right .uq-ck { vertical-align: -3px; margin-left: 8px }
.uq-opt.right:not(.shown), .opt.right { animation: uq-pop .35s cubic-bezier(.2, .9, .3, 1.4) }
@keyframes uq-draw { from { stroke-dasharray: 1; stroke-dashoffset: 1 } to { stroke-dasharray: 1; stroke-dashoffset: 0 } }
@keyframes uq-pop { 0% { transform: scale(1) } 40% { transform: scale(1.03) } 100% { transform: scale(1) } }
.uq-shake { animation: uq-shake .32s cubic-bezier(.36, .07, .19, .97) both }
@keyframes uq-shake { 20%, 60% { transform: translateX(-5px) } 40%, 80% { transform: translateX(5px) } 0%, 100% { transform: none } }
.uq-hint { margin: 0; font-size: 14.5px; color: var(--ink); border-left: 3px solid var(--bad); padding: 2px 0 2px 12px }
.uq-hint b { color: var(--bad) }
.uq-pd-foot { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 14px }
.uq-skip { display: inline-flex; align-items: center; gap: 6px; color: var(--soft) }
.uq-pd-st { font-size: 14px; color: var(--soft) }
.uq-pd-st b { color: var(--ok) }
.uq-reveal { border-top: 1px dashed var(--line); padding-top: 12px; display: flex; flex-direction: column; gap: 10px }
.uq-reveal.in { animation: uq-rise .45s cubic-bezier(.2, .7, .2, 1) both }
@keyframes uq-rise { from { opacity: .001; transform: translateY(10px) } to { opacity: 1; transform: none } }

.quiz .uq-meter { display: flex; align-items: center; gap: 12px; background: var(--panel); border: 1px solid var(--line); border-radius: 10px; padding: 10px 14px }
.uq-ring { flex: none }
.uq-ring path { fill: none; stroke: var(--line); stroke-width: 5; stroke-linecap: round; transition: stroke .3s }
.uq-ring path.on { stroke: var(--accent) }
.quiz.uq-all .uq-ring path { stroke: var(--ok) }
.uq-meter .uq-num { font: 700 20px/1.1 var(--f-head); font-variant-numeric: tabular-nums; color: var(--ink) }
.uq-meter .uq-num span { font: 500 13px var(--f-mono); color: var(--soft) }
.uq-meter .uq-sub { font-size: 13px; color: var(--soft); line-height: 1.4 }
.quiz.uq-all .uq-meter { border-color: var(--ok); box-shadow: 0 0 0 1px color-mix(in srgb, var(--ok) 30%, transparent) }
.quiz.uq-all .uq-meter .uq-num { color: var(--ok) }
.uq-end { display: flex; align-items: center; gap: 10px }
.uq-end .quiz-state { margin: 0 }
.uq-trophy { display: none; flex: none; place-items: center; width: 36px; height: 36px; border-radius: 50%; color: var(--ok);
  background: color-mix(in srgb, var(--ok) 16%, var(--panel)); border: 1px solid var(--ok) }
.quiz.uq-all .uq-trophy { display: grid; animation: uq-pop .5s cubic-bezier(.2, .9, .3, 1.4) both }
.quiz.uq-all .uq-end { background: color-mix(in srgb, var(--ok) 8%, var(--panel)); border: 1px solid var(--ok); border-radius: 10px; padding: 10px 14px }

.uq-tiles-w { container-type: inline-size; max-width: 100% }
.uq-tiles { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); grid-auto-rows: minmax(118px, auto); grid-auto-flow: dense; gap: 12px }
.uq-tile { --mx: -999px; --my: -999px; --go: 0; position: relative; grid-column: span var(--c, 1); grid-row: span var(--r, 1); min-width: 0;
  display: flex; flex-direction: column; gap: 6px; background: var(--panel); border: 1px solid var(--line); border-radius: 12px; padding: 16px 18px;
  color: var(--ink); text-decoration: none; isolation: isolate; overflow: hidden;
  animation: uq-rise .5s cubic-bezier(.2, .7, .2, 1) calc(var(--i, 0) * 70ms) both }
.uq-tile::before { content: ""; position: absolute; inset: 0; border-radius: inherit; padding: 1.5px; pointer-events: none; z-index: 1;
  background: radial-gradient(240px circle at var(--mx) var(--my), var(--accent), transparent 65%);
  -webkit-mask: linear-gradient(#000 0 0) content-box, linear-gradient(#000 0 0); -webkit-mask-composite: xor;
  mask: linear-gradient(#000 0 0) content-box exclude, linear-gradient(#000 0 0); opacity: var(--go); transition: opacity .25s }
.uq-tile::after { content: ""; position: absolute; inset: 0; z-index: -1; pointer-events: none; opacity: var(--go); transition: opacity .25s;
  background: radial-gradient(320px circle at var(--mx) var(--my), var(--glow), transparent 60%) }
.uq-tile-top { display: flex; align-items: center; justify-content: space-between; gap: 8px }
.uq-tile-ic { display: grid; place-items: center; width: 38px; height: 38px; border-radius: 10px; color: var(--accent); background: var(--tint) }
.uq-tile-n { font: 600 12px var(--f-mono); color: var(--soft); letter-spacing: .06em }
.uq-tile-t { font: 600 16.5px/1.4 var(--f-head); margin: 4px 0 0 }
.uq-tile-x { margin: 0; font-size: 14.5px; line-height: 1.6; color: var(--soft) }
.uq-tile-x b, .uq-tile-x .term { color: var(--ink) }
.uq-tile-stat { margin: 2px 0 0; font: 700 clamp(28px, 4vw, 40px)/1 var(--f-head); color: var(--accent); font-variant-numeric: tabular-nums }
.uq-tile-stat span { font: 600 14px var(--f-mono); color: var(--soft); margin-left: 4px }
.uq-tile.link { border-style: dashed; background: color-mix(in srgb, var(--tint) 55%, var(--panel)); transition: transform .15s, border-color .15s }
.uq-tile.link .uq-tile-ic { color: var(--b); background: var(--panel) }
.uq-tile.link:hover { transform: translateY(-2px); border-color: var(--accent) }
.uq-tile-go { margin-top: auto; display: inline-flex; align-items: center; gap: 6px; font: 600 13.5px var(--f-body); color: var(--accent) }
@container (max-width: 600px) { .uq-tiles { grid-template-columns: minmax(0, 1fr); grid-auto-rows: auto } .uq-tile { grid-column: auto; grid-row: auto } }
@media (max-width: 600px) { .uq-tiles { grid-template-columns: minmax(0, 1fr); grid-auto-rows: auto } .uq-tile { grid-column: auto; grid-row: auto } }
@media (prefers-reduced-motion: reduce) { .uq-tile::before, .uq-tile::after { transition: none } }
`;
  if (typeof document !== 'undefined' && !document.getElementById('uq-css')) {
    const st = document.createElement('style'); st.id = 'uq-css'; st.textContent = CSS; document.head.appendChild(st);
  }

  /* ---------- predict, then reveal ----------
     K.predict(el, {q, options:[html…], answer: index, reveal: html | fn(box), hint: one line, label?: '先猜一猜', onReveal?: fn(correct)})
     Put it right before the demo / figure whose result it asks about. Correct -> check draw-on + confetti, then the reveal.
     Wrong -> shake + one-line hint, pick again. "直接看答案" shows the right option and the reveal without celebration.
     Returns {el, reveal()} — reveal() opens it from code (e.g. when the learner starts the demo anyway). */
  const LET = 'ABCDEFGH';
  K.predict = function (el, o) {
    const id = 'uqp' + (++uid);
    const w = K.h(`<div class="uq-pd" role="group" aria-labelledby="${id}">
      <div class="uq-pd-head"><span class="uq-chip">${icon('bulb', 14)}${o.label || '先猜一猜'}</span><p class="uq-pd-q" id="${id}">${o.q}</p></div>
      <div class="uq-opts"></div>
      <p class="uq-hint" hidden aria-live="polite"></p>
      <div class="uq-pd-foot"><button type="button" class="btn uq-skip">${icon('eye', 15)}直接看答案</button><span class="uq-pd-st" aria-live="polite">先选一个，再看结果。</span></div>
      <div class="uq-reveal" hidden></div></div>`);
    const opts = w.querySelector('.uq-opts'), hint = w.querySelector('.uq-hint'), skip = w.querySelector('.uq-skip'),
      stt = w.querySelector('.uq-pd-st'), rv = w.querySelector('.uq-reveal');
    let done = false, shown = false;
    const btns = o.options.map((t, i) => {
      const b = K.h(`<button type="button" class="uq-opt"><span class="uq-l">${LET[i]}</span><span class="uq-tx">${t}</span></button>`);
      b.addEventListener('click', () => pick(i, b)); opts.appendChild(b); return b;
    });
    const reveal = correct => {
      if (shown) return; shown = true;
      rv.hidden = false;
      if (typeof o.reveal === 'function') o.reveal(rv); else { const r = o.reveal || ''; rv.innerHTML = /^\s*</.test(r) && /^\s*<(p|div|figure|svg|ul|ol|table|section)\b/i.test(r) ? r : `<p>${r}</p>`; }   /* plain/inline reveal text stays one paragraph (the reveal box is a flex column) */
      if (!rm()) rv.classList.add('in');
      if (o.onReveal) o.onReveal(!!correct);
    };
    const finish = (b, correct) => {
      done = true; w.classList.add('done'); skip.hidden = true; if (!correct) hint.hidden = true;
      btns.forEach((x, i) => { x.setAttribute('aria-disabled', 'true'); if (i !== o.answer && !x.classList.contains('wrong')) x.classList.add('dim'); });
      b.classList.add('right'); if (!correct) b.classList.add('shown');
      b.insertAdjacentHTML('beforeend', checkSvg());
    };
    function pick(i, b) {
      if (done || b.classList.contains('wrong')) return;
      if (i === o.answer) {
        hint.hidden = true; finish(b, true);
        stt.innerHTML = '<b>猜对了。</b>结果如下：';
        K.confetti(b); reveal(true);
      } else {
        b.classList.add('wrong'); b.setAttribute('aria-disabled', 'true'); shake(b);
        hint.hidden = false; hint.innerHTML = `<b>不对。</b>${o.hint || '再想想上面讲的内容。'}再选一次。`;
        stt.textContent = '';
      }
    }
    skip.addEventListener('click', () => {
      if (done) return; finish(btns[o.answer], false);
      stt.innerHTML = `答案是 <b>${LET[o.answer]}</b>。`; reveal(false);
    });
    el.appendChild(w);
    return { el: w, reveal: () => { if (!done) skip.click(); } };
  };

  /* ---------- quiz upgrade: wraps kit.js's K.quiz (same signature, same progress / K.markDone behaviour) ---------- */
  const ringSvg = n => {
    const R = 17, C = 22, gap = n > 1 ? 14 : 0, seg = 360 / n;
    const pt = a => { const r = (a - 90) * Math.PI / 180; return `${(C + R * Math.cos(r)).toFixed(2)} ${(C + R * Math.sin(r)).toFixed(2)}`; };
    let s = '';
    for (let k = 0; k < n; k++) {
      const a0 = k * seg + gap / 2, a1 = (k + 1) * seg - gap / 2;
      s += n === 1 ? `<path d="M${pt(0)} A${R} ${R} 0 1 1 ${pt(359.9)}"/>` : `<path d="M${pt(a0)} A${R} ${R} 0 ${a1 - a0 > 180 ? 1 : 0} 1 ${pt(a1)}"/>`;
    }
    return `<svg class="uq-ring" width="44" height="44" viewBox="0 0 44 44" aria-hidden="true">${s}</svg>`;
  };
  const enhanceQuiz = (box, total) => {
    const meter = K.h(`<div class="uq-meter" role="status" aria-live="polite">${ringSvg(total)}<div><div class="uq-num">0<span> / ${total}</span></div>
      <div class="uq-sub">每答对一题，点亮一格</div></div></div>`);
    box.insertBefore(meter, box.firstChild);
    const st = box.querySelector('.quiz-state');
    if (st) {
      const end = K.h(`<div class="uq-end"><span class="uq-trophy">${icon('trophy', 20)}</span></div>`);
      box.insertBefore(end, st); end.appendChild(st);
    }
    const segs = meter.querySelectorAll('.uq-ring path'), num = meter.querySelector('.uq-num'), sub = meter.querySelector('.uq-sub');
    let celebrated = false;
    const update = () => {
      const n = box.querySelectorAll('.q[data-done]').length;
      segs.forEach((p, k) => p.classList.toggle('on', k < n));
      num.innerHTML = `${n}<span> / ${total}</span>`;
      if (n === total) {
        box.classList.add('uq-all'); sub.textContent = '全部答对';
        if (!celebrated) { celebrated = true; K.confetti(box.querySelector('.uq-end') || meter, { n: 90, spread: 80, v: 32 }); }
      }
    };
    /* the option's own listener (kit.js) has already set .right / .wrong when the click bubbles here */
    box.addEventListener('click', e => {
      const b = e.target.closest && e.target.closest('.opt'); if (!b || !box.contains(b)) return;
      b.parentNode.querySelectorAll('.uq-ck').forEach(x => x.remove());
      if (b.classList.contains('right')) { b.insertAdjacentHTML('beforeend', checkSvg()); b.style.animation = 'none'; void b.offsetWidth; b.style.animation = ''; }
      else if (b.classList.contains('wrong')) shake(b);
      update();
    });
    update();
  };
  if (K.quiz && !K.quiz._uq) {
    const orig = K.quiz;
    K.quiz = function (parent, lid, qs) {
      const before = parent.lastElementChild;
      const r = orig.apply(this, arguments);
      const box = parent.lastElementChild;
      if (box && box !== before && box.classList.contains('quiz')) enhanceQuiz(box, qs.length);
      return r;
    };
    K.quiz._uq = true;
  }

  /* ---------- key takeaways: bento tiles ----------
     K.tiles(el, [{icon, title, text, href?, go?, stat?: {v, unit}, span?: [cols, rows]}])
     icon: Tabler name (K.icon / K.ICON_TILE) or a raw '<svg…>' string. href makes a link tile (dashed, "回顾 →", label = go).
     Default spans (3-column grid): 3 tiles = one even row; 4 = wide, 1, 1, wide; otherwise the first tile is wide.
     One column when the grid is narrower than 600 px. The border spotlight follows the pointer (hover devices only). */
  const SPANS = { 1: [[3, 1]], 2: [[2, 1], [1, 1]], 3: [[1, 1], [1, 1], [1, 1]], 4: [[2, 1], [1, 1], [1, 1], [2, 1]] };   // 3 tiles = one even row (the wide/tall/wide bento left a tall, mostly empty tile)
  K.tiles = function (el, items) {
    const pat = SPANS[items.length];
    let k = 0;
    const html = items.map((t, i) => {
      const sp = t.span || (pat ? pat[i] : i === 0 ? [2, 1] : [1, 1]);
      const link = !!t.href, tag = link ? 'a' : 'div';
      const num = link ? '' : `<span class="uq-tile-n">${String(++k).padStart(2, '0')}</span>`;
      const stat = t.stat ? `<p class="uq-tile-stat"><b class="uq-sv">${t.stat.v}</b><span>${t.stat.unit || ''}</span></p>` : '';
      return `<${tag} class="uq-tile${link ? ' link' : ''}" style="--c:${sp[0]};--r:${sp[1]};--i:${i}"${link ? ` href="${t.href}"` : ''}>
        <div class="uq-tile-top"><span class="uq-tile-ic">${icon(t.icon || (link ? 'arrow-back-up' : 'bulb'), 22)}</span>${num}</div>
        ${stat}<h3 class="uq-tile-t">${t.title}</h3>${t.text ? `<p class="uq-tile-x">${t.text}</p>` : ''}
        ${link ? `<span class="uq-tile-go">${t.go || '回去看看'}${icon('arrow-right', 16)}</span>` : ''}</${tag}>`;
    }).join('');
    const w = K.h(`<div class="uq-tiles-w"><div class="uq-tiles">${html}</div></div>`);
    const grid = w.firstElementChild, tiles = [...grid.children];
    const hover = window.matchMedia ? matchMedia('(hover: hover) and (pointer: fine)').matches : true;
    if (hover) {
      let raf = 0, px = 0, py = 0;
      const paint = () => {
        raf = 0;
        tiles.forEach(t => { const r = t.getBoundingClientRect(); t.style.setProperty('--mx', (px - r.left) + 'px'); t.style.setProperty('--my', (py - r.top) + 'px'); });
      };
      grid.addEventListener('pointermove', e => { px = e.clientX; py = e.clientY; if (!raf) raf = requestAnimationFrame(paint); });
      grid.addEventListener('pointerenter', () => tiles.forEach(t => t.style.setProperty('--go', 1)));
      grid.addEventListener('pointerleave', () => tiles.forEach(t => t.style.setProperty('--go', 0)));
    }
    if (K.count && K.onVisible && !rm()) w.querySelectorAll('.uq-sv').forEach(b => {
      const v = parseFloat(b.textContent); if (isFinite(v)) K.onVisible(b, () => K.count(b, v), { once: true });
    });
    el.appendChild(w);
    return w;
  };
})();
