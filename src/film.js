/* Film tour engine: every chapter is a click-paced tour of scenes (FILM_GUIDE.md is the author's manual).

   K.film(spec)                 register a chapter (src/films/cN.js calls it; nothing is shown until the route opens it)
   K.film.mount(id, ref)        open chapter id at scene ref (index or scene id) full-viewport; returns the controller
   K.film.current               the open controller {id, spec, go(ref, instant), index(), destroy()} or null
   K.film.find(spec, ref)       scene index of ref (number, numeric string or scene id); -1 if none
   K.film.ro(k, v, d, u, c, f, live)   a readout row for scene.read (label, value, decimals, unit, colour, formula text, live fn)
   K.FILMS                      the registered specs by id
   K.film.onScene(id, i, n)     optional hook (set by the shell): called on every scene change (app.js remembers "继续上次")
   Optional spec fields (course intro): label ('序章' instead of "第 N 章"), skip {t, href} (a header link, e.g. 跳过序章);
   scene fields: btns [{t, href, pri}] on an end scene (its own buttons), chipColsPhone (chip columns on phones).

   The learner sets the pace: click / tap / → / Space / PageDown / Enter = next (a click during an animation first finishes
   it); ← / PageUp = back (previous scene in its final state); swipe on touch; A = autoplay (opt-in, stops at quiz and demo
   scenes); F = fullscreen; Esc closes a drawer.  Deep link #c3-7 = scene 7 (0-based; #c3 = scene 0); #c3-<scene id> works too.
   Jumps: to a later scene (deep link, hash change, 目录, @{id}, progress bar, End) = its start (timed beats play, click beats
   wait); to an earlier scene (←, Home, jump back) = its final state.  ?end: every scene opens in its final state; ?nogl: 2D stage.
   Figures size from their own viewBox and pan when their text would be < 11 px (fitFig); 3D state keys part / explode.
   Reduced motion: every beat lands in its final state at once, no kinetic type, no camera flights.
   One shared stage per open film: K.stage3d (src/stage3d.js) or, without WebGL, K.stage2d (src/stage2d.js). */
(function () {
  const PI = Math.PI;
  const RMQ = window.matchMedia ? window.matchMedia('(prefers-reduced-motion: reduce)') : { matches: false };
  const RM = () => RMQ.matches || /[?&]rm\b/.test(location.search);
  const fx = (v, d) => (+v).toFixed(d);
  const esc = s => String(s == null ? '' : s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const CV = { acc: 'var(--accent)', b: 'var(--b)', warn: 'var(--warn)', bad: 'var(--bad)', ink: 'var(--ink)', ok: 'var(--ok)', soft: 'var(--soft)' };
  const HOLD = { quiz: 1, demo: 1 };
  const END = () => /[?&]end\b/.test(location.search);   // preview flag: every scene opens in its final state   // scenes that a background click does not leave (the learner works inside them)

  K.FILMS = {};
  K.film = function (spec) {
    spec.scenes.forEach((s, i) => { s.i = i; s.type = s.type || (s.rw ? 'rewrite' : s.think ? 'pause' : 'talk'); });
    /* sections: a scene with sec starts one; the index scene and the progress bar group by them */
    let cur = null; spec.sections = [];
    spec.scenes.forEach(s => { if (s.sec) { cur = { t: s.sec, start: s.i, scenes: [] }; spec.sections.push(cur); } if (!cur) { cur = { t: '开始', start: 0, scenes: [] }; spec.sections.push(cur); } cur.scenes.push(s.i); s.secI = spec.sections.length - 1; });
    spec.quizzes = spec.scenes.filter(s => s.type === 'quiz').map(s => s.i);
    spec._q = spec._q || {};
    K.FILMS[spec.id] = spec;
    return spec;
  };
  K.film.ro = (k, v, d, u, c, f, live) => ({ k, v, d, u, c, f, live });
  /* body "up" axis (the thrust direction) in the author frame [forward, right, up] for a state's roll / pitch / yaw */
  K.film.up = s => {
    const r = K.rad(s.roll || 0), p = K.rad(s.pitch || 0), y = -K.rad(s.yaw || 0);
    /* three.js 'YZX' Euler: R = Ry(y) Rz(p) Rx(r); up = R [0, 1, 0] in the three frame (X forward, Y up, Z right) */
    const a = [-Math.sin(p) * Math.cos(r), Math.cos(p) * Math.cos(r), Math.sin(r)];          // Rz(p) Rx(r) [0, 1, 0]
    return [Math.cos(y) * a[0] + Math.sin(y) * a[2], -Math.sin(y) * a[0] + Math.cos(y) * a[2], a[1]];
  };
  K.film.find = (spec, ref) => {
    if (ref == null || ref === '') return 0;
    if (/^\d+$/.test(String(ref))) return +ref < spec.scenes.length ? +ref : -1;
    return spec.scenes.findIndex(s => s.id === ref);
  };
  K.film.current = null;

  /* ------------------------------------------------------------ CSS ------------------------------------------------------------ */
  const CSS = `
.flm{position:fixed;inset:0;z-index:1000;background:var(--bg);color:var(--ink);overflow:hidden;font-family:var(--f-body);touch-action:pan-y;--tx-l:max(40px,5vw);--tx-w:min(44vw,620px)}
.flm.idle{cursor:none}
.flm-stage{position:absolute;inset:0}
.flm-stage .stg-cv,.flm-stage .stg-2d{position:absolute;inset:0;width:100%;height:100%;display:block;transition:opacity .28s,filter .4s}
.flm.cutting .flm-stage{opacity:0;transition:none}
.flm-stage{transition:opacity .28s}
.flm-bg{position:absolute;inset:0;pointer-events:none;background:radial-gradient(60% 50% at 72% 8%,color-mix(in oklab,var(--accent) 16%,transparent),transparent 70%),radial-gradient(50% 45% at 92% 80%,color-mix(in oklab,var(--b) 12%,transparent),transparent 70%)}
.flm-bg::after{content:"";position:absolute;inset:0;background-image:linear-gradient(var(--grid) 1px,transparent 1px),linear-gradient(90deg,var(--grid) 1px,transparent 1px);background-size:40px 40px;-webkit-mask-image:radial-gradient(ellipse 70% 60% at 70% 30%,#000 20%,transparent 75%);mask-image:radial-gradient(ellipse 70% 60% at 70% 30%,#000 20%,transparent 75%);opacity:.8}
.flm-dim{position:absolute;inset:0;pointer-events:none;background:color-mix(in oklab,var(--bg) 82%,transparent);opacity:0;transition:opacity .45s}
.flm.dimst .flm-dim{opacity:1}
.flm.dimst .flm-stage .stg-cv,.flm.dimst .flm-stage .stg-2d{filter:blur(3px) saturate(.7)}
.flm-vig{position:absolute;inset:0;pointer-events:none;background:radial-gradient(ellipse 120% 95% at 60% 45%,transparent 55%,rgba(0,0,0,.32) 100%)}
.flm-grain{position:absolute;inset:-50%;pointer-events:none;opacity:.05;mix-blend-mode:overlay;background-image:url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='160' height='160'%3E%3Cfilter id='n'%3E%3CfeTurbulence type='fractalNoise' baseFrequency='.9' numOctaves='2' stitchTiles='stitch'/%3E%3C/filter%3E%3Crect width='100%25' height='100%25' filter='url(%23n)'/%3E%3C/svg%3E");animation:flmGrain 1s steps(4) infinite}
@keyframes flmGrain{0%{transform:translate(0,0)}25%{transform:translate(-3%,2%)}50%{transform:translate(2%,-3%)}75%{transform:translate(-2%,-1%)}}
.flm-scrim{position:absolute;pointer-events:none;inset:0 auto 0 0;width:62%;background:linear-gradient(90deg,color-mix(in oklab,var(--bg) 90%,transparent) 0%,color-mix(in oklab,var(--bg) 70%,transparent) 55%,transparent 100%)}
/* text column */
.flm-text{position:absolute;left:var(--tx-l);top:50%;transform:translateY(-46%);width:var(--tx-w);display:flex;flex-direction:column;gap:14px;max-height:calc(100% - 150px);overflow-y:auto;scrollbar-width:thin;padding:4px 6px 4px 2px;overscroll-behavior:contain}
.flm-text > *{flex-shrink:0;animation:flmUp .5s cubic-bezier(.16,1,.3,1) both;animation-delay:calc(var(--k,0) * 50ms + 40ms)}
@keyframes flmUp{from{opacity:0;transform:translateY(12px)}to{opacity:1;transform:none}}
.flm.fk-fig[data-type="demo"]{--tx-w:min(32vw,460px)}
.flm.fk-page .flm-text{width:min(86vw,980px);left:50%;transform:translate(-50%,-46%)}
.flm-kick{font:600 12.5px var(--f-mono);letter-spacing:.14em;color:var(--soft);margin:0;text-transform:uppercase;display:flex;align-items:center;gap:8px}
.flm-kick::before{content:"";width:18px;height:2px;border-radius:1px;background:var(--accent)}
.flm-say{font:800 clamp(26px,2vw + 13px,54px)/1.24 var(--f-disp);letter-spacing:-.02em;margin:0;color:var(--ink);text-wrap:balance}
.flm-say.sm{font-size:clamp(22px,1.2vw + 13px,34px);line-height:1.35}
.flm-say .g{display:inline-block;animation:flmRise .7s cubic-bezier(.16,1,.3,1) both;animation-delay:calc(var(--i) * var(--st,22ms))}
.flm-say .m{display:inline-block;overflow:hidden;vertical-align:bottom;padding-bottom:.08em;margin-bottom:-.08em}
@keyframes flmRise{from{transform:translateY(105%);opacity:0}to{transform:none;opacity:1}}
.flm-sub,.flm-sub2{font-size:clamp(15px,.45vw + 12.5px,19px);line-height:1.7;color:var(--soft);margin:0;max-width:36em}
.flm-sub b,.flm-sub2 b,.flm-task b{color:var(--ink)}
.flm-sub a,.flm-task a{color:var(--accent)}
.flm-cap{font-size:clamp(15.5px,.4vw + 13px,19px);line-height:1.65;color:var(--ink);margin:0;border-left:3px solid var(--accent);padding:2px 0 2px 12px;min-height:3.3em}
.flm-ref{all:unset;cursor:pointer;color:var(--accent);text-decoration:underline;text-underline-offset:3px;white-space:nowrap}
.flm-ref:hover{color:var(--ink)}
.flm-note{font-size:13.5px;color:var(--soft);margin:0;font-style:italic}
.flm .later{opacity:0;transform:translateY(10px);transition:opacity .5s,transform .5s cubic-bezier(.16,1,.3,1)}
.flm .later.on{opacity:1;transform:none}
/* readouts */
.flm-read{display:flex;flex-direction:column;gap:6px;margin:2px 0 0}
.flm-ro{display:flex;align-items:baseline;flex-wrap:wrap;gap:4px 10px;font-size:15px;color:var(--soft)}
.flm-ro i{font-style:normal;display:inline-flex;align-items:center;gap:7px;min-width:5.2em;color:var(--ink)}
.flm-ro i::before{content:"";width:12px;height:12px;border-radius:3px;background:var(--c);flex:none}
.flm-ro i sub,.flm-ro i sup{font-size:.72em;line-height:0}
.flm-ro .f{font:400 14px var(--f-mono)}
.flm-ro b{font:600 clamp(22px,1.2vw + 14px,34px)/1.1 var(--f-mono);color:var(--c);font-variant-numeric:tabular-nums}
.flm-ro u{text-decoration:none;font:500 15px var(--f-mono);color:var(--soft)}
.flm-barw{display:flex;flex-direction:column;gap:4px;max-width:440px}
.flm-bar{position:relative;height:16px;border-radius:8px;background:color-mix(in oklab,var(--line) 70%,transparent);overflow:hidden}
.flm-bar span{position:absolute;inset:0 auto 0 0;background:linear-gradient(90deg,color-mix(in oklab,var(--accent) 70%,var(--b)),var(--accent));border-radius:8px;transform-origin:left;transition:transform 1s cubic-bezier(.16,1,.3,1)}
.flm-barw:not(.on) .flm-bar span{transform:scaleX(0)}
.flm-barl{position:relative;height:18px;font:500 12.5px var(--f-mono);color:var(--soft)}.flm-barl span{position:absolute;top:0;white-space:nowrap}
/* rewrite */
.flm-rw{display:flex;flex-direction:column;gap:10px}
.flm-rw .ln{position:relative;font:800 clamp(24px,1.7vw + 13px,46px)/1.3 var(--f-disp);letter-spacing:-.015em;margin:0;color:var(--ink)}
.flm-rw .tag{display:inline-block;font:600 12px var(--f-mono);letter-spacing:.06em;padding:2px 8px;border-radius:4px;margin-bottom:6px;vertical-align:middle}
.flm-rw .w .tag{background:var(--line);color:var(--soft)}
.flm-rw .w.x .tag{background:var(--bad);color:var(--panel)}
.flm-rw .w .tx{position:relative;transition:color .5s}
.flm-rw .w.x .tx{color:var(--soft)}
/* the strike-through: one bar per line of the struck statement (layStrike measures the lines), drawn line after line */
.flm-rw .w .sk{position:absolute;height:.09em;min-height:3px;margin-top:-.045em;border-radius:2px;background:var(--bad);transform:scaleX(0);transform-origin:left;transition:transform .45s cubic-bezier(.65,0,.35,1);transition-delay:var(--d,0s);pointer-events:none}
.flm-rw .w.x .sk{transform:scaleX(1)}
.flm-rw .w.x .sk.now{transition:none}
.flm-rw .r{color:var(--accent)}
.flm-rw .r .tag{background:var(--accent);color:var(--panel)}
.flm-rw .r:not(.on){visibility:hidden}
.flm-caret{display:inline-block;width:.08em;min-width:2px;height:1em;background:var(--accent);vertical-align:-.12em;margin-left:2px;animation:flmBlink .9s steps(2) infinite}
@keyframes flmBlink{50%{opacity:0}}
/* pause */
.flm-think{border:1.5px dashed var(--line);border-radius:12px;padding:12px 16px;font-size:16px;line-height:1.65;color:var(--soft)}
.flm-think .q{font:600 13px var(--f-mono);color:var(--warn)}
.flm-think .a{display:none;color:var(--ink)}
.flm-think.on{border-style:solid;border-color:var(--accent);background:color-mix(in oklab,var(--accent) 9%,transparent);box-shadow:var(--e1)}
.flm-think.on .a{display:block}.flm-think.on .q{display:none}
.flm-think .a b{display:block;font:700 clamp(19px,1vw + 13px,27px)/1.35 var(--f-body);color:var(--accent);margin-bottom:4px}
/* chips (mixing summary, degrees of freedom, …) */
.flm-chips{display:grid;grid-template-columns:repeat(var(--cols,4),minmax(0,1fr));gap:6px;max-width:480px}
.flm-chips div{border:1.5px solid var(--line);border-radius:8px;padding:6px 8px;font-size:13.5px;line-height:1.4;color:var(--soft);background:color-mix(in oklab,var(--panel) 70%,transparent);transition:all .35s}
.flm-chips div b{display:block;font:600 14px var(--f-body);color:var(--ink)}
.flm-chips div.on{border-color:var(--accent);color:var(--ink);background:color-mix(in oklab,var(--accent) 14%,transparent);box-shadow:0 0 0 1px var(--accent),0 6px 20px -10px var(--glow2)}
.flm-chips div.no{border-color:var(--warn)}.flm-chips div.no span{color:var(--warn)}
.flm-chips s{color:var(--bad)}.flm-chips em{font-style:normal;color:var(--accent)}
/* numbered list (take-aways) */
.flm-list{display:flex;flex-direction:column;gap:10px;margin:0;padding:0;list-style:none;counter-reset:k}
.flm-list li{counter-increment:k;display:flex;gap:12px;align-items:baseline;font-size:clamp(16px,.6vw + 12px,21px);line-height:1.5;margin:0}
.flm-list li::before{content:counter(k);font:700 15px var(--f-mono);color:var(--panel);background:var(--accent);border-radius:50%;width:26px;height:26px;display:inline-grid;place-items:center;flex:none;transform:translateY(2px)}
/* formula */
.flm-tex{background:color-mix(in oklab,var(--panel) 88%,transparent);border:1px solid var(--hair);border-radius:12px;padding:12px 16px;box-shadow:var(--e1);overflow-x:auto;font-size:clamp(15px,.5vw + 12px,19px)}
.flm-tex .tex-d{margin:4px 0}
.flm-sym{display:grid;grid-template-columns:auto minmax(0,1fr);gap:6px 14px;margin:0;font-size:15px;line-height:1.55;align-items:baseline}
.flm-sym dt{font:600 16px var(--f-mono);color:var(--ink);white-space:nowrap;text-align:right}
.flm-sym dd{margin:0;color:var(--soft)}
/* KaTeX arrives from a CDN: its plain-text stand-ins stay invisible (they keep their space) until it is there, or for
   1.5 s at most (.texslow: CDN slow or blocked -> the readable fallback shows); typeset formulas fade in */
.flm:not(.texslow) .tex-wait{opacity:0}
/* KaTeX draws root signs, long arrows and braces as inline SVG sized by its own CSS: keep every generic "svg" rule of the
   page and of the figure plate (width 100 %, height auto) off them, or \\sqrt loses its sign */
.flm .katex svg{width:100%;height:inherit;max-width:none;max-height:none;display:block}
.flm-text .katex,.flm-drawer .katex,.flm-text math{animation:flmFade .35s ease-out both}
@keyframes flmFade{from{opacity:0}to{opacity:1}}
/* quiz */
.flm-q{font:700 clamp(19px,.9vw + 13px,27px)/1.45 var(--f-body);margin:0;text-wrap:pretty}
.flm-opts{display:flex;flex-direction:column;gap:8px}
.flm-opt{display:grid;grid-template-columns:30px minmax(0,1fr);gap:10px;align-items:start;text-align:left;font:16px/1.5 var(--f-body);color:var(--ink);background:color-mix(in oklab,var(--panel) 88%,transparent);border:1.5px solid var(--hair);border-radius:12px;padding:10px 14px;cursor:pointer;transition:border-color .2s,background .2s,transform .2s}
.flm-opt:hover{border-color:var(--accent)}
.flm-opt i{font:700 13px var(--f-mono);font-style:normal;width:26px;height:26px;border-radius:50%;display:grid;place-items:center;border:1.5px solid var(--line);color:var(--soft)}
.flm-opt.right{border-color:var(--ok);background:color-mix(in oklab,var(--ok) 16%,var(--panel))}
.flm-opt.right i{background:var(--ok);border-color:var(--ok);color:var(--panel)}
.flm-opt.wrong{border-color:var(--bad);background:color-mix(in oklab,var(--bad) 12%,var(--panel));animation:flmShake .4s}
.flm-opt.wrong i{background:var(--bad);border-color:var(--bad);color:var(--panel)}
@keyframes flmShake{20%,60%{transform:translateX(-5px)}40%,80%{transform:translateX(5px)}}
.flm-fb{font-size:15.5px;line-height:1.7;color:var(--soft);border-radius:12px;padding:10px 14px;border:1px solid var(--hair);background:color-mix(in oklab,var(--panel) 80%,transparent)}
.flm-fb[hidden]{display:none}
.flm-fb.ok{border-color:var(--ok)}.flm-fb.bad{border-color:var(--bad)}
.flm-fb b.okt{color:var(--ok)}.flm-fb b.badt{color:var(--bad)}
.flm-qp{display:flex;align-items:center;gap:8px;font:600 13px var(--f-mono);color:var(--soft)}
.flm-qp span{width:22px;height:6px;border-radius:3px;background:color-mix(in oklab,var(--soft) 30%,transparent)}
.flm-qp span.ok{background:var(--ok)}.flm-qp span.cur{outline:1.5px solid var(--accent);outline-offset:1px}
.flm-done{color:var(--ok);font-weight:600}
/* demo */
.flm-task{font-size:15px;line-height:1.7;border-left:3px solid var(--warn);padding:4px 0 4px 14px;margin:0}
.flm-task::before{content:"试一试";display:inline-block;font:600 12px var(--f-mono);letter-spacing:.06em;color:var(--panel);background:var(--warn);border-radius:4px;padding:1px 8px;margin-right:8px}
.flm-task ol{margin:6px 0 0;padding-left:1.3em}
.flm-w{display:flex;flex-direction:column;gap:12px;cursor:auto;user-select:text;-webkit-user-select:text}
.flm-w .demo{box-shadow:var(--e2)}
.flm-wok{font:600 14px var(--f-body);color:var(--ok)}
/* figure plate */
.flm-plate{position:absolute;left:calc(var(--tx-l) + var(--tx-w) + 3vw);right:max(24px,3vw);top:72px;bottom:72px;display:flex;align-items:center;justify-content:center;pointer-events:none}
.flm-plate > *{pointer-events:auto}
.flm-plate:empty{display:none}
.flm-fig{margin:0;max-width:100%;max-height:100%;display:flex;flex-direction:column;gap:10px;background:color-mix(in oklab,var(--panel) 84%,transparent);border:1px solid var(--hair);border-radius:16px;padding:16px;box-shadow:var(--e2);overflow:auto;animation:flmFig .6s cubic-bezier(.16,1,.3,1) both;box-sizing:border-box}
.flm-fig svg,.flm-fig img{width:100%;height:auto;display:block;max-height:calc(100vh - 230px)}
.flm-fig img{object-fit:contain;background:#fff;border-radius:8px;padding:6px}
.flm-fig figcaption{font-size:14px;line-height:1.6;color:var(--soft);flex-shrink:0}
/* figure media box: the engine sizes .flm-figi from the figure's own viewBox (fitFig); .flm-figm pans when the figure is
   shown larger than the plate to keep its text legible (smallest text >= 11 px) */
.flm-figm{position:relative;max-width:100%;min-height:0;overflow:auto;overscroll-behavior:contain;scrollbar-width:thin;flex:0 1 auto;border-radius:6px}
.flm-figi{margin:0 auto}
.flm-figi.sized > svg{width:100%!important;height:auto!important;max-width:none!important;max-height:none!important}
.flm-figm.pan{touch-action:pan-x pan-y;cursor:grab;-webkit-mask-image:linear-gradient(90deg,#000 calc(100% - 22px),transparent);mask-image:linear-gradient(90deg,#000 calc(100% - 22px),transparent)}
.flm-figm.pan.end{-webkit-mask-image:none;mask-image:none}
.flm-pan{align-self:center;font:600 12px var(--f-body);color:var(--accent);border:1px solid var(--hair);background:var(--panel);border-radius:999px;padding:2px 10px;pointer-events:none;transition:opacity .4s;flex-shrink:0}
.flm-pan.off{opacity:0}
.flm-plate .flm-w{width:100%;max-height:100%;overflow:auto;padding:2px}
/* demo widgets on phones: an SVG figure whose text would show below 11 px is drawn at the legible size and pans (wPan) */
.flm-w .flm-wpan{display:block;width:100%;min-width:0;max-width:100%}
.flm-w .flm-wpan > svg{max-width:none}
.flm-w .flm-pan{margin-top:-2px}
@keyframes flmFig{from{opacity:0;transform:translateY(14px) scale(.98)}to{opacity:1;transform:none}}
.flm-fig .fp{transition:opacity .3s,filter .3s}
.flm-fig .fp.dim{opacity:.35;filter:saturate(.3)}
.flm-fig .fp.hl{filter:drop-shadow(0 0 6px color-mix(in oklab,var(--accent) 60%,transparent))}
/* index / end */
.flm-idx{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px}
.flm-idx section{background:color-mix(in oklab,var(--panel) 86%,transparent);border:1px solid var(--hair);border-radius:14px;padding:12px 14px;box-shadow:var(--e1)}
.flm-idx h3{font:700 15px var(--f-body);margin:0 0 6px;color:var(--ink)}
.flm-idx ol{list-style:none;margin:0;padding:0;display:flex;flex-direction:column;gap:2px}
.flm-idx li{margin:0}
.flm-idx button{all:unset;cursor:pointer;display:grid;grid-template-columns:28px minmax(0,1fr);gap:6px;font-size:14px;line-height:1.45;color:var(--soft);padding:3px 6px;border-radius:6px;width:calc(100% - 12px)}
.flm-idx button:hover,.flm-idx button:focus-visible{background:color-mix(in oklab,var(--accent) 12%,transparent);color:var(--ink)}
.flm-idx button span{font:600 12px var(--f-mono);color:var(--accent);padding-top:2px}
.flm-idx button.cur{color:var(--ink);background:color-mix(in oklab,var(--accent) 10%,transparent)}
.flm-next{display:flex;flex-direction:column;gap:2px;border:1px solid var(--hair);border-radius:14px;padding:12px 16px;background:color-mix(in oklab,var(--panel) 86%,transparent);box-shadow:var(--e1);text-decoration:none;color:var(--ink);max-width:460px}
.flm-next small{font:600 12px var(--f-mono);color:var(--soft);letter-spacing:.08em}
.flm-next b{font:700 18px var(--f-body)}
.flm-next em{font-style:normal;font-size:13px;color:var(--warn)}
a.flm-next:hover{border-color:var(--accent)}
.flm-btns{display:flex;flex-wrap:wrap;gap:10px}
.flm-btn{font:600 15px var(--f-body);border-radius:10px;padding:10px 16px;border:1.5px solid var(--line);background:var(--panel);color:var(--ink);cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:8px;line-height:1.3}
.flm-btn.pri{background:var(--accent);border-color:var(--accent);color:var(--panel);box-shadow:0 8px 28px -10px var(--accent)}
.flm-btn:hover{border-color:var(--accent)}
.flm-more{display:flex;flex-wrap:wrap;gap:8px}
.flm-more button{font:500 13.5px var(--f-body);border:1px dashed color-mix(in oklab,var(--accent) 55%,var(--line));background:color-mix(in oklab,var(--panel) 70%,transparent);color:var(--accent);border-radius:999px;padding:5px 12px;cursor:pointer;display:inline-flex;gap:6px;align-items:center}
.flm-more button:hover{border-style:solid}
.flm :focus-visible{outline:2px solid var(--accent);outline-offset:2px}
/* chrome: compact frosted header + bottom bar */
.flm-top{position:absolute;left:0;right:0;top:0;height:52px;display:flex;align-items:center;gap:12px;padding:0 max(16px,2.4vw);background:color-mix(in oklab,var(--bg) 62%,transparent);-webkit-backdrop-filter:blur(14px) saturate(1.4);backdrop-filter:blur(14px) saturate(1.4);border-bottom:1px solid var(--hair);z-index:5}
.flm-home{display:inline-flex;align-items:center;gap:8px;text-decoration:none;color:var(--ink);font:700 14px var(--f-body);white-space:nowrap;min-width:0}
.flm-home .mk{color:var(--accent);flex:none}
.flm-home .tt{overflow:hidden;text-overflow:ellipsis;max-width:26vw}
.flm-home .sc{color:var(--soft);font-weight:500}
.flm-prog{flex:1;display:flex;gap:3px;min-width:60px}
.flm-prog button{flex:1;height:18px;border:0;padding:7px 0;background:none;cursor:pointer;min-width:0}
.flm-prog button.s0{margin-left:7px}
.flm-prog button::before{content:"";display:block;height:4px;border-radius:2px;background:color-mix(in oklab,var(--soft) 30%,transparent);transition:background .3s}
.flm-prog button.past::before{background:color-mix(in oklab,var(--accent) 55%,transparent)}
.flm-prog button.qok::before{background:var(--ok)}
.flm-prog button[aria-current="step"]::before{background:var(--accent);box-shadow:0 0 8px var(--accent)}
.flm-cnt{font:600 13px var(--f-mono);color:var(--soft);white-space:nowrap}
.flm-tb{border:1px solid var(--hair);background:color-mix(in oklab,var(--panel) 75%,transparent);color:var(--ink);border-radius:8px;font:500 13px var(--f-body);padding:5px 10px;cursor:pointer;white-space:nowrap;display:inline-flex;align-items:center;gap:6px}
.flm-tb:hover{border-color:var(--accent)}
.flm-skip{text-decoration:none;font-weight:600;color:var(--accent);border-color:color-mix(in oklab,var(--accent) 55%,var(--hair))}
.flm-tb[aria-pressed="true"]{border-color:var(--accent);color:var(--accent)}
.flm-bar2{position:absolute;left:max(16px,2.4vw);right:max(16px,2.4vw);bottom:max(14px,env(safe-area-inset-bottom));display:flex;gap:8px;align-items:center;justify-content:flex-end;pointer-events:none;z-index:4}
.flm-bar2 > *{pointer-events:auto}
.flm-keys{font:500 12px var(--f-mono);color:var(--soft);opacity:.8;margin-right:auto;pointer-events:none}
.flm-nb{border:1px solid var(--hair);background:color-mix(in oklab,var(--panel) 80%,transparent);color:var(--ink);border-radius:999px;font:600 14px var(--f-body);padding:8px 14px;cursor:pointer;-webkit-backdrop-filter:blur(8px);backdrop-filter:blur(8px)}
.flm-nb:hover{border-color:var(--accent)}
.flm-nb.go{background:var(--accent);border-color:var(--accent);color:var(--panel);padding:9px 20px;box-shadow:0 8px 26px -12px var(--accent)}
.flm-nb.go.play{opacity:.55}
.flm-nb.go.wait{animation:flmPulse 2.2s ease-in-out infinite}
@keyframes flmPulse{50%{box-shadow:0 0 0 6px color-mix(in oklab,var(--accent) 25%,transparent)}}
.flm-nb[hidden]{display:none}
.flm-leg{position:absolute;right:max(16px,2.4vw);bottom:70px;display:flex;flex-direction:column;align-items:flex-end;gap:4px;pointer-events:none;z-index:3}
.flm-leg span{font-size:13px;color:var(--ink);background:color-mix(in oklab,var(--panel) 78%,transparent);border-radius:6px;padding:2px 8px;display:inline-flex;gap:6px;align-items:center}
.flm-leg span::before{content:"";width:16px;height:4px;border-radius:2px;background:var(--c)}
.flm-toast{position:absolute;left:50%;top:64px;transform:translateX(-50%);background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:6px 14px;font-size:14px;opacity:0;transition:opacity .3s;pointer-events:none;z-index:9;box-shadow:var(--e1)}
.flm-toast.on{opacity:1}
.flm-fbk{position:absolute;left:50%;bottom:64px;transform:translateX(-50%);font-size:12.5px;color:var(--soft);white-space:nowrap}
.flm-more-ind{position:sticky;bottom:-4px;align-self:center;font:600 12px var(--f-body);color:var(--accent);background:var(--panel);border:1px solid var(--hair);border-radius:999px;padding:2px 10px;pointer-events:none;animation:none!important;opacity:0;transition:opacity .3s}
.flm-text.ovf .flm-more-ind{opacity:1}
/* focus frame "看这里" */
.flm-focus{position:absolute;left:0;top:0;width:10px;height:10px;pointer-events:none;border:1.5px solid var(--accent);border-radius:6px;opacity:0;transition:opacity .25s;z-index:3;filter:drop-shadow(0 0 6px var(--glow2))}
.flm-focus.on{opacity:1}
.flm-focus i{position:absolute;width:8px;height:8px;background:var(--panel);border:1.5px solid var(--accent);border-radius:2px}
.flm-focus i:nth-child(1){left:-5px;top:-5px}.flm-focus i:nth-child(2){right:-5px;top:-5px}.flm-focus i:nth-child(3){left:-5px;bottom:-5px}.flm-focus i:nth-child(4){right:-5px;bottom:-5px}
.flm-focus span{position:absolute;left:-1px;bottom:calc(100% + 8px);font:600 12.5px var(--f-mono);color:var(--panel);background:var(--accent);border-radius:5px;padding:2px 8px;white-space:nowrap}
.flm-focus.below span{bottom:auto;top:calc(100% + 8px)}
/* drawer */
.flm-drawer{position:absolute;top:0;right:0;bottom:0;width:min(560px,94vw);background:color-mix(in oklab,var(--panel) 94%,transparent);-webkit-backdrop-filter:blur(16px);backdrop-filter:blur(16px);border-left:1px solid var(--hair);box-shadow:-30px 0 60px -30px rgba(0,0,0,.5);transform:translateX(105%);transition:transform .35s cubic-bezier(.16,1,.3,1);z-index:8;display:flex;flex-direction:column;cursor:auto;user-select:text;-webkit-user-select:text}
.flm.drawer-open .flm-drawer{transform:none}
.flm-drawer header{display:flex;align-items:center;gap:10px;padding:14px 18px;border-bottom:1px solid var(--hair)}
.flm-drawer header h2{font:700 17px var(--f-body);margin:0;flex:1}
.flm-drawer header h2::before{display:none}
.flm-drawer .body{padding:16px 18px 40px;overflow-y:auto;display:flex;flex-direction:column;gap:12px;font-size:15px;line-height:1.75}
.flm-drawer .body img{max-width:100%;height:auto;background:#fff;border-radius:8px;padding:6px}
.flm-drawer .body .svgfig{background:transparent}
.flm-shade{position:absolute;inset:0;background:rgba(0,0,0,.28);opacity:0;pointer-events:none;transition:opacity .3s;z-index:7}
.flm.drawer-open .flm-shade{opacity:1;pointer-events:auto}
/* phones and portrait windows */
@media (max-width:760px),(max-aspect-ratio:1/1){
  .flm{--tx-l:16px;--tx-w:auto}
  .flm-scrim{inset:auto 0 0 0;width:auto;height:68%;background:linear-gradient(0deg,color-mix(in oklab,var(--bg) 95%,transparent) 0%,color-mix(in oklab,var(--bg) 84%,transparent) 62%,transparent 100%)}
  .flm-text{left:16px;right:16px;width:auto;top:auto;bottom:62px;transform:none;max-height:56%;gap:10px}
  .flm.fk-page .flm-text{left:16px;right:16px;width:auto;transform:none;top:60px;bottom:62px;max-height:none}
  .flm.tall .flm-text{top:36%;max-height:none;background:color-mix(in oklab,var(--bg) 88%,transparent);border-radius:14px 14px 0 0;padding:12px 12px 8px;-webkit-backdrop-filter:blur(10px);backdrop-filter:blur(10px);border:1px solid var(--hair);border-bottom:0;left:8px;right:8px}
  .flm.tall.full .flm-text{top:60px}
  .flm-plate{left:12px;right:12px;top:60px;bottom:auto;height:calc(36% - 66px)}
  .flm.fk-fig .flm-plate{height:var(--fig-h,calc(48% - 66px));align-items:flex-start}
  .flm.fk-fig .flm-text{top:var(--fig-b,48%);max-height:none}
  .flm.fk-fig.tall:not(.full) .flm-text{top:var(--fig-b,48%)}
  .flm.fk-fig.full .flm-text{top:60px}
  .flm-fig{padding:8px;border-radius:12px;gap:6px}
  .flm-fig svg,.flm-fig img{max-height:100%}
  .flm-fig figcaption{font-size:13px;line-height:1.5;display:-webkit-box;-webkit-box-orient:vertical;-webkit-line-clamp:2;overflow:hidden;cursor:pointer;position:relative}
  .flm-fig figcaption.open{display:block;-webkit-line-clamp:unset}
  .flm-fig figcaption.clamp::after{content:"图注 ▾";position:absolute;right:0;bottom:0;padding-left:18px;font:600 12px var(--f-body);color:var(--accent);background:linear-gradient(90deg,transparent,color-mix(in oklab,var(--panel) 96%,transparent) 14px)}
  .flm-fig figcaption.open.clamp::after{content:none}
  .flm-say{font-size:clamp(22px,5.8vw,34px)}
  .flm-rw .ln{font-size:clamp(20px,5.4vw,30px)}
  .flm-ro b{font-size:22px}
  .flm-keys{display:none}
  .flm-home .tt{display:none}
  .flm-leg{bottom:auto;top:58px;right:auto;left:12px;align-items:flex-start}.flm-leg span{font-size:11.5px}
  .flm.tall .flm-leg,.flm.fk-fig .flm-leg{display:none}
  .flm-fbk{display:none}
  .flm-sym{font-size:14px}
  .flm-chips{grid-template-columns:repeat(var(--pcols,var(--cols,4)),minmax(0,1fr))}
  .flm-opt{font-size:15px;padding:8px 10px}
  .flm-q{font-size:18px}
}
@media (max-width:480px){.flm-cnt{display:none}.flm-top{gap:8px}}
@media (prefers-reduced-motion:reduce){.flm-say .g,.flm-grain,.flm-caret,.flm-text > *,.flm-fig,.flm-text .katex,.flm-drawer .katex,.flm-text math,.flm-nb.go.wait,.flm-opt.wrong{animation:none!important}.flm .later,.flm-bar span,.flm-rw .sk,.flm-drawer,.flm-focus{transition:none!important}}
:root[data-theme="light"] .flm-grain{display:none}
@media (prefers-color-scheme:light){:root:not([data-theme="dark"]) .flm-grain{display:none}}
:root[data-theme="light"] .flm-vig{background:radial-gradient(ellipse 120% 95% at 60% 45%,transparent 60%,rgba(40,60,80,.14) 100%)}
@media (prefers-color-scheme:light){:root:not([data-theme="dark"]) .flm-vig{background:radial-gradient(ellipse 120% 95% at 60% 45%,transparent 60%,rgba(40,60,80,.14) 100%)}}
:root[data-theme="light"] .flm-focus{filter:none}
@media (prefers-color-scheme:light){:root:not([data-theme="dark"]) .flm-focus{filter:none}}`;

  /* ------------------------------------------------------------ text helpers ------------------------------------------------------------ */
  /* words of a sentence; punctuation and units stick to the word before (closing) or after (opening), so a line never
     starts with "，" or "°" (each word becomes an inline-block, which the browser's CJK line-break rules cannot see across) */
  const seg = s => {
    let raw;
    if (window.Intl && Intl.Segmenter) { raw = []; for (const p of new Intl.Segmenter('zh', { granularity: 'word' }).segment(s)) raw.push(p.segment); }
    else raw = s.match(/[A-Za-z0-9.%°]+|./gu) || [s];
    const out = []; let open = '';
    raw.forEach(p => {
      if (/^[“‘（(「『《\[]+$/.test(p)) { open += p; return; }
      if (out.length && !open && /^[，。、；：？！,.;:?!）)」』》”’…—°%·\]]+$/.test(p)) { out[out.length - 1] += p; return; }
      out.push(open + p); open = '';
    });
    if (open) out.push(open);
    return out;
  };
  /* kinetic sentence: each word rises out of a mask; the total stagger is capped at ~350 ms */
  function kinetic(s) {
    if (RM() || /</.test(s)) return s;
    const parts = seg(s), st = Math.min(22, Math.round(350 / Math.max(1, parts.length)));
    return parts.map((p, i) => /^\s+$/.test(p) ? p : `<span class="m" aria-hidden="true"><span class="g" style="--i:${i};--st:${st}ms">${p}</span></span>`).join('');
  }
  const plainText = h => String(h).replace(/<[^>]*>/g, '');
  /* @{scene-id} in any scene text, quiz feedback or drawer -> a "第 N 幕" link (N as the learner sees it: 1-based) */
  const refs = (spec, html) => String(html).replace(/@\{([\w-]+)\}/g, (m, id) => { const i = K.film.find(spec, id); return i < 0 ? m : `<button type="button" class="flm-ref" data-go="${i}">第 ${i + 1} 幕</button>`; });
  K.film.refs = refs;

  /* default stage state (FILM_GUIDE.md "state keys"); a chapter's spec.state overrides it, each scene's st on top */
  function defState(spec) {
    const P = Object.assign({ m: 2.74, twr: 1.95 }, spec.phys), HOV = P.m * K.g / 4;
    return Object.assign({ model: spec.model || 'x500', x: 0, y: 0, h: 0, roll: 0, pitch: 0, yaw: 0, f1: HOV, f2: HOV, f3: HOV, f4: HOV, spin: 1, rot: 1, ghost: 0,
      h1: 0, h2: 0, h3: 0, h4: 0, arcS: 0, arcR: 0, flow: 0.35, lab: 0, lt: 'num', part: '', explode: 0, caz: PI + 0.8, cel: 0.3, cdist: 2, cty: 0, cfol: 1, v2: '' }, spec.state || {});
  }
  const withCam = (spec, o) => { if (!o) return o; const c = o.cam && spec.cams && spec.cams[o.cam]; const r = Object.assign({}, c || {}, o); delete r.cam; return r; };

  /* ------------------------------------------------------------ scene HTML ------------------------------------------------------------ */
  function sceneHTML(spec, s, ctx) {
    let h = '';
    const kick = s.type === 'quiz' ? `小测验 · 第 ${spec.quizzes.indexOf(s.i) + 1} / ${spec.quizzes.length} 题` : s.kick;
    if (kick) h += `<p class="flm-kick">${kick}</p>`;
    if (s.type === 'rewrite') h += `<div class="flm-rw"><p class="ln w"><span class="tag">直觉？</span><br><span class="tx">${s.rw.from}</span></p><p class="ln r"><span class="tag">改正</span><br><span class="ty" aria-label="${esc(plainText(s.rw.to))}"></span></p></div>`;
    else if (s.type === 'quiz') h += `<p class="flm-q" role="heading" aria-level="2">${s.q}</p>`;
    else if (s.say) h += `<p class="flm-say${s.small || s.type === 'formula' || s.type === 'demo' || s.type === 'index' ? ' sm' : ''}" role="heading" aria-level="2" aria-label="${esc(plainText(s.say))}">${kinetic(s.say)}</p>`;
    if (s.cap != null) h += `<p class="flm-cap">${s.cap}</p>`;
    if (s.type === 'formula') {
      h += `<div class="flm-tex">${[].concat(s.tex).map(t => K.tex(t, { display: true })).join('')}</div>`;
      if (s.sym) h += `<dl class="flm-sym">${s.sym.map(([a, b]) => `<dt>${/\\|[_^{]/.test(a) ? K.tex(a) : a}</dt><dd>${b}</dd>`).join('')}</dl>`;
    }
    if (s.sub) h += `<p class="flm-sub">${s.sub}</p>`;
    if (s.read) h += `<div class="flm-read">${s.read.map((r, j) => `<div class="flm-ro later r${j}" style="--c:${CV[r.c] || CV.ink}"><i><span>${r.k}</span></i>${r.f ? `<span class="f">${r.f}</span>` : ''}<b data-to="${r.v}" data-d="${r.d}">${fx(r.v, r.d)}</b><u>${r.u}</u></div>`).join('')}</div>`;
    if (s.bar) h += `<div class="flm-barw later"><div class="flm-bar"><span style="width:${s.bar.v}%"></span></div><div class="flm-barl">${s.bar.labels.map(([p, t]) => `<span style="${p >= 99 ? 'right:0' : p <= 1 ? 'left:0' : `left:${p}%;transform:translateX(-50%)`}">${t}</span>`).join('')}</div></div>`;
    if (s.chips) h += `<div class="flm-chips" style="--cols:${s.chipCols || 4};--pcols:${s.chipColsPhone || s.chipCols || 4}">${s.chips.map((c, j) => `<div class="c${j}${c.later ? ' later' : ''}${c.no ? ' no' : ''}"><b>${c.t}</b><span>${c.s || ''}</span></div>`).join('')}</div>`;
    if (s.sub2) h += `<p class="flm-sub2 later">${s.sub2}</p>`;
    if (s.list) h += `<ol class="flm-list">${s.list.map((t, j) => `<li class="later k${j}"><span>${t}</span></li>`).join('')}</ol>`;
    if (s.type === 'pause') h += `<div class="flm-think"><span class="q">停一下，先自己想一想 · 点击看答案</span><div class="a"><b>${s.think.a}</b>${s.think.why || ''}</div></div>`;
    if (s.type === 'quiz') {
      const st = spec._q[s.i] || {};
      h += `<div class="flm-opts" role="group" aria-label="选项">${s.o.map((t, j) => `<button type="button" class="flm-opt${st.ok && j === s.a ? ' right' : ''}" data-opt="${j}"><i>${'ABCDEF'[j]}</i><span>${t}</span></button>`).join('')}</div>`;
      h += `<div class="flm-fb${st.ok ? ' ok' : ''}" aria-live="polite"${st.ok ? '' : ' hidden'}>${st.ok ? '<b class="okt">对。</b>' + s.e : ''}</div>`;
      h += `<div class="flm-qp">${spec.quizzes.map(q => `<span class="${spec._q[q] && spec._q[q].ok ? 'ok' : ''}${q === s.i ? ' cur' : ''}"></span>`).join('')}<em class="qn" style="font-style:normal"></em></div>`;
    }
    if (s.type === 'demo') { h += `<div class="flm-task">${s.task}</div>`; if (ctx.wInText) h += '<div class="flm-w"></div>'; }
    if (s.type === 'index') h += indexHTML(spec, ctx.cur);
    if (s.type === 'end' && s.btns) {      // a film's own end buttons (the course intro): [{t, href, pri}]
      if (s.take) h += `<ol class="flm-list">${s.take.map((t, j) => `<li class="later k${j}"><span>${t}</span></li>`).join('')}</ol>`;
      h += `<div class="flm-btns">${s.btns.map(b => `<a class="flm-btn${b.pri ? ' pri' : ''}" href="${b.href}">${b.t}</a>`).join('')}</div>`;
    } else if (s.type === 'end') {
      if (s.take) h += `<ol class="flm-list">${s.take.map((t, j) => `<li class="later k${j}"><span>${t}</span></li>`).join('')}</ol>`;
      const nx = spec.next, has = nx && K.FILMS[nx.id];
      if (nx) h += has ? `<a class="flm-next later k3" href="#${nx.id}"><small>下一章</small><b>第 ${K.FILMS[nx.id].num} 章 · ${K.FILMS[nx.id].title}</b></a>`
        : `<div class="flm-next later k3"><small>下一章</small><b>第 ${nx.num} 章 · ${nx.title}</b><em>制作中：先回首页看看别的章节</em></div>`;
      const qd = spec.quizzes.filter(q => spec._q[q] && spec._q[q].ok).length;
      if (spec.quizzes.length) h += `<p class="flm-sub">${K.progress[spec.id] ? '<span class="flm-done">✓ 小测验全部答对，本章已完成。</span>' : `小测验答对 ${qd} / ${spec.quizzes.length} 题。全部答对，本章会在目录里打勾。`}</p>`;
      h += `<div class="flm-btns">${has ? `<a class="flm-btn pri" href="#${nx.id}">下一章 ›</a>` : ''}${spec.quizzes.length && !K.progress[spec.id] ? `<button type="button" class="flm-btn${has ? '' : ' pri'}" data-go="${spec.quizzes[0]}">去做小测验</button>` : ''}<button type="button" class="flm-btn" data-act="index">本章要点</button><button type="button" class="flm-btn" data-go="0" data-play>↺ 从头再看</button><a class="flm-btn" href="#home">回首页</a></div>`;
    }
    if (s.note) h += `<p class="flm-note later">${s.note}</p>`;
    if (s.more && s.more.length) h += `<div class="flm-more">${s.more.map((m, j) => `<button type="button" data-more="${j}">${K.icon ? K.icon('book', { size: 15 }) : ''}<span>深入：${m.t}</span></button>`).join('')}</div>`;
    h += '<span class="flm-more-ind" aria-hidden="true">↓ 往下还有</span>';
    return refs(spec, h);
  }
  function indexHTML(spec, cur) {
    const more = [];
    spec.scenes.forEach(s => (s.more || []).forEach((m, j) => more.push([s.i, j, m.t])));
    return `<div class="flm-idx">${spec.sections.map(sec => `<section><h3>${sec.t}</h3><ol>${sec.scenes.map(i => { const s = spec.scenes[i];
      const t = s.type === 'quiz' ? '小测验 ' + (spec.quizzes.indexOf(i) + 1) + (spec._q[i] && spec._q[i].ok ? ' ✓' : '') : plainText(s.toc || s.say || (s.rw && s.rw.to) || s.q || s.kick || '');
      return `<li><button type="button" data-go="${i}"${i === cur ? ' class="cur"' : ''}><span>${i + 1}</span>${esc(t)}</button></li>`; }).join('')}</ol></section>`).join('')}
      ${more.length ? `<section><h3>深入阅读（不读也能看懂主线）</h3><ol>${more.map(([i, j, t]) => `<li><button type="button" data-more-of="${i}:${j}"><span>${i + 1}</span>${esc(t)}</button></li>`).join('')}</ol></section>` : ''}</div>`;
  }

  /* ------------------------------------------------------------ mount ------------------------------------------------------------ */
  K.film.mount = function (id, ref) {
    const spec = K.FILMS[id]; if (!spec) return null;
    if (K.film.current) K.film.current.destroy();
    if (K.texReady) K.texReady.then(() => {}, () => {});   // start loading KaTeX now (formulas also sit in sub texts, quiz feedback and drawers)
    if (!document.getElementById('flm-css')) { const st = document.createElement('style'); st.id = 'flm-css'; st.textContent = CSS; document.head.appendChild(st); }
    const SC = spec.scenes, LBL = spec.label || `第 ${spec.num} 章`;   // label: '序章' for the course intro (no chapter number)
    const root = K.h(`<div class="flm" role="region" aria-label="${LBL} ${esc(spec.title)}" tabindex="-1">
      <div class="flm-bg"></div><div class="flm-stage"></div><div class="flm-dim"></div><div class="flm-vig"></div><div class="flm-grain"></div><div class="flm-scrim"></div>
      <div class="flm-plate"></div><div class="flm-text" aria-live="polite"></div><div class="flm-leg" aria-hidden="true"></div>
      <div class="flm-focus" aria-hidden="true"><i></i><i></i><i></i><i></i><span></span></div>
      <header class="flm-top"><a class="flm-home" href="#home" title="回课程首页"><svg class="mk" width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" aria-hidden="true"><path d="M5 5l14 14M19 5L5 19"/><circle cx="5" cy="5" r="2.6"/><circle cx="19" cy="5" r="2.6"/><circle cx="5" cy="19" r="2.6"/><circle cx="19" cy="19" r="2.6"/></svg><span class="tn">${LBL}</span><span class="tt">· ${esc(spec.title)}</span></a>
        <div class="flm-prog" role="tablist" aria-label="幕"></div><span class="flm-cnt"></span>${spec.skip ? `<a class="flm-tb flm-skip" href="${spec.skip.href}">${spec.skip.t}</a>` : ''}<button type="button" class="flm-tb" data-act="index" aria-label="本章目录">${K.icon ? K.icon('list-check', { size: 16 }) : ''}<span>目录</span></button></header>
      <div class="flm-bar2"><span class="flm-keys">← → 翻幕 · 空格继续 · A 自动播放 · F 全屏</span>
        <button type="button" class="flm-nb" data-act="auto" aria-pressed="false" title="自动播放（A）">自动</button>
        <button type="button" class="flm-nb" data-act="prev" aria-label="上一幕">‹</button><button type="button" class="flm-nb go" data-act="next">继续 ›</button></div>
      <div class="flm-shade" data-act="close"></div>
      <aside class="flm-drawer" aria-hidden="true"><header><h2></h2><button type="button" class="flm-tb" data-act="close" aria-label="关闭">✕ 关闭</button></header><div class="body"></div></aside>
      <div class="flm-toast" role="status"></div></div>`);
    document.body.appendChild(root);
    const prevOverflow = document.documentElement.style.overflow; document.documentElement.style.overflow = 'hidden';
    const $ = q => root.querySelector(q);
    const textEl = $('.flm-text'), plate = $('.flm-plate'), prog = $('.flm-prog'), cnt = $('.flm-cnt'), nextB = $('.flm-nb.go'), autoB = $('[data-act="auto"]'), legEl = $('.flm-leg'), toastEl = $('.flm-toast');
    const focusEl = $('.flm-focus'), drawer = $('.flm-drawer');
    prog.innerHTML = SC.map((s, j) => `<button type="button" data-go="${j}" class="${j && spec.sections.some(x => x.start === j) ? 's0' : ''}" aria-label="第 ${j + 1} 幕：${esc(plainText(s.toc || s.kick || s.say || ''))}"></button>`).join('');
    const portrait = () => innerWidth <= 760 || innerWidth / innerHeight <= 1;

    /* ---- state + tweens (numeric keys tween; strings jump) ---- */
    const DEF = defState(spec);
    const st = Object.assign({}, DEF); let tw = {}; let now = 0;
    const EASE = { io: u => u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2, in: u => u * u, out: u => 1 - (1 - u) * (1 - u), lin: u => u };
    const LAND = () => R && R.landH ? R.landH() : -1.02;
    function set(p, d, e, amb) {
      p = withCam(spec, p);
      Object.keys(p).forEach(k => {
        let v = p[k];
        if (v === 'land' && k === 'h') v = LAND();
        if (typeof v !== 'number') { st[k] = v; delete tw[k]; return; }
        if (typeof st[k] !== 'number' || !(d > 0) || RM()) { st[k] = v; delete tw[k]; } else tw[k] = { a: st[k], b: v, t0: now, d, e: EASE[e] || EASE.io, amb: !!amb };
      });
    }
    const stepTw = () => { Object.keys(tw).forEach(k => { const w = tw[k], u = K.clamp((now - w.t0) / w.d, 0, 1); st[k] = w.a + (w.b - w.a) * w.e(u); if (u >= 1) delete tw[k]; }); };
    const snap = () => { Object.keys(tw).forEach(k => { if (tw[k].amb) return; st[k] = tw[k].b; delete tw[k]; }); };
    const snapAll = () => { Object.keys(tw).forEach(k => { st[k] = tw[k].b; }); tw = {}; };

    /* ---- the shared stage ---- */
    const noGL = /[?&]nogl\b/.test(location.search);
    /* the text column's box (root px) for the stage: the vehicle is framed in the free part of the screen and the 3D labels
       keep out of the column; null while the stage is dimmed (figure / page scenes) */
    let txtRect = null;
    const updTxtRect = () => {
      if (root.classList.contains('dimst') || !textEl.firstChild) { txtRect = null; return; }
      const b = root.getBoundingClientRect(), r = textEl.getBoundingClientRect();
      txtRect = r.width > 0 && r.height > 0 ? { x: r.left - b.left, y: r.top - b.top, w: r.width, h: r.height } : null;
    };
    /* KaTeX: formulas stay invisible until it has arrived, at most 1.5 s (then the plain-text fallback shows) */
    let texSlow = !K.texMode || K.texMode() != null;
    if (!texSlow) {
      const flip = () => { if (texSlow) return; texSlow = true; root.classList.add('texslow'); checkOverflow(); };
      setTimeout(flip, 1500);
      if (K.texReady) K.texReady.then(() => { flip(); if (K.film.current === ctl) { fitFig(); checkOverflow(); } }, flip);
    }
    const sopts = { model: spec.model, phys: spec.phys, kf: spec.kf, overlays: spec.overlays || {}, legends: spec.legends || {}, offset: true, avoid: () => txtRect };
    let R = noGL ? null : K.stage3d($('.flm-stage'), sopts);
    if (!R) { R = K.stage2d($('.flm-stage'), sopts); root.appendChild(K.h('<div class="flm-fbk">这个浏览器没能打开 3D，导览用平面图播放，内容相同。</div>')); }

    let cur = -1, bi = 0, phaseT0 = 0, busy = 0, typers = [], counters = [], auto = false, autoT = 0, sceneT0 = 0;
    let focus = null, fRect = null, sceneLoops = [], sceneClean = [], parts = [], landLock = false;
    const sc = () => SC[cur];

    /* ---- text effects ---- */
    function finishText() {
      typers.forEach(f => f()); typers = [];
      counters.forEach(c => { c.el.textContent = fx(c.to, c.d); }); counters = [];
      textEl.querySelectorAll('.g').forEach(g => { g.style.animation = 'none'; });
    }
    function countIn(scope, inst) {
      scope.querySelectorAll('b[data-to]').forEach(b => {
        const to = +b.dataset.to, d = +b.dataset.d, r = sc().read && sc().read.find(x => Math.abs(x.v - to) < 1e-9 && x.live);
        if (r) return;
        if (inst || RM()) { b.textContent = fx(to, d); return; }
        b.textContent = fx(0, d); counters.push({ el: b, to, d, t0: now, dur: 0.9 });
      });
    }
    function strike() { const w = textEl.querySelector('.flm-rw .w'); if (!w) return; layStrike(); w.classList.add('x'); w.querySelector('.tag').textContent = '✕ 不对'; }
    /* rewrite: one strike bar per line box of the struck statement (it may wrap); rebuilt when the lines move (fonts, resize) */
    function layStrike() {
      const w = textEl.querySelector('.flm-rw .w'), tx = w && w.querySelector('.tx'); if (!tx) return;
      const b = w.getBoundingClientRect(), L = [];
      Array.from(tx.getClientRects()).forEach(r => { if (r.width < 1) return; const l = L.find(q => Math.abs(q.t - r.top) < r.height * 0.5); if (l) { l.l = Math.min(l.l, r.left); l.r = Math.max(l.r, r.right); } else L.push({ t: r.top, l: r.left, r: r.right, h: r.height }); });
      const key = L.map(q => [q.t - b.top, q.l - b.left, q.r - q.l].map(Math.round).join()).join('|');
      if (key === w.dataset.sk) return; w.dataset.sk = key;
      w.querySelectorAll('.sk').forEach(e => e.remove());
      const now = w.classList.contains('x');
      L.forEach((q, k) => w.insertAdjacentHTML('beforeend', `<span class="sk${now ? ' now' : ''}" aria-hidden="true" style="left:${(q.l - b.left - 2).toFixed(1)}px;width:${(q.r - q.l + 4).toFixed(1)}px;top:${(q.t - b.top + q.h * 0.55).toFixed(1)}px;--d:${(k * 0.38).toFixed(2)}s"></span>`));
    }
    function type(inst) {
      const r = textEl.querySelector('.flm-rw .r'); if (!r) return; r.classList.add('on');
      const ty = r.querySelector('.ty'), full = sc().rw.to;
      if (inst || RM() || /</.test(full)) { ty.innerHTML = full; return; }
      const chars = Array.from(full); let k = 0; busy++;
      ty.innerHTML = '<span class="t"></span><span class="flm-caret"></span>'; const t = ty.querySelector('.t');
      const iv = setInterval(() => { k++; t.textContent = chars.slice(0, k).join(''); if (k >= chars.length) done(); }, 110);
      const done = () => { clearInterval(iv); t.textContent = full; const c = ty.querySelector('.flm-caret'); if (c) setTimeout(() => c.remove(), 900); busy = Math.max(0, busy - 1); typers = typers.filter(f => f !== done); };
      typers.push(done);
    }
    /* figure parts: every selector named by some beat's `on` in this scene is a part; `on` lights its parts and dims the others */
    function lightParts(sel) {
      const fig = plate.querySelector('.flm-fig'); if (!fig) return;
      const on = sel ? new Set([].concat(sel).flatMap(q => Array.from(fig.querySelectorAll(q)))) : null;
      parts.forEach(el => { el.classList.toggle('hl', !!on && on.has(el)); el.classList.toggle('dim', !!on && !on.has(el)); });
    }
    /* figure sizing: from the figure's own viewBox (SVG) or image size, never from the caption length.  The media gets the
       plate width (capped by `figW`, or by a chapter's wide(svg, px) inline width, or 1.6 x its viewBox width) and the plate
       height minus the caption.  If its smallest text would show below LEG px (phones, narrow windows) the media is drawn at
       a legible size instead and pans inside .flm-figm (swipe / drag / scroll).  Phones: the plate takes the full width at
       the top, its height follows the figure (≤ 56 % of the screen) and the text panel starts below it. */
    const LEG = 11;
    const svgFont = svg => {
      const v = Array.from(svg.querySelectorAll('text')).slice(0, 120).map(t => parseFloat(getComputedStyle(t).fontSize) || 0).filter(x => x >= 5).sort((a, b) => a - b);
      return v.length ? v[Math.floor(v.length * 0.15)] : 0;
    };
    function fitFig() {
      const fig = plate.querySelector('.flm-fig'); if (!fig) return;
      const fm = fig.querySelector('.flm-figm'), fi = fig.querySelector('.flm-figi'), cap = fig.querySelector('figcaption'), s = sc(), ph = portrait();
      const el = fi.firstElementChild, vb = el && el.tagName.toLowerCase() === 'svg' && el.viewBox && el.viewBox.baseVal;
      const svg = vb && vb.width > 60 && vb.height > 20 ? el : null, img = !svg && fi.querySelector('img');
      fig.style.width = ''; fi.style.width = ''; fi.classList.remove('sized'); fm.classList.remove('pan', 'end'); fm.style.maxHeight = '';
      const oldH = fig.querySelector('.flm-pan'); if (oldH) oldH.remove();
      const cs = getComputedStyle(fig), padX = parseFloat(cs.paddingLeft) + parseFloat(cs.paddingRight) + 2, padY = parseFloat(cs.paddingTop) + parseFloat(cs.paddingBottom) + 2, gap = parseFloat(cs.rowGap) || 10;
      const RH = root.clientHeight || innerHeight, PH = ph ? Math.max(150, RH * (cap && cap.classList.contains('open') ? 0.74 : 0.56) - 60) : plate.clientHeight;
      if (ph) root.style.setProperty('--fig-h', Math.ceil(PH + 4) + 'px');      // measure with the full allowance, shrink to the figure below
      const PW = plate.clientWidth;
      const capH = () => cap ? cap.offsetHeight + gap : 0, avW = PW - padX;
      if (svg) {
        const m = /width:\s*min\(\s*(\d+(?:\.\d+)?)px/.exec(svg.getAttribute('style') || '');      // wide(svg, px) of the chapters = a width cap
        let mw = Math.min(avW, s.figW || (m ? +m[1] : Math.min(980, vb.width * 1.6)));
        fig.style.width = Math.ceil(mw + padX) + 'px';
        const avH = PH - padY - capH();
        if (avH > 60) mw = Math.min(mw, avH * vb.width / vb.height);
        mw = Math.max(mw, Math.min(avW, 220));
        const fs = svgFont(svg);
        if (fs > 0 && mw * fs / vb.width < LEG) { const need = Math.min(LEG * vb.width / fs, avW * 2.2); mw = need <= avW * 1.06 ? Math.max(mw, Math.min(need, avW)) : Math.max(mw, need); }
        fi.classList.add('sized'); fi.style.width = mw.toFixed(1) + 'px';
        fig.style.width = Math.ceil(Math.min(mw, avW) + padX) + 'px';
        if (mw > avW + 1) { fm.classList.add('pan'); fm.insertAdjacentHTML('afterend', '<span class="flm-pan" aria-hidden="true">← 左右拖动看全图 →</span>'); }
      } else if (img) {
        const mx = parseFloat(getComputedStyle(img).maxWidth), nw = img.naturalWidth || 480;
        const inner = img.parentElement !== fi ? 32 : 0;                                       // the chapters' img() helper wraps it in a padded figure
        fig.style.width = Math.ceil(Math.min(PW, Math.max(240, s.figW || (mx > 0 ? mx : nw)) + inner + padX)) + 'px';
      }
      const hintH = (fig.querySelector('.flm-pan') || { offsetHeight: 0 }).offsetHeight;
      if (svg || img) fm.style.maxHeight = Math.max(80, PH - padY - capH() - (hintH ? hintH + gap : 0)) + 'px';
      if (cap) cap.classList.toggle('clamp', ph && !cap.classList.contains('open') && cap.scrollHeight > cap.clientHeight + 2);
      if (ph) { const H = Math.min(fig.offsetHeight, PH + 4); root.style.setProperty('--fig-h', Math.ceil(H) + 'px'); root.style.setProperty('--fig-b', Math.ceil(60 + H + 10) + 'px'); }
      else { root.style.removeProperty('--fig-h'); root.style.removeProperty('--fig-b'); }
      checkOverflow();
    }
    /* demo widgets: the same legibility rule as figure scenes, on phones / portrait windows.  Every SVG figure in the widget
       (viewBox, <text>) whose smallest text would show below LEG px is drawn at the legible size inside a panning wrapper
       (.flm-figm.pan.flm-wpan: swipe / drag / scroll, "← 左右拖动看全图 →" until the learner has panned once).  Widgets that
       redraw their figure (innerHTML on every slider move) are followed by a MutationObserver; the pan position is kept. */
    let wpanSeen = false, wpanPos = [];
    function wPan(box) {
      if (!box || !box.isConnected) return;
      const ph = portrait(), svgs = Array.from(box.querySelectorAll('svg')).filter(v => !v.closest('.katex') && v.viewBox && v.viewBox.baseVal && v.viewBox.baseVal.width > 60 && v.viewBox.baseVal.height > 20 && v.querySelector('text'));
      svgs.forEach((v, k) => {
        let wr = v.parentElement && v.parentElement.classList.contains('flm-wpan') ? v.parentElement : null;
        const avW = (wr || v.parentElement || box).clientWidth, vb = v.viewBox.baseVal, fs = svgFont(v);
        const need = fs > 0 ? Math.min(LEG * vb.width / fs, avW * 2.2) : 0;
        const pan = ph && avW > 40 && need > avW * 1.06;
        if (!pan) { if (wr) { v.style.minWidth = ''; wr.classList.remove('pan'); const h = wr.nextElementSibling; if (h && h.classList.contains('flm-pan')) h.remove(); } return; }
        if (!wr) {
          wr = document.createElement('div'); wr.className = 'flm-figm flm-wpan'; v.parentElement.insertBefore(wr, v); wr.appendChild(v);
          wr.addEventListener('scroll', () => { wpanPos[k] = wr.scrollLeft; wr.classList.toggle('end', wr.scrollLeft + wr.clientWidth >= wr.scrollWidth - 4); if (wr.scrollLeft > 8 && !wpanSeen) { wpanSeen = true; box.querySelectorAll('.flm-pan').forEach(h => h.classList.add('off')); } }, { passive: true });
        }
        v.style.minWidth = need.toFixed(0) + 'px'; wr.classList.add('pan');
        if (!(wr.nextElementSibling && wr.nextElementSibling.classList.contains('flm-pan'))) wr.insertAdjacentHTML('afterend', `<span class="flm-pan${wpanSeen ? ' off' : ''}" aria-hidden="true">← 左右拖动看全图 →</span>`);
        if (wpanPos[k]) wr.scrollLeft = wpanPos[k];
      });
    }
    function watchW(box) {
      let q = 0;
      const run = () => { q = 0; mo.disconnect(); try { wPan(box); } finally { mo.observe(box, { childList: true, subtree: true }); } };
      const mo = new MutationObserver(() => { if (!q) q = requestAnimationFrame(run); });
      wpanSeen = false; wpanPos = []; run();
      const onR = () => run(); window.addEventListener('resize', onR);
      if (K.texReady) K.texReady.then(() => { if (box.isConnected) run(); }, () => {});
      sceneClean.push(() => { mo.disconnect(); if (q) cancelAnimationFrame(q); window.removeEventListener('resize', onR); });
    }
    /* a panned figure scrolls its lit / framed part into view */
    function panTo(sel) {
      const fm = plate.querySelector('.flm-fig .flm-figm.pan'); if (!fm || !sel) return;
      let els = [];
      try { els = [].concat(sel).filter(q => typeof q === 'string' && /^[.#\[]/.test(q)).flatMap(q => Array.from(fm.querySelectorAll(q))); } catch (e) { return; }
      if (!els.length) return;
      const b = fm.getBoundingClientRect(), rs = els.map(e => e.getBoundingClientRect());
      const x0 = Math.min(...rs.map(r => r.left)), x1 = Math.max(...rs.map(r => r.right)), y0 = Math.min(...rs.map(r => r.top)), y1 = Math.max(...rs.map(r => r.bottom));
      const dx = (x0 + x1) / 2 - (b.left + b.width / 2), dy = (y0 + y1) / 2 - (b.top + b.height / 2);
      const o = { left: fm.scrollLeft + dx, top: fm.scrollTop + dy, behavior: RM() ? 'auto' : 'smooth' };
      if (fm.scrollTo) fm.scrollTo(o); else { fm.scrollLeft = o.left; fm.scrollTop = o.top; }
    }
    function setFocus(f) { focus = f ?(typeof f === 'string' ? { t: f } : f) : null; if (!focus) focusEl.classList.remove('on'); else { focusEl.querySelector('span').textContent = focus.label == null ? '看这里' : focus.label; fRect = null; } }
    const bctx = () => ({ root, text: textEl, st, set: (p, d) => set(p, d || 0), chip: chipLit, R });
    function chipLit(k) { textEl.querySelectorAll('.flm-chips > div').forEach((d, j) => d.classList.toggle('on', [].concat(k).includes(j))); }
    function runBeat(b, inst) {
      if (b.set) { if ('h' in b.set) landLock = false; set(b.set, inst ? 0 : (b.dur || 1), b.e, b.amb); }
      if (b.show) textEl.querySelectorAll(b.show.split(',').map(s => s.trim()).join(',')).forEach(el => { el.classList.add('on'); countIn(el, inst); });
      if (b.strike) strike();
      if (b.type) type(inst);
      if (b.reveal) { const t = textEl.querySelector('.flm-think'); if (t) t.classList.add('on'); }
      if (b.chip !== undefined) chipLit(b.chip);
      if (b.cap != null) { const c = textEl.querySelector('.flm-cap'); if (c) { c.innerHTML = b.cap; if (!inst && !RM() && c.animate) c.animate([{ opacity: 0, transform: 'translateY(6px)' }, { opacity: 1, transform: 'none' }], { duration: 320, easing: 'ease-out' }); } }
      if (b.chipSet) b.chipSet.forEach(([j, html]) => { const el = textEl.querySelector(`.flm-chips .c${j} span`); if (el) el.innerHTML = html; });
      if ('on' in b) { lightParts(b.on); panTo(b.on); }
      if ('focus' in b) { setFocus(b.focus); if (b.focus && (typeof b.focus === 'string' || typeof b.focus.t === 'string')) panTo(typeof b.focus === 'string' ? b.focus : b.focus.t); }
      if (b.fn) b.fn(bctx(), inst);
    }

    /* ---- scene switching ---- */
    function leaveScene() {
      sceneClean.forEach(f => { try { f(); } catch (e) { console.error(e); } }); sceneClean = []; sceneLoops = [];
      plate.innerHTML = ''; parts = []; setFocus(null);
    }
    function go(i, opts) {
      opts = opts || {};
      i = K.clamp(i, 0, SC.length - 1);
      finishText(); busy = 0; closeDrawer();
      leaveScene();
      const prevI = cur; cur = i; bi = 0; phaseT0 = now; sceneT0 = now; autoT = 0;
      const s = sc();
      const full = Object.assign({}, DEF, withCam(spec, s.st || {}));
      if (s.model) full.model = s.model;
      if (s.v2) full.v2 = s.v2;
      /* layout of the scene */
      const kind = s.type === 'index' ? 'page' : s.fig || (s.type === 'demo' && s.place === 'plate') ? 'fig' : 'stage';
      const tall = portrait() && (s.type === 'quiz' || s.type === 'demo' || s.type === 'formula' || s.type === 'end' || s.tall);
      const wInText = s.type === 'demo' && (s.place !== 'plate' || portrait());
      root.className = 'flm fk-' + kind + (tall ? ' tall' : '') + (tall && s.type === 'demo' && s.place === 'plate' ? ' full' : '') + (kind !== 'stage' || s.dim ? ' dimst' : '') + (texSlow ? ' texslow' : '');
      root.style.removeProperty('--fig-h'); root.style.removeProperty('--fig-b');
      root.dataset.type = s.type;
      const cut = opts.instant || s.cut || prevI < 0 || Math.abs(i - prevI) > 1 || (full.model !== st.model);
      landLock = full.h === 'land';
      set(full, cut ? 0 : 1.8, 'io');
      if (cut && prevI >= 0 && !RM()) { root.classList.add('cutting'); requestAnimationFrame(() => requestAnimationFrame(() => root.classList.remove('cutting'))); }
      if (s.link) s.link(st);
      textEl.innerHTML = sceneHTML(spec, s, { cur: i, wInText }); textEl.scrollTop = 0;
      Array.from(textEl.children).forEach((c, k) => c.style.setProperty('--k', k));
      if (K.texAll) K.texAll(textEl);
      if (s.type === 'rewrite') layStrike();
      /* figure plate */
      if (s.fig) {
        const fig = K.h(`<figure class="flm-fig"><div class="flm-figm"><div class="flm-figi">${typeof s.fig === 'function' ? s.fig() : s.fig}</div></div>${s.figCap ? `<figcaption>${s.figCap}</figcaption>` : ''}</figure>`);
        plate.appendChild(fig);
        const sels = [].concat(...(s.beats || []).filter(b => b.on).map(b => [].concat(b.on)), s.parts || []);
        parts = Array.from(new Set(sels.flatMap(q => Array.from(fig.querySelectorAll(q))))); parts.forEach(el => el.classList.add('fp'));
        if (K.glow && s.glow) K.glow(fig.querySelector('svg'));
        if (K.texAll) K.texAll(fig.querySelector('figcaption') || fig);
        fig.querySelectorAll('img').forEach(im => { if (!im.complete) im.addEventListener('load', () => fitFig(), { once: true }); });
        const fm = fig.querySelector('.flm-figm');
        fm.addEventListener('scroll', () => { fm.classList.toggle('end', fm.scrollLeft + fm.clientWidth >= fm.scrollWidth - 4); const h = fig.querySelector('.flm-pan'); if (h && fm.scrollLeft > 8) h.classList.add('off'); }, { passive: true });
        fitFig();
      }
      /* demo widget */
      if (s.type === 'demo') {
        const box = wInText ? textEl.querySelector('.flm-w') : plate.appendChild(K.h('<div class="flm-w"></div>'));
        const api = { el: box, R, st, phys: Object.assign({ m: 2.74, twr: 1.95 }, spec.phys),
          set: p => set(p, 0), tween: (p, d) => set(p, d || 0.6),
          loop: fn => { sceneLoops.push(fn); },
          done: msg => { if (box.querySelector('.flm-wok')) return; box.appendChild(K.h(`<p class="flm-wok">✓ ${msg || '做到了。'}</p>`)); } };
        try { const c = s.mount(box, api); if (typeof c === 'function') sceneClean.push(c); } catch (e) { console.error(e); box.innerHTML = '<p class="flm-sub">这个实验没能打开。</p>'; }
        watchW(box);
      }
      if (s.focus) setFocus(s.focus);
      chipLit(-1);
      prog.querySelectorAll('button').forEach((b, j) => { b.classList.toggle('past', j < i); b.classList.toggle('qok', !!(spec._q[j] && spec._q[j].ok)); b.setAttribute('aria-current', j === i ? 'step' : 'false'); });
      cnt.textContent = `${i + 1} / ${SC.length}`;
      if (s.type === 'pause' && !(s.beats || []).some(b => b.reveal)) s.beats = (s.beats || []).concat([{ click: true, reveal: 1 }]);
      s.beats = s.beats || [];
      if (opts.instant) { runTimed(true, true); snapAll(); finishText(); }
      else if (RM()) runTimed(true);
      const hsh = '#' + spec.id + (i ? '-' + i : '');
      if (location.hash !== hsh) try { history.replaceState(null, '', hsh); } catch (e) { /* sandboxed */ }
      if (K.film.onScene) try { K.film.onScene(spec.id, i, SC.length); } catch (e) { console.error(e); }   // the shell remembers "继续上次"
      updHint(); checkOverflow(); updTxtRect();
    }
    /* timed beats of the current phase whose time has come (all of them when inst; through click beats too when all) */
    function runTimed(inst, all) {
      const bs = sc().beats;
      while (bi < bs.length && (all || !bs[bi].click) && (inst || now - phaseT0 >= bs[bi].at)) { const b = bs[bi++]; runBeat(b, b.amb && !all ? false : inst); }
    }
    const playing = () => (bi < sc().beats.length && !sc().beats[bi].click && !sc().beats[bi].amb) || Object.keys(tw).some(k => !tw[k].amb) || busy > 0 || counters.length > 0;
    const waitingClick = () => bi < sc().beats.length && sc().beats[bi].click && !playing();
    function next(src) {
      autoT = 0;
      const s = sc(), bs = s.beats;
      if (bi < bs.length && bs[bi].click && !busy) { if (playing()) { runTimed(true); snap(); finishText(); } runBeat(bs[bi++], false); phaseT0 = now; updHint(); return; }
      if (playing() && now - sceneT0 > 0.25) { runTimed(true); snap(); finishText(); if (s.link) s.link(st); updHint(); return; }
      if (HOLD[s.type] && src === 'bg') { nextB.classList.add('wait'); toast(s.type === 'quiz' ? '先选一个答案；想跳过就点右下角“继续”' : '先在实验里动手试试；看完点右下角“继续”'); return; }
      if (cur < SC.length - 1) go(cur + 1);
    }
    function prev() { if (cur > 0) go(cur - 1, { instant: true }); }
    function updHint() {
      const p = playing(), s = sc();
      nextB.classList.toggle('play', p);
      nextB.classList.toggle('wait', !p && (waitingClick() || HOLD[s.type] === 1) && !RM());
      nextB.textContent = waitingClick() ? (s.type === 'pause' ? '看答案 ›' : '下一步 ›') : cur === SC.length - 1 ? '回到开头 ↺' : '继续 ›';
    }
    function toast(t) { toastEl.textContent = t; toastEl.classList.add('on'); clearTimeout(toast.id); toast.id = setTimeout(() => toastEl.classList.remove('on'), 1800); }
    function fullscreen() { if (document.fullscreenElement) { document.exitFullscreen().catch(() => {}); return; } if (root.requestFullscreen) root.requestFullscreen().catch(() => {}); }
    function setAuto(v) { auto = v; autoT = 0; autoB.setAttribute('aria-pressed', String(v)); autoB.textContent = v ? '自动 ■' : '自动'; toast(v ? '自动播放：开（再按 A 停止）' : '自动播放：关'); }
    function checkOverflow() { textEl.classList.toggle('ovf', textEl.scrollHeight > textEl.clientHeight + 8 && textEl.scrollTop + textEl.clientHeight < textEl.scrollHeight - 8); }
    textEl.addEventListener('scroll', checkOverflow, { passive: true });

    /* ---- quiz ---- */
    function answer(j) {
      const s = sc(); if (s.type !== 'quiz') return;
      const st0 = spec._q[s.i] = spec._q[s.i] || { tries: 0 };
      const fb = textEl.querySelector('.flm-fb'), btns = textEl.querySelectorAll('.flm-opt');
      btns.forEach(b => b.classList.remove('wrong', 'right'));
      const b = btns[j]; void b.offsetWidth;
      st0.tries++;
      if (j === s.a) {
        b.classList.add('right'); st0.ok = true;
        fb.hidden = false; fb.className = 'flm-fb ok'; fb.innerHTML = refs(spec, '<b class="okt">对。</b>' + s.e);
        if (K.confetti && !RM()) K.confetti(b, { n: 26 });
        textEl.querySelectorAll('.flm-qp span').forEach((x, k) => x.classList.toggle('ok', !!(spec._q[spec.quizzes[k]] && spec._q[spec.quizzes[k]].ok)));
        prog.querySelectorAll('button')[s.i].classList.add('qok');
        if (spec.quizzes.every(q => spec._q[q] && spec._q[q].ok) && !K.progress[spec.id]) { K.markDone(spec.id); toast(`全部答对，${LBL}完成`); }
        nextB.classList.add('wait');
      } else {
        b.classList.add('wrong');
        fb.hidden = false; fb.className = 'flm-fb bad';
        fb.innerHTML = refs(spec, '<b class="badt">不对。</b>' + ((s.w && s.w[j]) || '') + (s.h ? ' <b>提示：</b>' + s.h : '') + ' 再选一次。');
      }
      if (K.texAll) K.texAll(fb);
      fb.scrollIntoView && fb.scrollIntoView({ block: 'nearest', behavior: RM() ? 'auto' : 'smooth' }); checkOverflow();
    }

    /* ---- details drawer ---- */
    function openDrawer(title, html, mountFn) {
      drawer.querySelector('h2').textContent = title;
      const body = drawer.querySelector('.body'); body.innerHTML = refs(spec, html || ''); body.scrollTop = 0;
      if (mountFn) try { mountFn(body); } catch (e) { console.error(e); }
      if (K.texAll) K.texAll(body);
      root.classList.add('drawer-open'); drawer.setAttribute('aria-hidden', 'false');
      setTimeout(() => { const c = drawer.querySelector('[data-act="close"]'); if (c) c.focus({ preventScroll: true }); }, 30);
    }
    function closeDrawer() { if (!root.classList.contains('drawer-open')) return; root.classList.remove('drawer-open'); drawer.setAttribute('aria-hidden', 'true'); root.focus({ preventScroll: true }); }
    function openMore(si, j) { const m = SC[si].more[j]; openDrawer(m.t, m.html, m.mount); }
    function openIndex() { openDrawer(`${LBL} · 目录`, indexHTML(spec, cur)); }

    /* ---- colour legend ---- */
    let legKey = '';
    function legend() {
      const s = sc(), L = root.classList.contains('dimst') ? [] : R.legend(st).concat(s.legend || []);
      const k = L.map(x => x.join()).join('|');
      if (k !== legKey) { legKey = k; legEl.innerHTML = L.map(([c, t]) => `<span style="--c:${CV[c] || CV.acc}">${t}</span>`).join(''); }
    }
    /* ---- focus frame: spring towards its target's rectangle ---- */
    function updFocus(dt) {
      if (!focus) return;
      let r = null;
      const t = focus.t;
      if (typeof t === 'string' && /^[.#\[]/.test(t)) {
        const fig = root.querySelector('.flm-fig'), els = Array.from((fig && fig.querySelectorAll(t).length ? fig : textEl).querySelectorAll(t));
        if (els.length) {
          const b = root.getBoundingClientRect(), p = focus.pad == null ? 6 : focus.pad, rs = els.map(e => e.getBoundingClientRect());
          let x0 = Math.min(...rs.map(a => a.left)), y0 = Math.min(...rs.map(a => a.top)), x1 = Math.max(...rs.map(a => a.right)), y1 = Math.max(...rs.map(a => a.bottom));
          const fmv = els[0].closest && els[0].closest('.flm-figm');      // a panning figure: frame only its visible part
          if (fmv && (fmv.scrollWidth > fmv.clientWidth + 1 || fmv.scrollHeight > fmv.clientHeight + 1)) { const v = fmv.getBoundingClientRect(); x0 = Math.max(x0, v.left + p); y0 = Math.max(y0, v.top + p); x1 = Math.min(x1, v.right - p); y1 = Math.min(y1, v.bottom - p); if (x1 - x0 < 8 || y1 - y0 < 8) { focusEl.classList.remove('on'); return; } }
          r = { x: x0 - b.left - p, y: y0 - b.top - p, w: x1 - x0 + 2 * p, h: y1 - y0 + 2 * p };
        }
      } else r = R.project(t);
      if (!r || !(r.w > 0)) { focusEl.classList.remove('on'); return; }
      const m = Math.max(0, (focus.min || 44) - r.w) / 2, n = Math.max(0, (focus.min || 44) - r.h) / 2; r = { x: r.x - m, y: r.y - n, w: r.w + 2 * m, h: r.h + 2 * n };
      if (!fRect || RM()) fRect = Object.assign({}, r);
      else { const a = 1 - Math.exp(-dt * 14); ['x', 'y', 'w', 'h'].forEach(k => { fRect[k] += (r[k] - fRect[k]) * a; }); }
      focusEl.style.transform = `translate(${fRect.x.toFixed(1)}px,${fRect.y.toFixed(1)}px)`; focusEl.style.width = fRect.w.toFixed(1) + 'px'; focusEl.style.height = fRect.h.toFixed(1) + 'px';
      focusEl.classList.toggle('below', fRect.y < 90); focusEl.classList.add('on');
    }

    /* ---- frame loop ---- */
    let last = null, idleT = 0, raf = 0, txtT = 0;
    const frame = ts => {
      if (K.film.current !== ctl) return;
      raf = requestAnimationFrame(frame);
      if (last == null) last = ts; const dt = Math.min(0.05, (ts - last) / 1000); last = ts;
      if (document.hidden) return;
      now += dt;
      if (cur < 0) return;
      runTimed(RM());
      stepTw();
      if (landLock && !tw.h) st.h = LAND();   /* 'land' = standing on the ground: follows the model once its real height is known */
      const s = sc(); if (s.link) s.link(st);
      sceneLoops.forEach(fn => { try { fn(dt); } catch (e) { console.error(e); } });
      counters = counters.filter(c => { const u = K.clamp((now - c.t0) / c.dur, 0, 1); c.el.textContent = fx(c.to * (1 - Math.pow(1 - u, 3)), c.d); return u < 1; });
      if (s.read) s.read.forEach((r, j) => { if (!r.live) return; const b = textEl.querySelector(`.r${j} b`); if (b) b.textContent = fx(r.live(st), r.d); });
      legend();
      if (auto) {
        if (HOLD[s.type]) { setAuto(false); toast('自动播放停在这里：这一幕要你动手。'); }
        else if (!playing()) { autoT += dt; const hold = Math.max(2.5, textEl.textContent.length / 7 + 1.2); if (autoT > hold) { if (cur < SC.length - 1 || waitingClick()) next('auto'); else setAuto(false); } }
      }
      updHint();
      idleT += dt; root.classList.toggle('idle', idleT > 2.5 && !RM() && !HOLD[s.type]);
      if ((txtT += dt) > 0.25) { txtT = 0; updTxtRect(); if (s.type === 'rewrite') layStrike(); }
      R.draw(dt, st);
      updFocus(dt);
    };

    /* ---- input ---- */
    const NOADV = '.flm-w, .flm-drawer, .flm-top, .flm-bar2, .flm-opts, .flm-fb, .flm-more, a, button, input, select, textarea, label, [data-noadv]';
    let down = null, swiped = false;
    let pan = null;   // mouse drag on a panning figure
    root.addEventListener('pointerdown', e => {
      down = { x: e.clientX, y: e.clientY, t: e.target }; swiped = false;
      const fm = e.pointerType === 'mouse' && e.target.closest && e.target.closest('.flm-figm.pan');
      pan = fm ? { fm, x: e.clientX, y: e.clientY, l: fm.scrollLeft, t: fm.scrollTop } : null;
    });
    const onPM = e => { if (!pan) return; if (!(e.buttons & 1)) { pan = null; return; } pan.fm.scrollLeft = pan.l - (e.clientX - pan.x); pan.fm.scrollTop = pan.t - (e.clientY - pan.y); };
    window.addEventListener('pointermove', onPM);
    root.addEventListener('pointerup', e => {
      pan = null;
      if (!down) return; const dx = e.clientX - down.x, dy = e.clientY - down.y, t = down.t; down = null;
      if (Math.abs(dx) > 8 || Math.abs(dy) > 8) swiped = true;
      if (Math.abs(dx) > 60 && Math.abs(dx) > 1.5 * Math.abs(dy) && e.pointerType !== 'mouse' && !(t.closest && t.closest('.flm-w, .flm-drawer, .flm-figm.pan'))) { if (dx < 0) next('key'); else prev(); }
    });
    root.addEventListener('pointermove', () => { idleT = 0; });
    root.addEventListener('click', e => {
      idleT = 0;
      const a = e.target.closest('[data-act],[data-go],[data-more],[data-more-of],[data-opt]');
      if (a && root.contains(a)) {
        if (a.dataset.go != null) { const j = +a.dataset.go; closeDrawer(); go(j, { instant: END() || (j < cur && a.dataset.play == null) }); }
        else if (a.dataset.opt != null) answer(+a.dataset.opt);
        else if (a.dataset.more != null) openMore(cur, +a.dataset.more);
        else if (a.dataset.moreOf != null) { const [si, j] = a.dataset.moreOf.split(':').map(Number); openMore(si, j); }
        else if (a.dataset.act === 'prev') prev();
        else if (a.dataset.act === 'next') { if (cur === SC.length - 1 && !playing()) go(0); else next('button'); }
        else if (a.dataset.act === 'auto') setAuto(!auto);
        else if (a.dataset.act === 'index') openIndex();
        else if (a.dataset.act === 'close') closeDrawer();
        return;
      }
      const fc = e.target.closest('.flm-fig figcaption');
      if (fc && portrait() && !swiped) { fc.classList.toggle('open'); fitFig(); return; }
      if (e.target.closest(NOADV)) { if (e.target.closest('a') && document.fullscreenElement) document.exitFullscreen().catch(() => {}); return; }
      if (swiped) { swiped = false; return; }
      if (window.getSelection && String(window.getSelection())) return;
      next('bg');
    });
    const onKey = e => {
      if (K.film.current !== ctl || e.altKey || e.ctrlKey || e.metaKey) return;
      const t = e.target, k = e.key; idleT = 0;
      if (k === 'Escape') { if (root.classList.contains('drawer-open')) { closeDrawer(); e.preventDefault(); } return; }
      if (root.classList.contains('drawer-open')) return;
      if (t && t.closest && (t.closest('input, select, textarea, [contenteditable]') || (t.closest('.flm-w') && /^Arrow/.test(k)))) return;
      if ((k === ' ' || k === 'Enter') && t && t.closest && t.closest('button, a, [role="button"]')) return;
      let used = true;
      if (k === 'ArrowRight' || k === ' ' || k === 'PageDown' || k === 'Enter') next('key');
      else if (k === 'ArrowLeft' || k === 'PageUp') prev();
      else if (k === 'Home') go(0, { instant: true });
      else if (k === 'End') go(SC.length - 1, { instant: END() });
      else if (k === 'a' || k === 'A') setAuto(!auto);
      else if (k === 'f' || k === 'F') fullscreen();
      else used = false;
      if (used) { e.preventDefault(); e.stopImmediatePropagation(); }
    };
    window.addEventListener('keydown', onKey, true);
    const onRM = () => go(cur, { instant: true });
    if (RMQ.addEventListener) RMQ.addEventListener('change', onRM);
    const onResize = () => { fitFig(); checkOverflow(); updTxtRect(); }; window.addEventListener('resize', onResize);

    const ctl = {
      id: spec.id, spec,
      index: () => cur,
      go(ref, instant) { const j = K.film.find(spec, ref); if (j >= 0 && j !== cur) go(j, { instant: instant || END() || j < cur }); },
      destroy() {
        if (K.film.current !== ctl) return;
        K.film.current = null; cancelAnimationFrame(raf); typers.forEach(f => f()); leaveScene();
        window.removeEventListener('keydown', onKey, true); window.removeEventListener('resize', onResize); window.removeEventListener('pointermove', onPM);
        if (RMQ.removeEventListener) RMQ.removeEventListener('change', onRM);
        if (document.fullscreenElement === root && document.exitFullscreen) document.exitFullscreen().catch(() => {});
        R.dispose(); root.remove(); document.documentElement.style.overflow = prevOverflow;
      }
    };
    K.film.current = ctl;
    raf = requestAnimationFrame(frame);
    const j0 = Math.max(0, K.film.find(spec, ref));
    go(j0, { instant: END() });
    root.focus({ preventScroll: true });
    return ctl;
  };
})();
