/* Course shell: routes, landing page (hero + course map), chapter route (flight-route nav), "制作中" pages.
   Routes: #home (landing; the very first visit opens #intro instead, ?nointro skips that) · #intro / #intro-S -> the course
   intro film 序章 (src/films/intro.js) · #cN / #cN-S / #cN-<scene id> -> chapter N's film tour (src/film.js) at scene S (0-based) ·
   a chapter without a film yet -> a short "制作中" page · #papers and the hidden #ui… showcases (K.add lessons) -> plain page.
   The old paged chapters (src/c0.js … c17.js) are content sources only and are not built. */
(function () {
  const nav = document.getElementById('nav'), main = document.getElementById('main');
  const RMQ = () => !!(window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches) || /[?&]rm\b/.test(location.search);
  /* chapter catalogue (titles from src/cN.js); a chapter is "ready" when its film is registered (src/films/cN.js) */
  const CH = [
    ['c0', 0, '一架自主无人机的全貌', '感知 → 状态估计 → 规划 → 控制 → 电机：每一层做什么、多快'],
    ['c1', 1, '硬件组成', '机架、电机、电调、桨、电池、飞控板、传感器和通信：以 Holybro X500 V2 为例'],
    ['c2', 2, '坐标系与姿态表示', '世界坐标和机身坐标、ENU 和 NED、欧拉角、旋转矩阵、四元数、万向锁'],
    ['c3', 3, '四旋翼为什么能飞', '推力、力矩、混控、欠驱动，以及为什么要先倾斜才能移动'],
    ['c4', 4, '动力学模型', '力和力矩怎样变成运动，仿真器怎样一步一步算出来'],
    ['c5', 5, '传感器与状态估计', '传感器各有毛病，用模型预测、用测量纠正'],
    ['c6', 6, 'PX4 飞控软件', '模块、消息、飞行模式、offboard 指令和失效保护'],
    ['c7', 7, '反馈控制与 PID', '看误差、算动作：比例、积分、微分各管什么'],
    ['c8', 8, '级联控制：一环套一环', '为什么一个 PID 不够、每一环管什么、内环为什么要快'],
    ['c9', 9, '稳定性与带宽', '稳不稳、快不快：时间常数、带宽、阻尼、延迟和稳定裕度'],
    ['c10', 10, '状态反馈与 LQR', '把该看的量排成一列，用“误差 + 力气”的账一次算出全部增益'],
    ['c11', 11, '反馈线性化与 NDI', '先定想要的加速度，再用模型反算推力和力矩'],
    ['c12', 12, '几何控制 SE(3)', '先算“推力该朝哪”，再在旋转群上算姿态误差，大角度也不出错'],
    ['c13', 13, '轨迹生成与微分平坦', '参考轨迹为什么要平滑，为什么只规划位置就够，航点之间怎么连'],
    ['c14', 14, '抗干扰：积分、扰动观测器、ESO/ADRC', '风、载荷、机械臂带来的看不见的力：先估出来，再抵消掉'],
    ['c15', 15, '增量与自适应：INDI、MRAC、L1', '模型总有错：只补“还差多少”，或者边飞边改模型'],
    ['c16', 16, '模型预测控制 MPC', '先预测未来一小段，再挑最好的一串动作，只执行第一步'],
    ['c17', 17, '带机械臂飞行', '手臂一动，重心、反作用力和惯量怎样扰动机身，又怎样补偿'],
    ['c18', 18, '论文里的数学物理', '李群、非线性稳定性、最优控制、概率学习、进阶气动与特殊平台'],
  ].map(([id, num, title, sub]) => ({ id, num, title, sub }));
  const PARTS = [{ name: '第一部分 · 无人机基础', ids: CH.filter(c => c.num <= 6) }, { name: '第二部分 · 经典控制方法', ids: CH.filter(c => c.num >= 7 && c.num <= 17) },
    { name: '第三部分 · 论文里的数学物理', ids: CH.filter(c => c.num >= 18) }];
  const ready = c => !!K.FILMS[c.id];
  const film = c => K.FILMS[c.id];
  const lesson = id => K.lessons.find(L => L.id === id);
  const parseHash = () => { const m = /^([a-z]+\d*|[a-z0-9]+?)(?:-([\w-]+))?$/.exec((location.hash || '#home').slice(1)) || []; return { id: m[1] || 'home', ref: m[2] }; };
  const mark = '<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" aria-hidden="true"><path d="M5 5l14 14M19 5L5 19"/><circle cx="5" cy="5" r="2.6"/><circle cx="19" cy="5" r="2.6"/><circle cx="5" cy="19" r="2.6"/><circle cx="19" cy="19" r="2.6"/></svg>';

  /* ---- remembered state (localStorage, every access guarded; an in-memory copy keeps the page working without it) ----
     fc-course-intro: the course intro (序章) has been opened once -> it no longer opens by itself on the home page
     fc-course-last:  {id, i, n} the chapter and scene the learner last opened ("继续上次") */
  const mem = {};
  const sget = k => { try { const v = localStorage.getItem(k); if (v != null) return v; } catch (e) { /* no storage */ } return mem[k] == null ? null : mem[k]; };
  const sset = (k, v) => { mem[k] = v; try { localStorage.setItem(k, v); } catch (e) { /* no storage: memory only */ } };
  const introSeen = () => !!sget('fc-course-intro');
  const lastSeen = () => { try { const o = JSON.parse(sget('fc-course-last') || 'null'); return o && CH.find(c => c.id === o.id) && ready(CH.find(c => c.id === o.id)) ? o : null; } catch (e) { return null; } };
  K.film.onScene = (id, i, n) => { if (CH.find(c => c.id === id)) sset('fc-course-last', JSON.stringify({ id, i, n })); };
  const hasIntro = () => !!K.FILMS.intro;
  /* "继续上次": the remembered scene; a chapter left on its last scene continues with the next chapter */
  function resume() {
    const L = lastSeen(); if (!L) return null;
    const c = CH.find(x => x.id === L.id);
    if (L.n && L.i >= L.n - 1) { const nx = CH.find(x => x.num === c.num + 1); if (nx && ready(nx)) return { href: '#' + nx.id, t: `▶ 继续：第 ${nx.num} 章`, d: nx.title, c: nx }; }
    return { href: '#' + c.id + (L.i ? '-' + L.i : ''), t: `▶ 继续上次：第 ${c.num} 章${L.i ? ` · 第 ${L.i + 1} 幕` : ''}`, d: c.title, c };
  }

  /* ---- chapter list = a flight route: waypoints on a line; ready chapters lit, finished ones ticked ---- */
  function renderNav(cur) {
    const item = c => {
      const done = !!K.progress[c.id], ok = ready(c);
      return `<li class="wpi${ok ? ' ok' : ' wip'}${done ? ' done' : ''}"><a class="wp" href="#${c.id}" ${c.id === cur ? 'aria-current="page"' : ''}><span class="n">${done ? '✓' : c.num}</span><span class="t">${c.title}${ok ? '' : '<small>制作中</small>'}</span></a></li>`;
    };
    nav.innerHTML = `<a class="brand" href="#home"><span class="mk">${mark}</span><span>飞控从零学起</span></a><p class="brand-sub">从无人机基础到读懂飞控论文，每章一段点击式导览</p>
      ${hasIntro() ? `<a class="nav-intro" href="#intro" ${cur === 'intro' ? 'aria-current="page"' : ''}>${K.icon('player-play', { size: 14 })}<span>序章：这门课怎么学<small>约 3 分钟</small></span></a>` : ''}
      ${PARTS.map(P => `<p class="part">${P.name}</p><ol class="route">${P.ids.map(item).join('')}</ol>`).join('')}
      <p class="part">论文精选</p><ol class="route">
        <li class="wpi ok"><a class="wp" href="#papers" ${cur === 'papers' ? 'aria-current="page"' : ''}><span class="n">文</span><span class="t">论文列表</span></a></li>
        ${K.papers.map(paper => `<li class="wpi ok"><a class="wp" href="#${paper.id}" ${cur === paper.id ? 'aria-current="page"' : ''}><span class="n">↗</span><span class="t">${paper.title}</span></a></li>`).join('')}
      </ol>`;
    const a = nav.querySelector('.route a[aria-current="page"]');
    if (a && a.scrollIntoView && getComputedStyle(nav).position !== 'sticky') a.scrollIntoView({ block: 'nearest', inline: 'center' });
  }

  /* ---- landing page: compact hero + the course map (the chapters as waypoints of a flight route) ---- */
  let hero = null, mapOff = null;
  const mins = c => (film(c) && film(c).minutes) || 0;
  function renderHome(el) {
    const all = CH, done = all.filter(c => K.progress[c.id]).length, totalMin = all.reduce((a, c) => a + mins(c), 0);
    const R = resume(), L = lastSeen();
    /* the waypoint to highlight: the remembered chapter if it is not finished, else the first unfinished ready chapter */
    const curC = (L && !K.progress[L.id] && !(L.n && L.i >= L.n - 1) ? CH.find(c => c.id === L.id) : null) || (R && !K.progress[R.c.id] ? R.c : null) || all.find(c => ready(c) && !K.progress[c.id]) || null;
    const curTag = curC && L && curC.id === L.id ? '上次看到这里' : '下一站';
    const pri = R ? `<a class="btn primary big" href="${R.href}">${R.t}</a>` : hasIntro() ? `<a class="btn primary big" href="#intro">▶ 开始序章</a>` : `<a class="btn primary big" href="#c0">▶ 从第 0 章开始</a>`;
    const sec = R ? (hasIntro() ? `<a class="btn big" href="#intro">重看序章（约 3 分钟）</a>` : '') : `<a class="btn big" href="#c0">直接从第 0 章开始</a>`;
    const wp = (c, k) => {
      const d = !!K.progress[c.id], ok = ready(c), cur = curC && curC.id === c.id;
      const st = d ? '已完成' : !ok ? '制作中' : cur ? curTag : '';
      return `<li class="wpt${d ? ' done' : ''}${ok ? '' : ' wip'}${cur ? ' cur' : ''}" data-k="${k}"><a class="wpa" href="#${c.id}" data-k="${k}" aria-label="第 ${c.num} 章：${c.title}。${c.sub}${mins(c) ? '。约 ' + mins(c) + ' 分钟' : ''}${st ? '。' + st : ''}">
        <span class="dot" aria-hidden="true">${d ? '✓' : c.num}</span><span class="wl"><span class="wn">第 ${c.num} 章${st ? ` <em>${st}</em>` : ''}</span><span class="wt">${c.title}</span><span class="ws">${c.sub}${mins(c) ? ` · 约 ${mins(c)} 分钟` : ''}</span></span></a></li>`;
    };
    const leg = (P, k, extra) => {
      const dn = P.ids.filter(c => K.progress[c.id]).length, m = P.ids.reduce((a, c) => a + mins(c), 0), a = P.ids[0].num, b = P.ids[P.ids.length - 1].num;
      return `<section class="leg"><header class="leg-h"><span class="leg-k">第${['一', '二', '三', '四'][k] || (k + 1)}程</span><h3>${P.name}</h3><span class="leg-m">第 ${a}–${b} 章 · 约 ${(m / 60).toFixed(1)} 小时 · 已完成 ${dn} / ${P.ids.length}</span></header>
        <ol class="wps">${P.ids.map(c => wp(c, CH.indexOf(c))).join('')}${extra || ''}</ol></section>`;
    };
    const fin = `<li class="wpt fin" data-k="${CH.length}"><a class="wpa" href="#papers" data-k="${CH.length}" aria-label="终点：论文精选。阅读论文卡片和解读"><span class="dot" aria-hidden="true">${K.icon('flag', { size: 15 })}</span><span class="wl"><span class="wn">终点</span><span class="wt">论文精选</span><span class="ws">从论文卡片进入专题解读</span></span></a></li>`;
    el.innerHTML = `
<section class="hx">
  <div class="hx-copy">
    <p class="eyebrow">飞控入门 · 从零学起</p>
    <h1 class="disp"><span class="nw">从一架 X500 开始，</span><span class="grad nw">学会飞控</span></h1>
    <p class="lede">写给刚进组的同学，不假设你学过控制理论。每一章是一段<b>点击式导览</b>：你点一下，它走一步；中途停下来让你先猜、动手试、做小测验。</p>
    <div class="cta">${pri}${sec}</div>
    <div class="hx-prog" role="group" aria-label="学习进度"><div class="hx-bar" style="--p:${(done / all.length * 100).toFixed(1)}%"><span></span></div>
      <p><b>${done}</b> / ${all.length} 章已完成 · 全部约 ${(totalMin / 60).toFixed(1)} 小时 · 进度只存在你的浏览器里</p></div>
  </div>
  <div class="land-3d" aria-hidden="true"></div>
</section>
<section class="cmap" aria-labelledby="map-h" id="parts">
  <header class="cmap-h"><h2 id="map-h">课程地图</h2>
    <p>每一章是航线上的一站，沿着航线一程一程往前飞。宽屏上把鼠标停在一站上（触屏上点一下）看它讲什么。</p>
    <ul class="cmap-leg" aria-label="图例"><li><i class="lg done"></i>已完成</li><li><i class="lg cur"></i>${curC ? curTag : '下一站'}</li><li><i class="lg ok"></i>可以看了</li><li><i class="lg wip"></i>建设中</li></ul></header>
  <div class="rmap">
    <svg class="rm-svg" aria-hidden="true"><path class="rm-base"/><path class="rm-lit"/></svg>
    ${PARTS.map((P, k) => leg(P, k, k === PARTS.length - 1 ? fin : '')).join('')}
    <div class="rm-pop" role="status" hidden></div>
  </div>
</section>
<p class="foot">示例飞机：质量约 2.74 kg，推重比约 1.95，悬停约用 51% 推力，接近 Holybro X500 V2 加一个小机械臂的量级。所有实验都做了简化，数值用来建立直觉，不代表真机的结果。三维模型：PX4-gazebo-models（BSD-3-Clause）${K.ours('', '')}。</p>`;
    mountHero(el.querySelector('.land-3d'));
    mountMap(el.querySelector('.rmap'), curC ? CH.indexOf(curC) : -1);
  }

  /* the course map: lays the waypoints out in rows (as many columns as fit; 1 column = a vertical route on phones) and draws
     the route through their markers: along each row, then a "carriage return" in the gap below it (out in the right
     gutter, back along the gap, in from the left gutter).  The lit part runs from the start to the furthest finished or
     current waypoint.  Hover / focus / (touch) first tap shows the waypoint's card; a second tap opens it. */
  function mountMap(map, curK) {
    if (mapOff) mapOff();
    const svg = map.querySelector('svg'), base = svg.querySelector('.rm-base'), lit = svg.querySelector('.rm-lit'), pop = map.querySelector('.rm-pop');
    const items = Array.from(map.querySelectorAll('.wpt')), dots = items.map(li => li.querySelector('.dot'));
    const doneK = items.reduce((a, li, k) => li.classList.contains('done') ? k : a, -1);
    const reach = Math.max(doneK, curK);
    const rm = RMQ;
    let cols = 0, sel = -1, drawn = false;
    function pathOf(P) {
      /* rounded polyline */
      if (P.length < 2) return '';
      const r = 14; let d = `M${P[0][0].toFixed(1)} ${P[0][1].toFixed(1)}`;
      for (let j = 1; j < P.length - 1; j++) {
        const [ax, ay] = P[j - 1], [bx, by] = P[j], [cx, cy] = P[j + 1];
        const l1 = Math.hypot(bx - ax, by - ay), l2 = Math.hypot(cx - bx, cy - by), q = Math.min(r, l1 / 2, l2 / 2);
        if (q < 0.5) { d += ` L${bx.toFixed(1)} ${by.toFixed(1)}`; continue; }
        d += ` L${(bx - (bx - ax) / l1 * q).toFixed(1)} ${(by - (by - ay) / l1 * q).toFixed(1)} Q${bx.toFixed(1)} ${by.toFixed(1)} ${(bx + (cx - bx) / l2 * q).toFixed(1)} ${(by + (cy - by) / l2 * q).toFixed(1)}`;
      }
      const z = P[P.length - 1]; return d + ` L${z[0].toFixed(1)} ${z[1].toFixed(1)}`;
    }
    function layout() {
      if (!map.isConnected) return;
      const W = map.clientWidth, cs = getComputedStyle(map), g = parseFloat(cs.paddingLeft) || 24;
      const n = Math.floor((W - 2 * g) / 122);
      const c = n >= 7 ? 7 : n >= 3 ? n : 1;
      if (c !== cols) { cols = c; map.style.setProperty('--cols', c); map.classList.toggle('one', c === 1); }
      const b = map.getBoundingClientRect();
      svg.setAttribute('width', W); svg.setAttribute('height', map.clientHeight); svg.setAttribute('viewBox', `0 0 ${W} ${map.clientHeight}`);
      const C = dots.map(d => { const r = d.getBoundingClientRect(); return [r.left - b.left + r.width / 2, r.top - b.top + r.height / 2]; });
      const B = items.map(li => li.getBoundingClientRect().bottom - b.top);
      const xR = W - g / 2, xL = g / 2;
      const pts = upTo => {
        const P = [C[0]];
        for (let k = 1; k <= upTo; k++) {
          const a = C[k - 1], z = C[k];
          if (Math.abs(a[1] - z[1]) < 4 || cols === 1) { P.push(z); continue; }
          const y = B[k - 1] + 15;
          P.push([xR, a[1]], [xR, y], [xL, y], [xL, z[1]], z);
        }
        return P;
      };
      base.setAttribute('d', pathOf(pts(C.length - 1)));
      lit.setAttribute('d', reach > 0 ? pathOf(pts(reach)) : '');
      if (!drawn && reach > 0 && !rm() && lit.getTotalLength) {
        const len = lit.getTotalLength(); lit.style.strokeDasharray = len; lit.style.strokeDashoffset = len;
        lit.getBoundingClientRect(); lit.style.transition = 'stroke-dashoffset 1.6s cubic-bezier(.4,0,.2,1)'; lit.style.strokeDashoffset = 0;
        setTimeout(() => { lit.style.strokeDasharray = ''; lit.style.strokeDashoffset = ''; lit.style.transition = ''; }, 1700);
      }
      drawn = true;
      if (sel >= 0) place(sel);
    }
    /* the waypoint card */
    function place(k) {
      const li = items[k], b = map.getBoundingClientRect(), r = li.querySelector('.dot').getBoundingClientRect();
      const W = map.clientWidth, pw = Math.min(300, W - 24);
      pop.style.width = pw + 'px';
      let x = r.left - b.left + r.width / 2 - pw / 2; x = Math.max(12, Math.min(W - pw - 12, x));
      const lb = li.getBoundingClientRect();
      pop.style.left = x + 'px'; pop.style.top = (lb.bottom - b.top + 6) + 'px';
    }
    function show(k, tap) {
      if (cols === 1) return;
      sel = k; const a = items[k].querySelector('.wpa');
      const wn = a.querySelector('.wn').innerHTML, wt = a.querySelector('.wt').textContent, ws = a.querySelector('.ws').textContent;
      pop.innerHTML = `<small>${wn}</small><b>${wt}</b><span>${ws}</span>${tap ? `<a class="btn primary" href="${a.getAttribute('href')}">▶ 打开</a>` : ''}`;
      pop.hidden = false; items.forEach((li, j) => li.classList.toggle('sel', j === k)); place(k);
    }
    function hide() { sel = -1; pop.hidden = true; items.forEach(li => li.classList.remove('sel')); }
    let ptype = 'mouse';
    const onDown = e => { ptype = e.pointerType || 'mouse'; };
    const onOver = e => { const a = e.target.closest('.wpa'); if (a && ptype === 'mouse') show(+a.dataset.k); };
    const onLeave = () => { if (ptype === 'mouse') hide(); };
    const onFocus = e => { const a = e.target.closest('.wpa'); if (a && (ptype === 'mouse' || ptype === 'key')) show(+a.dataset.k); };   // a tap focuses too: the tap handler shows the card
    const onKey = () => { ptype = 'key'; };
    const onClick = e => {
      const a = e.target.closest('.wpa'); if (!a) return;
      if (ptype !== 'mouse' && cols > 1 && sel !== +a.dataset.k) { e.preventDefault(); show(+a.dataset.k, true); }
    };
    const onDoc = e => { if (!map.contains(e.target)) hide(); };
    map.addEventListener('pointerdown', onDown); map.addEventListener('mouseover', onOver); map.addEventListener('mouseleave', onLeave);
    map.addEventListener('focusin', onFocus); map.addEventListener('click', onClick); document.addEventListener('pointerdown', onDoc); document.addEventListener('keydown', onKey);
    const ro = window.ResizeObserver ? new ResizeObserver(() => layout()) : null;
    if (ro) ro.observe(map); else window.addEventListener('resize', layout);
    layout(); requestAnimationFrame(layout);
    if (document.fonts && document.fonts.ready) document.fonts.ready.then(layout, () => {});
    mapOff = () => { if (ro) ro.disconnect(); else window.removeEventListener('resize', layout); document.removeEventListener('pointerdown', onDoc); document.removeEventListener('keydown', onKey); mapOff = null; };
  }
  /* landing hero: the shared film stage, the X500 hovering with its downwash while the camera orbits slowly */
  function mountHero(box) {
    const HOV = 2.74 * K.g / 4;
    const st = { model: K.ours('', 'x500'), x: 0, y: 0, h: 0, roll: 0, pitch: 0, yaw: 0, f1: HOV, f2: HOV, f3: HOV, f4: HOV, spin: 1, rot: 0, ghost: 0,
      h1: 0, h2: 0, h3: 0, h4: 0, arcS: 0, arcR: 0, flow: 0.75, lab: 0, lt: 'num', caz: Math.PI + 0.7, cel: 0.2, cdist: 0.85, cty: 0.0, cfol: 1, v2: 'rear' };
    const R = K.stage3d(box, { model: st.model, offset: false }) || K.stage2d(box, { offset: false });
    hero = R; let t = 0;
    const rm = RMQ();
    R.draw(0, st);
    K.loop(dt => {
      if (!box.isConnected) return;
      t += dt;
      if (!rm) { st.caz = Math.PI + 0.7 + 0.35 * Math.sin(t * 0.12); st.h = 0.03 * Math.sin(t * 1.3); st.roll = 2 * Math.sin(t * 0.7); }
      R.draw(dt, st);
    });
  }

  /* ---- a chapter whose film is still being made ---- */
  function renderWip(el, c) {
    const ok = CH.filter(ready);
    el.innerHTML = `<p class="eyebrow">第 ${c.num} 章</p><h1 class="disp sm">${c.title}</h1><p class="lede">${c.sub}</p>
      <div class="wipbox"><b>这一章正在改成点击式导览，很快上线。</b><span>先看已经做好的章节：</span><div class="cta">${ok.map(x => `<a class="btn primary" href="#${x.id}">▶ 第 ${x.num} 章 · ${x.title}</a>`).join('')}<a class="btn" href="#home">回首页</a></div></div>`;
  }

  /* ---- router ---- */
  let first = true;
  function go() {
    let { id, ref } = parseHash();
    if (id === 'c3film') { location.replace('#c3' + (ref ? '-' + ref : '')); return; }
    /* the very first visit to the home page opens the course intro (序章); ?nointro turns that off (screenshots) */
    const was = first; first = false;
    if (was && id === 'home' && hasIntro() && !introSeen() && !/[?&]nointro\b/.test(location.search)) { try { history.replaceState(null, '', '#intro'); } catch (e) { /* sandboxed */ } id = 'intro'; ref = undefined; }
    if (id === 'intro' && hasIntro()) {
      sset('fc-course-intro', '1');
      const cur = K.film.current;
      if (cur && cur.id === 'intro') { cur.go(ref == null ? 0 : ref); return; }
      leave(); renderNav('intro'); K.film.mount('intro', ref);
      return;
    }
    const c = CH.find(x => x.id === id);
    if (c && ready(c)) {
      const cur = K.film.current;
      if (cur && cur.id === id) { cur.go(ref == null ? 0 : ref); return; }
      leave(); renderNav(id);
      K.film.mount(id, ref);
      return;
    }
    leave();
    if (!c && id !== 'home' && !lesson(id)) id = 'home';
    renderNav(id);
    main.innerHTML = '';
    const wrap = document.createElement('article'); wrap.className = 'lesson' + (id === 'home' ? ' home' : ''); main.appendChild(wrap);
    if (id === 'home') renderHome(wrap);
    else if (c) renderWip(wrap, c);
    else { const L = lesson(id); wrap.innerHTML = `<p class="eyebrow">${L.num || ''}</p><h1 class="disp sm">${L.title}</h1>`; const b = document.createElement('div'); b.className = 'lbody'; wrap.appendChild(b); L.render(b); }
    window.scrollTo(0, 0);
    if (ref && document.getElementById(ref)) document.getElementById(ref).scrollIntoView();
  }
  function leave() {
    if (K.film.current) K.film.current.destroy();
    K.stopAll();
    if (hero) { hero.dispose(); hero = null; }
    if (mapOff) mapOff();
  }
  K.onProgress = () => { if (K.film.current) return; const { id } = parseHash(); renderNav(id); };
  window.addEventListener('hashchange', go);
  go();
})();
