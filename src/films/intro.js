/* 序章 · 这门课怎么学 — the course-opening film (engine: src/film.js; author manual: FILM_GUIDE.md).
   Not a numbered chapter: id 'intro', label '序章', not in the chapter catalogue or the progress totals (src/app.js).
   It opens by itself on the very first visit to the home page (app.js remembers that in localStorage, with an in-memory
   fallback), has a "跳过序章" link in its header, and is reachable later from the home hero and the nav.
   Built after the chapter films (build.py), so the part chips and the total minutes are read from K.FILMS.
   Numbers: m = 2.74 kg, W = 26.9 N, T_max = 1.95 W = 52.4 N, hover 51 % — the course constants. */
(function () {
  const PI = Math.PI, ro = K.film.ro;
  const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, HOV = W / 4, HPCT = 100 / 1.95;
  const hov4 = { f1: HOV, f2: HOV, f3: HOV, f4: HOV };
  const UP4 = { f1: HOV + 1.2, f2: HOV + 1.2, f3: HOV + 1.2, f4: HOV + 1.2 };
  const ids = Array.from({ length: 19 }, (_, k) => 'c' + k);
  const totalMin = ids.reduce((a, id) => a + ((K.FILMS[id] && K.FILMS[id].minutes) || 0), 0);
  const hours = totalMin / 60;
  /* plain-language names of the chapters (no unexplained acronyms in the intro; each chapter explains its own terms) */
  const P1 = [['第 0 章', '全貌', '从看见到转桨，分几层'], ['第 1 章', '硬件', '电机、桨、电池、飞控板'], ['第 2 章', '坐标和姿态', '怎么说清“朝哪、歪多少”'],
    ['第 3 章', '为什么能飞', '四个桨，四种动作'], ['第 4 章', '动力学', '力怎样变成运动'], ['第 5 章', '传感器', '各有毛病，怎么合起来'], ['第 6 章', '飞控软件', '最常用的开源飞控 PX4']];
  const P2 = [['第 7 章', '反馈', '看差多少，就改多少'], ['第 8 章', '一环套一环', '外环管位置，内环管姿态'], ['第 9 章', '稳不稳、快不快', '会不会抖，跟得多快'],
    ['第 10 章', '一次算出全部增益', '按“误差 + 力气”记账'], ['第 11 章', '用模型反算', '先定加速度，再算推力'], ['第 12 章', '大角度不出错', '直接在“转动”上算误差'],
    ['第 13 章', '平滑的路线', '航点之间怎么连'], ['第 14 章', '抗干扰', '先估出风，再抵消'], ['第 15 章', '边飞边补', '模型错了也能跟上'],
    ['第 16 章', '向前看几步', '预测未来，挑最好的动作'], ['第 17 章', '带机械臂飞', '手臂一动，机身怎么稳']];
  const P3 = [['第 18 章', '论文里的数学物理', '李群、稳定性、最优控制、概率学习、气动、特殊平台'], ['论文精选', '建设中', '之后每篇一张卡片']];
  const chips = L => L.map(([n, t, s]) => ({ t: `<small style="font:600 11px var(--f-mono);color:var(--soft);display:block">${n}</small>${t}`, s }));
  const upTo = k => Array.from({ length: k + 1 }, (_, j) => j);

  /* tiny live demo: one throttle slider, vertical motion only */
  function throttle(box, api) {
    const d = K.demo(box, '动手', '油门：四个桨一起');
    const tl = K.telemetry(d, [{ key: 'T', label: '总推力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, TMAX] }, { key: 'W', label: '重量', unit: 'N', fmt: v => v.toFixed(1) },
      { key: 'v', label: '上下', fmt: v => v }]);
    const c = K.box(d, 'controls');
    const sl = K.slider(c, { id: 'intro-thr', label: '油门（开满的百分之几）', min: 0, max: 100, step: 1, value: 30, fmt: v => v + ' %' });
    K.box(d, 'assume', '<b>简化：</b>只算上下方向，另加了一点空气阻力，让它好控制。真飞机上，这个油门由飞控自己找（第 7 章）。');
    const R = api.R, land = () => (R && R.landH ? R.landH() : -1.02);
    let h = land(), v = 0, hold = 0;
    api.set({ spin: 1, rot: 1, wt: 1, flow: 0.6 });
    api.loop(dt => {
      const T = sl.v / 100 * TMAX, a = (T - W) / M;
      v += (a - 2.2 * v) * dt; h += v * dt;
      const lo = land(), hi = 0.55;
      if (h <= lo) { h = lo; if (v < 0) v = 0; }
      if (h >= hi) { h = hi; if (v > 0) v = 0; }
      api.set({ h, f1: T / 4, f2: T / 4, f3: T / 4, f4: T / 4, flow: 0.25 + 0.75 * sl.v / 100 });
      const dir = h <= lo + 1e-3 && T < W ? '没离地' : Math.abs(v) < 0.03 ? '停住' : v > 0 ? '往上' : '往下';
      tl.set({ T, W, v: dir });
      hold = Math.abs(sl.v - HPCT) <= 1.2 && h > lo + 0.05 ? hold + dt : 0;
      if (hold > 1.2) api.done(`停住了：推力 ≈ 重量 ${W.toFixed(1)} N，正好是开满（${TMAX.toFixed(1)} N）的约 ${Math.round(HPCT)} %。`);
    });
  }

  K.film({
    id: 'intro', label: '序章', title: '这门课怎么学', sub: '课程是什么、两个部分各学什么、导览怎么操作', minutes: 3,
    model: 'x500', phys: { m: M, twr: 1.95 }, kf: 0.028,
    skip: { t: '跳过序章 ›', href: '#home' },
    state: { wt: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.3, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.6, cty: 0.02 },
      wide: { caz: PI + 1.1, cel: 0.2, cdist: 3.0, cty: -0.35 }, top: { caz: PI, cel: 1.3, cdist: 1.5, cty: 0 }, rear: { caz: PI, cel: 0.16, cdist: 1.9, cty: 0 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: { arrows: [{ id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', label: `重量 ${W.toFixed(1)} N`, legend: '重量（向下）' }] },
    scenes: [
      /* ---------- 这门课 ---------- */
      { sec: '这门课', id: 'cover', kick: '序章', say: '先花 3 分钟，看看这门课怎么学。', toc: '这门课是什么',
        sub: '这是一门写给新同学的飞控入门课。<b>飞控</b> = 飞行控制：飞机上的小电脑，以及它让飞机听话的那套方法。不需要学过控制理论。',
        note: '点击画面任意处，或按 → / 空格，进入下一幕。不想看？点右上角“跳过序章”。',
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, flow: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.18, cdist: 1.8 }, dur: 7, amb: 1 }, { at: 0.7, show: '.flm-note' }] },
      { id: 'route', type: 'count', kick: '从哪里到哪里', say: '从“一架无人机由什么组成”，到读懂飞控论文。', small: 1, toc: '19 章，从零到论文',
        sub: `每章 12–28 分钟，可以分几次看完。看到哪一幕，浏览器会记住，首页的“继续上次”能接着看。`,
        read: [ro('章节', 19, 0, '章', 'acc'), ro('总时长', hours, 1, '小时', 'b', `约 ${totalMin} 分钟 ÷ 60 =`), ro('需要先学的控制课', 0, 0, '门', 'warn')],
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0, flow: 0 },
        beats: [{ at: 0.3, set: { spin: 1, flow: 0.7 }, dur: 1 }, { at: 0.5, show: '.r0' }, { at: 1.1, set: { h: 0 }, dur: 2.4 }, { at: 1.3, show: '.r1' }, { at: 2.1, show: '.r2' }] },

      /* ---------- 两个部分 ---------- */
      { sec: '三个部分', id: 'part1', kick: '第一部分 · 无人机基础', say: '先认识这架飞机：由什么组成，为什么能飞。', small: 1, toc: '第一部分：无人机基础',
        sub: '7 章（第 0–6 章）。学完你会知道：一架四旋翼从传感器到电机，每一块在做什么。',
        chips: chips(P1), chipCols: 4, chipColsPhone: 2, tall: 1,
        st: { cam: 'hero', cdist: 2.2, rot: 0 },
        beats: [{ at: 0.3, set: { explode: 1 }, dur: 1.6 }].concat(P1.map((_, k) => ({ at: 0.6 + k * 0.4, chip: upTo(k) }))) },
      { id: 'part2', kick: '第二部分 · 经典控制方法', say: '再学让它听话的经典方法。', toc: '第二部分：经典控制方法',
        sub: '11 章（第 7–17 章），每章一种思路：它想解决什么问题，要付出什么代价，用在这架飞机上效果怎样。学完还有第 18 章，把工具带到论文里。',
        chips: chips(P2), chipCols: 4, chipColsPhone: 2, tall: 1,
        st: { cam: 'hero', cdist: 2.6, cfol: 0.6 },
        beats: [{ at: 0.4, set: { roll: 14 }, dur: 0.8 }, { at: 1.0, set: { y: 0.6 }, dur: 2.4 }, { at: 2.4, set: { roll: -10 }, dur: 0.8 }, { at: 3.4, set: { roll: 0, y: 0.6 }, dur: 0.8 }]
          .concat(P2.map((_, k) => ({ at: 0.5 + k * 0.32, chip: upTo(k) }))) },

      { id: 'part3', kick: '第三部分 · 论文里的数学物理', say: '最后，把论文里没讲过的那部分数学物理补上。', toc: '第三部分：论文里的数学物理',
        sub: '第 18 章不再重复前面 17 章，而是专门讲论文里用到、课上没展开的硬内容：李群与 SE(3)、Lyapunov/ISS、最优控制与 MPC 的数学、GP/neural ODE、叶素气动与动态入流、吊挂与扑翼的拉格朗日力学。',
        chips: chips(P3), chipCols: 2, chipColsPhone: 1, tall: 1,
        st: { cam: 'hero', cdist: 2.4, cfol: 0.6 },
        beats: [{ at: 0.3, set: { roll: 8, pitch: -6 }, dur: 1.2 }, { at: 0.9, chip: 0 }, { at: 1.5, chip: [0, 1] }, { at: 2.0, set: { roll: 0, pitch: 0 }, dur: 1.2 }] },

      /* ---------- 学完以后 ---------- */
      { sec: '学完以后', id: 'after', kick: '学完以后', say: '学完以后，你能做到这三件事。', toc: '学完能做什么',
        list: ['看懂一架四旋翼从传感器到电机，每一环在做什么。', '在仿真里调一个控制器，并说出它好在哪、差在哪。', '拿到一篇飞控论文，知道它改了哪一环、和谁比、赢在哪里。'],
        note: '课程地图的最后一站是“论文精选”：还在建设中。第 18 章先把论文里最难的数学物理补上。',
        st: { cam: 'hero', caz: PI + 0.5 },
        beats: [{ at: 0.4, show: '.k0' }, { at: 1.2, show: '.k1' }, { at: 2.0, show: '.k2' }, { at: 2.8, show: '.flm-note' }, { at: 0.2, set: { caz: PI + 1.1 }, dur: 8, amb: 1 }] },
      { id: 'rw', kick: '换个想法', rw: { from: '飞控 = 一堆公式？', to: '飞控 = 让飞机听话的一串反馈环，每章都能动手试。' }, toc: '飞控不是一堆公式',
        sub: '<b>反馈</b> = 先看看现在离目标差多少，再决定怎么改；改完再看，一圈一圈地转，所以叫“环”。看飞机：它被推歪了，自己又摆正。第 7 章从这里讲起。',
        st: { cam: 'rear' },
        beats: [{ at: 0.3, set: { roll: 16 }, dur: 0.5, e: 'out' }, { at: 0.9, set: { roll: 0 }, dur: 1.4 }, { at: 1.2, strike: 1 }, { at: 2.0, type: 1 }] },

      /* ---------- 怎么用导览 ---------- */
      { sec: '怎么用导览', id: 'click', kick: '操作 1 · 点一下', say: '点一下，走一步。', toc: '点一下，走一步',
        cap: '现在就试：<b>点一下</b>画面任意处，让桨转起来。',
        sub: '键盘的 → 或空格、右下角的“继续”按钮也一样；手机上向左滑。',
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0, flow: 0 },
        beats: [{ click: true, set: { spin: 1, flow: 0.8 }, dur: 0.8, cap: '桨转起来了。<b>再点一下</b>：起飞。' },
          { click: true, set: { h: 0, rot: 1 }, dur: 2, cap: '飞起来了，青色箭头 = 每个桨的推力。<b>再点一下</b>：往右歪一下。' },
          { click: true, set: { roll: 16 }, dur: 0.7, cap: '动画在放的时候点一下，会直接跳到它的结尾。全部放完，再点一下就进入下一幕。' }, { at: 1.0, set: { roll: 0 }, dur: 1 }] },
      { id: 'back', kick: '操作 2 · 回看', say: '没看清？按 ← 回上一幕。', toc: '按 ← 回上一幕',
        sub: '回去的那一幕会直接停在<b>最后的样子</b>，不用再等动画。现在就试：按 <b>←</b>，看到飞机已经停在空中，再按 <b>→</b> 回来。没有键盘？点右下角的“‹”，手机上向右滑。',
        st: { cam: 'hero', caz: PI + 1.2 } },
      { id: 'guess', type: 'pause', kick: '操作 3 · 先猜', say: '四个桨一起加速，飞机会怎样？', toc: '先猜，再看答案',
        sub: '看到虚线框，先自己猜一个答案，再点一下看。猜错没关系：先猜再看，记得更牢。',
        think: { a: '直直往上升，不会往前飞。', why: '推力总是朝着机身的“头顶”。四个一样大，没有理由偏向哪边。想往前飞要先“低头”，第 3 章细讲。' },
        st: { cam: 'rear', cdist: 2.4, cty: 0.15 },
        beats: [{ click: true, reveal: 1, set: Object.assign({ h: 0.45 }, UP4), dur: 2, e: 'in' }, { at: 2.1, set: hov4, dur: 0.4 }] },
      { id: 'demo', type: 'demo', kick: '操作 4 · 动手', say: '把油门推到刚好托住飞机。', toc: '动手：找到悬停油门',
        task: '<ol><li>拖动“油门”滑块，看四个桨的青色推力箭头变长。</li><li>推力比重量（红色箭头）大，飞机往上走；比重量小，往下掉。</li><li>先推高让它离地，再慢慢往回拉，找到让它停在半空几乎不动的那一格。提示：大约一半。</li></ol>',
        sub: '在实验里点击不会翻页；做完了点右下角的“继续”。',
        st: { cam: 'hero', cdist: 2.6, cty: -0.3, h: -0.9, spin: 1 }, mount: throttle },
      { id: 'quiz', type: 'quiz', q: '想回到上一幕再看一遍，应该按哪个键？', toc: '小测验：哪个键回看',
        sub: '每章最后有 4–6 道这样的小题。选错会告诉你错在哪，可以再选；全部答对，这一章在课程地图上亮起（只记在你的浏览器里）。',
        o: ['→ 或空格', '←', 'A', 'F'], a: 1,
        e: '← 回到上一幕，而且直接停在它最后的样子。→ 和空格正好相反，是往前走。',
        w: { 0: '→ 和空格是“继续”，会走到下一幕，不是回去。', 2: 'A 是自动播放：一幕放完，自己往下走。', 3: 'F 是全屏。' },
        h: '回去看 @{back}。', st: { cam: 'hero' } },
      { id: 'drawer', kick: '操作 5 · 深入和目录', say: '想多知道一点？点“深入”。', toc: '深入抽屉和目录',
        sub: '带书本图标的按钮会从右边拉出一个抽屉，放细节和出处，<b>不看也能看懂主线</b>。按 Esc 或“关闭”收起。右上角的“目录”列出这一章的每一幕和全部抽屉，点哪一幕就跳到哪一幕。',
        st: { cam: 'top', cel: 1.1, cdist: 1.8 },
        more: [{ t: '这门课用的示例飞机', html: `<p>整门课都用同一架四旋翼：质量约 <b>2.74 kg</b>，重量约 <b>${W.toFixed(1)} N</b>（N 是力的单位，1 kg 的东西大约重 9.8 N）。四个桨开满一共能推 <b>${TMAX.toFixed(1)} N</b>，是重量的 1.95 倍（这叫推重比），所以悬停只用约 ${Math.round(HPCT)} % 的推力。</p>
<p>它接近 Holybro X500 V2（一种常见的 500 mm 四旋翼机架）加一个小机械臂的量级。所有实验都做了简化，数值用来建立直觉，不代表真机的结果。</p>
<p>三维模型：PX4 仿真用的 x500 模型（PX4-gazebo-models，BSD-3-Clause）。</p>` }] },
      { id: 'keys', kick: '操作 6 · 自动播放和全屏', say: '按 A 自动播放，按 F 全屏。', toc: 'A 自动播放，F 全屏',
        sub: '自动播放在实验和小测验前会停下，等你动手；右下角的“自动”按钮和 A 键一样。手机上没有键盘：点画面、左右滑就够了。',
        chips: [{ t: '点击 / → / 空格', s: '继续' }, { t: '←', s: '回上一幕' }, { t: 'A', s: '自动播放，再按停' }, { t: 'F', s: '全屏，Esc 退出' }], chipCols: 2,
        st: { cam: 'hero', caz: PI + 0.4 },
        beats: [{ at: 0.4, chip: 0 }, { at: 1.0, chip: [0, 1] }, { at: 1.6, chip: [0, 1, 2] }, { at: 2.2, chip: [0, 1, 2, 3] }, { at: 0.2, set: { caz: PI + 1.0 }, dur: 8, amb: 1 }] },

      /* ---------- 出发 ---------- */
      { sec: '出发', id: 'go', type: 'end', kick: '准备好了', say: '从第 0 章开始，一站一站往前飞。', toc: '出发',
        sub: `第 0 章先看一架自主无人机的全貌（约 ${(K.FILMS.c0 && K.FILMS.c0.minutes) || 12} 分钟）。也可以先去课程地图挑一章。序章随时能从首页和左边的目录再打开。`,
        btns: [{ t: '▶ 从第 0 章开始', href: '#c0', pri: 1 }, { t: '看课程地图', href: '#home' }],
        st: { cam: 'hero', cdist: 2.8, cfol: 0.5 },
        beats: [{ at: 0.4, set: { pitch: -10 }, dur: 0.8 }, { at: 1.0, set: { x: 0.8, h: 0.12 }, dur: 3.2 }, { at: 3.4, set: { pitch: 0 }, dur: 0.8 }] },
    ],
  });
})();
