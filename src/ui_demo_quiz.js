'use strict';
/* Hidden showcase for src/ui_quiz.js (route #uiquiz). Only in `build.py --ui` / tools/preview.py, never in the published build. */
K.add({ id: 'uiquiz', num: '—', title: '组件：测验', render(el) {
  el.innerHTML = `<p class="lede">先猜再看（K.predict）、带进度环的测验（K.quiz 升级版）、要点便当格（K.tiles）。</p>
<h2>先猜一猜 · K.predict</h2><div id="uq-p"></div>
<h2>小测验 · K.quiz</h2><div id="uq-q"></div>
<h2>这一章记住三件事 · K.tiles</h2><div id="uq-t"></div>`;

  /* X500: 2.74 kg, 4 motors × 13.1 N = 52.4 N max; hover thrust = m g = 26.88 N -> 51.3 % */
  const m = 2.74, Tmax = 52.4, W = m * K.g, pct = W / Tmax * 100;
  K.predict(el.querySelector('#uq-p'), {
    q: 'X500 重 <b>2.74 kg</b>，四个电机加起来最多能产生 <b>52.4 N</b> 推力。悬停时，推力大约要开到最大值的多少？',
    options: ['约 25 %', '约 51 %', '约 75 %', '100 %'], answer: 1,
    hint: '悬停 = 推力正好托住重量：先算重量 m·g，再除以最大推力。',
    reveal(box) {
      const x0 = 20, w = 560, xw = x0 + w * W / Tmax;
      box.innerHTML = K.fig(K.S.svg(600, 120, `
        <rect x="${x0}" y="40" width="${w}" height="26" rx="5" class="sv-fill-grid"/>
        <rect x="${x0}" y="40" width="${(w * W / Tmax).toFixed(1)}" height="26" rx="5" class="sv-fill-acc"/>
        <line x1="${xw.toFixed(1)}" y1="30" x2="${xw.toFixed(1)}" y2="76" class="sv-l-ink"/>
        ${K.S.text(xw, 24, `重量 m·g = ${W.toFixed(1)} N`, 'sv-n', 'middle')}
        ${K.S.text(x0, 96, '0 N', 'sv-s', 'start')}
        ${K.S.text(x0 + w, 96, `最大 ${Tmax} N`, 'sv-s', 'end')}
        ${K.S.text(xw, 100, `悬停 ≈ ${pct.toFixed(0)} %`, 'sv-big', 'middle')}`, '悬停推力占最大推力的比例'),
        `2.74 × 9.81 = ${W.toFixed(2)} N，${W.toFixed(2)} ÷ 52.4 ≈ ${(W / Tmax).toFixed(3)}，也就是一半左右。剩下的一半是机动和抗风的余量。`);
    },
  });

  K.quiz(el.querySelector('#uq-q'), 'uiquiz', [
    { q: '悬停时，四个电机的总推力等于什么？', o: ['飞机的重量 m·g', '最大推力', '零', '重量的两倍'], a: 0,
      e: '悬停 = 不升不降，竖直方向受力平衡：总推力 = m·g。', h: '不升也不降，说明竖直方向的力怎样？' },
    { q: '想让飞机向左平移，第一步做什么？', o: ['四个桨一起加速', '让机身向左倾', '让机身向右倾', '只转头'], a: 1,
      e: '推力垂直于机身，机身向左倾，推力才有朝左的分量。', h: '推力箭头插在机身上，要有向左的分量，机身该往哪边倒？' },
    { q: '推重比 1.95 意味着什么？', o: ['最大推力约是重量的 1.95 倍', '电池能飞 1.95 倍时间', '飞机重 1.95 kg', '桨转速 1.95 万转'], a: 0,
      e: '52.4 N ÷ 26.9 N ≈ 1.95：开满油门时推力是重量的约 1.95 倍。' },
  ]);

  K.tiles(el.querySelector('#uq-t'), [
    { icon: 'propeller', title: '四个转速 = 一个总推力 + 三个力矩', text: '混控表负责两边互换：想要什么力和力矩，就算出每个电机该转多快。' },
    { icon: 'gauge', stat: { v: 51, unit: '%' }, title: 'X500 悬停用掉约一半推力', text: '26.9 N ÷ 52.4 N。剩下的留给机动和抗风。' },
    { icon: 'drone', title: '想平移，先倾斜', text: '推力垂直于机身；倾斜后要把推力加到 ÷ cosθ 才不掉高。' },
    { icon: 'arrow-back-up', title: '和第 2 章的关系', text: '“机身倾斜多少”用的就是第 2 章的姿态角。', href: '#c2', go: '回顾第 2 章' },
  ]);
} });
