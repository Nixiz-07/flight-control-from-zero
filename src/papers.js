/* Paper catalogue and registration. Detail modules load after this file, before app.js. */
K.papers = [];
K.addPaper = paper => {
  K.papers.push(paper);
  K.add(paper);
};
K.add({ id: 'papers', num: '文', title: '论文精选', render(el) {
  el.innerHTML = `<p class="lede">把飞控论文拆成能读懂、能和课程知识对照的解读。</p>
    <div class="paper-list" aria-label="论文列表">
      ${K.papers.map(paper => `<a class="card paper-card" href="#${paper.id}">
        <div><span class="paper-tag">论文解读 · 学习与控制</span><div class="paper-title">${paper.title}</div>
        <p class="paper-desc">${paper.description}</p></div>
        <span class="paper-link">阅读论文解读 →</span>
      </a>`).join('')}
    </div>
    <p class="paper-note">论文解读会区分论文报告的结果与我们的解释；实验条件、数字和结论以原文为准。</p>`;
} });
