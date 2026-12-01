/* 论文精选：placeholder for the selected-papers part (content to be added later; one card per paper). */
K.add({ id: 'papers', num: '文', title: '论文精选', sub: '建设中：之后在这里收录精选论文', render(el) {
  el.innerHTML = `<p class="lead1">这一部分还在建设中。</p>
<p>之后会在这里收录精选论文：每篇一张卡片，写清要解决的问题、方法、实验设置、关键数字和局限，并链接到前面对应的章节。</p>`;
} });
