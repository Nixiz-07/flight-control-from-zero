/* Paper detail. Load before app.js; #paper2 is the public route. */
(() => {
  K.addPaper({ id: 'paper2', num: '论文精读',
    description: '从刚体方程、增量控制律、同步滤波、闭环传递函数到 LMS 在线学习，结合论文全部 27 张图完整读懂 Adaptive INDI。',
    title: 'Adaptive Incremental Nonlinear Dynamic Inversion',
    sub: '公式推导、原论文图解与实验结论：微型飞行器如何边飞边测、边飞边学',
    render(el) {
      const fig = (n, title, reading) => `
        <figure class="paper-figure paper-original">
          <a href="assets/img/papers/adaptive-indi/paper/fig-${String(n).padStart(2, '0')}.png" target="_blank" rel="noopener noreferrer" aria-label="打开原论文图 ${n} 大图">
            <img src="assets/img/papers/adaptive-indi/paper/fig-${String(n).padStart(2, '0')}.png" alt="原论文 Fig. ${n}：${title}" loading="lazy">
          </a>
          <figcaption><b>原论文 Fig. ${n} · ${title}</b>${reading ? ` ${reading}` : ''}<br>图源：Smeur、Chu、de Croon（2016），教学引用；点击查看大图。</figcaption>
        </figure>`;

      el.classList.add('paper-body');
      el.innerHTML = `
        <p class="paper-kicker">论文精读 · 飞行控制 / INDI / 在线自适应</p>
        <p class="lede">这篇论文不是只把 PID 换成另一条控制律。它把姿态控制重新组织成三层：外环给出期望角加速度，INDI 根据刚刚测到的角加速度计算下一小步电机增量，LMS 再在线修正“电机变化会产生多少角加速度”。下面按论文的推导顺序，把公式、框图和全部 27 张实验图连起来读。</p>
        <div class="paper-callout"><b>一句话抓住全文：</b>传统 NDI 用完整模型预测当前动力学再求逆；INDI 用传感器测量替代大部分模型；Adaptive INDI 继续在线学习剩下的输入—角加速度映射。</div>

        <section class="paper-section">
          <h2>1. 先建立问题：为什么需要“增量”动态逆？</h2>
          <p>微型四旋翼的惯量、螺旋桨效率、电池电压和气动环境都会变化。重心偏移、保护框和阵风还会引入未建模力矩。完整非线性动态逆（NDI）理论上可以抵消耦合，但它把模型误差直接带进控制律。INDI 的策略是：不重算全部力矩，只围绕当前采样点计算一小步输入增量。</p>
          <div class="paper-flow method">
            <div><b>PID</b><span>模型要求低；持续扰动通常等待积分项慢慢建立补偿。</span></div>
            <div><b>NDI</b><span>用完整非线性模型求逆；模型失配会直接破坏抵消效果。</span></div>
            <div><b>INDI</b><span>把当前未知动力学压进测得的角加速度，只求局部输入增量。</span></div>
            <div><b>Adaptive INDI</b><span>再用 LMS 在线学习控制效能，适应构型与执行器变化。</span></div>
          </div>
          <div class="paper-symbols">
            <div><b>&Omega; = [p,q,r]<sup>T</sup></b><br>机体系滚转、俯仰、偏航角速度</div>
            <div><b>&omega; = [&omega;<sub>1</sub>…&omega;<sub>4</sub>]<sup>T</sup></b><br>四个旋翼转速</div>
            <div><b>&nu;</b><br>外环给出的期望角加速度（virtual control）</div>
            <div><b>G<sub>1</sub>, G<sub>2</sub>, G<sub>3</sub></b><br>稳态力矩、旋翼加速反作用力矩、陀螺耦合效能</div>
          </div>
        </section>

        <section class="paper-section paper-wide">
          <h2>2. 飞行器与总体控制结构（Fig. 1–5）</h2>
          <div class="paper-gallery">
            ${fig(1, 'Bebop 四旋翼与机体系坐标、旋翼编号', '先确认 X/Y/Z 轴和 M1–M4 编号，后面的 G 矩阵每一列都对应一个电机。')}
            ${fig(2, 'INDI 完整控制框图', '主线是 ν → 角加速度误差 → 电机增量；H(z) 同时作用于角速度反馈和电机状态基准。')}
            ${fig(3, 'MAV 模块内部结构', 'G1 对应稳态转速增量，G2 对应转速变化率；二者共同形成角加速度增量。')}
            ${fig(4, '没有电机转速反馈时的执行器状态估计', '若不能直接测 ω，就用执行器模型 A′(z) 重建状态，但估计信号仍要与 H(z) 的延迟同步。')}
            ${fig(5, '外环姿态 PD 与内环 INDI', '外环由角度误差和角速度误差生成 ν；内环把 ν 转换成电机命令。')}
          </div>
          <p>Fig. 2 是整篇论文最重要的图。看图时不要只盯着伪逆块：真正决定闭环能否按推导工作的是 <b>执行器动态 A(z)、滤波器 H(z) 与一个采样延迟 z<sup>−1</sup> 的配合</b>。</p>
        </section>

        <section class="paper-section">
          <h2>3. 公式主线（一）：从刚体力矩到局部增量模型</h2>
          <p>论文把控制力矩、未知气动力矩和旋翼角动量效应写进刚体旋转方程：</p>
          <div class="paper-equation">I<sub>v</sub>Ω̇ + Ω × I<sub>v</sub>Ω = M<sub>c</sub>(&omega;) + M<sub>a</sub>(Ω,v) − M<sub>r</sub>(&omega;,ω̇,Ω) <span class="eqno">(6)</span></div>
          <p>整理后，角加速度可以分成未知机体/气动部分 F，以及三类可由旋翼输入解释的效应：</p>
          <div class="paper-equation">Ω̇ = F(Ω,v) + ½G<sub>1</sub>&omega;<sup>2</sup> − T<sub>s</sub>G<sub>2</sub>ω̇ − C(Ω)G<sub>3</sub>&omega; <span class="eqno">(8)</span></div>
          <ul class="paper-reading">
            <li><b>G<sub>1</sub>&omega;<sup>2</sup>：</b>旋翼稳态推力/阻力矩，含机体惯量、力臂和螺旋桨系数。</li>
            <li><b>G<sub>2</sub>ω̇：</b>旋翼加减速改变角动量时，机体受到的反作用力矩；快速偏航尤其依赖它。</li>
            <li><b>C(Ω)G<sub>3</sub>&omega;：</b>旋翼角动量与机体角速度的陀螺耦合。</li>
          </ul>
          <p>围绕当前工作点 (&Omega;<sub>0</sub>, &omega;<sub>0</sub>) 做一阶泰勒展开。未知的 F 不需要单独建模，因为它已经包含在当前测得的 Ω̇<sub>0</sub> 里：</p>
          <div class="paper-equation">Ω̇ = Ω̇<sub>0</sub> + G<sub>1</sub>diag(&omega;<sub>0</sub>)(&omega;−&omega;<sub>0</sub>) + T<sub>s</sub>G<sub>2</sub>(ω̇−ω̇<sub>0</sub>) − C(Ω<sub>0</sub>)G<sub>3</sub>(&omega;−&omega;<sub>0</sub>) <span class="eqno">(14)</span></div>
          <div class="paper-callout"><b>INDI 的核心就在 Eq. (14)：</b>当前未知动力学不再靠模型算，而由 Ω̇<sub>0</sub> 这次测量“打包”；模型只负责描述输入改变后的局部斜率。</div>
        </section>

        <section class="paper-section">
          <h2>4. 公式主线（二）：滤波、离散化与最终控制律</h2>
          <p>陀螺角速度微分会放大振动噪声，所以论文采用二阶低通滤波器，控制回路参数为 &omega;<sub>n</sub>=50 rad/s、&zeta;=0.55：</p>
          <div class="paper-equation">H(s) = &omega;<sub>n</sub><sup>2</sup> / (s<sup>2</sup> + 2&zeta;&omega;<sub>n</sub>s + &omega;<sub>n</sub><sup>2</sup>) <span class="eqno">(15)</span></div>
          <p>因为 Ω̇<sub>f</sub> 已经被滤波并延迟，展开点中的 Ω 和 &omega; 也必须采用同一时间基准。再用 ω̇ = (&omega;−&omega;z<sup>−1</sup>)/T<sub>s</sub> 离散化，得到：</p>
          <div class="paper-equation-group">
            <div class="paper-equation">Ω̇ = Ω̇<sub>f</sub> + G<sub>1</sub>diag(&omega;<sub>f</sub>)(&omega;−&omega;<sub>f</sub>) + G<sub>2</sub>(&omega;−&omega;z<sup>−1</sup>−&omega;<sub>f</sub>+&omega;<sub>f</sub>z<sup>−1</sup>) − C(Ω<sub>f</sub>)G<sub>3</sub>(&omega;−&omega;<sub>f</sub>) <span class="eqno">(17)</span></div>
            <div class="paper-equation">Ω̇ = Ω̇<sub>f</sub> + [G<sub>1</sub>diag(&omega;<sub>f</sub>)+G<sub>2</sub>−C(Ω<sub>f</sub>)G<sub>3</sub>](&omega;−&omega;<sub>f</sub>) − G<sub>2</sub>z<sup>−1</sup>(&omega;−&omega;<sub>f</sub>) <span class="eqno">(18)</span></div>
          </div>
          <p>令预测角加速度等于期望值 &nu;，再对输入求伪逆，就得到一般形式的 INDI 控制律：</p>
          <div class="paper-equation">&omega;<sub>c</sub> = &omega;<sub>f</sub> + [G<sub>1</sub>diag(&omega;<sub>f</sub>)+G<sub>2</sub>−C(Ω<sub>f</sub>)G<sub>3</sub>]<sup>+</sup>{&nu;−Ω̇<sub>f</sub>+G<sub>2</sub>z<sup>−1</sup>(&omega;<sub>c</sub>−&omega;<sub>f</sub>)} <span class="eqno">(19)</span></div>
          <p>飞行数据最小二乘辨识表明：删去 G<sub>3</sub> 只让平方误差增加约 0.2%，把 &omega;<sup>2</sup> 的局部关系简化为线性只增加约 0.9%。因此论文实际采用：</p>
          <div class="paper-equation">&omega;<sub>c</sub> = &omega;<sub>f</sub> + (G<sub>1</sub>+G<sub>2</sub>)<sup>+</sup>{&nu;−Ω̇<sub>f</sub>+G<sub>2</sub>z<sup>−1</sup>(&omega;<sub>c</sub>−&omega;<sub>f</sub>)} <span class="eqno">(21)</span></div>
          <p>其中上标 + 是 Moore–Penrose 伪逆。它同时完成两件事：把三轴期望角加速度映射到四个电机增量，以及在冗余输入中进行控制分配。</p>
        </section>

        <section class="paper-section">
          <h2>5. 公式主线（三）：为什么同步后闭环只剩执行器动态？</h2>
          <p>令电机增量 e<sub>&omega;</sub>=&omega;<sub>c</sub>−&omega;<sub>f</sub>。论文依次计算三个小环节：</p>
          <div class="paper-equation-group">
            <div class="paper-equation">TF<sub>Ω̇err→e&omega;</sub>(z) = (G<sub>1</sub>+G<sub>2</sub>−G<sub>2</sub>z<sup>−1</sup>)<sup>+</sup> <span class="eqno">(22)</span></div>
            <div class="paper-equation">TF<sub>e&omega;→&omega;</sub>(z) = I[1−A(z)H(z)z<sup>−1</sup>]<sup>−1</sup>A(z) <span class="eqno">(23)</span></div>
            <div class="paper-equation">TF<sub>&omega;→Ω̇</sub>(z) = G<sub>1</sub>+G<sub>2</sub>−G<sub>2</sub>z<sup>−1</sup> <span class="eqno">(24)</span></div>
          </div>
          <p>控制效能项在开环中相消，得到：</p>
          <div class="paper-equation">TF<sub>Ω̇err→Ω̇</sub>(z) = I[1−A(z)H(z)z<sup>−1</sup>]<sup>−1</sup>A(z) <span class="eqno">(25)</span></div>
          <p>再闭合角加速度反馈后，滤波器和延迟项继续相消：</p>
          <div class="paper-equation">TF<sub>&nu;→Ω̇</sub>(z) = I A(z) <span class="eqno">(26)</span></div>
          <div class="paper-equation">TF<sub>d→Ω̇</sub>(z) = I[1−A(z)H(z)z<sup>−1</sup>] <span class="eqno">(27)</span></div>
          <p>Eq. (26) 说明从虚拟输入到角加速度的闭环响应主要由执行器动态决定；Eq. (27) 说明常值扰动会按执行器、滤波器和一个采样延迟的速度被抵消。<b>这两个漂亮结论成立的前提，就是输入基准与角加速度反馈必须同步。</b></p>
          <figure class="paper-figure">
            <img src="assets/img/papers/adaptive-indi/synchronized-feedback.svg" alt="角速度测量和电机状态经过匹配滤波与延迟后进入 INDI 控制律" loading="lazy">
            <figcaption>按论文 Fig. 2–4 重绘的时序示意：不是简单“多加一个滤波器”，而是让反馈量和增量基准对应同一历史时刻。图：课程作者，CC BY 4.0。</figcaption>
          </figure>
        </section>

        <section class="paper-section paper-wide">
          <h2>6. 实验装置与基线跟踪（Fig. 6–11）</h2>
          <p>平台是 396.2 g 的 Parrot Bebop，传感器与控制环均运行在 512 Hz。作者用机头配重制造持续俯仰力矩，用每个 12 g 的保护框改变惯量和气流，并用双脉冲分别检验滚转与偏航。</p>
          <div class="paper-gallery">
            ${fig(6, '机头前方的配重容器', '42.5 g 配重放在质心前约 11 cm，制造持续而非瞬时的俯仰扰动力矩。')}
            ${fig(7, '安装保护框的 Bebop', '保护框同时改变转动惯量和桨周气流，用来构造控制效能失配。')}
            ${fig(8, '滚转双脉冲中的角加速度', '实测 ṗ 更接近经执行器模型滤过的参考 ṗrefA，而不是瞬时参考 ṗref，正好对应 Eq. (26)。')}
            ${fig(9, 'INDI 的 30° 滚转双脉冲响应', '约 0.2 s 到达参考，超调很小。')}
            ${fig(10, 'PID 的滚转双脉冲响应', '上升时间与超调总体接近 INDI；论文并未声称 INDI 在普通跟踪上天然快很多。')}
            ${fig(11, '取消滤波延迟补偿后的 INDI', '明显持续振荡，直接验证“同步”不是理论装饰，而是能否飞稳的实现条件。')}
          </div>
          <div class="paper-caveat"><b>汇报时要说清楚：</b>Fig. 8–10 的结论不是“INDI 比 PID 快”，而是“在模型正确且无强扰动时两者可相近；INDI 的优势在抗扰、参数变化和可解释的闭环结构”。</div>
        </section>

        <section class="paper-section paper-wide">
          <h2>7. 持续外扰：为什么 INDI 不必等积分项？（Fig. 12–15）</h2>
          <div class="paper-gallery">
            ${fig(12, '配重扰动发生时的俯仰角加速度', '扰动使实际 q̇ 突变；控制器迅速改变参考补偿，约 0.1 s 后重新贴近预期响应。')}
            ${fig(13, 'INDI 在配重扰动下的俯仰角', '最低约 −3°，约 0.3 s 回到 0°，没有稳态偏差。')}
            ${fig(14, '前后电机转速差', '扰动后长期保持新的转速差，平均变化约 578 RPM，证明补偿力矩持续存在。')}
            ${fig(15, 'PID 在同类配重扰动下的俯仰角', '依靠积分项消除偏差，约 1.5 s 才恢复。')}
          </div>
          <figure class="paper-figure">
            <img src="assets/img/papers/adaptive-indi/disturbance-recovery.svg" alt="INDI 与 PID 持续配重扰动恢复时间比较" loading="lazy">
            <figcaption>依据原论文 Fig. 13–15 报告数值重绘：INDI 约 0.3 s，PID 约 1.5 s。条形表示恢复时间，不是原始曲线。图：课程作者，CC BY 4.0。</figcaption>
          </figure>
          <p>INDI 快的原因不是把积分增益调得更激进，而是外扰已经进入测得的 Ω̇<sub>f</sub>；下一次增量计算会直接要求电机抵消这部分角加速度。按论文实验，恢复时间约为 PID 的五分之一。</p>
        </section>

        <section class="paper-section">
          <h2>8. 公式主线（四）：LMS 怎样在线学习 G<sub>1</sub> 与 G<sub>2</sub>？</h2>
          <p>INDI 弱化了机体模型，但控制效能仍会随惯量、螺旋桨、电池和构型变化。论文把稳态效能和旋翼加速效能拼成一个矩阵：</p>
          <div class="paper-equation">G = [ G<sub>1</sub> &nbsp; G<sub>2</sub> ] <span class="eqno">(29)</span></div>
          <p>令回归向量 x(k)=[Δ&omega;<sub>f</sub><sup>T</sup>, Δω̇<sub>f</sub><sup>T</sup>]<sup>T</sup>，LMS 更新为：</p>
          <div class="paper-equation">G(k)=G(k−1)−&mu;<sub>2</sub>{G(k−1)x(k)−ΔΩ̇<sub>f</sub>}x(k)<sup>T</sup>&mu;<sub>1</sub> <span class="eqno">(28)</span></div>
          <ul class="paper-reading">
            <li><b>预测误差：</b>Gx−ΔΩ̇<sub>f</sub> 比较“按当前效能应产生多少角加速度”与实测变化。</li>
            <li><b>&mu;<sub>1</sub>：</b>按输入通道设置学习率；<b>&mu;<sub>2</sub>：</b>按滚转/俯仰/偏航轴调节，适应不同信噪比。</li>
            <li><b>持续激励：</b>没有输入变化就没有参数更新；机动越丰富，辨识越快。</li>
            <li><b>额外滤波：</b>在线估计需要 ΔΩ̇<sub>f</sub>，噪声更敏感，论文用 &omega;<sub>n</sub>=25 rad/s、&zeta;=0.55 的更强滤波。</li>
          </ul>
          <div class="paper-callout"><b>自适应不是“零知识起飞”：</b>论文明确要求起飞前有大致正确的控制效能初值，否则飞行器可能在参数收敛前就失稳。</div>
        </section>

        <section class="paper-section paper-wide">
          <h2>9. 构型失配与在线收敛（Fig. 16–23）</h2>
          <div class="paper-gallery">
            ${fig(16, '有保护框却使用无保护框效能，且关闭自适应', '真实控制效能更低，命令不足并产生明显振荡。')}
            ${fig(17, '无保护框却使用有保护框效能，且关闭自适应', '真实控制效能更高，控制器过度动作，同样出现振荡。')}
            ${fig(18, 'G1 第一行：滚转效能在线变化', '四条曲线的正负号对应电机对滚转轴的相反作用；构型切换后重新收敛。')}
            ${fig(19, 'G1 第二行：俯仰效能在线变化', '俯仰通道也随保护框装拆发生可辨识的效能变化。')}
            ${fig(20, 'G1 第三行：偏航稳态效能', '偏航效能幅值更小、噪声影响更明显，但仍能区分旋翼方向。')}
            ${fig(21, 'G2 第三行：偏航旋翼加速效能', '这是快速偏航的关键项；装拆保护框后也会改变。')}
            ${fig(22, '开启自适应后的有保护框飞行', '即使初值来自另一构型，双脉冲响应恢复到接近基准。')}
            ${fig(23, '开启自适应后的无保护框飞行', '重新起飞后参数继续向新构型收敛，响应仍保持稳定。')}
          </div>
          <p>Fig. 18–21 中的竖线对应飞行阶段变化。起飞/降落时机体与地面接触，电机输入变化不会产生自由飞行时应有的角加速度，因此参数会短暂偏移。工程实现通常应在接地阶段冻结或门控自适应。</p>
        </section>

        <section class="paper-section paper-wide">
          <h2>10. 偏航：为什么 G<sub>2</sub> 不能省？（Fig. 24–27）</h2>
          <div class="paper-gallery">
            ${fig(24, '偏航角加速度变化的测量与预测', '包含 G2 的预测接近实测；忽略 G2 的简化预测显著偏离，证明旋翼加速反作用力矩很重要。')}
            ${fig(25, '把 G2 设为零后的 INDI 偏航', '按辨识值直接删掉 G2 时甚至无法起飞；人为放大其他效能后才能得到图中的勉强响应。')}
            ${fig(26, '包含 G2 的 INDI 偏航双脉冲', '±5°、正负各 0.5 s，响应快且超调小。')}
            ${fig(27, 'PID 偏航双脉冲', '相同任务下上升更慢、超调更大。')}
          </div>
          <div class="paper-callout"><b>因果链：</b>忽略 G<sub>2</sub> → 低估瞬时偏航效能 → 伪逆给出过大的电机增量 → 实际角加速度超出预期 → 控制器来回修正并振荡。</div>
        </section>

        <section class="paper-section paper-wide">
          <h2>11. 把整篇论文压成一条推理链</h2>
          <div class="paper-diagram" aria-label="Adaptive INDI 论文推理链">
            <div class="node"><b>测量</b>Ω̇<sub>f</sub> 包含未知动力学与外扰</div><span class="arr">→</span>
            <div class="node"><b>增量求逆</b>Δ&omega; = G<sup>+</sup>(&nu;−Ω̇<sub>f</sub>)</div><span class="arr">→</span>
            <div class="node"><b>同步</b>H(z)、A(z)、z<sup>−1</sup> 对齐</div><span class="arr">→</span>
            <div class="node"><b>自适应</b>LMS 用预测误差更新 G</div>
          </div>
          <div class="paper-table-wrap"><table class="paper-table">
            <thead><tr><th>论文主张</th><th>理论依据</th><th>实验依据</th></tr></thead>
            <tbody>
              <tr><td>内环响应主要由执行器动态决定</td><td>Eq. (22)–(26) 的效能、滤波与延迟项相消</td><td>Fig. 8 的实测角加速度贴近经 A(z) 滤过的参考</td></tr>
              <tr><td>能快速抵消持续外扰</td><td>Eq. (27) 中 A(z)H(z)z<sup>−1</sup> 最终趋近 1</td><td>Fig. 12–15：0.3 s 对 1.5 s，且有持续电机转速差</td></tr>
              <tr><td>同步滤波是必要条件</td><td>不同时间基准会破坏 Eq. (25)–(26) 的相消</td><td>Fig. 11：移除补偿后严重振荡</td></tr>
              <tr><td>在线适应构型变化</td><td>Eq. (28) 用角加速度预测误差更新 G</td><td>Fig. 16–23：保护框失配导致振荡，自适应后恢复</td></tr>
              <tr><td>旋翼加速力矩影响偏航</td><td>G<sub>2</sub> 进入 Eq. (17)–(24)</td><td>Fig. 24–27：含 G<sub>2</sub> 的预测与控制明显更好</td></tr>
            </tbody>
          </table></div>
        </section>

        <section class="paper-section">
          <h2>12. 贡献、边界与复现顺序</h2>
          <ul class="paper-reading">
            <li><b>贡献：</b>给出包含旋翼加速反作用力矩的四旋翼 INDI 推导，并用闭环分析解释同步滤波后的结构。</li>
            <li><b>贡献：</b>在真实 Bebop 上验证快速持续抗扰、在线控制效能适应和更好的偏航响应。</li>
            <li><b>边界：</b>实验只覆盖一台 Bebop、有限构型变化和人工扰动，不能直接推出任意机型与任意故障下都稳定。</li>
            <li><b>边界：</b>LMS 步长、参数投影、缺乏持续激励时的漂移和自适应闭环稳定性仍需要工程保护。</li>
            <li><b>复现顺序：</b>先辨识执行器动态与时间戳 → 做匹配滤波/延迟 → 离线估计 G 初值 → 小幅机动验证 → 最后用小步长开启在线适应并在接地阶段门控。</li>
          </ul>
        </section>

        <section class="paper-section">
          <h2>13. 论文信息与课程连接</h2>
          <p>Ewoud J. J. Smeur、Qiping Chu、Guido C. H. E. de Croon，<i>Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles</i>，<i>Journal of Guidance, Control, and Dynamics</i>，39(3)，450–461，2016。</p>
          <div class="paper-links">
            <a href="https://doi.org/10.2514/1.G001490" target="_blank" rel="noopener noreferrer">论文 DOI</a>
            <a href="https://github.com/EwoudSmeur/paparazzi" target="_blank" rel="noopener noreferrer">论文给出的代码仓库</a>
            <a href="#c3">第 3 章 · 推力、力矩与混控</a>
            <a href="#c4">第 4 章 · 四旋翼动力学</a>
            <a href="#c7">第 7 章 · 反馈控制与 PID</a>
            <a href="#c15">第 15 章 · 增量与自适应方法</a>
          </div>
          <p class="paper-note">本页公式按论文编号整理；27 张原论文图仅作为带来源标注的教学引用，版权归原作者及出版方。两张彩色图为课程重绘。实验数值和结论必须结合论文平台、滤波器与控制频率理解。</p>
          <p><a href="#papers">← 返回论文精选</a></p>
        </section>`;
    }
  });
})();
