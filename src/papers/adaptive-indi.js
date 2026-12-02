/* Paper detail. Load before app.js; #paper2 is the public route. */
(() => {
  K.addPaper({ id: 'paper2', num: '论文解读',
    description: '用测得的角加速度替代难以精确建模的机体动力学，再用 LMS 在线学习控制效能：Adaptive INDI 如何让微型四旋翼快速抗扰并适应构型变化。',
    title: 'Adaptive Incremental Nonlinear Dynamic Inversion',
    sub: '从“依赖精确模型”到“边飞边测、边飞边学”的微型飞行器姿态控制',
    render(el) {
      el.classList.add('paper-body');
      el.innerHTML = `
        <p class="paper-kicker">论文导读 · 飞行控制 / INDI / 在线自适应</p>
        <p class="lede">这篇论文解决的是一个很实际的问题：微型飞行器的惯量、螺旋桨效率、电池电压和气动扰动都会变化，依赖精确动力学模型的控制器很容易失配。作者把“上一时刻已经发生了什么”直接从陀螺仪角加速度中测出来，只用局部控制效能计算下一小步电机增量，并通过 LMS 在飞行中继续修正控制效能。</p>
        <div class="paper-callout"><b>一句话抓住全文：</b>传统 NDI 先用模型预测动力学再求逆；INDI 用测量到的角加速度替代大部分模型，自适应 INDI 再在线学习剩下的输入—角加速度映射。</div>

        <section class="paper-section">
          <h2>论文要解决什么问题？</h2>
          <p>四旋翼姿态控制的目标，是让滚转、俯仰和偏航按指令变化。难点不只在“算出力矩”，还在于真实飞行器并不会长期保持同一套参数：载荷会改变惯量，保护框会改变气流，电机与螺旋桨存在个体差异，阵风和重心偏移又会引入未建模力矩。</p>
          <div class="paper-flow method">
            <div><b>PID</b><span>不需要完整动力学模型，但持续扰动主要依赖积分项慢慢消除；参数与构型变化后常要重新调参。</span></div>
            <div><b>NDI</b><span>用非线性模型求逆，理论结构清晰；模型误差会直接进入控制律，复杂气动和扰动很难准确建模。</span></div>
            <div><b>INDI</b><span>围绕当前工作点只计算输入增量，用测得的角加速度吸收未知动力学与外扰，模型依赖显著降低。</span></div>
            <div><b>Adaptive INDI</b><span>进一步在线估计控制效能矩阵，使控制器能适应惯量、电机、螺旋桨与构型变化。</span></div>
          </div>
        </section>

        <section class="paper-section">
          <h2>核心直觉：不要重算整个世界，只修正下一小步</h2>
          <p>设机体角速度为 <b>&Omega; = [p, q, r]<sup>T</sup></b>，四个旋翼转速为 <b>&omega;</b>。在当前采样时刻，陀螺仪给出角速度，经过微分滤波得到角加速度 <b>Ω̇<sub>f</sub></b>。控制器不再依赖模型重新计算当前全部气动力矩，而是问：</p>
          <div class="paper-equation">为了让角加速度从 Ω̇<sub>f</sub> 变成期望值 &nu;，电机转速还需要增加多少？</div>
          <div class="paper-diagram" aria-label="增量非线性动态逆控制思路">
            <div class="node"><b>已经发生的结果</b>测得 Ω̇<sub>f</sub></div><span class="arr">→</span>
            <div class="node"><b>比较目标</b>&nu; − Ω̇<sub>f</sub></div><span class="arr">→</span>
            <div class="node"><b>局部求逆</b>计算电机增量 Δ&omega;</div><span class="arr">→</span>
            <div class="node"><b>更新指令</b>&omega;<sub>c</sub> = &omega;<sub>f</sub> + Δ&omega;</div>
          </div>
          <p>关键好处是：重力、气动力、交叉耦合和外部力矩只要已经反映在测得的角加速度里，就不必分别建立精确模型。控制器主要保留“电机变化会带来多大角加速度变化”这一局部关系。</p>
        </section>

        <section class="paper-section">
          <h2>从旋转动力学到 INDI 控制律</h2>
          <p>作者从刚体旋转方程出发，把旋翼的稳态推力/阻力矩、旋翼加减速产生的反作用力矩，以及旋翼角动量的陀螺耦合写入模型。围绕当前状态做一阶展开后，角加速度的增量可以写成三类控制效应：</p>
          <div class="paper-equation">ΔΩ̇ ≈ G<sub>1</sub> diag(&omega;<sub>f</sub>) Δ&omega; + G<sub>2</sub> Δω̇ − C(&Omega;<sub>f</sub>)G<sub>3</sub>Δ&omega;</div>
          <ul>
            <li><b>G<sub>1</sub>：</b>旋翼稳态转速变化带来的推力与阻力矩效能，包含机体惯量和螺旋桨系数。</li>
            <li><b>G<sub>2</sub>：</b>旋翼加速或减速时，旋翼角动量变化对机体产生的反作用力矩；它对快速偏航尤其重要。</li>
            <li><b>G<sub>3</sub>：</b>旋翼角动量与机体角速度耦合产生的陀螺项。</li>
          </ul>
          <p>对飞行数据做最小二乘辨识后，作者发现去掉 G<sub>3</sub> 只使平方估计误差增加约 0.2%，把转速平方关系线性化只增加约 0.9%。因此实现中采用更简洁的控制律：</p>
          <div class="paper-equation">&omega;<sub>c</sub> = &omega;<sub>f</sub> + (G<sub>1</sub> + G<sub>2</sub>)<sup>+</sup>[&nu; − Ω̇<sub>f</sub> + G<sub>2</sub>z<sup>−1</sup>(&omega;<sub>c</sub> − &omega;<sub>f</sub>)]</div>
          <p>上标 <b>+</b> 是 Moore–Penrose 伪逆：它一边把期望角加速度映射成四个电机增量，一边完成三轴到四电机的控制分配。<b>&nu;</b> 是外环 PD 控制器给出的期望角加速度。</p>
          <div class="paper-caveat"><b>不要把“少用模型”误读成“完全无模型”：</b>INDI 仍然需要输入到角加速度的控制效能 G<sub>1</sub>、G<sub>2</sub>，还需要电机动态、传感器滤波与时序设计。论文的自适应部分正是为了解决控制效能会变化的问题。</div>
        </section>

        <section class="paper-section">
          <h2>最容易被忽略的关键：滤波延迟必须同步</h2>
          <p>角加速度通常由陀螺仪角速度微分得到。微分会放大噪声，所以必须使用低通滤波器 H(z)；但滤波又会带来延迟。如果角加速度是“过去的”，而电机状态却使用“现在的”，控制器会在第一条增量尚未出现在反馈中时继续叠加新增量，最终导致振荡。</p>
          <figure class="paper-figure">
            <svg viewBox="0 0 760 250" role="img" aria-labelledby="sync-title sync-desc">
              <title id="sync-title">INDI 中角加速度与电机状态同步示意</title>
              <desc id="sync-desc">电机反馈和角速度测量经过相同滤波与延迟后，在同一时间基准上进入增量控制律。</desc>
              <defs><marker id="indi-arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0L10 5L0 10Z" fill="var(--accent)"/></marker></defs>
              <rect x="22" y="34" width="150" height="58" rx="12" fill="none" stroke="var(--line)" stroke-width="2"/><text x="97" y="58" text-anchor="middle" fill="var(--text)" font-size="15" font-weight="700">陀螺仪 Ω</text><text x="97" y="79" text-anchor="middle" fill="var(--soft)" font-size="13">微分 + H(z)</text>
              <rect x="22" y="158" width="150" height="58" rx="12" fill="none" stroke="var(--line)" stroke-width="2"/><text x="97" y="182" text-anchor="middle" fill="var(--text)" font-size="15" font-weight="700">电机状态 ω</text><text x="97" y="203" text-anchor="middle" fill="var(--soft)" font-size="13">同一 H(z) + z⁻¹</text>
              <path d="M172 63H310" fill="none" stroke="var(--accent)" stroke-width="3" marker-end="url(#indi-arrow)"/><path d="M172 187H310" fill="none" stroke="var(--accent)" stroke-width="3" marker-end="url(#indi-arrow)"/>
              <rect x="318" y="80" width="190" height="90" rx="14" fill="none" stroke="var(--accent)" stroke-width="3"/><text x="413" y="111" text-anchor="middle" fill="var(--text)" font-size="16" font-weight="700">同一时间基准</text><text x="413" y="137" text-anchor="middle" fill="var(--soft)" font-size="14">Ω̇f 与 ωf 对齐</text><text x="413" y="158" text-anchor="middle" fill="var(--soft)" font-size="13">再计算 Δω</text>
              <path d="M508 125H636" fill="none" stroke="var(--accent)" stroke-width="3" marker-end="url(#indi-arrow)"/>
              <rect x="644" y="96" width="94" height="58" rx="12" fill="none" stroke="var(--line)" stroke-width="2"/><text x="691" y="121" text-anchor="middle" fill="var(--text)" font-size="15" font-weight="700">电机</text><text x="691" y="143" text-anchor="middle" fill="var(--soft)" font-size="13">A(z)</text>
            </svg>
            <figcaption>按论文 Fig. 2–4 的逻辑重绘：这里最重要的不是某个滤波器阶数，而是反馈量与输入基准必须经历匹配的滤波和延迟。</figcaption>
          </figure>
          <p>论文的闭环推导给出两个很干净的结论：</p>
          <div class="paper-equation">TF<sub>&nu;→Ω̇</sub>(z) = I A(z)</div>
          <div class="paper-equation">TF<sub>d→Ω̇</sub>(z) = I[1 − A(z)H(z)z<sup>−1</sup>]</div>
          <p>第一式说明正确同步后，从期望角加速度到实际角加速度的闭环主要由执行器动态决定；第二式说明常值扰动会随着执行器、滤波器和一个采样延迟的响应被快速抵消。论文随后用“移除延迟补偿会严重振荡”的实验证明这不是可有可无的实现细节。</p>
        </section>

        <section class="paper-section">
          <h2>自适应层：用 LMS 在线学习控制效能</h2>
          <p>即使 INDI 已经弱化了机体动力学模型，G<sub>1</sub> 与 G<sub>2</sub> 仍会随惯量、螺旋桨、电池和构型变化。作者把它们拼成一个待估计矩阵 <b>G = [G<sub>1</sub> G<sub>2</sub>]</b>，用 LMS 根据“预测角加速度变化”和“实际角加速度变化”之间的误差逐步更新：</p>
          <div class="paper-equation">G(k) ← G(k−1) − &mu;<sub>2</sub>[G(k−1)x(k) − ΔΩ̇<sub>f</sub>]x(k)<sup>T</sup>&mu;<sub>1</sub></div>
          <div class="paper-equation">x(k) = [Δ&omega;<sub>f</sub><sup>T</sup>, Δω̇<sub>f</sub><sup>T</sup>]<sup>T</sup></div>
          <p>直观上，若某次电机变化预测会产生 100 deg/s²，实测却只有 80 deg/s²，算法就会把相关方向上的控制效能往小调整。没有输入变化时不更新；机动越丰富、激励越充分，收敛越快。</p>
          <div class="paper-callout"><b>自适应不是“零知识起飞”：</b>论文明确指出，起飞前仍需一个大致正确的控制效能初值，否则飞行器可能在参数收敛前就失稳。LMS 的步长还需要在收敛速度、噪声敏感性和稳定性之间折中。</div>
        </section>

        <section class="paper-section">
          <h2>实验平台与四组验证</h2>
          <p>实验平台是 Parrot Bebop 四旋翼，机体质量 396.2 g；每个保护框质量 12 g。Paparazzi 开源飞控运行在机载计算机上，传感器读取和控制环频率均为 512 Hz，在线参数估计也在机上完成。</p>
          <div class="paper-table-wrap"><table class="paper-table">
            <thead><tr><th>实验</th><th>设置</th><th>要验证的结论</th></tr></thead>
            <tbody>
              <tr><td>滚转双脉冲</td><td>±30°，正负各 0.25 s</td><td>响应速度，以及滤波延迟补偿是否必要</td></tr>
              <tr><td>持续外扰</td><td>机头前方约 11 cm 处加入 42.5 g 质量</td><td>重心偏移产生持续俯仰力矩时的恢复能力</td></tr>
              <tr><td>构型变化</td><td>安装/拆除保护框，并故意使用不匹配的 G 矩阵</td><td>LMS 能否在线恢复正确控制效能</td></tr>
              <tr><td>偏航双脉冲</td><td>±5°，正负各 0.5 s；对比 G<sub>2</sub>=0</td><td>旋翼加速反作用力矩对快速偏航的贡献</td></tr>
            </tbody>
          </table></div>
        </section>

        <section class="paper-section">
          <h2>结果一：跟踪不靠“更激进”，而靠正确的闭环结构</h2>
          <p>在 30° 滚转双脉冲中，INDI 在约 0.2 s 内到达参考角度，超调很小。手工调好的 PID 在上升时间和超调上总体接近，说明论文并没有把 INDI 描述成单纯“比 PID 快很多”的方法。它真正的优势出现在抗扰、构型变化与偏航建模上。</p>
          <p>当作者取消滤波延迟补偿，用未同步的电机状态与延迟后的角加速度计算增量时，飞行器出现严重振荡，出于安全考虑甚至没有继续执行双脉冲。这个消融实验直接验证了前面的闭环推导。</p>
        </section>

        <section class="paper-section">
          <h2>结果二：持续扰动下，INDI 比等待积分更快</h2>
          <p>作者在飞行中把 42.5 g 配重放入机头前方约 11 cm 的容器。配重相当于一个持续存在的俯仰力矩，而不是短暂冲击。</p>
          <div class="paper-flow method">
            <div><b>约 0.1 s</b><span>受到扰动并偏离后，实际角加速度重新贴近期望的执行器动态响应。</span></div>
            <div><b>约 0.3 s</b><span>INDI 使俯仰角回到 0°，且没有稳态误差。</span></div>
            <div><b>约 1.5 s</b><span>同一配重实验中，PID 依靠积分项消除偏差所需的恢复时间。</span></div>
            <div><b>578 RPM</b><span>扰动前后，前后电机为抵消持续力矩形成的平均转速差变化。</span></div>
          </div>
          <p>因此这不是“扰动自己消失了”：电机在扰动后长期保持新的转速差，说明控制器确实持续输出补偿力矩。按论文给出的恢复时间，INDI 约为 PID 的五分之一。</p>
        </section>

        <section class="paper-section">
          <h2>结果三：保护框让模型失配，LMS 把性能学回来</h2>
          <p>保护框虽然每个只有 12 g，却远离质心，会明显增加转动惯量并改变螺旋桨周围气流。不开自适应时，用“无保护框”的控制效能控制“有保护框”的飞行器，或反过来使用，都会产生明显振荡。</p>
          <p>开启自适应后，飞行器先带保护框飞行并做滚转、俯仰和偏航机动，让参数收敛；随后降落、拆掉保护框再起飞，G<sub>1</sub> 与 G<sub>2</sub> 会向新构型对应的数值重新收敛。最终，无论有无保护框、初始矩阵来自哪种构型，双脉冲响应都恢复到与基准实验相近的水平。</p>
          <div class="paper-caveat"><b>一个工程细节：</b>起飞和降落时，机体仍与地面接触，输入变化却没有产生自由飞行时应有的角加速度，参数会短暂偏移。论文把它解释为地面作用，而不是算法在空中失效；实际实现可以考虑在接地阶段冻结或门控自适应。</div>
        </section>

        <section class="paper-section">
          <h2>结果四：G<sub>2</sub> 为什么决定偏航性能？</h2>
          <p>四旋翼偏航通常依赖螺旋桨阻力矩，控制效能较弱；但当旋翼快速加减速时，旋翼角动量变化会立刻给机体一个反作用力矩，这正是 G<sub>2</sub> 描述的效应。论文数据表明，包含 G<sub>2</sub> 后对偏航角加速度变化的预测与测量接近。</p>
          <p>如果直接把 G<sub>2</sub> 设为零并使用辨识得到的其他效能，振荡强到无法起飞。人为把模型效能调大后虽然可以勉强飞行，但偏航响应明显变差。加入 G<sub>2</sub> 的 INDI 则比手工调好的 PID 上升更快、超调更小。</p>
          <div class="paper-callout"><b>这里的因果链：</b>忽略旋翼加速力矩 → 模型低估瞬时偏航效能 → 伪逆给出过大的电机增量 → 实际角加速度超出预期 → 控制器来回修正并振荡。</div>
        </section>

        <section class="paper-section">
          <h2>汇报时可以用的六句话</h2>
          <ol>
            <li><b>问题：</b>微型四旋翼模型不准且会变化，持续扰动也不适合只靠积分慢慢消除。</li>
            <li><b>关键思想：</b>INDI 用实测角加速度代替难建模的当前动力学，只求下一小步电机增量。</li>
            <li><b>控制律：</b>通过 G<sub>1</sub> 与 G<sub>2</sub> 的伪逆，把期望角加速度误差分配给四个旋翼。</li>
            <li><b>实现重点：</b>角加速度与电机状态必须经过匹配的滤波和延迟，否则会持续重复补偿并振荡。</li>
            <li><b>自适应：</b>LMS 根据预测与实测角加速度增量的误差在线修正控制效能，但仍需要合理初值和充分激励。</li>
            <li><b>证据：</b>0.3 s 抵消持续配重扰动、适应保护框构型变化，并用 G<sub>2</sub> 显著改善快速偏航。</li>
          </ol>
        </section>

        <section class="paper-section">
          <h2>贡献、边界与可复现要点</h2>
          <ul>
            <li><b>贡献：</b>给出了包含旋翼加速反作用力矩的四旋翼 INDI 推导，并通过闭环分析说明同步滤波后响应主要由执行器动态决定。</li>
            <li><b>贡献：</b>用真实飞行实验证明快速持续抗扰、在线控制效能适应和更好的偏航响应。</li>
            <li><b>边界：</b>实验只覆盖一台 Bebop、有限构型变化和人工施加扰动，不能直接推出任意机型和任意故障下都稳定。</li>
            <li><b>边界：</b>自适应律的稳定性、步长选择、参数投影/约束和缺乏持续激励时的行为仍需要工程保护。</li>
            <li><b>复现：</b>优先确认电机动态、时间戳与滤波同步，再做离线效能辨识；最后以小步长启用在线适应，并在地面阶段门控更新。</li>
          </ul>
        </section>

        <section class="paper-section">
          <h2>和课程内容怎么连起来？</h2>
          <div class="paper-links">
            <a href="#c3">第 3 章 · 推力、力矩与混控</a>
            <a href="#c4">第 4 章 · 四旋翼动力学</a>
            <a href="#c7">第 7 章 · 反馈控制与 PID</a>
            <a href="#c15">第 15 章 · 增量与自适应方法</a>
          </div>
        </section>

        <section class="paper-section">
          <h2>论文信息与资料</h2>
          <p>Ewoud J. J. Smeur、Qiping Chu、Guido C. H. E. de Croon，<i>Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles</i>，<i>Journal of Guidance, Control, and Dynamics</i>，39(3)，450–461，2016。</p>
          <p><a href="https://doi.org/10.2514/1.G001490" target="_blank" rel="noopener noreferrer">打开论文 DOI 页面 ↗</a> · <a href="https://github.com/EwoudSmeur/paparazzi" target="_blank" rel="noopener noreferrer">论文给出的 Paparazzi 代码仓库 ↗</a></p>
          <p class="paper-note">公式、实验设置和数值依据论文正文整理；控制流程图为本页按论文 Fig. 2–4 的逻辑重绘，帮助理解时序关系，不是论文原图。文中 0.3 s 与 1.5 s 来自论文对应配重实验，不能脱离实验条件解释为所有场景下的固定性能。</p>
          <p><a href="#papers">← 返回论文精选</a></p>
        </section>`;
    }
  });
})();
