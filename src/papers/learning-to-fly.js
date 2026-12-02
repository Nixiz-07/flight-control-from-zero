/* Paper detail. Registered before app.js; #paper1 remains the public route. */
(() => {
  K.addPaper({ id: 'paper1', num: '论文解读',
    description: '仿真中直接学习电机 RPM 控制：TD3、不对称 Actor–Critic 和课程学习如何帮助四旋翼快速训练并迁移到真实 Crazyflie。', title: 'Learning to Fly in Seconds', sub: '从仿真训练到真实飞行：端到端学习电机控制', render(el) {
    el.classList.add('paper-body');
    el.innerHTML = `
      <p class="paper-kicker">论文导读 · 强化学习 / 端到端控制 / Sim-to-Real</p>
      <p class="lede">这项工作把学习策略直接接到四个电机上：Actor 输出各旋翼的 RPM 指令，而不是依赖预先设计的 PX4 位置、姿态或角速度级联控制器。作者关注的是如何让这种低层策略训练得快、训练得稳，并能从仿真迁移到真实 Crazyflie。</p>
      <div class="paper-callout"><b>先澄清标题：</b>“Seconds”指高效仿真训练达到可用飞行策略所需的墙钟时间，论文图中约 30 万训练步对应约 18 秒。它不是说真实无人机只飞几秒就完成在线学习。</div>

      <section class="paper-section">
        <h2>从级联控制走向直接电机控制</h2>
        <p>常见飞控把问题分成多层：位置环给出姿态和推力目标，姿态环再给角速度目标，角速度环计算力矩，最后混控器把推力和力矩分配到各电机。每层都更容易单独设计，但策略需要通过多层接口才能影响电机。</p>
        <p>本文的 Actor 直接输出四个旋翼的转速指令（RPM）。这样学习器可以直接针对最终飞行效果优化，同时也必须自己学会处理电机响应、姿态变化和位置误差之间的耦合。</p>
        <div id="paper1-control-levels"></div>
        <div class="paper-callout"><b>本文位于“直接给电机”这一层：</b>Actor 一次给出四个旋翼的 RPM 目标，控制策略承担位置、速度、姿态、角速度控制和电机分配所实现的功能，但网络内部并不要求显式复刻这些控制环。</div>
        <p><b>层级相同，接口不同：</b>上图使用第 6 章的 PX4 架构帮助定位。PX4 的 ActuatorMotors 是归一化电机指令，不是 RPM 数值；本文使用 Crazyflie，不能把论文的 RPM 输出直接当成该 PX4 消息发送。电调、驱动和电机响应仍然存在，状态观测也仍然需要。</p>
        <p><a href="#c6-pick">回到第 6 章，查看 PX4 指令层级 →</a></p>
      </section>

      <section class="paper-section">
        <h2>为什么直接输出 RPM 更难？</h2>
        <p>策略动作在电机端变化得很快，但飞行任务通常以位置或轨迹误差来评分。动作的影响要经过电机、角速度、姿态、加速度和位置等环节逐步传递。探索噪声如果变化过快，可能先被这些动力学环节滤掉，回报就很难告诉学习器哪次电机动作更好。</p>
        <div class="paper-diagram" aria-label="电机命令到位置误差的影响链">
          <div class="node"><b>RPM 命令</b>四个电机动作</div><span class="arr">→</span>
          <div class="node"><b>电机与机体</b>转速、推力、力矩</div><span class="arr">→</span>
          <div class="node"><b>飞行结果</b>加速度、位置误差、奖励</div>
        </div>
        <p>因此训练不只需要“正确的奖励”，也需要高样本效率、稳定的探索方式，以及能在仿真中忠实表达电机延迟的动力学。</p>
      </section>

      <section class="paper-section">
        <h2>核心方法：TD3 + 不对称 Actor–Critic</h2>
        <div class="paper-flow method">
          <div><b>TD3</b><span>离策略算法，从 Replay Buffer 重用经验；双 Critic 和目标策略平滑用于降低 Q 值过估计带来的问题。</span></div>
          <div><b>不对称观测</b><span>部署时 Actor 只用真实平台可获得的观测；训练时 Critic 还能看到电机实际转速和扰动等特权状态。</span></div>
          <div><b>动作历史 H</b><span>Actor 输入近期动作历史，弥补真实飞行中无法直接测得电机实际转速的问题，并帮助处理延迟。</span></div>
          <div><b>课程学习</b><span>逐步调整奖励权重，并同步衰减探索噪声，让训练先学会持续飞行，再收紧跟踪要求。</span></div>
        </div>
        <div class="paper-diagram" aria-label="不对称 Actor Critic 训练和部署示意">
          <div class="node"><b>Actor 观测</b>p、R、v、ω、动作历史 H</div><span class="arr">→</span>
          <div class="node"><b>Actor</b>输出四个 RPM 指令</div><span class="arr">→</span>
          <div class="node"><b>四旋翼</b>真实部署时执行</div>
        </div>
        <p><b>训练时的 Critic</b>额外读取仿真中的电机实际转速、外力和外力矩，帮助判断动作价值；这些仿真特权信息不会作为 Actor 的部署输入。</p>
      </section>

      <section class="paper-section">
        <h2>电机延迟：很小的模型，关键的影响</h2>
        <p>论文用一阶低通模型描述 RPM 命令不能瞬间变成实际转速。目标转速变化得越快，实际转速的响应滞后越明显：</p>
        <div class="paper-equation">dω<sub>m</sub>/dt = (ω<sub>sp</sub> − ω<sub>m</sub>) / τ<sub>m</sub></div>
        <p>其中 ω<sub>sp</sub> 是转速设定值，ω<sub>m</sub> 是电机实际转速，τ<sub>m</sub> 是时间常数。笔记记录的论文设置为 τ<sub>m</sub> = 0.15 s。消融实验显示，去掉 Rotor Delay 后难以得到可用策略；因此 Sim-to-Real 并不等于“仿真模型可以省略电机动态”。</p>
        <figure class="paper-figure">
          <svg viewBox="0 0 680 190" role="img" aria-labelledby="motor-title motor-desc">
            <title id="motor-title">一阶电机延迟响应示意</title><desc id="motor-desc">RPM 设定值阶跃上升，电机实际转速以一阶指数曲线逐渐跟随。</desc>
            <path d="M58 18V150H642" fill="none" stroke="var(--soft)" stroke-width="1.5"/>
            <path d="M60 128H170V48H640" fill="none" stroke="var(--warn)" stroke-width="2.5" stroke-dasharray="7 5"/>
            <path d="M60 128H170 C205 128 213 107 238 87 C272 58 306 50 365 48 H640" fill="none" stroke="var(--accent)" stroke-width="4" stroke-linecap="round"/>
            <path d="M170 25V150" stroke="var(--line)" stroke-width="1" stroke-dasharray="4 4"/>
            <text x="60" y="174" fill="var(--soft)" font-size="13">时间</text><text x="15" y="32" fill="var(--soft)" font-size="13">RPM</text>
            <text x="420" y="38" fill="var(--warn)" font-size="13">目标转速 ωsp</text><text x="420" y="70" fill="var(--accent)" font-size="13">实际转速 ωm</text>
            <text x="178" y="145" fill="var(--soft)" font-size="12">命令变化后，电机逐渐跟上</text>
          </svg>
          <figcaption>一阶低通响应示意，按公式重绘；曲线仅示意，不代表论文实测电机曲线。</figcaption>
        </figure>
      </section>

      <section class="paper-section">
        <h2>仿真到真实：不做动力学域随机化，不等于没有随机性</h2>
        <p>这项工作的一个重点是不用随机改变质量、电机参数等动力学参数来训练通用策略。但训练中仍加入了状态观测噪声、动作探索噪声、初始状态变化和外力/外力矩扰动；仿真也显式建模了电机延迟。</p>
        <p>换句话说，论文强调的不是“完全没有随机化”，而是策略可以在不依赖动力学参数域随机化的条件下迁移。辨别哪些随机项存在，有助于避免把 Sim-to-Real 结论概括得过头。</p>
        <figure class="paper-figure">
          <img src="assets/img/papers/learning-to-fly/quadrotor-axes.png" alt="四旋翼机体坐标与滚转、俯仰、偏航示意图" loading="lazy">
          <figcaption>四旋翼姿态与机体轴示意。图源：随用户提供的论文读书笔记附图；用于帮助辨认姿态状态量。</figcaption>
        </figure>
      </section>

      <section class="paper-section">
        <h2>训练速度与可靠性</h2>
        <p>论文以 50 个不同随机种子评估训练过程。图中纵轴为 Episode Length，水平轴同时给出训练步数和墙钟时间：约 30 万步、18 秒时，平均回合长度已明显增加；阴影表示均值与标准差，灰线展示表现较差的若干次训练。</p>
        <figure class="paper-figure">
          <img src="assets/img/papers/learning-to-fly/training-curve.png" alt="50 次随机种子训练的 episode length 随训练步数和墙钟时间变化曲线" loading="lazy">
          <figcaption>论文 Fig. 4：50 次不同初始随机种子的 Episode Length。阴影为均值与标准差，灰线为最差的 5 次运行；图中约 30 万步对应约 18 秒墙钟时间。此图说明的是仿真训练速度，不是实机在线学习时间。</figcaption>
        </figure>
        <p>消融实验的总体结论是：不对称 Actor–Critic 和课程学习加快早期学会飞行；移除其中一项后，长期训练可能逐渐接近，但训练变慢。动作历史提升真实测试中的可靠性和精度。模型中的电机延迟则关系到能否学到可用策略。</p>
      </section>

      <section class="paper-section">
        <h2>真实 Crazyflie 轨迹跟踪</h2>
        <p>作者让真实四旋翼跟踪 Lissajous 轨迹，并用周期 15 s、5.5 s 和 3.5 s 分别代表慢速、常规和快速任务。每次测试要求连续完成四个周期，提前坠毁算失败。下表转录论文 Table III 的三维位置 RMSE 与水平面 RMSE，单位为米；∞ 表示对应配置在该任务下未能完成有效跟踪。</p>
        <div class="paper-table-wrap"><table class="paper-table">
          <thead><tr><th>控制器</th><th colspan="2">慢速 · 15 s</th><th colspan="2">常规 · 5.5 s</th><th colspan="2">快速 · 3.5 s</th></tr><tr><th></th><th>3D RMSE</th><th>XY RMSE</th><th>3D RMSE</th><th>XY RMSE</th><th>3D RMSE</th><th>XY RMSE</th></tr></thead>
          <tbody>
            <tr><td>PID</td><td>0.23</td><td>0.22</td><td>0.72</td><td>0.72</td><td>0.88</td><td>0.87</td></tr>
            <tr><td>几何控制</td><td><b>0.06</b></td><td><b>0.04</b></td><td><b>0.16</b></td><td>0.16</td><td>0.36</td><td>0.36</td></tr>
            <tr><td>非线性控制</td><td>0.29</td><td>0.11</td><td>0.38</td><td>0.32</td><td>∞</td><td>∞</td></tr>
            <tr><td>INDI</td><td>0.21</td><td>0.21</td><td>1.13</td><td>1.13</td><td>1.04</td><td>1.04</td></tr>
            <tr><td>Baseline [27]</td><td>0.15</td><td>0.13</td><td>0.25</td><td>0.24</td><td>0.52</td><td>0.50</td></tr>
            <tr><td>Baseline [30]</td><td><b>0.06</b></td><td>0.05</td><td>0.23</td><td>0.21</td><td>∞</td><td>∞</td></tr>
            <tr class="ours"><td><b>本文方法</b></td><td>0.08</td><td>0.08</td><td>0.17</td><td><b>0.15</b></td><td><b>0.24</b></td><td><b>0.22</b></td></tr>
          </tbody>
        </table></div>
        <p>结果呈现一个有意思的取舍：慢速轨迹上，几何控制和一个基线的误差更低；到最快的 3.5 s 轨迹，本文方法的误差最低，而部分基线无法完成任务。端到端学习并没有在所有速度、所有指标上都获胜，优势集中在高速跟踪能力。作者从每种配置前 10 个随机种子得到的策略中进行真实测试，并要求配置在三项测试中各至少有 5/10 次成功，才纳入最佳结果评选；看表时也要留意这个成功筛选条件。</p>
        <div class="paper-caveat"><b>读表注意：</b>表中只比较论文指定的 Crazyflie、轨迹、训练配置和成功筛选条件。它不能单独证明策略适用于其他机型、任意载荷或未经约束的环境。</div>
      </section>

      <section class="paper-section">
        <h2>这篇论文的贡献与边界</h2>
        <ul>
          <li><b>贡献：</b>展示了仿真中直接学习低层电机 RPM 策略的可行性，并通过高效训练、Actor/Critic 信息不对称和课程学习获得较快且可重复的训练结果。</li>
          <li><b>贡献：</b>在真实 Crazyflie 上完成轨迹跟踪，快速轨迹上的误差优于所比较的经典控制器和学习基线。</li>
          <li><b>边界：</b>“几秒”是训练仿真的墙钟时间；训练步数、GPU/仿真吞吐量和实机飞行时间是不同的量。</li>
          <li><b>边界：</b>结果依赖特定仿真器、任务、硬件和奖励设计；端到端并不自动意味着更容易调试、解释或保证安全。</li>
        </ul>
      </section>

      <section class="paper-section">
        <h2>和课程内容怎么连起来？</h2>
        <div class="paper-links">
          <a href="#c3">第 3 章 · 推力、力矩与混控</a>
          <a href="#c4">第 4 章 · 四旋翼动力学</a>
          <a href="#c7">第 7 章 · 反馈控制与 PID</a>
          <a href="#c13">第 13 章 · 轨迹生成</a>
          <a href="#c15">第 15 章 · 增量与自适应方法</a>
        </div>
      </section>

      <section class="paper-section">
        <h2>论文信息与资料</h2>
        <p>Elia Kaufmann 等，<i>Learning to Fly in Seconds</i>，<i>Science Robotics</i>，2023。</p>
        <p><a href="https://doi.org/10.1126/scirobotics.ade7996" target="_blank" rel="noopener noreferrer">打开论文 DOI 页面 ↗</a> · <a href="https://github.com/arplaboratory/learning-to-fly" target="_blank" rel="noopener noreferrer">作者代码仓库 ↗</a></p>
        <p class="paper-note">配图与结果表依据论文图表和你提供的读书笔记整理。控制框图与电机响应曲线为本页重绘示意；数值表格标注为论文 Table III 的转录。</p>
        <p><a href="#papers">← 返回论文精选</a></p>
      </section>`;
    K.controlLevels(el.querySelector('#paper1-control-levels'), {
      value: 'act',
      hint: '先选“CTBR”，再选“直接给电机”：观察角速度环和电机分配何时也交给外部控制器。灰色块表示由你负责，蓝绿色块表示仍由 PX4 计算。点按钮或图中的方块即可切换。'
    });
  } });
})();
