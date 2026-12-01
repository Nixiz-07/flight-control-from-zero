/* 第 18 章 · 论文里的数学物理 — film tour (engine: src/film.js).
   NOT a summary of the 28 papers: it is the advanced mathematics and physics those papers use that chapters 0–17 do not
   develop. Six blocks:
     1. Lie groups SO(3)/SE(3): hat/vee, exp/log, adjoint, geodesic error, Lie-group Kalman.
     2. Nonlinear stability: Lyapunov/LaSalle, ISS, finite-time and fixed-time convergence, homogeneity.
     3. Optimal control and real-time optimisation: HJB, Pontryagin, LQR/Riccati, MPC terminal ingredients, KKT/QP.
     4. Probability and learning: Bayes/observability, GP regression, neural ODE/adjoint, Lipschitz/spectral norm.
     5. Advanced rotor aerodynamics: blade-element theory, momentum theory with the factor 2, advance ratio, dynamic inflow,
        blade flapping, ground effect/downwash.
     6. Special-platform physics: Lagrangian mechanics of a slung payload, flapping-wing aeroelasticity, event cameras,
        micro-scale scaling.

   Numbers: W = 2.74 × 9.81 = 26.879 N, T_max = 1.95 W = 52.415 N. BEM demo: C_T = 0.01, hover λ_h = sqrt(C_T/2) = 0.0707;
   at μ = 0.4 the inflow equation gives λ_i ≈ 0.0125, so induced power falls to ≈ 18 % of hover at the same thrust.
   Slung pendulum: T = 2π sqrt(L/g); L = 0.5 m -> 1.42 s; L = 1.5 m -> 2.46 s. Finite-time demo: x' = -sign(x)|x|^α + d. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const G = K.g, M = 2.74, W = M * G, TMAX = 1.95 * W;
  const f1 = v => (+v).toFixed(1), f2 = v => (+v).toFixed(2), f0 = v => Math.round(v).toString();
  const tex = s => K.tex(s, { display: true });
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const wide = (svg, px) => svg.replace('<svg ', `<svg style="width:min(${px}px,calc(100vw - 48px))" `);
  const txt = (x, y, t, cls, anchor) => S.text(x, y, t, cls || 'sv-s', anchor);
  const ln = (x1, y1, x2, y2, c, w, dash) => `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" class="sv-l-${c}"${dash ? ' stroke-dasharray="5 4"' : ''}${w ? ` style="stroke-width:${w}"` : ''} marker-end="url(#AH-${c})"/>`;

  /* ---------- formulas ---------- */
  const TX_SO3 = String.raw`\begin{aligned}\mathfrak{so}(3)&=\left\{[\boldsymbol\omega]_\times\right\},\quad \theta=\|\boldsymbol\omega\|\\\exp([\boldsymbol\omega]_\times)&=\mathbf I+\frac{\sin\theta}{\theta}[\boldsymbol\omega]_\times\\&\quad+\frac{1-\cos\theta}{\theta^{2}}[\boldsymbol\omega]_\times^{2}\end{aligned}`;
  const TX_LOG = String.raw`\log(\mathbf R)^\vee=\frac{\theta}{2\sin\theta}\left(\mathbf R-\mathbf R^\top\right)^\vee,\qquad \theta=\arccos\!\left(\frac{\operatorname{tr}\mathbf R-1}{2}\right)`;
  const TX_GEO = String.raw`\begin{aligned}\Psi(\mathbf R,\mathbf R_d)&=\tfrac12\operatorname{tr}\!\left(\mathbf I-\mathbf R_d^\top\mathbf R\right)\\\mathbf e_R&=\tfrac12\left(\mathbf R_d^\top\mathbf R-\mathbf R^\top\mathbf R_d\right)^\vee\end{aligned}`;
  const TX_SE3 = String.raw`\begin{aligned}\mathbf T&=\begin{bmatrix}\mathbf R&\mathbf p\\ \mathbf 0^\top&1\end{bmatrix}\in SE(3),\qquad \boldsymbol\xi=\begin{bmatrix}\boldsymbol\rho\\ \boldsymbol\phi\end{bmatrix}\in\mathfrak{se}(3)\\\exp([\boldsymbol\xi]^\wedge)&=\begin{bmatrix}\exp([\boldsymbol\phi]_\times)&\mathbf V(\boldsymbol\phi)\boldsymbol\rho\\ \mathbf 0^\top&1\end{bmatrix}\end{aligned}`;
  const TX_AD = String.raw`\operatorname{Ad}_{\mathbf T}=\begin{bmatrix}\mathbf R&[\mathbf p]_\times\mathbf R\\ \mathbf 0&\mathbf R\end{bmatrix},\qquad \mathbf T^{-1}\dot{\mathbf T}=[\operatorname{Ad}_{\mathbf T^{-1}}\boldsymbol\xi_b]^\wedge`;
  const TX_LYAP = String.raw`\begin{aligned}V(\mathbf x)&>0,\qquad \dot V(\mathbf x)\le -W(\mathbf x)\le0\\&\Longrightarrow\quad \mathbf x(t)\to\left\{\mathbf x:W(\mathbf x)=0\right\}\end{aligned}`;
  const TX_ISS = String.raw`\|\mathbf x(t)\|\le\beta(\|\mathbf x(0)\|,t)+\gamma\!\left(\sup_{s\ge0}\|\mathbf u(s)\|\right)`;
  const TX_FINITE = String.raw`\dot V\le-cV^{\alpha},\ \alpha\in(0,1)\quad\Longrightarrow\quad T\le\frac{V(0)^{1-\alpha}}{c(1-\alpha)}`;
  const TX_FIXED = String.raw`\dot V\le-aV^{p}-bV^{q},\ p<1,\ q>1\quad\Longrightarrow\quad T\le T_{\max}`;
  const TX_HJB = String.raw`-\frac{\partial V}{\partial t}=\min_{\mathbf u}\left[\ell(\mathbf x,\mathbf u)+\nabla_{\mathbf x}V^\top\mathbf f(\mathbf x,\mathbf u)\right]`;
  const TX_PONT = String.raw`H=\ell+\boldsymbol\lambda^\top\mathbf f,\qquad \dot{\mathbf x}=H_{\boldsymbol\lambda},\qquad \dot{\boldsymbol\lambda}=-H_{\mathbf x},\qquad \mathbf 0=H_{\mathbf u}`;
  const TX_MPC = String.raw`\begin{aligned}\min_{\mathbf u_{0:N-1}}\quad &\sum_{k=0}^{N-1}\ell(\mathbf x_k,\mathbf u_k)+V_f(\mathbf x_N)\\\text{s.t.}\quad &\mathbf x_{k+1}=\mathbf f(\mathbf x_k,\mathbf u_k),\quad \mathbf x_k\in\mathcal X,\quad \mathbf u_k\in\mathcal U,\quad \mathbf x_N\in\mathcal X_f\end{aligned}`;
  const TX_KKT = String.raw`\nabla f(\mathbf z)+\mathbf A^\top\boldsymbol\lambda=\mathbf 0,\qquad \boldsymbol\lambda\ge\mathbf 0,\qquad \lambda_i\,g_i(\mathbf z)=0`;
  const TX_BAYES = String.raw`p(\mathbf x\mid\mathbf z)=\frac{p(\mathbf z\mid\mathbf x)\,p(\mathbf x)}{p(\mathbf z)},\qquad \mathcal O=\begin{bmatrix}\mathbf H\\ \mathbf H\mathbf A\\ \vdots\\ \mathbf H\mathbf A^{n-1}\end{bmatrix}`;
  const TX_GP = String.raw`\begin{aligned}f&\sim\mathcal{GP}(m,k)\\\mu_*&=\mathbf k_*^\top\left(\mathbf K+\sigma^2\mathbf I\right)^{-1}\mathbf y\\\Sigma_*&=k_{**}-\mathbf k_*^\top\left(\mathbf K+\sigma^2\mathbf I\right)^{-1}\mathbf k_*\end{aligned}`;
  const TX_NODE = String.raw`\begin{aligned}\dot{\mathbf x}&=\mathbf f_\theta(\mathbf x,t)\\\frac{dL}{d\theta}&=-\int_0^T\boldsymbol\lambda^\top\frac{\partial\mathbf f_\theta}{\partial\theta}\,dt\\\dot{\boldsymbol\lambda}&=-\boldsymbol\lambda^\top\frac{\partial\mathbf f_\theta}{\partial\mathbf x}\end{aligned}`;
  const TX_LIP = String.raw`\|\mathbf f(\mathbf x)-\mathbf f(\mathbf y)\|\le L\|\mathbf x-\mathbf y\|,\qquad \mathbf W_{\ell}=\frac{\mathbf W_{\ell}}{\sigma_{\max}(\mathbf W_{\ell})}`;
  const TX_BEM = String.raw`\begin{aligned}\mathrm{d}T&=\tfrac12\rho W^{2}c\left(C_L\cos\phi-C_D\sin\phi\right)\mathrm{d}r\\\mathrm{d}Q&=\tfrac12\rho W^{2}c\,r\left(C_L\sin\phi+C_D\cos\phi\right)\mathrm{d}r\\ W^{2}&=(\Omega r)^{2}+v_i^{2}\end{aligned}`;
  const TX_MOM = String.raw`T=2\rho A v_i^{2},\qquad P_{\rm ind}=T v_i=\frac{T^{3/2}}{\sqrt{2\rho A}}`;
  const TX_INFLOW = String.raw`\mu=\frac{V\cos\alpha}{\Omega R},\qquad \lambda=\frac{V\sin\alpha}{\Omega R}+\lambda_i,\qquad \tau\dot\lambda+\lambda=\lambda_{qs}`;
  const TX_SLUNG = String.raw`\begin{aligned}L&=\tfrac12m\|\dot{\mathbf p}\|^{2}+\tfrac12\boldsymbol\omega^\top\mathbf J\boldsymbol\omega+\tfrac12m_p\|\dot{\mathbf p}_p\|^{2}-m_pgz_p\\ \mathbf p_p&=\mathbf p+\mathbf R\mathbf r+\ell\,\mathbf e(\alpha,\beta)\end{aligned}`;
  const TX_EL = String.raw`\frac{d}{dt}\frac{\partial L}{\partial\dot{\mathbf q}}-\frac{\partial L}{\partial\mathbf q}=\mathbf Q,\qquad \mathbf q=(\mathbf p,\mathbf R,\alpha,\beta)`;
  const TX_EVENT = String.raw`\Delta\log I(\mathbf x_k,t_k)=p_kC,\qquad \max_{\mathbf u}\ \sum_{\mathbf x}\left(\sum_k\delta(\mathbf x-\mathbf x_k'(\mathbf u))\right)^{2}`;

  /* ---------- figures ---------- */
  /* 1. paper methods × advanced tools */
  function figMap() {
    const cols = [['李群', 'SE(3)'], ['非线性', '稳定性'], ['最优', 'MPC'], ['概率', '学习'], ['叶素', '入流'], ['拉格朗日', '多物理']];
    const rows = [
      ['几何 / 自适应', '12 14 15 27', [3, 3, 1, 1, 1, 1]],
      ['MPC / 实时优化', '18 21 23 24 26', [2, 2, 3, 2, 2, 1]],
      ['学习模型 / 自适应', '06 16 17 19 20 28', [2, 3, 2, 3, 2, 1]],
      ['估计 / 感知', '07 09 11 22 25', [2, 2, 2, 3, 1, 1]],
      ['气动建模', '16 17 19 20 25', [1, 1, 2, 2, 3, 1]],
      ['特殊平台', '09 10 17 22', [2, 2, 1, 2, 2, 3]],
    ];
    const x0 = 154, cw = 57, y0 = 86, rh = 41;
    let b = txt(280, 24, '论文方法 × 真正需要的进阶工具', 'sv-t');
    cols.forEach((c, j) => {
      b += txt(x0 + j * cw + cw / 2, 53, c[0], 'sv-s') + txt(x0 + j * cw + cw / 2, 68, c[1], 'sv-s');
      b += `<line x1="${x0 + j * cw}" y1="78" x2="${x0 + j * cw}" y2="330" class="sv-l-grid"/>`;
    });
    rows.forEach((r, i) => {
      const y = y0 + i * rh;
      b += `<line x1="18" y1="${y + 30}" x2="546" y2="${y + 30}" class="sv-l-grid"/>`;
      b += txt(146, y + 14, r[0], 'sv-t', 'end') + txt(146, y + 28, r[1], 'sv-s', 'end');
      r[2].forEach((v, j) => {
        const cx = x0 + j * cw + cw / 2, cy = y + 15;
        b += `<circle cx="${cx.toFixed(1)}" cy="${cy}" r="${(2.5 + v * 2.4).toFixed(1)}" class="sv-fill-${v === 3 ? 'acc' : v === 2 ? 'b' : 'soft'}" opacity="${v === 1 ? '.55' : '.9'}"/>`;
      });
    });
    b += txt(18, 349, '● 必须会', 'sv-s acc', 'start') + txt(96, 349, '● 会一点更顺', 'sv-s b', 'start') + txt(206, 349, '● 读到再查', 'sv-s soft', 'start');
    b += txt(18, 368, '数字是论文编号；一行可以跨多列，说明一篇论文常同时需要几种工具。', 'sv-s', 'start');
    return S.svg(560, 380, b, '论文方法与进阶数学物理工具的关系矩阵');
  }

  /* 2. manifold / tangent space / exponential map */
  function figLie() {
    const cx = 160, cy = 168, r = 92;
    const P = a => [cx + r * Math.cos(a), cy + r * Math.sin(a)];
    const A = P(K.rad(-42)), B = P(K.rad(8));
    const t = K.rad(-42), tx = -Math.sin(t), ty = Math.cos(t);
    const tip = [A[0] + 62 * tx, A[1] + 62 * ty];
    let b = `<circle cx="${cx}" cy="${cy}" r="${r}" class="sv-l-soft" style="fill:none"/>`;
    b += `<path d="M${A[0].toFixed(1)} ${A[1].toFixed(1)} A ${r} ${r} 0 0 1 ${B[0].toFixed(1)} ${B[1].toFixed(1)}" class="sv-l-acc" style="fill:none;stroke-width:2.5" marker-end="url(#AH-acc)"/>`;
    b += `<circle cx="${A[0].toFixed(1)}" cy="${A[1].toFixed(1)}" r="5" class="sv-fill-warn"/>` + txt(A[0] - 10, A[1] - 8, 'R', 'sv-n warn', 'end');
    b += `<circle cx="${B[0].toFixed(1)}" cy="${B[1].toFixed(1)}" r="5" class="sv-fill-acc"/>` + txt(B[0] + 6, B[1] + 22, 'R′', 'sv-n acc', 'start');
    b += S.arrow(A[0], A[1], tip[0], tip[1], { c: 'b' }) + txt(tip[0] + 4, tip[1] + 16, '[ω]×', 'sv-n b', 'start');
    b += txt(cx, cy + 4, 'SO(3) 流形', 'sv-t');
    b += txt(330, 56, '流形：姿态只在“球面”上走', 'sv-t', 'start');
    b += txt(330, 82, '切空间：角速度 ω 住在这里', 'sv-s', 'start');
    b += txt(330, 106, '指数映射 exp：ω → R', 'sv-s acc', 'start');
    b += txt(330, 130, '对数映射 log：R → ω', 'sv-s', 'start');
    b += txt(330, 162, '欧拉角是“坐标卡”：', 'sv-s', 'start') + txt(330, 182, '局部好用，全局有奇点。', 'sv-s', 'start');
    b += txt(330, 214, '几何控制直接在流形上算误差，', 'sv-s', 'start') + txt(330, 234, '所以大角度也不出错。', 'sv-s acc', 'start');
    return S.svg(560, 270, b, 'SO(3) 流形、切空间与指数映射的示意');
  }

  /* 3. SE(3): pose, twist, adjoint */
  function figSE3() {
    const ox = 95, oy = 202, bx = 335, by = 112, th = K.rad(24);
    let b = `<line x1="${ox}" y1="${oy}" x2="${ox + 96}" y2="${oy}" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(ox + 100, oy + 4, 'x_w', 'sv-s', 'start');
    b += `<line x1="${ox}" y1="${oy}" x2="${ox}" y2="${oy - 96}" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(ox - 4, oy - 100, 'z_w', 'sv-s', 'end');
    b += `<line x1="${ox}" y1="${oy}" x2="${bx}" y2="${by}" class="sv-l-warn" stroke-dasharray="5 4" marker-end="url(#AH-warn)"/>` + txt((ox + bx) / 2 - 18, (oy + by) / 2, 'p', 'sv-n warn', 'start');
    const ax = (dx, dy) => [bx + dx * Math.cos(th) - dy * Math.sin(th), by + dx * Math.sin(th) + dy * Math.cos(th)];
    const X = ax(64, 0), Z = ax(0, -64);
    b += `<line x1="${bx}" y1="${by}" x2="${X[0].toFixed(1)}" y2="${X[1].toFixed(1)}" class="sv-l-acc" marker-end="url(#AH-acc)"/>` + txt(X[0] + 6, X[1] + 4, 'x_b', 'sv-s acc', 'start');
    b += `<line x1="${bx}" y1="${by}" x2="${Z[0].toFixed(1)}" y2="${Z[1].toFixed(1)}" class="sv-l-acc" marker-end="url(#AH-acc)"/>` + txt(Z[0] - 4, Z[1] - 8, 'z_b', 'sv-s acc', 'end');
    b += `<rect x="${bx - 18}" y="${by - 10}" width="36" height="20" rx="4" class="sv-fill-ink"/>`;
    b += txt(330, 44, 'SE(3) = 旋转 + 平移', 'sv-t', 'start');
    b += txt(330, 186, 'T = (R, p)', 'sv-n', 'start');
    b += txt(330, 210, 'ξ = (ρ, φ) ∈ se(3)', 'sv-s', 'start');
    b += txt(330, 234, 'Ad_T：把机体系的速度换到世界系', 'sv-s', 'start');
    b += txt(330, 258, '李群卡尔曼、几何控制都在这上面算。', 'sv-s acc', 'start');
    return S.svg(560, 282, b, 'SE(3) 位姿、李代数 twist 与伴随矩阵');
  }

  /* 4. Lyapunov level sets and trajectories */
  function figPhase() {
    const cx = 280, cy = 150;
    let b = `<line x1="80" y1="${cy}" x2="480" y2="${cy}" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(484, cy + 4, 'x₁', 'sv-s', 'start');
    b += `<line x1="${cx}" y1="30" x2="${cx}" y2="272" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(cx + 4, 24, 'x₂', 'sv-s', 'start');
    [0.35, 0.65, 1].forEach((k, i) => {
      b += `<ellipse cx="${cx}" cy="${cy}" rx="${(150 * k).toFixed(0)}" ry="${(88 * k).toFixed(0)}" class="sv-l-${i === 2 ? 'acc' : 'soft'}" style="fill:none;stroke-width:${i === 2 ? 2 : 1}${i === 2 ? '' : ';stroke-dasharray:5 4'}"/>`;
    });
    for (let s = 0; s < 4; s++) {
      const a0 = s * 1.7 + 0.3, rr = 1 - s * 0.17, pts = [];
      for (let k = 0; k <= 36; k++) {
        const u = k / 36, a = a0 + u * 2.6, rr2 = rr * (1 - u);
        pts.push([cx + 150 * rr2 * Math.cos(a), cy + 88 * rr2 * Math.sin(a)]);
      }
      b += `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:1.6" marker-end="url(#AH-b)"/>`;
    }
    b += txt(90, 52, 'V 正定；V̇ < 0：能量一直降', 'sv-t', 'start');
    b += txt(90, 76, '轨迹进到 V 的等值线里，就出不来了', 'sv-s', 'start');
    b += txt(90, 250, 'LaSalle：最后停在 V̇ = 0 的最大不变集里', 'sv-s', 'start');
    return S.svg(560, 280, b, 'Lyapunov 等值线与相轨迹：能量下降，轨迹被“关”进不变集');
  }

  /* 5. MPC terminal set and recursive feasibility */
  function figMPC() {
    const cx = 270, cy = 150;
    let b = `<line x1="50" y1="${cy}" x2="470" y2="${cy}" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(474, cy + 4, 'x₁', 'sv-s', 'start');
    b += `<line x1="${cx}" y1="26" x2="${cx}" y2="250" class="sv-l-soft" marker-end="url(#AH-soft)"/>` + txt(cx + 4, 20, 'x₂', 'sv-s', 'start');
    b += `<ellipse cx="${cx}" cy="${cy}" rx="196" ry="94" class="sv-l-warn" style="fill:none;stroke-width:2"/>`;
    b += txt(cx + 150, cy - 112, 'X_N：N 步可行集', 'sv-s warn', 'start');
    b += `<ellipse cx="${cx}" cy="${cy}" rx="66" ry="38" class="sv-l-ok" style="fill:none;stroke-width:2.4"/>`;
    b += txt(cx, cy - 52, 'X_f：终端集（不变）', 'sv-s ok');
    for (let s = 0; s < 3; s++) {
      const y0 = cy - 70 + s * 52, pts = [];
      for (let k = 0; k <= 24; k++) {
        const u = k / 24, x = 80 + (cx - 80) * u, y = y0 + (0 - y0) * Math.pow(u, 1.7);
        pts.push([x, y]);
      }
      b += `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:1.6" marker-end="url(#AH-b)"/>`;
    }
    b += txt(20, 286, '终端代价 V_f 当 Lyapunov 函数；X_f 不变 ⇒ 递归可行。', 'sv-s acc', 'start');
    b += txt(20, 306, '每一拍只执行第一步，下一拍从新状态重新解。', 'sv-s', 'start');
    return S.svg(560, 316, b, 'MPC 的终端集与递归可行性示意');
  }

  /* 6. blade-element / inflow triangle */
  function figBEM() {
    const cx = 150, cy = 104, rx = 82, ry = 13;
    let b = `<ellipse cx="${cx}" cy="${cy}" rx="${rx}" ry="${ry}" class="sv-l-acc" style="fill:none;stroke-width:2.6"/>`;
    b += `<line x1="${cx}" y1="${cy}" x2="${cx + 92}" y2="${cy}" class="sv-l-ink" style="stroke-width:3"/>` + txt(cx + 96, cy + 4, '桨叶', 'sv-s', 'start');
    const bx = cx + 58, by = cy;
    b += `<line x1="${bx}" y1="${by}" x2="${bx + 72}" y2="${by}" class="sv-l-b" marker-end="url(#AH-b)"/>` + txt(bx + 36, by + 18, 'Ωr', 'sv-n b');
    b += `<line x1="${bx}" y1="${by}" x2="${bx + 48}" y2="${by + 58}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + txt(bx + 52, by + 58, 'W', 'sv-n warn', 'start');
    b += `<line x1="${bx + 72}" y1="${by}" x2="${bx + 72}" y2="${by + 52}" class="sv-l-soft" stroke-dasharray="4 4"/>`;
    b += `<line x1="${bx}" y1="${by}" x2="${bx}" y2="${by + 52}" class="sv-l-soft" stroke-dasharray="4 4"/>` + txt(bx - 6, by + 62, 'v_i', 'sv-n', 'end');
    b += `<path d="M${bx + 30} ${by} A 30 30 0 0 0 ${bx + 24} ${by + 17}" class="sv-l-ink" style="fill:none;stroke-width:1.4"/>` + txt(bx + 34, by + 14, 'φ', 'sv-n', 'start');
    b += txt(cx, cy + 92, '桨盘 / 叶素', 'sv-s acc');
    b += txt(330, 44, '叶素：把桨叶切成小段', 'sv-t', 'start');
    b += txt(330, 70, 'W² = (Ωr)² + v_i²', 'sv-s', 'start');
    b += txt(330, 94, 'φ = atan(v_i / Ωr)', 'sv-s', 'start');
    b += txt(330, 118, 'α = θ − φ（攻角）', 'sv-s', 'start');
    b += txt(330, 144, 'dT ∝ W² c C_L dr', 'sv-s', 'start');
    b += txt(330, 168, 'dQ ∝ W² c C_D r dr', 'sv-s', 'start');
    b += txt(330, 202, '沿翼展积分 → T、Q', 'sv-s acc', 'start');
    b += txt(330, 226, '再让入流自洽：BEM 迭代', 'sv-s', 'start');
    return S.svg(560, 248, b, '叶素理论：速度三角形、入流角、攻角与推力/扭矩微元');
  }

  /* 7. slung payload */
  function figSlung(L, alpha) {
    const dx = 175, dy = 88, a = K.rad(alpha), len = L * 95;
    const px = dx + len * Math.sin(a), py = dy + len * Math.cos(a);
    let b = `<line x1="30" y1="252" x2="530" y2="252" class="sv-l-soft"/>`;
    b += S.quad(dx, dy, 0, 40, {});
    b += `<line x1="${dx}" y1="${dy + 10}" x2="${px.toFixed(1)}" y2="${py.toFixed(1)}" class="sv-l-warn" style="stroke-width:2.4"/>`;
    b += `<rect x="${(px - 22).toFixed(1)}" y="${(py - 10).toFixed(1)}" width="44" height="28" rx="6" class="sv-fill-warn"/>` + txt(px, py + 6, 'mₚ', 'sv-n', 'middle');
    b += S.arrow(px, py + 30, px, py + 58, { c: 'bad' }) + txt(px + 8, py + 56, 'mₚ g', 'sv-s bad', 'start');
    b += `<line x1="${dx}" y1="${dy + 10}" x2="${dx}" y2="${dy + 10 + len}" class="sv-l-soft" stroke-dasharray="4 4"/>`;
    b += `<path d="M${dx} ${dy + 50} A 40 40 0 0 1 ${(dx + 40 * Math.sin(a)).toFixed(1)} ${(dy + 10 + 40 * Math.cos(a)).toFixed(1)}" class="sv-l-ok" style="fill:none;stroke-width:1.4"/>` + txt(dx + 46, dy + 58, 'α', 'sv-n ok', 'start');
    b += txt((dx + px) / 2 + 14, (dy + py) / 2, 'L', 'sv-n warn', 'start');
    b += txt(330, 54, '吊挂 = 多一个摆', 'sv-t', 'start');
    b += txt(330, 80, '广义坐标 q = (p, R, α, β)', 'sv-s', 'start');
    b += txt(330, 104, 'L = T − V，拉格朗日方程', 'sv-s', 'start');
    b += txt(330, 128, '摆的自然频率 ω = √(g/L)', 'sv-s', 'start');
    b += txt(330, 152, '周期 T = 2π√(L/g)', 'sv-s acc', 'start');
    b += txt(330, 184, '机身一动，摆就被激励；', 'sv-s', 'start') + txt(330, 204, '反过来摆也拉机身。', 'sv-s', 'start');
    return S.svg(560, 264, b, '带吊挂负载的四旋翼：摆角、绳长与拉格朗日广义坐标');
  }

  /* ---------- demos ---------- */
  const demoView = d => { const v = K.box(d, 'lview'); v.style.width = '100%'; v.style.maxWidth = '470px'; return v; };

  function rodrigues(u, th) {
    const c = Math.cos(th), s = Math.sin(th), C = 1 - c, [x, y, z] = u;
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
      [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
      [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
  }
  function quatOf(R) {
    const tr = R[0][0] + R[1][1] + R[2][2]; let w, x, y, z;
    if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = s / 4; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s; }
    else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) { const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2; w = (R[2][1] - R[1][2]) / s; x = s / 4; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s; }
    else if (R[1][1] > R[2][2]) { const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2; w = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = s / 4; z = (R[1][2] + R[2][1]) / s; }
    else { const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2; w = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = s / 4; }
    if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
    return [w, x, y, z];
  }
  function eulerOf(R) {
    return [K.deg(Math.atan2(R[1][0], R[0][0])), K.deg(-Math.asin(K.clamp(R[2][0], -1, 1))), K.deg(Math.atan2(R[2][1], R[2][2]))];
  }
  function figExp(u, th, R) {
    const cx = 230, cy = 132, r = 92;
    const ax = u[0], ay = u[1];
    let b = `<circle cx="${cx}" cy="${cy}" r="${r}" class="sv-l-soft" style="fill:none"/>`;
    b += `<line x1="${cx}" y1="${cy}" x2="${cx - 70}" y2="${cy + 70}" class="sv-l-soft" stroke-dasharray="4 4"/>`;
    b += S.arrow(cx, cy, cx + 70 * ax, cy + 70 * ay, { c: 'b' }) + txt(cx + 76 * ax, cy + 76 * ay, '旋转轴 u', 'sv-s b', 'start');
    const er = [R[0][0], R[1][0], R[2][0]], ex = [R[0][1], R[1][1], R[2][1]];
    const px = (x, y) => [cx + 70 * x, cy + 70 * y];
    let A = px(1, 0), B = px(er[0], er[1]), C = px(ex[0], ex[1]);
    b += S.arrow(cx, cy, A[0], A[1], { c: 'soft' }) + S.arrow(cx, cy, B[0], B[1], { c: 'acc' }) + S.arrow(cx, cy, C[0], C[1], { c: 'warn' });

    b += `<path d="M${cx + 56} ${cy} A 56 56 0 0 1 ${(cx + 56 * Math.cos(K.rad(th))).toFixed(1)} ${(cy + 56 * Math.sin(K.rad(th))).toFixed(1)}" class="sv-l-ok" style="fill:none;stroke-width:2"/>` + txt(cx + 64, cy + 20, `θ = ${f0(th)}°`, 'sv-n ok', 'start');
    b += txt(20, 24, '指数映射：轴 u + 角 θ → R', 'sv-t', 'start');
    b += txt(20, 238, '灰：世界 x 轴 · 青/橙：机体 x/y 轴 · 蓝：转轴 u', 'sv-s', 'start');
    return S.svg(460, 250, b, '指数映射：绕轴 u 转 θ 得到旋转矩阵 R');
  }

  function expDemo(box, api) {
    const d = K.demo(box, '动手', '指数映射：轴、角、四元数', '');
    const view = demoView(d);
    const tl = K.telemetry(d, [{ key: 'q0', label: 'q_w', fmt: v => f2(v) }, { key: 'q1', label: 'q_x', fmt: v => f2(v) },
      { key: 'q2', label: 'q_y', fmt: v => f2(v) }, { key: 'q3', label: 'q_z', fmt: v => f2(v) }]);
    let seen = false;
    const draw = () => {
      const az = K.rad(azS.v), el = K.rad(elS.v), th = K.rad(thS.v);
      const u = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
      const R = rodrigues(u, th), q = quatOf(R), e = eulerOf(R);
      view.innerHTML = K.fig(figExp(u, thS.v, R));
      if (K.glow) K.glow(view.querySelector('svg'));
      tl.set({ q0: q[0], q1: q[1], q2: q[2], q3: q[3] });
      api.set({ roll: e[2], pitch: e[1], yaw: e[0] });
      if (thS.v >= 120) { if (!seen) { seen = true; api.done(`θ = ${f0(thS.v)}°：四元数仍然平滑，欧拉角却开始“绕路”。这就是论文用李群/四元数的原因。`); } }
    };
    const azS = K.slider(K.box(d, 'controls'), { id: 'c18-az', label: '转轴方位角', min: 0, max: 360, step: 1, value: 35, fmt: v => v + '°', on: draw });
    const elS = K.slider(K.box(d, 'controls'), { id: 'c18-el', label: '转轴仰角', min: -60, max: 60, step: 1, value: 20, fmt: v => v + '°', on: draw });
    const thS = K.slider(K.box(d, 'controls'), { id: 'c18-th', label: '绕轴转角 θ', min: 0, max: 170, step: 1, value: 40, fmt: v => v + '°', on: draw });
    draw();
    K.box(d, 'assume', '<b>简化：</b>只演示旋转，不含平移；四元数 q = [cos(θ/2), u sin(θ/2)]。三维姿态由 R 反解成欧拉角再驱动模型，所以大角度时模型可能“绕一下”，这正好说明欧拉角不适合做状态。');
  }

  function figIss(a, d) {
    const l = 54, r = 440, t = 30, b2 = 190, T = 6, h = 0.001;
    let x = 1; const pts = [[0, 1]];
    for (let n = 1; n <= T / h; n++) {
      x += h * (-Math.sign(x) * Math.pow(Math.abs(x), a) + d);
      if (n % 20 === 0) pts.push([n * h, x]);
    }
    const X = v => l + v / T * (r - l), Y = v => b2 - (K.clamp(v, -0.2, 1) + 0.2) / 1.2 * (b2 - t);
    let b = `<line x1="${l}" y1="${Y(0)}" x2="${r}" y2="${Y(0)}" class="sv-l-grid"/>`;
    b += `<polyline points="${pts.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" class="sv-l-acc" style="fill:none;stroke-width:2.4"/>`;
    [0, 2, 4, 6].forEach(v => txt(X(v), b2 + 18, v + ' s', 'sv-s'));
    [-0.2, 0, 0.5, 1].forEach(v => txt(l - 6, Y(v) + 4, v, 'sv-s', 'end'));
    b += txt(l + 6, 20, `ẋ = −sign(x)|x|^${f1(a)} + ${f2(d)}`, 'sv-t', 'start');
    b += txt(l + 6, 232, `α = ${f1(a)}：${a < 0.99 ? '有限时间到达' : '渐近收敛'}；d = ${f2(d)}`, 'sv-s', 'start');
    return S.svg(460, 242, b, '有限时间收敛：不同 α 下 x(t) 的轨迹');
  }

  function issDemo(box, api) {
    const d = K.demo(box, '动手', '有限时间：为什么固定时间观测器能“说到就到”', '');
    const view = demoView(d);
    const tl = K.telemetry(d, [{ key: 'a', label: '指数 α', fmt: v => f2(v) }, { key: 'd', label: '扰动 d', fmt: v => f2(v) }, { key: 'x', label: 'x(6 s)', fmt: v => f2(v) }, { key: 's', label: '状态' }]);
    const draw = () => {
      const a = aS.v, dd = dS.v, h = 0.001;
      let x = 1, settle = null;
      for (let n = 1; n <= 6000; n++) {
        x += h * (-Math.sign(x) * Math.pow(Math.abs(x), a) + dd);
        if (settle == null && Math.abs(x) < 0.02) settle = n * h;
      }
      view.innerHTML = K.fig(figIss(a, dd));
      if (K.glow) K.glow(view.querySelector('svg'));
      tl.set({ a, d: dd, x: Math.abs(x) < 5e-4 ? 0 : x, s: dd > 0 ? '有界' : settle != null ? '到达' : '未到' });
      if (a < 0.7 && dd === 0) api.done(`α = ${f2(a)} < 1：${settle == null ? '6 秒内' : f2(settle) + ' 秒'}到 0；固定时间版本还能让到达时间与初值无关。`);
    };
    const aS = K.slider(K.box(d, 'controls'), { id: 'c18-a', label: '指数 α（1 = 指数收敛，<1 = 有限时间）', min: 0.2, max: 1, step: 0.05, value: 0.5, fmt: v => f2(v), on: draw });
    const dS = K.slider(K.box(d, 'controls'), { id: 'c18-d', label: '常值扰动 d', min: 0, max: 0.3, step: 0.01, value: 0, fmt: v => f2(v), on: draw });
    draw();
    K.box(d, 'assume', '<b>简化：</b>标量系统 ẋ = −sign(x)|x|^α + d。α=1 指数收敛，理论上永远到不了 0；α&lt;1 有限时间，V̇≤−cV^α 给出到达时间上界；d&gt;0 只能到有界集。真实固定时间观测器是向量、高阶版本，还要用齐次性证明。');
  }

  function figInflow(mu) {
    const CT = 0.01, lh = Math.sqrt(CT / 2);
    const solve = m => { let li = lh; for (let k = 0; k < 30; k++) li = CT / (2 * Math.sqrt(m * m + li * li)); return li; };
    const l = 56, r = 440, t = 30, b2 = 190, MU = 0.6;
    const X = v => l + v / MU * (r - l), Y = v => b2 - v / 1.1 * (b2 - t);
    let pts = []; for (let m = 0; m <= MU; m += 0.01) pts.push([X(m), Y(solve(m) / lh)]);
    let b = `<line x1="${l}" y1="${b2}" x2="${r}" y2="${b2}" class="sv-l-soft"/>` + `<line x1="${l}" y1="${t}" x2="${l}" y2="${b2}" class="sv-l-soft"/>`;
    [0, 0.15, 0.3, 0.45, 0.6].forEach(v => txt(X(v), b2 + 18, f1(v), 'sv-s'));
    [0, 0.25, 0.5, 0.75, 1].forEach(v => txt(l - 6, Y(v) + 4, v, 'sv-s', 'end'));
    b += `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:2.4"/>`;
    const li = solve(mu), ratio = li / lh;
    b += `<line x1="${X(mu)}" y1="${b2}" x2="${X(mu)}" y2="${Y(ratio)}" class="sv-l-warn" stroke-dasharray="4 4"/><line x1="${l}" y1="${Y(ratio)}" x2="${X(mu)}" y2="${Y(ratio)}" class="sv-l-warn" stroke-dasharray="4 4"/>`;
    b += `<circle cx="${X(mu)}" cy="${Y(ratio)}" r="6" class="sv-fill-warn"/>`;
    b += txt(l + 6, 20, 'λ_i / λ_h（同样推力下）', 'sv-t', 'start') + txt(r, 216, '前进比 μ', 'sv-s', 'end');
    b += txt(l + 6, 238, `μ = ${f2(mu)}：入流降到悬停的 ${f0(ratio * 100)}%，诱导功率也降到 ${f0(ratio * 100)}%。`, 'sv-s', 'start');
    return S.svg(460, 248, b, '前进比与诱导入流：前飞时同样推力所需的诱导功率下降');
  }

  function bemDemo(box, api) {
    const d = K.demo(box, '动手', '前飞：入流、诱导功率与挥舞', '');
    const view = demoView(d);
    const tl = K.telemetry(d, [{ key: 'm', label: '前进比 μ', fmt: v => f2(v) }, { key: 'l', label: 'λ_i / λ_h', fmt: v => f2(v) }, { key: 'p', label: '诱导功率比', unit: '%', fmt: v => f0(v) }]);
    const CT = 0.01, lh = Math.sqrt(CT / 2);
    const solve = m => { let li = lh; for (let k = 0; k < 40; k++) li = CT / (2 * Math.sqrt(m * m + li * li)); return li; };
    const draw = () => {
      const mu = muS.v, ratio = solve(mu) / lh;
      view.innerHTML = K.fig(figInflow(mu));
      if (K.glow) K.glow(view.querySelector('svg'));
      tl.set({ m: mu, l: ratio, p: ratio * 100 });
      if (mu >= 0.4) api.done(`μ = ${f2(mu)}：诱导功率只剩悬停的 ${f0(ratio * 100)}%。前飞不是“更费”，但桨盘前后不对称会带来挥舞和俯仰力矩。`);
    };
    const muS = K.slider(K.box(d, 'controls'), { id: 'c18-mu', label: '前进比 μ = V cosα / (ΩR)', min: 0, max: 0.6, step: 0.01, value: 0.1, fmt: v => f2(v), on: draw });
    draw();
    K.box(d, 'legend', '同样推力 C_T = 0.01 下，前飞时入流 λ_i 变小，诱导功率 P_i = T v_i 也变小；但桨盘前后速度不对称，会激起桨叶挥舞（flapping）。');
    K.box(d, 'assume', '<b>简化：</b>用 Glauert 入流方程 λ_i = C_T / (2√(μ²+λ_i²)) 迭代；没有算型阻、压缩性和桨叶柔性。真实前飞还要加周期变距、挥舞角和机身俯仰力矩。');
  }

  function figSlungDemo(L, alpha) {
    const dx = 190, dy = 70, len = 90 + L * 55;
    const a = K.rad(alpha), px = dx + len * Math.sin(a), py = dy + len * Math.cos(a);
    let b = `<line x1="20" y1="222" x2="440" y2="222" class="sv-l-soft"/>`;
    b += S.quad(dx, dy, 0, 34, {});
    b += `<line x1="${dx}" y1="${dy + 10}" x2="${px.toFixed(1)}" y2="${py.toFixed(1)}" class="sv-l-warn" style="stroke-width:2.4"/>`;
    b += `<circle cx="${px.toFixed(1)}" cy="${py.toFixed(1)}" r="13" class="sv-fill-warn"/>`;
    b += S.arrow(dx, dy + 10, dx, dy + 46, { c: 'soft' });
    b += `<path d="M${dx} ${dy + 50} A 38 38 0 0 1 ${(dx + 38 * Math.sin(a)).toFixed(1)} ${(dy + 10 + 38 * Math.cos(a)).toFixed(1)}" class="sv-l-ok" style="fill:none;stroke-width:1.4"/>` + txt(dx + 44, dy + 58, 'α', 'sv-n ok', 'start');
    b += txt(24, 24, `L = ${f2(L)} m · α = ${f0(alpha)}°`, 'sv-t', 'start');
    b += txt(24, 200, `周期 T = 2π√(L/g) = ${f2(2 * PI * Math.sqrt(L / G))} s`, 'sv-n acc', 'start');
    return S.svg(460, 232, b, '吊挂摆：绳长 L、摆角 α 与自然周期');
  }

  function slungDemo(box, api) {
    const d = K.demo(box, '动手', '绳长、周期与耦合力', '');
    const view = demoView(d);
    const tl = K.telemetry(d, [{ key: 'l', label: '绳长 L', unit: 'm', fmt: v => f2(v) }, { key: 't', label: '自然周期', unit: 's', fmt: v => f2(v) }, { key: 'f', label: '水平拉力', unit: 'N', fmt: v => f2(v) }]);
    const draw = () => {
      const L = lS.v, al = 25, T = 2 * PI * Math.sqrt(L / G), F = 0.5 * G * Math.tan(K.rad(al));
      view.innerHTML = K.fig(figSlungDemo(L, al));
      if (K.glow) K.glow(view.querySelector('svg'));
      tl.set({ l: L, t: T, f: F });
      if (L >= 1.2) api.done(`L = ${f2(L)} m：周期 ${f2(T)} s，摆更“慢”也更难快速抑制。吊挂论文必须把摆角放进状态，不能只当扰动。`);
    };
    const lS = K.slider(K.box(d, 'controls'), { id: 'c18-l', label: '绳长 L', min: 0.3, max: 2, step: 0.05, value: 0.5, fmt: v => f2(v) + ' m', on: draw });
    draw();
    K.box(d, 'legend', '摆的自然频率 ω = √(g/L)，周期 T = 2π√(L/g)。绳越长摆得越慢；水平拉力 mₚg·tanα 只由摆角和载荷重量决定，和绳长无关。');
    K.box(d, 'assume', '<b>简化：</b>平面单摆、小阻尼、绳长不变；假设载荷质量 0.5 kg、摆角 25°。真实吊挂还有双摆、绳的柔性、气动阻力和机身的反作用。');
  }

  /* ---------- paper-method chips (not paper cards) ---------- */
  const blocks = [
    { t: '李群与 SE(3)', s: '指数/对数映射、伴随、测地线误差、李群卡尔曼', papers: '12 14 15 27' },
    { t: '非线性稳定性', s: 'Lyapunov/LaSalle、ISS、有限/固定时间、齐次性', papers: '16 17 26 27' },
    { t: '最优控制与 MPC', s: 'HJB、庞特里亚金、Riccati、终端集、KKT/QP', papers: '18 21 23 24 26' },
    { t: '概率与学习', s: 'GP、neural ODE、伴随、Lipschitz/谱归一化', papers: '06 07 19 20 23 28' },
    { t: '进阶气动', s: '叶素理论、动量理论、前进比、动态入流、挥舞', papers: '16 17 19 20 25' },
    { t: '特殊平台物理', s: '拉格朗日吊挂、扑翼气动弹性、事件相机、微尺度', papers: '09 10 17 22' },
  ];

  K.film({
    id: 'c18', num: 18, part: 3, title: '论文里的数学物理', sub: '李群、非线性稳定性、最优控制、概率学习、进阶气动与特殊平台：前面没展开的那部分', minutes: 28,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    state: { h: 0, spin: 1, rot: 0.3, flow: 0.35 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.3, cdist: 2.0, cty: -0.05 }, wide: { caz: PI + 1.1, cel: 0.2, cdist: 3.0, cty: -0.3 },
      side: { caz: PI / 2, cel: 0.12, cdist: 1.9, cty: 0 }, top: { caz: PI, cel: 1.2, cdist: 1.7, cty: 0 },
    },
    legends: { rot: '每个桨的推力' },
    scenes: [
      /* ---------- 地图 ---------- */
      { sec: '先看地图', id: 'cover', kick: '第 18 章 · 进阶数学物理', say: '论文里真正难的，是这些前面没讲过的东西。', toc: '这门课与论文之间',
        sub: '前面 17 章把飞控的直觉、经典控制和工程做法讲完了。有些结论第 12、16 章已经用过（几何控制、MPC），但没展开数学。很多论文一上来就用<b>李群、Lyapunov/ISS、HJB、GP、neural ODE、叶素理论、拉格朗日力学</b>——这些是另一套数学物理语言。这一章只补这六块。',
        note: '点击画面任意处，或按 → / 空格，进入下一幕。不追求覆盖 28 篇论文，只讲它们共同依赖、而前面没展开的硬内容。',
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0, flow: 0 },
        beats: [{ at: 0.3, set: { spin: 0.6, flow: 0.5 }, dur: 1 }, { at: 0.8, show: '.flm-note' }] },

      { id: 'route', type: 'count', kick: '六块硬骨头', say: '不是 28 篇论文，是 6 块它们都绕不开的数学物理。', small: 1, toc: '六块硬骨头',
        sub: '三块数学：李群、非线性稳定性、最优控制/实时优化。三块物理/建模：概率与学习模型、进阶旋翼气动、特殊平台的多体/多物理。每一块都给最小但够用的公式，并说明它对应论文里的哪类做法。',
        read: [ro('硬骨头', 6, 0, '块', 'acc'), ro('数学', 3, 0, '块', 'b'), ro('物理/建模', 3, 0, '块', 'warn'), ro('前面 17 章讲过的基础', 0, 0, '块重复', 'ok', '默认你已经会')],
        st: { cam: 'hero', h: 0.1, spin: 1, rot: 0.3, flow: 0.5 },
        beats: [{ at: 0.2, set: { h: 0, dur: 1 } }, { at: 0.4, show: '.r0' }, { at: 0.8, show: '.r1, .r2' }, { at: 1.2, show: '.r3' }] },

      { id: 'map', kick: '怎么对应论文', say: '不同论文方法，卡在不同的进阶工具上。', small: 1, toc: '论文方法 × 进阶工具',
        fig: wide(figMap(), 560), figCap: '横轴是本章六块内容，纵轴是论文里的六类方法；点越大，读这类论文时越需要先补。数字是论文编号，只用来举例，不是论文卡片。',
        sub: '几何控制/自适应最吃李群和非线性稳定性；MPC 最吃最优控制与 KKT；学习型模型最吃 GP/neural ODE 和 Lipschitz；气动建模最吃叶素/入流；特殊平台还要拉格朗日力学。',
        more: [{ t: '这张表怎么用', html: `<p>读一篇论文时，先看它的<b>方法</b>落在哪一行，再看它引用的公式落在哪一列。如果一列完全陌生，就先读本章对应的一节；如果只是“会一点更顺”，可以边读论文边回查。</p><p>这张表故意不按论文分卡片：同一个方法会被多篇论文共用，同一篇论文也常横跨两三行。你要补的是“工具”，不是“摘要”。</p>` }] },

      /* ---------- 李群 ---------- */
      { sec: '李群：在流形上算姿态', id: 'so3', kick: '数学 1/6 · SO(3)', type: 'formula', say: '姿态不是三个角，而是一个流形上的点。', small: 1, toc: 'SO(3)：exp / log',
        tex: [TX_SO3, TX_LOG],
        sym: [['\\mathfrak{so}(3)', '李代数：所有 3×3 反对称矩阵，和 ω 一一对应'], ['\\exp', '指数映射：把角速度（切向量）变成旋转（流形上的点）'], ['\\log', '对数映射：反过来，把 R 变成旋转向量 ω'], ['\\theta', '旋转角；θ→0 或 π 时 log 有奇异，代码要分支'], ['(\\cdot)^\\vee', '把反对称矩阵变回三维向量']],
        sub: '欧拉角是“三个角”，但它在俯仰 ±90° 附近有奇点；旋转矩阵有 9 个数、只有 3 个自由度。李群的做法是：<b>姿态住在 SO(3) 这个弯曲的流形上，角速度住在它的切空间 so(3) 里</b>，用 exp/log 在两者之间走。',
        fig: wide(figLie(), 520), figCap: '流形上的点 R、切空间里的角速度 ω、指数映射 exp。几何控制直接在流形上量“最短弧”，所以大角度也不出错。',
        more: [{ t: '为什么 θ 很小时 exp 会退化成 I + [ω]×', html: `<p>把 sinθ/θ 和 (1−cosθ)/θ² 在 θ=0 展开：sinθ/θ ≈ 1 − θ²/6， (1−cosθ)/θ² ≈ 1/2 − θ²/24。代回去，一阶项就是 I + [ω]×，这正是线性化后的姿态运动学。</p><p>所以“小角度线性化”其实是李群指数映射的一阶截断；大角度时被丢掉的二阶、三阶项不能忽略，这就是几何控制要直接在 SO(3) 上算的原因。</p>` }] },

      { id: 'expdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖转轴和转角：看四元数怎么连续地转。', toc: '动手：exp 映射',
        task: '<ol><li>先把转角拖到 40°：四元数的四个分量都很平稳。</li><li>再把转角拖到 120°、170°：四元数仍然没有跳变，但欧拉角开始“绕路”。</li><li>换几个转轴方向：同一个转角，欧拉角可能完全不同。</li></ol>',
        mount: expDemo },

      { id: 'se3', kick: '数学 2/6 · SE(3)', type: 'formula', say: '位姿 = 旋转 + 平移；速度和不确定性也跟着升维。', small: 1, toc: 'SE(3)：位姿与 twist',
        tex: [TX_SE3, TX_AD],
        sym: [['\\mathbf T', '齐次变换：旋转 R 加平移 p，4×4'], ['\\boldsymbol\\xi', 'twist：6 维“广义速度”，前三维平移、后三维旋转'], ['\\mathbf V(\\boldsymbol\\phi)', 'SE(3) 指数映射里的耦合项；φ 很小时 ≈ I'], ['\\operatorname{Ad}_{\\mathbf T}', '伴随矩阵：把机体系的速度/协方差换到世界系']],
        sub: '几何控制、李群卡尔曼、VIO 的位姿都用 SE(3)。难点不是“多了一个 p”，而是<b>旋转和平移耦合</b>：机体系的速度换到世界系，要经过 Ad_T；协方差在流形上传播，也不能直接加减。',
        fig: wide(figSE3(), 520), figCap: 'SE(3) 的位姿 T=(R,p)、李代数 twist ξ=(ρ,φ)，以及把机体系速度换到世界系的伴随矩阵 Ad_T。',
        more: [{ t: '李群卡尔曼（InEKF）为什么更稳', html: `<p>普通 EKF 把姿态当三维向量，在四元数/旋转矩阵上直接加减，误差一大就“出界”。InEKF 把误差定义在<b>李代数</b>上：右不变误差 η = X̂<sup>−1</sup>X，或左不变误差 η = X X̂<sup>−1</sup>，再在切空间里做卡尔曼更新。</p><p>好处：误差永远在切空间里，不会破坏 R<sup>⊤</sup>R=I；对大的姿态不确定性也更稳。代价：要推 Ad 和雅可比，代码里容易把左/右不变弄反。</p>` }] },

      { id: 'geoerr', kick: '数学 3/6 · 误差', type: 'formula', say: '大角度姿态误差，不能拿欧拉角相减。', small: 1, toc: '测地线误差',
        tex: TX_GEO,
        sym: [['\\Psi', '测地线代价：0 表示完全对齐，2 表示转了 180°'], ['\\mathbf R_d', '期望姿态（desired）'], ['\\mathbf e_R', '姿态误差向量：在切空间里，可直接乘增益'], ['\\operatorname{tr}', '矩阵的迹：对角线元素之和']],
        sub: '几何控制（第 12 章）用的就是 Ψ 和 e_R：误差在 SO(3) 的切空间里，大小等于“最短旋转角”，不会因为欧拉角绕路而虚增。L1Quad 把 L1 自适应加到 SE(3) 几何控制上，稳定性证明也要在流形上做。',
        more: [{ t: 'e_R 和 log(R_d^T R) 的关系', html: `<p>严格说，e_R = ½(R_d<sup>⊤</sup>R − R<sup>⊤</sup>R_d)<sup>∨</sup> 是小角度下的近似；精确的误差向量是 log(R_d<sup>⊤</sup>R)<sup>∨</sup>。两者在误差小于约 30° 时很接近，大角度时 e_R 的幅值会偏离真实旋转角。</p><p>论文里写 e_R 的形式，通常是为了让 Lyapunov 函数的导数好看；证明里会再用 Ψ 或 ∠(R,R_d) 做严格界。读的时候注意它用的到底是哪一种。</p>` }] },

      /* ---------- 非线性稳定性 ---------- */
      { sec: '非线性稳定性：不只看特征值', id: 'lyap', kick: '数学 4/6 · Lyapunov', type: 'formula', say: '非线性系统没有“特征值”，要找一个会下降的能量。', small: 1, toc: 'Lyapunov 与 LaSalle',
        tex: TX_LYAP,
        sym: [['V(\\mathbf x)', 'Lyapunov 函数：正定，像一个“能量”'], ['\\dot V', '沿闭环轨迹对时间求导'], ['W(\\mathbf x)', '耗散项；V̇ ≤ −W ≤ 0 表示能量不增'], ['\\{\\mathbf x:W=0\\}', 'LaSalle：轨迹最后只能停在耗散为零的最大不变集里']],
        sub: '线性系统看 A 的特征值；非线性系统（大角度、气动非线性、学习型控制器）没有全局特征值。Lyapunov 方法：找一个正定 V，证明它沿轨迹一直下降，再用 LaSalle 排除“停在非原点”的可能。',
        fig: wide(figPhase(), 530), figCap: 'V 的等值线像一圈圈“围栏”；V̇ < 0 让轨迹只能往里去，最后停在 V̇=0 的最大不变集里。',
        more: [{ t: '为什么论文的稳定性证明总在找 V', html: `<p>因为一旦找到 V，闭环的收敛性就不依赖“在平衡点线性化”这件事。大角度、饱和、学习型残差都能包进来。</p><p>常见构造：能量型 V = ½‖e‖² + ½‖ω‖²；几何控制用 Ψ + ½‖e_ω‖²；Neural Lander/Neural-Swarm 把网络误差当成有界扰动，证 V̇ ≤ −(1−θ)W + 常数，得到“最终有界”。</p>` }] },

      { id: 'iss', kick: '数学 5/6 · ISS 与时间', type: 'formula', say: '有扰动时，“渐近稳定”要升级成“输入到状态稳定”。', small: 1, toc: 'ISS / 有限 / 固定时间',
        tex: [TX_ISS, TX_FINITE, TX_FIXED],
        sym: [['\\beta(\\cdot,\\cdot)', 'KL 类函数：初值影响随时间衰减'], ['\\gamma(\\cdot)', 'K∞ 类函数：扰动幅度的稳态放大'], ['\\alpha', '有限时间指数；α < 1 才能“说到就到”'], ['p,\\ q', '固定时间：p<1 负责“快”，q>1 负责“远处也快”'], ['T_{\\max}', '与初值无关的收敛时间上界；这就是“固定时间”']],
        sub: 'ISS 说：初值的影响会衰减，扰动的影响有界。有限时间（V̇≤−cV^α）给出到达时间的上界；固定时间（V̇≤−aV^p−bV^q）让这个上界与初值无关。固定时间扰动观测器、L1Quad 的瞬态界都用这一套。',
        more: [{ t: '齐次性（homogeneity）在证明里干什么', html: `<p>固定时间证明常把系统拆成“近原点”和“远原点”两段：近原点用 p&lt;1 的项保证快，远原点用 q&gt;1 的项保证也快。双极限齐次性（bi-limit homogeneity）把这两段拼起来，给出与初值无关的 T<sub>max</sub>。</p><p>读论文时看到“bi-limit homogeneous of degree (p,q)”，先找它的两个极限系统，再看 Lyapunov 函数是不是同时满足两段不等式。</p>` }] },

      { id: 'issdemo', kick: '动手', type: 'demo', place: 'plate', say: '把 α 拖到 1 以下：看“有限时间”到底差在哪。', toc: '动手：有限时间',
        task: '<ol><li>α = 1：指数收敛，理论上永远到不了 0。</li><li>α = 0.5、d = 0：有限时间到达 0，而且到达时间有上界。</li><li>把 d 拖到 0.1：只能到有界集，不再到 0——这就是 ISS 的 γ 项。</li></ol>',
        mount: issDemo },

      /* ---------- 最优控制 ---------- */
      { sec: '最优控制：从 HJB 到 KKT', id: 'hjb', kick: '数学 6/6 · HJB', type: 'formula', say: '最优控制的根，是一个偏微分方程。', small: 1, toc: 'HJB 与庞特里亚金',
        tex: [TX_HJB, TX_PONT],
        sym: [['V(\\mathbf x,t)', '值函数：从当前状态出发的最小代价'], ['\\ell', '运行代价；LQR 里是 xᵀQx + uᵀRu'], ['\\boldsymbol\\lambda', '协态（costate）：代价对状态的敏感度'], ['H', '哈密顿函数；庞特里亚金最小值原理的核心'], ['H_{\\mathbf u}=0', '无约束时，最优输入让哈密顿量对 u 的梯度为零']],
        sub: 'HJB 是“动态规划”的连续时间版本：值函数满足一个偏微分方程。庞特里亚金把最优轨迹写成哈密顿系统：状态方程 + 协态方程 + 最优性条件。LQR 是 HJB 在线性二次情形下的闭式解；MPC 是它在有限时域、带约束下的数值版。',
        more: [{ t: 'LQR 的 Riccati 方程从哪来', html: `<p>设 V(x)=x<sup>⊤</sup>Px，代入 HJB，对 u 求最小：u* = −R<sup>−1</sup>B<sup>⊤</sup>Px。再代回，要求对所有 x 成立，就得到连续时间 Riccati 方程：</p>$${String.raw`\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q=\mathbf 0`}$$<p>解出 P，就得到 K=R<sup>−1</sup>B<sup>⊤</sup>P。无限时域、无约束、线性二次——三个条件缺一不可。</p>` }] },

      { id: 'mpc', kick: '最优控制的数值版', type: 'formula', say: 'MPC 的数学难点：约束、终端集、递归可行性。', small: 1, toc: 'MPC：终端集与可行性',
        tex: TX_MPC,
        sym: [['N', '预测步数；有限时域'], ['V_f', '终端代价：常用 LQR 的值函数 xᵀPx'], ['\\mathcal X_f', '终端集：在它里面，局部控制器能一直保持可行'], ['\\mathcal X,\\ \\mathcal U', '状态、输入约束'], ['递归可行性', '这一拍有解 ⇒ 下一拍还有解']],
        sub: 'MPC 每拍解一个有限时域优化。要保证“这一拍有解，下一拍还有解”，标准做法是终端代价 + 终端集：V_f 当 Lyapunov 函数，X_f 在局部控制器下不变。没有终端保证的 MPC，仿真很好看，真机可能突然无解。',
        fig: wide(figMPC(), 530), figCap: '外层是 N 步可行集，内层是终端集 X_f。终端代价和终端集一起，把“递归可行性”和“闭环稳定性”证出来。',
        more: [{ t: '三种常见 MPC 稳定性配方', html: `<ul><li><b>终端等式约束：</b>x<sub>N</sub>=0；简单但保守，可行域小。</li><li><b>终端代价 + 终端集：</b>V<sub>f</sub> 用 LQR 的 P，X<sub>f</sub> 用最大不变集；最常用。</li><li><b>Tube / 鲁棒 MPC：</b>名义轨迹 + 辅助反馈，把扰动装进一个“管子”；计算更贵。</li></ul><p>读 MPC 论文先看它用哪一种：有没有终端集？约束怎么处理？求解器多快？</p>` }] },

      { id: 'kkt', kick: '每拍到底在解什么', type: 'formula', say: '带约束的 MPC，最后是一个 KKT 系统或 QP。', small: 1, toc: 'KKT / QP / 实时迭代',
        tex: TX_KKT,
        sym: [['\\mathbf z', '决策变量：整条输入序列（或状态+输入）'], ['g_i(\\mathbf z)', '不等式约束：推力上限、倾角上限、避障'], ['\\boldsymbol\\lambda', '拉格朗日乘子；大于 0 表示约束“顶住了”'], ['互补松弛', 'λ_i g_i=0：要么约束不紧，要么乘子为零']],
        sub: '线性 MPC + 二次代价 → 二次规划（QP）：min ½zᵀHz+gᵀz s.t. Az≤b。实时迭代（RTI）只解一步/几步牛顿，把“解得更准”换成“解得够快”；condensing 把状态消掉，只留输入，缩小 QP。',
        chips: [{ t: 'QP', s: '二次目标 + 线性约束；实时 MPC 的主力' }, { t: 'RTI', s: '每拍只做一步 SQP/牛顿，热启动' }, { t: 'Condensing', s: '用动力学消掉状态，只优化输入' }, { t: '有效集', s: '哪些约束“顶住了”，决定 QP 的结构' }], chipCols: 2,
        more: [{ t: '为什么论文老提“实时迭代”', html: `<p>非线性 MPC 每拍要解一个非线性规划，精确解太慢。RTI 的思路：用上一拍的解做初值，只做一步 SQP（线性化动力学 + 解一个 QP），得到“够好”的一步。它牺牲了最优性，换来了固定、可预测的计算时间。</p><p>Real-time Neural MPC 这类工作，把网络动力学嵌进这个循环；计算瓶颈从“解 QP”变成“网络推理 + 线性化”。</p>` }] },

      /* ---------- 概率与学习 ---------- */
      { sec: '概率与学习：从数据里补', id: 'bayes', kick: '数学 · 概率', type: 'formula', say: '估计的根是贝叶斯；可观测性决定“能不能估”。', small: 1, toc: '贝叶斯与可观测性',
        tex: TX_BAYES,
        sym: [['p(\\mathbf x\\mid\\mathbf z)', '后验：看到测量后对状态的信念'], ['\\mathcal O', '可观测性矩阵；满秩才“估得出”'], ['\\mathbf H', '测量矩阵：传感器测的是状态的哪些组合'], ['n', '状态维数；O 是 n×n 块矩阵']],
        sub: '卡尔曼滤波是贝叶斯 + 高斯 + 线性模型的闭式解。但“能不能估”不取决于滤波器，而取决于<b>可观测性</b>：O 满秩，状态才由测量唯一确定。VIO、InEKF、GPS/IMU 融合都要先过这一关。',
        chips: [{ t: '可观测性', s: 'O 满秩；否则有些状态永远估不出' }, { t: '李群卡尔曼', s: '误差在切空间，姿态不会“出界”' }], chipCols: 2,
        more: [{ t: '单目 VIO 的尺度为什么可观测/不可观测', html: `<p>单目 + IMU 在充分运动下，尺度是可观测的；如果无人机悬停不动，IMU 只测到重力，尺度和速度可能不可观测。这就是 VIO 论文强调“充分激励”的原因。</p><p>可观测性分析通常看非线性系统的可观测性矩阵/李导数；工程上则看协方差的某些方向是否一直很大。读论文时，先找它假设了哪种运动。</p>` }] },

      { id: 'gp', kick: '数学 · GP', type: 'formula', say: 'GP 给的是分布：均值 + 不确定性。', small: 1, toc: 'GP：小数据、有不确定性',
        tex: TX_GP,
        sym: [['k(\\cdot,\\cdot)', '核函数：描述函数的光滑性和相关长度'], ['\\mathbf K', '训练点之间的核矩阵；O(n³) 求逆'], ['\\sigma^2', '测量噪声方差；越大越不信任数据'], ['\\mu_*,\\ \\Sigma_*', '新点的后验均值和后验方差']],
        sub: 'GP 适合数据少、要保守的系统辨识：气动残差、风场、门的位置。它不只给一个预测，还给“有多不确定”。代价是 O(n³) 的核矩阵求逆；数据一多就要稀疏近似/诱导点。',
        chips: [{ t: 'GP', s: '小数据、有不确定性；O(n³) 贵' }, { t: 'Residual', s: '物理打底，GP 只学残差' }], chipCols: 2,
        more: [{ t: 'GP 和“物理 + 残差”怎么接', html: `<p>先用第一性原理算 f<sub>phy</sub>，再对残差 f−f<sub>phy</sub> 建 GP。预测时均值相加、方差只来自 GP；控制器用均值，规划/安全用方差。</p><p>Torrente 的 GP-MPC、NeuroBEM 的残差模型都是这个思路。读的时候注意：GP 的输入是什么？是状态、转速，还是风？核函数选了什么？</p>` }] },

      { id: 'node', kick: '数学 · neural ODE', type: 'formula', say: 'neural ODE 给的是连续时间向量场，伴随法省内存。', small: 1, toc: 'neural ODE 与伴随',
        tex: TX_NODE,
        sym: [['\\mathbf f_\\theta', 'neural ODE 的向量场（神经网络）'], ['\\boldsymbol\\lambda', '伴随状态：反向传播用的“协态”'], ['\\partial\\mathbf f_\\theta/\\partial\\theta', '网络输出对参数的偏导；伴随法不用存整条轨迹'], ['T', '积分时长；可以任意步长']],
        sub: 'neural ODE 把“离散层”换成“连续时间演化”：ẋ=f_θ(x,t)，用 ODE 求解器积分。训练用伴随法反传，内存与步数无关；代价是反向要重新积分，数值误差会累积。KNODE 把它嵌进 MPC，Real-time Neural MPC 关心的是推理/线性化要多久。',
        more: [{ t: '伴随法为什么省内存', html: `<p>直接反传要存下整个积分轨迹的中间状态；伴随法只存终态，反向再积一个伴随 ODE：λ̇=−λ<sup>⊤</sup>∂f/∂x，dL/dθ=−∫λ<sup>⊤</sup>∂f/∂θdt。</p><p>代价是反向要重新积分，数值误差也会累积；好处是内存与时间步数无关。Neural ODE 论文的“常数内存”就是这个意思。</p>` }] },

      { id: 'lip', kick: '数学 · 鲁棒性', type: 'formula', say: '学习型控制器要稳，网络得有 Lipschitz 上界。', small: 1, toc: 'Lipschitz 与谱归一化',
        tex: TX_LIP,
        sym: [['L', 'Lipschitz 常数：输入变一点，输出最多变 L 倍'], ['\\sigma_{\\max}', '矩阵的最大奇异值（谱范数）'], ['\\mathbf W_\\ell', '第 ℓ 层权重；除以谱范数把 L 压到 1'], ['压缩', 'L < 1：两个初值的距离会缩小']],
        sub: 'Neural Lander 用谱归一化把网络 Lipschitz 常数压住，再把网络误差当成有界扰动，证闭环稳定。Neural-Swarm 用置换不变结构 + 正则化。读这类论文，重点看它给网络加了什么结构约束，而不是网络多大。',
        more: [{ t: 'Lipschitz 与 ISS 怎么接起来', html: `<p>如果网络误差 ‖f<sub>θ</sub>(x)−f(x)‖ ≤ L‖x‖ + ε，那么闭环可以写成“名义稳定系统 + 有界扰动”。用 ISS 或 Lyapunov 的最终有界版本，就能得到“误差进到一个与 ε 成正比的球里”。</p><p>所以谱归一化不是为了“训练更好”，而是为了<b>给稳定性证明提供常数</b>。没有这个常数，V̇ 的界就写不出来。</p>` }] },

      /* ---------- 进阶气动 ---------- */
      { sec: '进阶气动：叶素、入流、挥舞', id: 'bem', kick: '物理 1/3 · 叶素', type: 'formula', say: '桨叶不是“一个圆盘”，是一段段小机翼。', small: 1, toc: '叶素理论（BEM）',
        tex: [TX_BEM, TX_MOM],
        sym: [['W', '叶素处的合速度：√((Ωr)²+v_i²)'], ['\\phi', '入流角：合速度与旋转平面的夹角'], ['\\alpha', '攻角 = 桨距角 θ − 入流角 φ'], ['C_L,\\ C_D', '升力、阻力系数；随攻角变化'], ['v_i', '诱导速度；动量理论给 T=2ρAv_i²']],
        sub: '动量理论只看整体，叶素理论把桨叶沿半径切成小段：每段有自己的合速度 W、入流角 φ、攻角 α，产生 dT、dQ；沿翼展积分，再让“叶片产生的入流”和“动量理论给出的入流”自洽。高速、侧风、地效下二次模型 T=kω² 失准，就是因为这些项变了。',
        fig: wide(figBEM(), 520), figCap: '叶素处的速度三角形：Ωr、v_i、W、入流角 φ；升力/阻力沿翼展积分得到 T、Q。动量理论里 T=2ρAv_i²，注意因子 2。',
        more: [{ t: '动量理论里的因子 2 到底从哪来', html: `<p>桨盘处诱导速度 v<sub>i</sub>，远后方尾流速度是 2v<sub>i</sub>。单位时间通过的空气质量流量是 ρAv<sub>i</sub>，速度从 0 加到 2v<sub>i</sub>，动量变化率 = ρAv<sub>i</sub>·2v<sub>i</sub> = 2ρAv<sub>i</sub><sup>2</sup>，所以 T=2ρAv<sub>i</sub><sup>2</sup>。</p><p>有的教材把 v<sub>i</sub> 定义成远场速度的一半，公式会写成 ρAv<sub>i</sub>²；读论文时先看它的 v<sub>i</sub> 定义。本章统一用“桨盘处诱导速度”。</p>` }] },

      { id: 'inflow', kick: '物理 2/3 · 前飞', type: 'formula', say: '前飞时，桨盘前后不对称：入流、挥舞、俯仰力矩都来了。', small: 1, toc: '前进比与动态入流',
        tex: TX_INFLOW,
        sym: [['\\mu', '前进比：前进速度 / 桨尖速度'], ['\\lambda', '入流比：总入流 / 桨尖速度'], ['\\lambda_i', '诱导入流比；悬停时 λ_h=√(C_T/2)'], ['\\tau', '入流时间常数；动态入流的一阶滞后'], ['\\lambda_{qs}', '准稳态入流；τλ̇+λ=λ_qs 追它']],
        sub: '前飞时，前进侧桨叶相对空气更快、后退侧更慢，桨盘前后不对称。入流不是瞬间到位，而是一阶滞后（动态入流）；桨叶还会挥舞（flapping），产生俯仰/滚转力矩。NeuroBEM、Neural-Fly 要补的就是这些“第一性原理算不准”的项。',
        more: [{ t: '动态入流与挥舞的耦合', html: `<p>Peters–He 有限状态入流模型把诱导速度沿桨盘展开成几个模态，每个模态一个一阶方程：τ<sub>i</sub>λ̇<sub>i</sub>+λ<sub>i</sub>=λ<sub>qs,i</sub>。挥舞方程再和入流耦合：桨叶看到的攻角变，升力变，挥舞角又反过来改变入流。</p><p>工程上常用简化：入流一阶滞后 + 挥舞准稳态。竞速论文更关心“挥舞带来的俯仰力矩”，因为它会让机身低头/抬头，必须进控制器模型。</p>` }] },

      { id: 'bemdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖前进比：同样推力，诱导功率怎么变？', toc: '动手：前进比与入流',
        task: '<ol><li>μ = 0（悬停）：入流和诱导功率都在最大值。</li><li>拖到 μ = 0.3：同样推力下，诱导功率已经明显下降。</li><li>拖到 μ = 0.6：诱导功率只剩悬停的一小部分；但挥舞和俯仰力矩变得更重要。</li></ol>',
        mount: bemDemo },

      /* ---------- 特殊平台 ---------- */
      { sec: '特殊平台：多体与多物理', id: 'slung', kick: '物理 3/3 · 拉格朗日', type: 'formula', say: '带吊挂、带手臂：不能只写“机身 + 扰动”，要写多体。', small: 1, toc: '拉格朗日与吊挂',
        tex: [TX_SLUNG, TX_EL],
        sym: [['\\mathbf q', '广义坐标：机身位置 p、姿态 R、摆角 α、β'], ['L', '拉格朗日量 = 动能 − 势能'], ['m_p', '载荷质量；r 是挂点到机身的臂'], ['\\ell', '绳长；不要和拉格朗日量 L 搞混'], ['\\mathbf e(\\alpha,\\beta)', '摆的单位方向向量'], ['\\mathbf Q', '广义力：推力、力矩、阻尼']],
        sub: '带吊挂/机械臂时，机身和载荷是两个刚体，用牛顿-欧拉要处理约束力；拉格朗日力学更省事：写动能 T、势能 V，代进 Euler–Lagrange，约束自动出现。代价是方程变长，而且摆角会进状态。',
        fig: wide(figSlung(1.0, 28), 520), figCap: '吊挂的广义坐标：机身 p、R，摆角 α、β，绳长 L；摆的自然频率 ω=√(g/L)。',
        more: [{ t: '为什么吊挂不能简单当成“扰动”', html: `<p>摆是一个有自己状态的动态系统：机身加速 → 摆被激励 → 摆反过来拉机身。只把它当外部扰动，控制器会永远慢一拍；把摆角放进状态，才能做前馈/MPC/全身控制。</p><p>论文 13（学习型 INDI + 吊挂）用 INDI 估残差，论文 17（带机械臂）用前馈 + 扰动观测器。它们的共同点：先把多体动力学写清楚，再决定哪一部分用模型、哪一部分用估计。</p>` }] },

      { id: 'slungdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖绳长：摆的周期和耦合力怎么变？', toc: '动手：吊挂摆',
        task: '<ol><li>L = 0.5 m：周期约 1.4 s，摆得比较快。</li><li>拖到 L = 1.5 m：周期约 2.5 s，摆得更慢、更难快速抑制。</li><li>看水平拉力：它只由摆角和载荷重量决定，和绳长无关；绳长改变的是周期。</li></ol>',
        mount: slungDemo },

      { id: 'multi', kick: '另外三块多物理', say: '扑翼、事件相机、毫克级机器人：各有各的“物理入口”。', small: 1, toc: '扑翼 / 事件 / 微尺度',
        chips: [
          { t: '扑翼：气动弹性', s: '翅膀不是刚体；应变 ∝ 气动载荷，载荷又改变攻角。论文 10 用翼应变感知姿态/风，再用 RL 控制。' },
          { t: '事件相机：异步像素', s: '只记录亮度变化 Δlog I = ±C；没有帧，延迟低、动态范围大。论文 09 用 SNN 处理事件流。' },
          { t: '微尺度：平方-立方定律', s: '尺寸缩小，质量 ∝ L³、气动 ∝ L²；10 mg 机器人装不下陀螺仪，只能用加速度计阵列（论文 22）。' },
          { t: '神经形态：脉冲与功耗', s: 'LIF 神经元：膜电位到阈值发脉冲；事件驱动，功耗低，但不可微、训练难。' },
        ], chipCols: 2, tall: 1,
        sub: '这三块不是“更难的控制器”，而是不同的物理/传感模型。读论文时先问：它的状态里多了什么物理量？应变、事件、还是加速度计阵列的几何？',
        more: [{ t: '扑翼的应变为什么能当姿态传感器', html: `<p>翅膀在拍动时承受气动载荷，载荷随攻角、风速、机身姿态变化；贴在翼根/翼梁上的应变片测到弯曲/扭转应变，就间接测到了气动载荷。论文 10 先做地面/风洞实验标定“应变 ↔ 姿态/风”，再把应变放进 RL 的状态。</p><p>难点：应变信号和拍动相位强耦合，要先解耦；翅膀柔性还会引入滞后。这就是“多物理”：结构、气动、控制一起建模。</p>` },
          { t: '事件相机的数学：对比度最大化', html: `<p>事件相机只记录亮度变化超过阈值 C 的像素：Δlog I = ±C。它没有“帧”，延迟低、动态范围大，但输出是异步事件流。</p>$${TX_EVENT}$$<p>对比度最大化：假设短时间内的运动可以用一个变换 u 描述，把所有事件按 u 挪到同一时刻；正确的 u 会让事件图像最清晰（对比度最大）。论文 09 用 SNN 处理事件流，MonoRace 用事件/单目视觉做竞速。</p>` }] },

      /* ---------- 读论文 ---------- */
      { sec: '怎么用这一章', id: 'read', kick: '方法 · 五步', say: '读论文时，先找它用了哪块“硬数学”。', small: 1, toc: '五步读法',
        list: [
          '<b>找状态与流形：</b>状态是向量、四元数、还是 SE(3)？误差定义在哪个空间？',
          '<b>找稳定性工具：</b>特征值、Lyapunov、ISS、还是固定时间？假设是什么？',
          '<b>找优化结构：</b>HJB、LQR、QP、还是 MPC？约束和终端条件怎么处理？',
          '<b>找模型来源：</b>第一性原理、GP、neural ODE、还是残差？不确定性怎么表示？',
          '<b>找物理假设：</b>叶素/入流/挥舞、多体、气动弹性、事件模型——哪一条被简化了？',
        ],
        sub: '这一章不是“读完就会推所有公式”，而是给你一张地图：看到论文里的符号和结构，知道它在哪一块、该回哪一节。公式不用逐行推，先认结构。',
        chips: [{ t: '流形', s: 'R 还是 q？误差在切空间吗？' }, { t: '稳定', s: 'V 怎么构造？假设有界吗？' }], chipCols: 2,
        more: [{ t: '三遍读法（进阶版）', html: `<ol><li><b>第一遍：</b>问题、方法框图、实验。只回答“它改哪一块”。</li><li><b>第二遍：</b>把状态、误差、稳定性/优化结构、模型来源四件事写下来；缺哪块，回本章对应节。</li><li><b>第三遍：</b>只推你准备复现的那一个公式；其余看假设和结论。</li></ol><p>如果一篇论文的数学你看不懂，先判断它是“新工具”还是“旧工具的新组合”。大多数论文是后者。</p>` }] },

      { id: 'symbols', kick: '符号陷阱', say: '进阶论文里，同一个符号的“空间”比字母本身更重要。', small: 1, toc: '符号：先看它住在哪个空间',
        chips: [
          { t: 'R', s: '旋转矩阵（SO(3) 的点）；也可能是奖励' }, { t: 'ω', s: '机体角速度（切空间）；也可能是旋翼转速' },
          { t: 'ξ', s: 'SE(3) 的 twist；也可能是一个随机变量' }, { t: 'λ', s: '入流比；也可能是协态/特征值' },
          { t: 'μ', s: '前进比；也可能是摩擦系数/均值' }, { t: 'τ', s: '时间常数；也可能是力矩' },
          { t: 'V', s: 'Lyapunov/值函数；也可能是速度' }, { t: 'L', s: '拉格朗日量/损失；也可能是绳长' },
          { t: 'Ad', s: '伴随矩阵；不是“自适应”' }, { t: 'exp/log', s: '李群映射；不是普通指数/对数' },
        ], chipCols: 2, tall: 1,
        sub: '进阶论文的符号表通常按“空间”分组：流形上的量、切空间里的量、对偶空间的量。先看它属于哪一组，再读公式。尤其是 R、ω、ξ、λ、μ、τ、V、L 这八个。',
        more: [{ t: '左不变 vs 右不变误差', html: `<p>李群卡尔曼里，误差可以定义成 η=X̂<sup>−1</sup>X（右不变）或 η=XX̂<sup>−1</sup>（左不变）。两种定义的雅可比、Ad 和更新公式都不同；论文如果不写清楚，代码很容易“看起来对、实际反了”。</p><p>经验：右不变误差通常让机体系的速度/噪声进协方差；左不变误差让世界系的量进协方差。看论文的噪声模型定义在哪一侧，就能判断它用哪一种。</p>` }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '指数映射 exp([ω]×) 把什么映射到什么？',
        o: ['把旋转矩阵映射成欧拉角', '把切空间里的角速度映射成流形上的旋转', '把四元数映射成平移', '把世界坐标映射成机体系'], a: 1,
        e: 'SO(3) 的切空间 so(3) 里是角速度 ω；指数映射把它变成流形上的旋转 R。对数映射反过来。容易选的“旋转矩阵→欧拉角”是坐标卡转换，不是 exp。',
        w: { 0: '那是坐标卡转换/反解欧拉角，不是指数映射。', 2: '四元数到平移没有这种映射；平移属于 SE(3)。', 3: '世界系到机体系是 R<sup>⊤</sup> 或 R，不是 exp。' },
        h: '回看 @{so3}：exp 从切空间走到流形。', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: 'Lyapunov 证明里，V̇ ≤ −W ≤ 0 且 W=0 只在原点，能推出什么？',
        o: ['系统一定线性', '轨迹渐近收敛到原点', '系统一定有限时间到达', '什么都不用假设'], a: 1,
        e: 'V 正定、V̇ 负定（或半负定 + LaSalle 排除非原点），轨迹渐近收敛。有限时间还需要 V̇ ≤ −cV^α（α<1）这种更强的条件。',
        w: { 0: 'Lyapunov 方法正是为非线性系统准备的，不需要线性。', 2: '渐近收敛不保证有限时间；有限时间要额外的幂次条件（@{iss}）。', 3: '需要 V 正定、径向无界、V̇ 半负定等假设；不是“什么都不用”。' },
        h: '回看 @{lyap}：V̇ 负 + LaSalle。', st: { cam: 'hero', h: 0.1, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: 'MPC 的终端集 X_f 主要用来保证什么？',
        o: ['解一定唯一', '递归可行性/闭环稳定', '计算一定最快', '模型一定准确'], a: 1,
        e: '终端集 + 终端代价是标准配方：X_f 在局部控制器下不变，保证这一拍有解则下一拍还有解（递归可行），并用 V_f 当 Lyapunov 函数证稳定。',
        w: { 0: '唯一性要看 QP 的凸性和约束；终端集不保证唯一。', 2: '终端集反而增加约束，可能更慢；它买的是可行性/稳定性。', 3: '模型准确性是另一回事；终端集不修正模型误差。' },
        h: '回看 @{mpc}：X_f 不变 ⇒ 下一拍还有解。', st: { cam: 'side', h: 0.2, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '动量理论里，若 v_i 是桨盘处诱导速度，推力 T 等于？',
        o: ['ρ A v_i²', '2 ρ A v_i²', '½ ρ A v_i²', 'ρ A v_i'], a: 1,
        e: '尾流远场速度是 2v_i；质量流量 ρAv_i，速度变化 2v_i，所以 T=ρAv_i·2v_i=2ρAv_i²。容易选的 ρAv_i² 是把远场速度当成 v_i 或漏了因子 2。',
        w: { 0: '漏了因子 2：尾流速度是 2v_i，不是 v_i。', 2: '½ 是动压公式里的因子，不是动量理论的推力。', 3: '量纲不对：ρAv_i 是质量流量，不是力。' },
        h: '回看 @{bem}：T=2ρAv_i²。', st: { cam: 'top', h: 0.1, spin: 1 } },
      { type: 'quiz', q: '带吊挂的四旋翼，为什么不能只把摆当“外部扰动”？',
        o: ['摆没有质量', '摆有自己的状态，会反过来拉机身', '摆只影响升力', '摆角不影响动力学'], a: 1,
        e: '摆是一个动态系统：机身加速激励摆，摆的拉力又反作用于机身。只当扰动，控制器永远慢一拍；把摆角放进状态，才能前馈/MPC/全身控制。',
        w: { 0: '摆有质量，而且质量越大耦合越强。', 2: '摆主要产生拉力和力矩，不只是升力。', 3: '摆角直接进动力学，影响机身的力和力矩。' },
        h: '回看 @{slung}：摆角 α 是广义坐标。', st: { cam: 'side', h: 0.2, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '谱归一化把每层权重的谱范数压到 1，主要目的是？',
        o: ['让网络更大', '给网络一个 Lipschitz 上界，便于稳定性证明', '加快推理', '去掉激活函数'], a: 1,
        e: '谱归一化控制每层最大奇异值，从而控制整个网络的 Lipschitz 常数；有了这个上界，才能把网络误差当成有界扰动，接进 Lyapunov/ISS 证明。',
        w: { 0: '它通常不增加网络大小，反而限制表达。', 2: '推理速度不是主要目的；它买的是鲁棒性/可证性。', 3: '激活函数还在；谱归一化只约束线性层。' },
        h: '回看 @{lip}：Lipschitz 上界接 ISS。', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 18 章 · 完', say: '这一章，就这六块。',
        take: ['<b>李群：</b>姿态在 SO(3) 上，角速度在 so(3) 里；exp/log 连接两者。', '<b>稳定性：</b>Lyapunov/LaSalle 管收敛，ISS 管扰动，有限/固定时间管“多久”。', '<b>优化与模型：</b>HJB/KKT 是根，MPC 是数值版；GP/neural ODE 是函数逼近，Lipschitz 是稳定性接口。'],
        sub: '接下来可以回 <a href="#c12">第 12 章 几何控制</a> 看李群怎么用，或去 <a href="#c16">第 16 章 MPC</a> 看终端集；论文精选还在建设中。',
        st: { cam: 'wide', h: 0, spin: 1, rot: 0.3, f1: W / 4, f2: W / 4, f3: W / 4, f4: W / 4 },
        btns: [{ t: '▶ 回第 12 章 几何控制', href: '#c12', pri: 1 }, { t: '回第 16 章 MPC', href: '#c16' }, { t: '回课程首页', href: '#home' }],
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }],
        more: [{ t: '本章用到的数字与简化', html: `<p>示例飞机：m = 2.74 kg，W = ${f2(W)} N，T<sub>max</sub> = ${f2(TMAX)} N。BEM 演示：C<sub>T</sub>=0.01，悬停 λ<sub>h</sub>=√(C<sub>T</sub>/2)=${f2(Math.sqrt(0.005))}；μ=0.4 时 λ<sub>i</sub>≈0.0125，诱导功率约为悬停的 18%。吊挂：T=2π√(L/g)，L=0.5 m 约 1.42 s，L=1.5 m 约 2.46 s。有限时间：ẋ=−sign(x)|x|^α+d。</p><p>所有实验都做了简化，数值用来建立直觉；论文里的系数、定义和假设请以原文为准。特别是 v<sub>i</sub> 的定义、左/右不变误差、以及“稳定性”是局部还是全局。</p>` }] },
    ],
  });
})();
