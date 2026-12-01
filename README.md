# 飞控从零学起 · Flight Control from Zero

一套从零讲起的交互式飞控课程（中文），写给刚接触多旋翼飞控的同学。全课 19 章 + 序章，每一章都是一段**点击式导览**：你点一下，它走一步；真实的 X500 四旋翼 3D 模型当主角，中途会停下来让你先猜、动手拖参数、做小测验。

An interactive, from-scratch course on multirotor flight control (in Chinese): an opening tour plus 19 chapters, each a click-paced guided "film" with a real 3D X500 quadrotor, predict-then-reveal questions, live simulations and quizzes.

## 打开 / Open

- 在线 / Online: GitHub Pages（Settings → Pages → Deploy from a branch → `main` / root）
- 本地 / Locally: 3D 模型需要通过 HTTP 加载。在仓库目录运行 `python3 -m http.server`，再打开 `http://localhost:8000/`。The 3D models load over HTTP: run `python3 -m http.server` in the repo and open `http://localhost:8000/`. (Opening `index.html` directly from disk still works, with a simplified 3D model.)

## 内容 / Contents

| 部分 | 章 |
|---|---|
| 序章 | 这门课怎么学 |
| 第一部分 · 无人机基础 | 0 一架自主无人机的全貌 · 1 硬件组成 · 2 坐标系与姿态表示 · 3 四旋翼为什么能飞 · 4 动力学模型 · 5 传感器与状态估计 · 6 PX4 飞控软件 |
| 第二部分 · 经典控制方法 | 7 反馈控制与 PID · 8 级联控制 · 9 稳定性与带宽 · 10 状态反馈与 LQR · 11 反馈线性化与 NDI · 12 几何控制 SE(3) · 13 轨迹生成与微分平坦 · 14 抗干扰：积分、扰动观测器、ESO/ADRC · 15 增量与自适应：INDI、MRAC、L1 · 16 模型预测控制 MPC · 17 带机械臂飞行 |
| 第三部分 · 论文里的数学物理 | 18 论文里的数学物理 |
| 论文精选 | 建设中 |

第 18 章只讲论文里用到、前面 17 章没展开的进阶数学物理：李群与 SE(3)、Lyapunov/ISS 与固定时间收敛、HJB/庞特里亚金与 MPC 的递归可行性、GP/neural ODE/谱归一化、叶素理论与动态入流、吊挂负载与扑翼的拉格朗日力学。

操作：点击 / → / 空格 前进，← 回看，A 自动播放，F 全屏。仿真实验都做了简化，每个实验都写明了简化了什么；数值用于建立直觉，不代表真机结果。论文数字均注明出处。

## 构建 / Build

```
python3 build.py      # -> index.html
```
源码在 `src/`：`film.js` 导览引擎，`stage3d.js` / `stage2d.js` 三维与二维舞台，`films/` 每章一份导览脚本，`kit.js` 与 `ui*.js` 组件，`app.js` 首页与导航。

## 许可 / License

代码 MIT（`LICENSE`），课程内容 CC BY 4.0（`LICENSE-CONTENT`）。三维模型与图片的来源和许可见 `assets/LICENSES.md`（PX4-gazebo-models BSD-3-Clause，SO-101 Apache-2.0，NASA/JPL-Caltech，PX4 文档图片 CC BY 4.0 等）。
