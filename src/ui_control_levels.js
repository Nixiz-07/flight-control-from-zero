/* Shared PX4 control-layer explorer. Used by chapter 6 and paper detail pages.
   PX4 v1.18 interface data carried over from src/c6.js; this is a logic diagram, not a flight simulation. */
(() => {
const TYPES = {
  pos: { e: 0, name: '位置', ros: 'TrajectorySetpoint（position 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标位置 x, y, z（NED，米）和航向；速度、加速度可同时给，让 PX4 提前动起来（叫前馈）', est: '位置', px4: '全部：位置环到电机分配；还会帮你限速（MPC_XY_VEL_MAX 等）、限倾角（MPC_TILTMAX_AIR）', you: '给出合理的目标点（例如一条平滑的轨迹）' },
  vel: { e: 1, name: '速度', ros: 'TrajectorySetpoint（velocity 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标速度（NED，m/s）', est: '速度', px4: '速度环及以内', you: '想去哪里：位置误差要你自己换算成速度' },
  acc: { e: 2, name: '加速度', ros: 'TrajectorySetpoint（acceleration 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标加速度（NED，m/s²）', est: '姿态', px4: '把加速度换成倾角和推力（要用悬停推力），再跑姿态环、角速度环', you: '位置和速度的反馈' },
  att: { e: 3, name: '姿态 + 推力', ros: 'VehicleAttitudeSetpoint', mav: 'SET_ATTITUDE_TARGET（四元数 + 推力）', what: '目标姿态四元数（FRD 到 NED，第 2 章）+ 0–1 的总推力', est: '姿态', px4: '姿态环、角速度环、电机分配', you: '算出要歪多少、总推力多大（包括悬停要多大推力）' },
  ctbr: { e: 4, name: 'CTBR', ros: 'VehicleRatesSetpoint', mav: 'SET_ATTITUDE_TARGET（角速度 + 推力）', what: '三个机体角速度（FRD，rad/s）+ 0–1 的总推力', est: '角速度（陀螺仪）', px4: '只跑角速度环和电机分配', you: '位置、速度、姿态三层，以及悬停要多大推力' },
  tt: { e: 5, name: '推力 + 力矩', ros: 'VehicleThrustSetpoint + VehicleTorqueSetpoint', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '0–1 的总推力和三轴归一化力矩（FRD）', est: '不需要', px4: '只做电机分配', you: '连角速度环也要自己做；官方文档提醒：绕过所有内部控制环，务必小心' },
  act: { e: 6, name: '直接给电机', ros: 'ActuatorMotors', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '每个电机 0–1 的指令', est: '不需要', px4: '不做任何控制计算', you: '全部，包括混控（第 3 章）' },
};

  const KEYS = Object.keys(TYPES);
  const BLOCKS = [
    ['位置环', '位置 → 速度'], ['速度环', '速度 → 加速度'],
    ['换算', '加速度 → 姿态 + 推力'], ['姿态环', '姿态 → 角速度'],
    ['角速度环', '角速度 → 力矩'], ['电机分配', '力矩 + 推力 → 电机'],
    ['电调 → 电机', '硬件仍然执行指令']
  ];
  const style = document.createElement('style');
  style.textContent = `
    .control-levels .controls { display: block; }
    .control-levels .level-figure { min-width: 0; }
    .control-levels .level-figure figure { width: 100%; max-width: 560px; margin-inline: auto; }
    .control-levels .level-compact { display: none; }
    @media (max-width: 560px) {
      .control-levels .level-wide { display: none; }
      .control-levels .level-compact { display: block; }
    }
    .control-levels [data-k] { cursor: pointer; }
    .control-levels [data-k]:focus-visible { outline: none; }
    .control-levels [data-k]:focus-visible rect { stroke: var(--warn); stroke-width: 3; }
    .control-levels .tbl { overflow-wrap: anywhere; }
    .control-levels .tbl th { width: 8em; }
    .control-levels details.more { margin-top: 10px; }
    .control-levels .level-status { color: var(--accent); font-size: 14px; }
  `;
  document.head.appendChild(style);

  function diagram(key, compact = false) {
    const S = K.S, T = TYPES[key], y = i => (compact ? 70 : 10) + i * 52;
    const x = compact ? 40 : 150, width = compact ? 270 : 230, center = x + width / 2;
    const bracket = (first, last, label, color) =>
      `<path d="M394 ${y(first)} h8 V${y(last) + 38} h-8" class="sv-l-${color}"/>` +
      S.text(412, (y(first) + y(last) + 38) / 2 + 4, label, 'sv-s ' + color, 'start');
    let body = BLOCKS.map(([name, sub], i) => {
      const skipped = i < T.e, hardware = i === 6;
      const state = hardware ? '硬件执行' : skipped ? '由外部控制器负责' : 'PX4 计算';
      return `<g data-k="${KEYS[i]}" role="button" tabindex="0" aria-pressed="${KEYS[i] === key}" aria-label="切换为${TYPES[KEYS[i]].name}指令；${name}：${state}">` +
        S.box(x, y(i), width, 38, name, skipped ? '外部控制器负责' : sub, skipped ? 'dim' : hardware ? '' : 'hl') + '</g>' +
        (i < 6 ? S.arrow(center, y(i) + 38, center, y(i + 1) - 1, { c: i >= T.e ? 'acc' : 'soft', dash: i < T.e }) : '');
    }).join('');
    if (compact) {
      body += S.box(4, 4, 306, 44, '外部电脑发：' + T.name, '橙色箭头指向接手位置', 'px') +
        S.path([[20, 48], [20, y(T.e) + 19], [38, y(T.e) + 19]], { c: 'warn' });
    } else {
      body += S.box(0, y(T.e) - 2, 128, 42, '外部电脑发', T.name, 'px') +
        S.arrow(128, y(T.e) + 19, 148, y(T.e) + 19, { c: 'warn', w: 2.5 });
      if (T.e > 0) body += bracket(0, T.e - 1, '要你自己算', 'warn');
      if (T.e < 6) body += bracket(T.e, 5, 'PX4 还在跑', 'acc');
    }
    // SVG contains interactive controls, so expose it as a group rather than a flattened image.
    return S.svg(compact ? 320 : 540, compact ? 430 : 366, body, '指令层级：' + T.name)
      .replace('role="img"', `role="group" class="level-${compact ? 'compact' : 'wide'}"`);
  }

  K.controlLevels = function (parent, options = {}) {
    const d = K.demo(parent, '动手', '选一种指令，看 PX4 还剩哪几环',
      options.hint ?? '点按钮或图里的方块，从“位置”一路点到“直接给电机”：灰色块由外部控制器负责，蓝绿色块仍由 PX4 计算。下面的表说明你要自己负责什么。');
    d.classList.add('control-levels');
    const ctl = K.box(d, 'controls');
    const seen = new Set();
    let completed = false;
    const typ = K.seg(ctl, {
      label: '外部电脑发的指令类型', options: KEYS.map(key => [key, TYPES[key].name]),
      value: KEYS.includes(options.value) ? options.value : 'ctbr', on: () => paint()
    });
    const status = K.box(d, 'level-status');
    status.setAttribute('role', 'status');
    const fig = K.box(d, 'level-figure');
    const info = K.box(d, 'tblwrap');
    const set = value => { if (KEYS.includes(value)) typ.set(value); };
    fig.addEventListener('click', event => {
      const block = event.target.closest('[data-k]');
      if (block) set(block.dataset.k);
    });
    fig.addEventListener('keydown', event => {
      const block = event.target.closest('[data-k]');
      if (block && (event.key === 'Enter' || event.key === ' ')) {
        event.preventDefault();
        const key = block.dataset.k;
        const layout = block.closest('svg').classList.contains('level-compact') ? 'level-compact' : 'level-wide';
        set(key);
        fig.querySelector(`.${layout} [data-k="${key}"]`).focus();
      }
    });
    K.box(d, 'assume', '<b>简化：</b>这是 PX4 控制层级示意，不是飞行仿真。灰色表示相应功能交给外部控制器，电调与电机仍然工作；状态估计、通信和失效保护不在这条控制链中。消息对应 PX4 v1.18。');
    function paint() {
      const T = TYPES[typ.v];
      status.textContent = `当前：${T.name} · PX4 保留 ${6 - T.e} 个控制/分配环节（不含硬件）`;
      fig.innerHTML = K.fig(diagram(typ.v) + diagram(typ.v, true), '灰色：外部控制器负责 · 蓝绿：PX4 计算 · 最后一块：硬件执行');
      info.innerHTML = `<table class="tbl"><tbody><tr><th scope="row">你发什么</th><td>${T.what}</td></tr><tr><th scope="row">PX4 还替你做</th><td>${T.px4}</td></tr><tr><th scope="row">你得自己负责</th><td>${T.you}</td></tr></tbody></table>` +
        K.more('展开：消息名、需要的估计', `<div class="tblwrap"><table class="tbl"><tbody><tr><th scope="row">ROS 2 消息</th><td>${T.ros}；配合 OffboardControlMode 对应开关，持续发送大于 2 Hz 的存活信号</td></tr><tr><th scope="row">MAVLink 消息</th><td>${T.mav}</td></tr><tr><th scope="row">该层级的估计要求</th><td>${T.est}（指 PX4 此指令层级的要求，不代表外部控制器无需状态观测）</td></tr></tbody></table></div>`);
      seen.add(typ.v);
      if (!completed && seen.size === KEYS.length) {
        completed = true;
        options.onComplete?.();
      }
    }
    paint();
    return { el: d, set, get value() { return typ.v; } };
  };
})();
