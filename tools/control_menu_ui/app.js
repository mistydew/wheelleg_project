const STORAGE_KEY = "new_wheelleg_control_menu_ui_v1";

const features = [
  {
    key: "motor_output_enable",
    enumName: "CONTROL_MENU_FEATURE_MOTOR_OUTPUT",
    label: "电机输出",
    codeField: "motor_output_enable",
    defaultValue: true,
    help: "控制最终电机 PWM/占空比是否真正输出。关闭后控制算法仍可运行，但不会驱动电机，适合上电检查和参数预调。",
    extra: ["对应 control_core.c 的电机输出门控。", "默认跟随 CONTROL_ENABLE_MOTOR_OUTPUT。"]
  },
  {
    key: "speed_loop_enable",
    enumName: "CONTROL_MENU_FEATURE_SPEED_LOOP",
    label: "速度环",
    codeField: "speed_loop_enable",
    defaultValue: true,
    help: "控制速度闭环是否参与目标俯仰角计算。关闭后速度积分和速度环状态会被复位。",
    extra: ["适合先单独调直立环，再逐步打开速度环。", "默认跟随 CONTROL_ENABLE_SPEED_LOOP。"]
  },
  {
    key: "turn_loop_enable",
    enumName: "CONTROL_MENU_FEATURE_TURN_LOOP",
    label: "转向环",
    codeField: "turn_loop_enable",
    defaultValue: true,
    help: "控制左右轮差速转向闭环是否参与输出。关闭后转向 PID 复位，输出保持 0。",
    extra: ["默认跟随 CONTROL_ENABLE_TURN_LOOP。"]
  },
  {
    key: "speed_kalman_enable",
    enumName: "CONTROL_MENU_FEATURE_SPEED_KALMAN",
    label: "速度 Kalman",
    codeField: "speed_kalman_enable",
    defaultValue: true,
    help: "对编码器速度和前向加速度做融合估计，降低速度测量抖动和偏置影响。",
    extra: ["编译时需要 CONTROL_ENABLE_SPEED_KALMAN=1。", "运行时关闭后使用原始平均速度。"]
  },
  {
    key: "gyro_filter_enable",
    enumName: "CONTROL_MENU_FEATURE_GYRO_FILTER",
    label: "陀螺低通滤波",
    codeField: "gyro_filter_enable",
    defaultValue: true,
    help: "对俯仰角速度做二阶巴特沃斯低通滤波，抑制高频噪声对 D 项和直立环输出的影响。",
    extra: ["默认跟随 CONTROL_ENABLE_GYRO_FILTER。", "截止频率来自 CONTROL_GYRO_FILTER_CUTOFF_HZ。"]
  },
  {
    key: "pick_up_detect_enable",
    enumName: "CONTROL_MENU_FEATURE_PICK_UP_DETECT",
    label: "捡起/倒地检测",
    codeField: "pick_up_detect_enable",
    defaultValue: true,
    help: "检测车体被拿起、倒地或姿态异常的状态，触发后会进入保护逻辑并复位控制状态。",
    extra: ["适合调车安全保护；调裸 PID 时可以临时关闭。"]
  },
  {
    key: "leg_balance_enable",
    enumName: "CONTROL_MENU_FEATURE_LEG_BALANCE",
    label: "轮腿参与平衡",
    codeField: "leg_balance_enable",
    defaultValue: true,
    help: "控制轮腿舵机是否参与平衡补偿。开启时舵机会使用速度环输出调整腿部 X 位置，并使用横滚姿态做左右腿高度补偿；关闭时舵机只保留基础腿形、桥、坡、跳跃等目标，不再吃平衡控制输出。",
    extra: ["适合排查车轮直立控制和腿部补偿之间的耦合。", "关闭后不会关闭舵机输出，只是不参与平衡。"]
  },
  {
    key: "pid_nonlinear_enable",
    enumName: "CONTROL_MENU_FEATURE_PID_NONLINEAR",
    label: "非线性 PID",
    codeField: "pid_nonlinear_enable",
    defaultValue: true,
    help: "开启后 PID 会按误差大小计算 Kp/Ki/Kd 的非线性倍率，让小误差和大误差阶段使用不同控制强度。",
    extra: ["这是 PID 增强的总开关。", "默认跟随 CONTROL_PID_NONLINEAR_ENABLE。"]
  },
  {
    key: "pid_adapt_kp_enable",
    enumName: "CONTROL_MENU_FEATURE_PID_ADAPT_KP",
    label: "自适应 KP",
    codeField: "pid_adapt_kp_enable",
    defaultValue: true,
    help: "控制非线性 PID 里的 Kp 动态倍率是否参与输出。关闭后 Kp 使用基础值，不再随误差变化。",
    extra: ["依赖非线性 PID 总开关。", "对应 control_pid_update() 里的 nl_factor_kp。"]
  },
  {
    key: "pid_deriv_median_enable",
    enumName: "CONTROL_MENU_FEATURE_PID_DERIV_MEDIAN",
    label: "导数中值滤波",
    codeField: "pid_deriv_median_enable",
    defaultValue: true,
    help: "对导数项做 3 点中值滤波，过滤突刺，减少 D 项因为单次噪声导致的输出尖峰。",
    extra: ["默认跟随 CONTROL_PID_DERIV_MEDIAN_ENABLE。"]
  },
  {
    key: "pid_adapt_kd_enable",
    enumName: "CONTROL_MENU_FEATURE_PID_ADAPT_KD",
    label: "自适应 KD",
    codeField: "pid_adapt_kd_enable",
    defaultValue: true,
    help: "按导数幅度线性调大 KD。导数越大，阻尼越强，用于抑制快速变化时的摆动。",
    extra: ["当模糊 KD 也开启时，当前代码优先使用模糊 KD。", "阈值来自 CONTROL_PID_ADAPT_KD_THRESHOLD。"]
  },
  {
    key: "pid_fuzzy_kd_enable",
    enumName: "CONTROL_MENU_FEATURE_PID_FUZZY_KD",
    label: "模糊 KD",
    codeField: "pid_fuzzy_kd_enable",
    defaultValue: false,
    help: "按误差幅度通过 5 级规则表直接输出 KD。误差大时 KD 小，误差小时 KD 大，用于兼顾防过冲和小误差阻尼。",
    extra: ["默认跟随 CONTROL_PID_FUZZY_KD_ENABLE。", "KD 上下限来自 CONTROL_PID_FUZZY_KD_MAX/MIN。"]
  }
];

const attitudeModes = [
  {
    value: "CONTROL_MENU_ATTITUDE_COMPLEMENTARY",
    label: "互补滤波",
    help: "最轻量的姿态融合方式，使用陀螺积分和加速度角度互补融合，资源占用最低。",
    extra: ["适合先确认 IMU 方向、零点和基础直立控制。"]
  },
  {
    value: "CONTROL_MENU_ATTITUDE_EKF",
    label: "EKF",
    help: "四元数扩展卡尔曼滤波姿态解算，融合模型更完整，但计算量和依赖源文件更多。",
    extra: ["需要 quaternion_ekf.c、kalman_filter.c 等文件参与编译。"]
  },
  {
    value: "CONTROL_MENU_ATTITUDE_MAHONY",
    label: "Mahony",
    help: "Mahony AHRS 姿态解算，使用 PI 反馈修正陀螺漂移，计算量介于互补滤波和 EKF 之间。",
    extra: ["需要 mahony_ahrs.c 参与编译。"]
  }
];

const pidGroups = [
  {
    key: "balance",
    enumName: "CONTROL_MENU_PID_BALANCE",
    label: "Balance",
    help: "直立环 PID，直接影响车体俯仰角保持和恢复能力。",
    defaults: {
      kp: 300.0,
      ki: 0.0,
      kd: 26.0,
      scale_kp: 1.0,
      scale_ki: 1.0,
      scale_kd: 1.0,
      output_limit: 1600.0,
      integral_limit: 200.0,
      integral_reset_error_abs: 8.0
    }
  },
  {
    key: "speed",
    enumName: "CONTROL_MENU_PID_SPEED",
    label: "Speed",
    help: "速度环 PID，用车轮速度误差修正目标俯仰角，让小车能保持或跟随速度。",
    defaults: {
      kp: 1.0,
      ki: 0.2,
      kd: 0.0,
      scale_kp: 1.0,
      scale_ki: 1.0,
      scale_kd: 1.0,
      output_limit: 150.0,
      integral_limit: 80.0,
      integral_reset_error_abs: 8.0
    }
  },
  {
    key: "angle",
    enumName: "CONTROL_MENU_PID_ANGLE",
    label: "Angle",
    help: "串级控制里的角度环，把角度误差转换成目标角速度。",
    defaults: {
      kp: 140.0,
      ki: 0.0,
      kd: 140.0,
      scale_kp: 0.1,
      scale_ki: 0.1,
      scale_kd: -0.01,
      output_limit: 1000.0,
      integral_limit: 20.0,
      integral_reset_error_abs: 0.0
    }
  },
  {
    key: "gyro",
    enumName: "CONTROL_MENU_PID_GYRO",
    label: "Gyro",
    help: "串级控制里的角速度环，把目标角速度和实际角速度误差转换成电机输出。",
    defaults: {
      kp: 800.0,
      ki: 50.0,
      kd: 1200.0,
      scale_kp: 0.01,
      scale_ki: 0.01,
      scale_kd: 0.01,
      output_limit: 8000.0,
      integral_limit: 8000.0,
      integral_reset_error_abs: 0.0
    }
  },
  {
    key: "turn",
    enumName: "CONTROL_MENU_PID_TURN",
    label: "Turn",
    help: "转向环 PID，用于左右轮差速控制车体转向。",
    defaults: {
      kp: 160.0,
      ki: 0.0,
      kd: 120.0,
      scale_kp: 0.1,
      scale_ki: 1.0,
      scale_kd: 0.1,
      output_limit: 7000.0,
      integral_limit: 8000.0,
      integral_reset_error_abs: 0.0
    }
  },
  {
    key: "bridge_yaw",
    enumName: "CONTROL_MENU_PID_BRIDGE_YAW",
    label: "Bridge Yaw",
    help: "Bridge/hengduanroad yaw PID. It is used instead of the normal turn gyro loop when hengduanroad mode is active.",
    defaults: {
      kp: 300.0,
      ki: 0.0,
      kd: 10.0,
      scale_kp: 0.1,
      scale_ki: 0.1,
      scale_kd: -0.1,
      output_limit: 6000.0,
      integral_limit: 14.0,
      integral_reset_error_abs: 0.0
    }
  }
];

const pidFields = [
  {
    key: "kp",
    label: "Kp",
    step: "0.01",
    help: "比例增益，误差越大输出越大。调大响应更快，但过大可能震荡。"
  },
  {
    key: "ki",
    label: "Ki",
    step: "0.01",
    help: "积分增益，用于消除长期静差。调大后更容易积累输出，也更容易产生积分饱和。"
  },
  {
    key: "kd",
    label: "Kd",
    step: "0.01",
    help: "导数增益，用于增加阻尼和抑制快速变化。过大可能放大噪声。"
  },
  {
    key: "scale_kp",
    label: "Kp Scale",
    step: "0.001",
    help: "Kp 的输出比例系数，用来保持原控制链路中的单位换算关系。"
  },
  {
    key: "scale_ki",
    label: "Ki Scale",
    step: "0.001",
    help: "Ki 的输出比例系数，用来保持原控制链路中的单位换算关系。"
  },
  {
    key: "scale_kd",
    label: "Kd Scale",
    step: "0.001",
    help: "Kd 的输出比例系数。某些环路可能为负，表示导数方向和误差方向相反。"
  },
  {
    key: "output_limit",
    label: "输出限幅",
    step: "0.1",
    min: "0",
    help: "限制该 PID 组最终输出的绝对值，防止单环输出过大。"
  },
  {
    key: "integral_limit",
    label: "积分限幅",
    step: "0.1",
    min: "0",
    help: "限制积分项累计范围，减少积分饱和和长时间恢复慢的问题。"
  },
  {
    key: "integral_reset_error_abs",
    label: "积分复位误差",
    step: "0.1",
    min: "0",
    help: "当误差绝对值超过该阈值时复位积分。0 表示该 PID 组不使用这个复位阈值。"
  }
];

const servoGroups = [
  {
    key: "left_front",
    label: "左前舵机",
    minKey: "left_front_min_deg",
    maxKey: "left_front_max_deg"
  },
  {
    key: "left_rear",
    label: "左后舵机",
    minKey: "left_rear_min_deg",
    maxKey: "left_rear_max_deg"
  },
  {
    key: "right_front",
    label: "右前舵机",
    minKey: "right_front_min_deg",
    maxKey: "right_front_max_deg"
  },
  {
    key: "right_rear",
    label: "右后舵机",
    minKey: "right_rear_min_deg",
    maxKey: "right_rear_max_deg"
  }
];

const defaultServoLimit = {
  left_front_min_deg: 0.0,
  left_front_max_deg: 180.0,
  left_rear_min_deg: 0.0,
  left_rear_max_deg: 180.0,
  right_front_min_deg: 0.0,
  right_front_max_deg: 180.0,
  right_rear_min_deg: 0.0,
  right_rear_max_deg: 180.0
};

const tuningFields = [
  {
    key: "motor_smooth_rate",
    label: "电机平滑速率",
    step: "0.01",
    min: "0",
    max: "1",
    help: "电机输出变化率平滑系数，0 表示保持不变，1 表示立即跟随。"
  },
  {
    key: "lpf_bypass_samples",
    label: "低通启动旁路",
    step: "1",
    min: "0",
    help: "二阶低通滤波启动时直接透传的采样数，0 表示不旁路。"
  },
  {
    key: "complementary_alpha",
    label: "互补滤波 Alpha",
    step: "0.001",
    min: "0",
    max: "1",
    help: "互补滤波中加速度计角度的权重。"
  },
  {
    key: "complementary_dt",
    label: "互补滤波 DT",
    step: "0.001",
    min: "0",
    help: "互补滤波陀螺积分时间步长，单位秒。"
  },
  {
    key: "move_avg_buffer_size",
    label: "滑动平均窗口",
    step: "1",
    min: "1",
    max: "32",
    help: "滑动平均滤波窗口大小，范围 1 到 32。"
  },
  {
    key: "kalman_p0",
    label: "一维卡尔曼 P0",
    step: "0.001",
    min: "0",
    help: "一维卡尔曼滤波初始估计协方差。"
  },
  {
    key: "kalman_q",
    label: "一维卡尔曼 Q",
    step: "0.001",
    min: "0",
    help: "一维卡尔曼滤波过程噪声协方差。"
  },
  {
    key: "kalman_r",
    label: "一维卡尔曼 R",
    step: "0.001",
    min: "0",
    help: "一维卡尔曼滤波测量噪声协方差。"
  }
];

const defaultTuning = {
  motor_smooth_rate: 0.25,
  lpf_bypass_samples: 100,
  complementary_alpha: 0.02,
  complementary_dt: 0.005,
  move_avg_buffer_size: 8,
  kalman_p0: 0.02,
  kalman_q: 0.01,
  kalman_r: 0.4
};

const defaultState = buildDefaultState();
let state = loadState();

const elements = {
  featureGrid: document.getElementById("featureGrid"),
  attitudeModes: document.getElementById("attitudeModes"),
  servoGrid: document.getElementById("servoGrid"),
  tuningGrid: document.getElementById("tuningGrid"),
  pidGrid: document.getElementById("pidGrid"),
  summaryList: document.getElementById("summaryList"),
  exportCode: document.getElementById("exportCode"),
  helpDialog: document.getElementById("helpDialog"),
  helpTitle: document.getElementById("helpTitle"),
  helpBody: document.getElementById("helpBody"),
  helpExtra: document.getElementById("helpExtra"),
  toast: document.getElementById("toast")
};

document.getElementById("resetButton").addEventListener("click", () => {
  state = buildDefaultState();
  persistAndRender("已恢复默认配置");
});

document.getElementById("exportButton").addEventListener("click", () => {
  updateExportCode();
  showToast("导出代码已刷新");
});

document.getElementById("copyButton").addEventListener("click", copyExportCode);
document.getElementById("writeFilesButton").addEventListener("click", writeUserConfigFiles);

document.getElementById("enablePidButton").addEventListener("click", () => {
  setFeatureGroup(["pid_nonlinear_enable", "pid_adapt_kp_enable", "pid_deriv_median_enable", "pid_adapt_kd_enable", "pid_fuzzy_kd_enable"], true);
  persistAndRender("PID 增强已打开");
});

document.getElementById("disableMotionButton").addEventListener("click", () => {
  setFeatureGroup(["motor_output_enable", "speed_loop_enable", "turn_loop_enable"], false);
  persistAndRender("运动输出相关开关已关闭");
});

document.getElementById("resetPidButton").addEventListener("click", () => {
  state.pid = structuredClone(defaultState.pid);
  persistAndRender("PID 参数已恢复默认");
});

elements.featureGrid.addEventListener("change", event => {
  const input = event.target.closest("input[data-feature]");
  if (!input) {
    return;
  }

  state.features[input.dataset.feature] = input.checked;
  persistAndRender();
});

elements.attitudeModes.addEventListener("change", event => {
  const input = event.target.closest("input[name='attitudeMode']");
  if (!input) {
    return;
  }

  state.attitudeMode = input.value;
  persistAndRender();
});

elements.attitudeModes.addEventListener("click", event => {
  if (event.target.closest("[data-help]") || event.target.closest("input")) {
    return;
  }

  const option = event.target.closest(".mode-option[data-mode]");
  if (!option) {
    return;
  }

  state.attitudeMode = option.dataset.mode;
  persistAndRender();
});

elements.servoGrid.addEventListener("input", event => {
  const input = event.target.closest("input[data-servo-limit]");
  if (!input) {
    return;
  }

  const value = Number(input.value);
  if (!Number.isFinite(value)) {
    input.setCustomValidity("请输入有效数字");
    return;
  }

  input.setCustomValidity("");
  state.servoLimit[input.dataset.servoLimit] = value;
  persistAndRender();
});

elements.tuningGrid.addEventListener("input", event => {
  const input = event.target.closest("input[data-tuning]");
  if (!input) {
    return;
  }

  const value = Number(input.value);
  if (!Number.isFinite(value)) {
    input.setCustomValidity("请输入有效数字");
    return;
  }

  input.setCustomValidity("");
  state.tuning[input.dataset.tuning] = value;
  persistAndRender();
});

elements.pidGrid.addEventListener("input", event => {
  const input = event.target.closest("input[data-pid][data-field]");
  if (!input) {
    return;
  }

  const value = Number(input.value);
  if (!Number.isFinite(value)) {
    input.setCustomValidity("请输入有效数字");
    return;
  }

  input.setCustomValidity("");
  state.pid[input.dataset.pid][input.dataset.field] = value;
  persistAndRender();
});

document.body.addEventListener("click", event => {
  const button = event.target.closest("[data-help]");
  if (!button) {
    return;
  }

  event.preventDefault();
  event.stopPropagation();
  openHelp(button.dataset.help);
});

render();

function buildDefaultState() {
  return {
    features: Object.fromEntries(features.map(item => [item.key, item.defaultValue])),
    attitudeMode: "CONTROL_MENU_ATTITUDE_COMPLEMENTARY",
    servoLimit: { ...defaultServoLimit },
    tuning: { ...defaultTuning },
    pid: Object.fromEntries(pidGroups.map(group => [group.key, { ...group.defaults }]))
  };
}

function loadState() {
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) {
      return buildDefaultState();
    }

    return mergeState(buildDefaultState(), JSON.parse(raw));
  } catch (error) {
    console.warn("Failed to load control menu UI state:", error);
    return buildDefaultState();
  }
}

function mergeState(base, saved) {
  const next = structuredClone(base);

  for (const item of features) {
    if (typeof saved?.features?.[item.key] === "boolean") {
      next.features[item.key] = saved.features[item.key];
    }
  }

  if (attitudeModes.some(mode => mode.value === saved?.attitudeMode)) {
    next.attitudeMode = saved.attitudeMode;
  }

  for (const key of Object.keys(defaultServoLimit)) {
    const value = saved?.servoLimit?.[key];
    if (Number.isFinite(value)) {
      next.servoLimit[key] = value;
    }
  }

  for (const key of Object.keys(defaultTuning)) {
    const value = saved?.tuning?.[key];
    if (Number.isFinite(value)) {
      next.tuning[key] = value;
    }
  }

  for (const group of pidGroups) {
    for (const field of pidFields) {
      const value = saved?.pid?.[group.key]?.[field.key];
      if (Number.isFinite(value)) {
        next.pid[group.key][field.key] = value;
      }
    }
  }

  return next;
}

function persistAndRender(message) {
  window.localStorage.setItem(STORAGE_KEY, JSON.stringify(state));
  render();

  if (message) {
    showToast(message);
  }
}

function setFeatureGroup(keys, enabled) {
  for (const key of keys) {
    state.features[key] = enabled;
  }
}

function render() {
  renderFeatures();
  renderAttitudeModes();
  renderServoLimits();
  renderTuningFields();
  renderPidGroups();
  renderSummary();
  updateExportCode();
}

function renderFeatures() {
  elements.featureGrid.innerHTML = "";

  for (const item of features) {
    const row = document.createElement("div");
    row.className = "feature-row";

    const left = document.createElement("span");
    left.className = "feature-name";

    const titleWrap = document.createElement("span");
    const title = document.createElement("strong");
    title.textContent = item.label;
    const code = document.createElement("span");
    code.className = "feature-id";
    code.textContent = item.enumName;
    titleWrap.append(title, code);

    left.append(titleWrap, createHelpButton(`feature:${item.key}`, `${item.label}说明`));

    const switchWrap = document.createElement("label");
    switchWrap.className = "switch";
    const input = document.createElement("input");
    input.type = "checkbox";
    input.dataset.feature = item.key;
    input.checked = Boolean(state.features[item.key]);
    input.setAttribute("aria-label", item.label);
    const slider = document.createElement("span");
    switchWrap.append(input, slider);

    row.append(left, switchWrap);
    elements.featureGrid.append(row);
  }
}

function renderAttitudeModes() {
  elements.attitudeModes.innerHTML = "";

  for (const mode of attitudeModes) {
    const label = document.createElement("div");
    label.className = "mode-option";
    label.dataset.mode = mode.value;
    if (state.attitudeMode === mode.value) {
      label.classList.add("is-active");
    }

    const top = document.createElement("span");
    top.className = "mode-top";

    const radio = document.createElement("input");
    radio.type = "radio";
    radio.name = "attitudeMode";
    radio.value = mode.value;
    radio.checked = state.attitudeMode === mode.value;

    const name = document.createElement("span");
    name.className = "mode-label";
    name.append(document.createTextNode(mode.label), createHelpButton(`attitude:${mode.value}`, `${mode.label}说明`));

    top.append(name, radio);

    const enumName = document.createElement("span");
    enumName.className = "mode-enum";
    enumName.textContent = mode.value;

    label.append(top, enumName);
    elements.attitudeModes.append(label);
  }
}

function renderServoLimits() {
  elements.servoGrid.innerHTML = "";

  for (const group of servoGroups) {
    const card = document.createElement("article");
    card.className = "servo-card";

    const header = document.createElement("header");
    const title = document.createElement("span");
    title.className = "pid-title";
    const strong = document.createElement("strong");
    strong.textContent = group.label;
    title.append(strong, createHelpButton(`servo:${group.key}`, `${group.label}限幅说明`));
    header.append(title);
    card.append(header);

    for (const [fieldKey, labelText] of [[group.minKey, "最小角度"], [group.maxKey, "最大角度"]]) {
      const label = document.createElement("div");
      label.className = "servo-field";
      const fieldText = document.createElement("span");
      fieldText.className = "field-label";
      fieldText.textContent = labelText;

      const input = document.createElement("input");
      input.type = "number";
      input.step = "0.1";
      input.min = "0";
      input.max = "180";
      input.dataset.servoLimit = fieldKey;
      input.value = String(state.servoLimit[fieldKey]);
      input.setAttribute("aria-label", `${group.label} ${labelText}`);

      label.append(fieldText, input);
      card.append(label);
    }

    elements.servoGrid.append(card);
  }
}

function renderTuningFields() {
  elements.tuningGrid.innerHTML = "";

  for (const field of tuningFields) {
    const card = document.createElement("article");
    card.className = "tuning-card";

    const header = document.createElement("header");
    const title = document.createElement("span");
    title.className = "pid-title";
    const strong = document.createElement("strong");
    strong.textContent = field.label;
    title.append(strong, createHelpButton(`tuning:${field.key}`, `${field.label}说明`));
    header.append(title);
    card.append(header);

    const label = document.createElement("div");
    label.className = "tuning-field";
    const fieldText = document.createElement("span");
    fieldText.className = "field-label";
    fieldText.textContent = "参数值";

    const input = document.createElement("input");
    input.type = "number";
    input.step = field.step;
    if (field.min !== undefined) {
      input.min = field.min;
    }
    if (field.max !== undefined) {
      input.max = field.max;
    }
    input.dataset.tuning = field.key;
    input.value = String(state.tuning[field.key]);
    input.setAttribute("aria-label", field.label);

    label.append(fieldText, input);
    card.append(label);
    elements.tuningGrid.append(card);
  }
}

function renderPidGroups() {
  elements.pidGrid.innerHTML = "";

  for (const group of pidGroups) {
    const card = document.createElement("article");
    card.className = "pid-card";

    const header = document.createElement("header");
    const title = document.createElement("span");
    title.className = "pid-title";
    const strong = document.createElement("strong");
    strong.textContent = group.label;
    title.append(strong, createHelpButton(`pid:${group.key}`, `${group.label} PID 说明`));
    const enumName = document.createElement("span");
    enumName.className = "mode-enum";
    enumName.textContent = group.enumName;
    header.append(title, enumName);
    card.append(header);

    for (const field of pidFields) {
      const label = document.createElement("div");
      label.className = "pid-field";
      const fieldText = document.createElement("span");
      fieldText.className = "field-label";
      fieldText.append(document.createTextNode(field.label), createHelpButton(`pidField:${field.key}`, `${field.label}说明`));

      const input = document.createElement("input");
      input.type = "number";
      input.step = field.step;
      if (field.min !== undefined) {
        input.min = field.min;
      }
      input.dataset.pid = group.key;
      input.dataset.field = field.key;
      input.value = String(state.pid[group.key][field.key]);
      input.setAttribute("aria-label", `${group.label} ${field.label}`);

      label.append(fieldText, input);
      card.append(label);
    }

    elements.pidGrid.append(card);
  }
}

function renderSummary() {
  const enabledCount = features.filter(item => state.features[item.key]).length;
  const mode = attitudeModes.find(item => item.value === state.attitudeMode)?.label ?? "未知";
  const changedPidCount = pidGroups.reduce((count, group) => {
    return count + (isPidChanged(group) ? 1 : 0);
  }, 0);

  const rows = [
    ["功能开启", `${enabledCount}/${features.length}`],
    ["姿态模式", mode],
    ["PID 修改", `${changedPidCount}/${pidGroups.length}`],
    ["保存位置", "浏览器本地"]
  ];

  elements.summaryList.innerHTML = "";
  for (const [name, value] of rows) {
    const row = document.createElement("div");
    const dt = document.createElement("dt");
    const dd = document.createElement("dd");
    dt.textContent = name;
    dd.textContent = value;
    row.append(dt, dd);
    elements.summaryList.append(row);
  }
}

function isPidChanged(group) {
  return pidFields.some(field => state.pid[group.key][field.key] !== defaultState.pid[group.key][field.key]);
}

function updateExportCode() {
  elements.exportCode.value = generateCCode();
}

function generateCCode() {
  const lines = [
    "/*",
    " * Generated by tools/control_menu_ui.",
    " * Edit from the web UI when possible; manual edits are still valid C.",
    " */",
    "",
    "#include \"control_menu_user_config.h\"",
    "",
    "#include \"control_menu.h\"",
    "",
    "void control_menu_user_config_apply(void)",
    "{",
    "    Control_Menu_t *menu;",
    ""
  ];

  for (const item of features) {
    lines.push(`    control_menu_set_feature(${item.enumName}, ${state.features[item.key] ? "1u" : "0u"});`);
  }

  lines.push(`    control_menu_set_attitude_mode(${state.attitudeMode});`);
  lines.push(`    control_menu_set_servo_limit(${formatFloat(state.servoLimit.left_front_min_deg)}, ${formatFloat(state.servoLimit.left_front_max_deg)}, ${formatFloat(state.servoLimit.left_rear_min_deg)}, ${formatFloat(state.servoLimit.left_rear_max_deg)}, ${formatFloat(state.servoLimit.right_front_min_deg)}, ${formatFloat(state.servoLimit.right_front_max_deg)}, ${formatFloat(state.servoLimit.right_rear_min_deg)}, ${formatFloat(state.servoLimit.right_rear_max_deg)});`);
  lines.push(`    control_menu_set_tuning(${formatFloat(state.tuning.motor_smooth_rate)}, ${formatUint(state.tuning.lpf_bypass_samples)}, ${formatFloat(state.tuning.complementary_alpha)}, ${formatFloat(state.tuning.complementary_dt)}, ${formatUint(state.tuning.move_avg_buffer_size)}, ${formatFloat(state.tuning.kalman_p0)}, ${formatFloat(state.tuning.kalman_q)}, ${formatFloat(state.tuning.kalman_r)});`);
  lines.push("");

  for (const group of pidGroups) {
    const pid = state.pid[group.key];
    lines.push(`    control_menu_set_pid_gain(${group.enumName}, ${formatFloat(pid.kp)}, ${formatFloat(pid.ki)}, ${formatFloat(pid.kd)});`);
    lines.push(`    control_menu_set_pid_limit(${group.enumName}, ${formatFloat(pid.output_limit)}, ${formatFloat(pid.integral_limit)}, ${formatFloat(pid.integral_reset_error_abs)});`);
  }

  lines.push("");
  lines.push("    menu = control_menu_get();");

  for (const group of pidGroups) {
    const pid = state.pid[group.key];
    lines.push(`    menu->pid[${group.enumName}].scale_kp = ${formatFloat(pid.scale_kp)};`);
    lines.push(`    menu->pid[${group.enumName}].scale_ki = ${formatFloat(pid.scale_ki)};`);
    lines.push(`    menu->pid[${group.enumName}].scale_kd = ${formatFloat(pid.scale_kd)};`);
  }

  lines.push("}");
  return lines.join("\n");
}

function formatFloat(value) {
  if (!Number.isFinite(value)) {
    return "0.0f";
  }

  if (Object.is(value, -0)) {
    value = 0;
  }

  const rounded = Math.round(value * 1000000) / 1000000;
  let text = String(rounded);

  if (!text.includes(".") && !text.includes("e")) {
    text += ".0";
  }

  return `${text}f`;
}

function formatUint(value) {
  if (!Number.isFinite(value)) {
    value = 0;
  }

  return `${Math.max(0, Math.round(value))}u`;
}

async function copyExportCode() {
  updateExportCode();

  try {
    await navigator.clipboard.writeText(elements.exportCode.value);
    showToast("C 代码已复制");
  } catch (error) {
    elements.exportCode.focus();
    elements.exportCode.select();
    document.execCommand("copy");
    showToast("已选中并尝试复制");
  }
}

async function writeUserConfigFiles() {
  updateExportCode();

  try {
    const response = await fetch("/api/user-config", {
      method: "POST",
      headers: {
        "Content-Type": "application/json"
      },
      body: JSON.stringify({ state })
    });
    const result = await response.json();

    if (!response.ok || !result.ok) {
      throw new Error(result.error || "生成失败");
    }

    if (typeof result.source === "string") {
      elements.exportCode.value = result.source;
    }

    showToast("已生成 control_menu_user_config.c/.h");
  } catch (error) {
    showToast("生成失败：请用 bat 启动本地服务");
    console.error(error);
  }
}

function createHelpButton(helpId, label) {
  const button = document.createElement("button");
  button.className = "help-button";
  button.type = "button";
  button.dataset.help = helpId;
  button.textContent = "?";
  button.setAttribute("aria-label", label);
  return button;
}

function openHelp(helpId) {
  const help = resolveHelp(helpId);
  if (!help) {
    return;
  }

  elements.helpTitle.textContent = help.title;
  elements.helpBody.textContent = help.body;
  elements.helpExtra.innerHTML = "";

  for (const line of help.extra ?? []) {
    const item = document.createElement("div");
    item.textContent = line;
    elements.helpExtra.append(item);
  }

  if (typeof elements.helpDialog.showModal === "function") {
    elements.helpDialog.showModal();
  } else {
    window.alert(`${help.title}\n\n${help.body}`);
  }
}

function resolveHelp(helpId) {
  const [type, key] = helpId.split(":");

  if (type === "feature") {
    const item = features.find(feature => feature.key === key);
    return item && {
      title: item.label,
      body: item.help,
      extra: [`枚举：${item.enumName}`, `字段：features.${item.codeField}`, ...item.extra]
    };
  }

  if (type === "attitude") {
    const item = attitudeModes.find(mode => mode.value === key);
    return item && {
      title: item.label,
      body: item.help,
      extra: [`枚举：${item.value}`, ...item.extra]
    };
  }

  if (type === "servo") {
    const item = servoGroups.find(group => group.key === key);
    return item && {
      title: `${item.label}限幅`,
      body: "限幅会在输出 PWM 前夹住 BDS300 的最终目标角度，用来避免调车时顶到机械硬限位。",
      extra: [`字段：servo_limit.${item.minKey}/${item.maxKey}`, "范围：0 到 180 度"]
    };
  }

  if (type === "tuning") {
    const item = tuningFields.find(field => field.key === key);
    return item && {
      title: item.label,
      body: item.help,
      extra: [`字段：tuning.${item.key}`]
    };
  }

  if (type === "pid") {
    const item = pidGroups.find(group => group.key === key);
    return item && {
      title: `${item.label} PID`,
      body: item.help,
      extra: [`枚举：${item.enumName}`, "参数会在 control_core.c 的周期任务中同步到对应 PID 实例。"]
    };
  }

  if (type === "pidField") {
    const item = pidFields.find(field => field.key === key);
    return item && {
      title: item.label,
      body: item.help,
      extra: [`字段：Control_Menu_PID_t.${item.key}`]
    };
  }

  return null;
}

let toastTimer = 0;

function showToast(message) {
  window.clearTimeout(toastTimer);
  elements.toast.textContent = message;
  elements.toast.classList.add("is-visible");
  toastTimer = window.setTimeout(() => {
    elements.toast.classList.remove("is-visible");
  }, 1800);
}
