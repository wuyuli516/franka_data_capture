const english = {
  "Franka 数采": "Franka Data Capture",
  "界面语言": "Language",
  "预览和录制": "Preview and recording",
  "跟随控制": "Follow controls",
  "正在核对 FCI 和关节锁…": "Checking FCI and joint locks…",
  "正在读取跟随状态…": "Loading follow status…",
  "实时对齐动画": "Live alignment",
  "两臂分别以各自的底座为参考。小主臂用简化骨架显示关节方向。":
    "Each view uses its own arm base. The simplified leader model shows joint directions.",
  "视角": "View",
  "斜视": "Oblique",
  "正视": "Front",
  "侧视": "Side",
  "俯视": "Top",
  "自定义": "Custom",
  "缩放": "Zoom",
  "缩小": "Zoom out",
  "缩放比例": "Zoom level",
  "放大": "Zoom in",
  "重置视图": "Reset View",
  "演示这个关节怎么转": "Show Joint Direction",
  "小主臂 · 实时姿态": "Leader arm · Live pose",
  "大臂 · 实时姿态": "Follower arm · Live pose",
  "小主臂骨架": "Leader arm model",
  "大臂骨架": "Follower arm model",
  "小主臂骨架，可拖动或用方向键旋转": "Leader arm model. Drag or use the arrow keys to rotate.",
  "大臂骨架，可拖动或用方向键旋转": "Follower arm model. Drag or use the arrow keys to rotate.",
  "拖动旋转，滚轮或「＋／−」缩放，两幅图同步。虚线是对齐目标，点击关节可看旋转方向。":
    "Drag to rotate both views. Scroll or use +/− to zoom. Dashed lines show the target. Select a joint to see which way to turn.",
  "关节": "Joint",
  "小主臂 / 目标": "Leader / target",
  "对齐偏差": "Alignment error",
  "往哪调": "Adjust toward",
  "调整趋势": "Trend",
  "查看启动动作": "View Startup Motion",
  "我在机械臂旁，已确认工作区清空、急停可用，并核对回零和夹爪动作":
    "I am at the robot and have checked the work area, emergency stop, home motion, and gripper motion.",
  "启动跟随": "Start Following",
  "停止跟随": "Stop Following",
  "正在读取设备状态…": "Loading device status…",
  "左相机": "Left Camera",
  "右相机": "Right Camera",
  "左相机预览模式": "Left camera preview mode",
  "右相机预览模式": "Right camera preview mode",
  "左相机 RGB": "Left camera RGB",
  "右相机 RGB": "Right camera RGB",
  "左相机深度": "Left camera depth",
  "右相机深度": "Right camera depth",
  "深度": "Depth",
  "等待相机": "Waiting for camera",
  "任务指令（Prompt）": "Task Prompt",
  "例如：抓取并放置方块": "Example: Pick and place the block",
  "请先填写任务指令。": "Enter a task prompt to start recording.",
  "本批目标条数": "Episode Target",
  "开始设置 Initial Pose": "Set Initial Pose",
  "确定 Initial Pose": "Confirm Initial Pose",
  "取消设置": "Cancel",
  "开始录制": "Start Recording",
  "保存": "Save",
  "丢弃": "Discard",
  "提前结束本批": "End Batch Early",
  "录制进度": "Recording progress",
  "已保存回合": "Saved Episodes",
  "连续采集会自动转换。也可以选择已保存的同任务回合，加入导出队列。":
    "Saved episodes are converted automatically. Select saved episodes for the same task to queue a manual export.",
  "没有可转换的回合。请先录制并保存。": "Record and save an episode to export it.",
  "转换所选回合为 LeRobot": "Convert Selected Episodes to LeRobot",
  "导出保存位置（服务器绝对路径）": "Export Directory (absolute path on server)",
  "应用导出目录": "Apply Export Directory",
  "正在读取数据目录…": "Loading datasets…",
  "已转换数据集": "Exported Datasets",
  "还没有可下载的数据集。": "No datasets are ready to download.",

  "已保存": "Saved",
  "已丢弃": "Discarded",
  "录制失败": "Recording failed",
  "请求失败": "Request failed",
  "本批录制已结束": "Batch completed",
  "重试转换": "Retry Export",
  "待启动": "Awaiting start",
  "正在启动": "Starting",
  "跟随中": "Following",
  "正在停止": "Stopping",
  "跟随异常": "Follow error",
  "此入口不控制跟随": "Follow control unavailable",
  "跟随 · {status}": "Follow · {status}",
  "连接中断": "Disconnected",
  "前往示范起始位": "Move to the initial pose",
  "回零": "Move to home",
  "{home} [{angles}] · 打开夹爪至 {opening} mm": "{home} [{angles}] · Open gripper to {opening} mm",
  "本次会话没有系统授权，无法启动跟随。": "This session is not authorized to start following.",
  "帧龄 {age} ms": "Frame age: {age} ms",
  "等待主臂实测反馈": "Waiting for measured leader arm feedback",
  "（对从臂 {degrees}°）": " (relative to follower: {degrees}°)",
  "未对齐": "Out of alignment",
  "主臂相对回位目标 · {joints} ｜ 关节容差 ±{limit}°":
    "Leader vs. return target · {joints} | Joint tolerance ±{limit}°",
  "主臂夹爪手柄开度偏差 · {error} 个百分点": "Leader gripper handle error · {error} pp",
  "容差 ±{limit} 个百分点": "Tolerance ±{limit} pp",
  "目标关节角 · {joints} ｜ 夹爪目标开口 · {opening}":
    "Target joint angles · {joints} | Target gripper opening · {opening}",
  "正在设置示范起始位 · 调整并摆稳后，点击「确定 Initial Pose」":
    "Setting the initial pose. Hold the robot steady, then click Confirm Initial Pose.",
  "当前实测关节角 · {joints} ｜ 夹爪实测开口 · {opening}":
    "Measured joint angles · {joints} | Measured gripper opening · {opening}",
  "等待实测关节和夹爪反馈": "Waiting for joint and gripper feedback",
  "正在请求回起始位": "Requesting return to the initial pose",
  "正在自动回起始位": "Returning to the initial pose",
  "从臂已回位，等待主臂和夹爪命令对齐": "Follower is at the initial pose. Align the leader and gripper.",
  "自动回位未完成": "Automatic return incomplete",
  "尚未保存": "Not saved",
  "已到起始位": "At the initial pose",
  "等待回到起始位": "Waiting to return to the initial pose",
  "示范起始位 · {status}": "Initial pose · {status}",
  "当前关节偏差（实测 − 目标） · {joints} ｜ 夹爪开口偏差 · {opening}":
    "Joint error (measured − target) · {joints} | Gripper opening error · {opening}",
  "当前偏差 · 等待实测关节和夹爪反馈": "Pose error · Waiting for joint and gripper feedback",
  "空闲": "Idle",
  "正在录制": "Recording",
  "正在保存或检查": "Validating and saving",
  "模拟": "Simulation",
  "遥测": "Telemetry",
  "在线": "online",
  "未就绪": "not ready",
  "相机": "Camera",
  "关节周期 {count}": "Joint cycles: {count}",
  "更新时延 {age} ms": "Update age: {age} ms",
  "正在检查并保存…": "Validating and saving…",

  "{frames} 帧 · {fps} FPS": "Frames: {frames} · {fps} FPS",
  "双相机": "Dual cameras",
  "{count} 回合": "Episodes: {count}",
  "下载 ZIP": "Download ZIP",
  "原始录制 · {path}": "Raw recordings · {path}",
  "默认导出目录 · {path}": "Default export directory · {path}",
  "数据目录暂不可用": "Dataset catalog unavailable",
  "正在转换已保存回合…": "Exporting saved episodes…",
  "转换失败": "Export failed",
  "转换完成，可下载 ZIP。": "Export complete. The ZIP is ready to download.",
  "当前环境未启用转换功能。": "Export is unavailable in this environment.",
  "排队 {count} 个导出任务": "Queued exports: {count}",
  "已保存 {saved} / {target} 条": "Saved: {saved} / {target}",
  "还差 {count} 条": "Remaining: {count}",
  "已转换 {count} 条": "Converted: {count}",
  "正在打包 ZIP": "Packaging ZIP",
  "转换中 {running} 条 · 队列 {queued} 条": "Converting: {running} · Queued: {queued}",
  "本批已保存 {count} 条": "Episodes saved in this batch: {count}",
  "填写任务和目标条数后开始录制。": "Enter a task prompt and episode target to start recording.",
  "{job}失败": "{job} failed",
  "打包": "Packaging",
  "重试": "Retry",
  "正在提交转换任务…": "Submitting export…",
  "丢弃当前回合？该回合不会导出。": "Discard the current episode? It will be excluded from exports.",

  "FCI 已开启": "FCI active",
  "FCI 未开启": "FCI inactive",
  "FCI 状态无法确认": "FCI status unknown",
  "关节已锁定": "Joints locked",
  "关节已解锁": "Joints unlocked",
  "关节锁状态无法确认": "Joint lock status unknown",
  "无法读取 Desk 状态，启动跟随暂不可用。": "Unable to read Desk status. Following is unavailable.",
  "、": ", ",
  "夹爪手柄": "Gripper handle",
  "已接近": "Near target",
  "捏拢手柄": "Close the handle",
  "放开手柄": "Open the handle",
  "往负方向转": "Turn in the negative direction",
  "往正方向转": "Turn in the positive direction",
  "更接近": "Closer",
  "更远": "Farther",
  "等待实时读数": "Waiting for live readings",
  "实时对齐动画 · 示范起始位": "Live alignment · Initial pose",
  "实时对齐动画 · 启动前": "Live alignment · Before startup",
  "超出对齐范围": "Outside alignment tolerance",
  "等待小主臂反馈": "Waiting for leader arm feedback",
  "大臂正在回起始位，到位后再对齐小主臂": "Wait for the follower to return before aligning the leader.",
  "橙色虚线正在演示 {joint} 的方向": "The orange guide shows which way to move {joint}.",
  "大臂已回位": "Follower returned",
  "请遥操回起始位": "Guide the follower back to the initial pose",
  "大臂": "Follower",
  "超限": "Out of range",
};

const chineseDiagnostics = new Map([
  ["Failed to fetch", "请求失败"],
  ["capture service is shutting down", "数采服务正在关闭"],
  ["return to the demonstration start pose before recording", "开始录制前请回到示范起始位"],
  ["enter a task name (1–160 characters)", "请输入 1–160 个字符的任务指令"],
  ["select episodes from the same task", "请选择同一任务的回合"],
  ["dataset conversion requires the export dependency extra", "当前环境未启用转换功能。"],
  ["finish the current dataset before changing its task name", "更换任务指令前，请先结束当前批次"],
]);

const storageKey = "franka-capture-language";
let currentLanguage = "zh-CN";

export function translate(message = "", values = {}, language = currentLanguage) {
  const template = language === "en" && Object.hasOwn(english, message) ? english[message] : message;
  return template.replace(/\{(\w+)\}/g, (token, key) =>
    Object.hasOwn(values, key) ? String(values[key]) : token);
}

export function diagnostic(message = "", language = currentLanguage) {
  if (!message) return "";
  if (language !== "en") return chineseDiagnostics.get(message) ?? message;
  return message
    .replace(/无法连接数采控制服务/g, "Cannot connect to the capture backend")
    .replace(/缺少本机 Desk 状态配置/g, "Missing local Desk configuration")
    .replace(/本机 Desk 状态配置无效/g, "Invalid local Desk configuration")
    .replace(/无法确认 FCI 状态[（(]/g, "Cannot verify FCI status (")
    .replace(/无法确认关节锁状态[（(]/g, "Cannot verify joint lock status (")
    .replace(/Desk 证书指纹不匹配/g, "Desk certificate fingerprint mismatch")
    .replace(/Desk 要求登录/g, "Desk requires login")
    .replace(/Desk 返回 HTTP/g, "Desk returned HTTP")
    .replace(/Desk 状态接口没有返回 JSON/g, "Desk status endpoint did not return JSON")
    .replace(/Desk 状态响应过大/g, "Desk status response exceeded the size limit")
    .replace(/Desk 只读接口连接失败或返回格式无效/g, "Desk status request failed or returned invalid data")
    .replace(/Desk 返回了未知 FCI 状态/g, "Desk returned an unknown FCI status")
    .replace(/Desk 未返回完整的关节锁状态/g, "Desk did not return complete joint lock status")
    .replace(/Desk 未返回 J1–J7 全部关节/g, "Desk did not return status for all seven joints")
    .replace(/距起始位 ([\d.]+)°，超过 ([\d.]+)° 的自动回位上限/g,
      "is $1° from the initial pose, exceeding the $2° return limit")
    .replace(/FCI 未开启/g, "FCI inactive")
    .replace(/关节已锁定[（(]/g, "Joints locked (")
    .replaceAll("）", ")").replaceAll("；", "; ").replaceAll("、", ", ")
    .replace(/^请求失败$/, "Request failed");
}

export function setupLanguage(control) {
  const options = [...control.querySelectorAll('input[type="radio"]')];
  const textTargets = [...document.querySelectorAll("[data-i18n]")].map(element => [
    element, element.textContent,
  ]);
  const attributeTargets = [...document.querySelectorAll("[data-i18n-attributes]")]
    .flatMap(element => element.dataset.i18nAttributes.split(" ").map(attribute => [
      element, attribute, element.getAttribute(attribute),
    ]));

  function apply(value) {
    currentLanguage = value === "en" ? "en" : "zh-CN";
    for (const option of options) option.checked = option.value === currentLanguage;
    document.documentElement.lang = currentLanguage;
    for (const [element, message] of textTargets) element.textContent = translate(message);
    for (const [element, attribute, message] of attributeTargets) {
      element.setAttribute(attribute, translate(message));
    }
  }

  let savedLanguage;
  try {
    savedLanguage = localStorage.getItem(storageKey);
  } catch {
    // The language can still be changed when browser storage is blocked.
  }
  apply(savedLanguage);
  control.addEventListener("change", event => {
    if (!event.target.checked) return;
    apply(event.target.value);
    try {
      localStorage.setItem(storageKey, currentLanguage);
    } catch {
      // Keep the selection for this page.
    }
    document.dispatchEvent(new Event("franka-language-change"));
  });
}
