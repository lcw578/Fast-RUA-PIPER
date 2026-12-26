const cameras = ["head", "left_wrist", "right_wrist"];
const cameraTimers = new Map();
let lastTask = "";
let lastImageList = "";
let lastEvents = [];
let toastTimer;

const $ = (id) => document.getElementById(id);
const ago = (stamp) => {
  const seconds = Math.max(0, Date.now() / 1000 - stamp);
  return seconds < 1 ? `${Math.round(seconds * 1000)} ms` : `${seconds.toFixed(1)} s`;
};

function toast(message) {
  $("toast").textContent = message;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $("toast").textContent = ""; }, 5000);
}

async function cameraFrame(name) {
  const image = $(`cam-${name}`);
  const view = image.parentElement;
  try {
    const response = await fetch(`/camera/${name}`, {cache: "no-store", signal: AbortSignal.timeout(900)});
    if (!response.ok) throw new Error("feed offline");
    const blob = await response.blob();
    const previous = cameraTimers.get(name);
    if (previous) URL.revokeObjectURL(previous);
    const url = URL.createObjectURL(blob);
    cameraTimers.set(name, url);
    image.src = url;
    view.classList.remove("offline");
    const stamp = Number(response.headers.get("X-Frame-Time"));
    $(`age-${name}`).textContent = `FRAME · ${ago(stamp)}`;
    const indicator = $(`state-${name}`);
    indicator.classList.add("ok");
    indicator.lastChild.textContent = "LIVE";
  } catch {
    view.classList.add("offline");
    const indicator = $(`state-${name}`);
    indicator.classList.remove("ok");
    indicator.lastChild.textContent = "NO SIGNAL";
    $(`age-${name}`).textContent = "等待新帧";
  }
}

function startCamera(name) {
  let busy = false;
  const poll = async () => {
    if (busy) return;
    busy = true;
    await cameraFrame(name);
    busy = false;
    setTimeout(poll, 180);
  };
  poll();
}

function renderEvents(task) {
  const events = task?.events || [];
  const signature = events.map((event) => `${event.time}:${event.kind}`).join("|");
  if (signature === lastEvents) return;
  const stream = $("eventStream");
  const stick = stream.scrollHeight - stream.scrollTop - stream.clientHeight < 55;
  stream.replaceChildren();
  if (!events.length) {
    const empty = document.createElement("div");
    empty.className = "empty-stream";
    empty.innerHTML = '<span class="empty-mark">⌁</span><strong>尚无模型输出</strong><span>任务开始后，模型代码、机械臂调用与返回状态将显示在这里。</span>';
    stream.append(empty);
  } else {
    for (const event of events) {
      const row = document.createElement("article");
      row.className = `event ${event.kind}${event.kind === "stop" ? (event.ok ? " good" : " bad") : ""}`;
      const head = document.createElement("div");
      head.className = "event-top";
      const label = document.createElement("span");
      label.className = "event-label";
      label.textContent = ({code: "MODEL · CODE", call: "ROBOT · CALL", return: "ROBOT · RESULT", result: "CODE · OUTPUT", assistant: "MODEL · RESPONSE", thinking: "MODEL · REQUEST", finish: "SESSION · FINISH", error: "SESSION · ERROR", stop: "DRIVER · STOP RECEIPT"})[event.kind] || event.kind;
      const time = document.createElement("span");
      time.className = "event-time";
      time.textContent = new Date(event.time * 1000).toLocaleTimeString("zh-CN", {hour12: false});
      head.append(label, time);
      const content = document.createElement("div");
      content.className = "event-text";
      content.textContent = event.text;
      row.append(head, content);
      if (event.kind === "assistant" && event.reasoning) {
        const reasoning = document.createElement("details");
        reasoning.className = "event-reasoning";
        const summary = document.createElement("summary");
        summary.textContent = "模型短 COT";
        const thought = document.createElement("div");
        thought.className = "event-text";
        thought.textContent = event.reasoning;
        reasoning.append(summary, thought);
        row.append(reasoning);
      }
      stream.append(row);
    }
  }
  if (stick) stream.scrollTop = stream.scrollHeight;
  lastEvents = signature;
  $("eventCount").textContent = `${events.length} 条记录`;
}

function renderVision(names, task) {
  const signature = `${task?.id || ""}:${names.join("|")}`;
  if (signature === lastImageList) return;
  lastImageList = signature;
  const strip = $("visionStrip");
  strip.replaceChildren();
  if (!task || !names.length) {
    const empty = document.createElement("div");
    empty.className = "empty-vision";
    empty.textContent = "模型开始任务后，此处显示它收到的图像记录。";
    strip.append(empty);
    $("visionNote").textContent = "等待任务图像";
    return;
  }
  $("visionNote").textContent = `${names.length} 张模型会话图像 · 存档`;
  for (const name of names) {
    const card = document.createElement("div");
    card.className = "vision-card";
    const img = document.createElement("img");
    img.loading = "lazy";
    img.alt = `模型输入 ${name}`;
    img.src = `/api/image?name=${encodeURIComponent(name)}`;
    const caption = document.createElement("span");
    caption.textContent = name.replace(/^\d+_/, "").replace(".jpg", "").replaceAll("_", " ");
    card.append(img, caption);
    strip.append(card);
  }
}

function renderState(payload) {
  const task = payload.task;
  const identity = task?.id || "idle";
  if (identity !== lastTask) {
    lastTask = identity;
    lastEvents = "";
    lastImageList = "";
  }
  const active = Boolean(task?.active);
  const live = Boolean(active && !task.read_only);
  $("runId").textContent = task ? `· ${task.id}` : "· —";
  $("instruction").textContent = task?.instruction || "等待模型任务启动";
  $("modelName").textContent = task?.model || "PiPER dual-arm";
  $("taskMode").textContent = active ? (live ? "实机任务 · 双臂控制已开放" : "只读预览 · 不发送运动") : (task ? "最近一次任务" : "等待任务");
  $("systemLabel").textContent = "相机订阅运行中";
  $("systemLabel").previousElementSibling.classList.add("on");
  const chip = $("modeChip");
  chip.textContent = active ? (live ? "LIVE · 实机" : "PREVIEW · 只读") : (task ? "任务已结束" : "待机");
  chip.className = `mode-chip${active ? (live ? " live" : " preview") : ""}`;
  const status = $("sessionStatus");
  status.textContent = active ? (task.status === "stopping" ? "正在中断 · 等待驱动服务回执" : "模型任务正在运行") : (task?.status === "interrupted" ? "已中断 · 请确认现场状态" : task?.status === "lost" ? "任务连接已丢失" : task ? "任务已结束" : "等待模型任务");
  const stream = $("streamState");
  stream.className = `stream-state${active ? (task.status === "stopping" ? " stopping" : " active") : ""}`;
  stream.innerHTML = `<i></i>${active ? (task.status === "stopping" ? "正在停止" : "LIVE") : (task ? "SESSION CLOSED" : "等待会话")}`;
  const button = $("stopButton");
  button.disabled = !active;
  button.dataset.task = task?.id || "";
  button.innerHTML = active ? (live ? '<span class="stop-icon">■</span>急停 <span class="stop-sub">停双臂并中断模型</span>' : '<span class="stop-icon">■</span>停止模型 <span class="stop-sub">只读任务</span>') : '<span class="stop-icon">■</span>急停 <span class="stop-sub">等待任务</span>';
  renderEvents(task);
  renderVision(payload.model_images || [], task);
}

async function pollState() {
  try {
    const response = await fetch("/api/state", {cache: "no-store", signal: AbortSignal.timeout(1200)});
    if (!response.ok) throw new Error("console unavailable");
    renderState(await response.json());
  } catch {
    $("systemLabel").textContent = "控制台连接中断";
    $("systemLabel").previousElementSibling.classList.remove("on");
  }
}

$("stopButton").addEventListener("click", async (event) => {
  const button = event.currentTarget;
  const taskId = button.dataset.task;
  if (!taskId || button.disabled) return;
  button.disabled = true;
  button.innerHTML = '<span class="stop-icon">■</span>正在发送停止请求';
  try {
    const response = await fetch("/api/stop", {method: "POST", headers: {"X-PiPER-Task": taskId}, signal: AbortSignal.timeout(1200)});
    if (response.status === 202) toast("停止请求已提交。等待两臂服务回执，并现场确认机械臂已停稳。");
    else toast("当前任务已结束或发生变化，未发送停止请求。");
  } catch {
    toast("无法确认停止请求是否送达。请立即现场确认，并使用实体急停。");
  }
  setTimeout(pollState, 80);
});

for (const camera of cameras) startCamera(camera);
pollState();
setInterval(pollState, 350);
