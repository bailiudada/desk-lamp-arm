"use strict";

const $ = (id) => document.getElementById(id);
const token = document.querySelector('meta[name="s03-token"]').content;
const moves = [...document.querySelectorAll("[data-move]")];
const scenes = [...document.querySelectorAll("[data-scene]")];
const presets = [...document.querySelectorAll("[data-brightness]")];
const slider = $("brightness");
const panelVoice = document.querySelector(".voice");
let snapshot;
let rendering;
let sending = false;
let closed = false;
let requestHistory = "";
let selectingLevel = false;
let notice = "";

async function api(path, message) {
  const headers = { "X-S03-Token": token };
  const options = { headers, cache: "no-store", signal: AbortSignal.timeout(6500) };
  if (message) {
    headers["Content-Type"] = "application/json";
    options.method = "POST";
    options.body = JSON.stringify(message);
  }
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw Error(result.error || "面板连接异常");
  return result;
}

function indicator(id, info) {
  const el = $(id);
  const connected = !info.error && (info.ready || Object.hasOwn(info, "brightness") || info.pose);
  el.textContent = info.error ? "未就绪" : connected ? "已就绪" : "检查中";
  el.className = "device " + (info.error ? "error" : connected ? "ok" : "");
  el.title = info.error || "";
  return Boolean(connected);
}

function log(entries) {
  const content = JSON.stringify(entries);
  if (content === requestHistory) return;
  requestHistory = content;
  if (!entries.length) return;
  const elements = entries.map((entry) => {
    const item = document.createElement("li");
    const time = document.createElement("time");
    time.textContent = entry.time;
    const source = document.createElement("span");
    source.className = "source";
    source.textContent = entry.source === "voice" ? "语音" : entry.source;
    const text = document.createElement("span");
    text.textContent = entry.text;
    const result = document.createElement("span");
    const failed = ["failed", "arm_motion_unverified"].includes(entry.result);
    result.className = "outcome" + (failed ? " failed" : "");
    result.textContent = entry.error || ({
      lamp_ack: "灯板确认 · " + entry.brightness + "%",
      arm_motion_observed: "机械臂回读已变化",
      arm_motion_unverified: "主控已接收，位移待核对",
    })[entry.result] || "已处理";
    item.append(time, source, text, result);
    return item;
  });
  $("history").replaceChildren(...elements);
  $("recent").textContent = entries[0].time + " 更新";
}

function paint() {
  if (!snapshot) {
    [...moves, ...scenes, ...presets, slider, $("scan"), $("voice-toggle"), $("quit")].forEach((button) => {
      button.disabled = true;
    });
    return;
  }
  const { arm, lamp } = snapshot.devices;
  const lampReady = indicator("lamp-state", lamp);
  const armReady = indicator("arm-state", arm);
  const connection = $("connection");
  connection.classList.toggle("ok", lampReady && armReady);
  connection.lastChild.textContent = lampReady && armReady ? "两台设备已就绪"
    : arm.error || lamp.error ? "设备待检查" : "正在自检";
  const locked = sending || snapshot.busy || closed;
  for (const button of moves) button.disabled = locked || !armReady;
  for (const button of scenes) {
    button.disabled = locked || !lampReady;
    button.setAttribute("aria-pressed", String(lamp.brightness > 0 && lamp.mode === button.dataset.scene));
  }
  const breathing = lamp.brightness > 0 && ["breath", "rainbow"].includes(lamp.mode);
  slider.disabled = locked || !lampReady || breathing;
  for (const button of presets) button.disabled = locked || !lampReady || (breathing && button.dataset.brightness !== "0");
  if (!selectingLevel) {
    slider.value = lamp.brightness ?? 0;
    slider.setAttribute("aria-valuetext", slider.value + "%");
    $("level").textContent = lamp.brightness == null ? "—" : breathing ? "固定节奏" : lamp.brightness + "%";
  }
  $("scan").disabled = locked;
  panelVoice.dataset.phase = snapshot.voice.phase;
  $("voice-status").textContent = snapshot.voice.message;
  const running = ["connecting", "listening", "reconnecting"].includes(snapshot.voice.phase);
  $("voice-toggle").textContent = running ? "停止聆听" : "开始聆听";
  $("voice-toggle").disabled = sending || closed || snapshot.voice.phase === "stopping";
  $("voice-toggle").dataset.enabled = String(running);
  $("quit").disabled = closed;
  const error = notice || [lamp.error, arm.error].filter(Boolean).join(" · ");
  $("notice").textContent = error;
  $("notice").classList.toggle("error", Boolean(error));
  log(snapshot.history);
}

async function refresh() {
  if (rendering || closed) return rendering;
  rendering = (async () => {
    try {
      snapshot = await api("/api/state");
    } catch {
      snapshot = null;
      $("connection").lastChild.textContent = "面板未连接";
      $("connection").classList.remove("ok");
      $("notice").textContent = "重新打开启动快捷方式后可恢复。";
    } finally {
      rendering = null;
      paint();
    }
  })();
  return rendering;
}

async function send(action, value) {
  if (sending || closed) return;
  sending = true;
  notice = "";
  paint();
  try {
    if (rendering) await rendering;
    await api("/api/action", { action, value });
    if (action === "quit") {
      closed = true;
      $("connection").classList.remove("ok");
      $("connection").lastChild.textContent = "测试已退出";
      $("voice-status").textContent = "已退出，关闭此标签页即可";
    }
  } catch (error) {
    notice = error.message;
  } finally {
    sending = false;
    if (!closed) await refresh();
    else {
      document.querySelectorAll("button, input").forEach((element) => { element.disabled = true; });
    }
  }
}

moves.forEach((button) => button.addEventListener("click", () => send("move", button.dataset.move)));
scenes.forEach((button) => button.addEventListener("click", () => send("scene", button.dataset.scene)));
presets.forEach((button) => button.addEventListener("click", () => send("brightness", Number(button.dataset.brightness))));
$("scan").addEventListener("click", () => send("scan"));
$("quit").addEventListener("click", () => send("quit"));
$("voice-toggle").addEventListener("click", (e) => send("voice", e.target.dataset.enabled !== "true"));
slider.addEventListener("input", () => {
  selectingLevel = true;
  slider.setAttribute("aria-valuetext", slider.value + "%");
  $("level").textContent = slider.value + "%";
});
slider.addEventListener("change", () => {
  const value = Number(slider.value);
  selectingLevel = false;
  send("brightness", value);
});
slider.addEventListener("blur", () => { selectingLevel = false; });
document.addEventListener("keydown", (e) => {
  if (e.repeat && (e.key === "Enter" || e.key === " ") && e.target instanceof HTMLButtonElement) {
    e.preventDefault();
  }
});
paint();
refresh();
setInterval(() => { if (!sending) refresh(); }, 500);
