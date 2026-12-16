"use strict";

const get = (id) => document.getElementById(id);
const form = get("bench-settings");
const scenario = get("scenario");
const duration = get("seconds");
const log = get("log-lines");
const consolePane = get("console");
const emptyLog = get("empty-log");
const activeStates = ["running", "stopping"];
const statusLabels = {
  idle: "Ready",
  running: "Running",
  stopping: "Stopping",
  passed: "Passed",
  failed: "Failed",
  error: "Error",
  stopped: "Stopped",
};

let runId = null;
let offset = 0;
let runStatus = "idle";
let selectedFilter = "all";
let failureDetail = false;
let updating = false;
let submitting = false;
let powerPrompt = null;

function updateScenario() {
  const fullSuite = scenario.value === "all";
  const minimum = scenario.selectedOptions[0].dataset.minimum;
  get("duration-field").hidden = !minimum;
  duration.disabled = !minimum;
  duration.min = minimum;
  duration.placeholder = minimum ? "Default" : "";
  get("stimulus-field").hidden = !fullSuite && !minimum;
  get("stimulus-note").hidden = !fullSuite;
  const notes = {
    all: "About 20 minutes plus two gateway power prompts.",
    "distance-to-empty": "Checks Holley Input #7 and the 20-mile reserve.",
    "rolling-mpg": "About 16 minutes plus two gateway power prompts.",
    "rolling-mpg-fresh": "Use a gateway with empty MPG history to check the five-mile startup threshold.",
  };
  const note = get("scenario-note");
  note.textContent = notes[scenario.value] || "";
  note.hidden = note.textContent === "";
}

function setError(message) {
  const error = get("action-error");
  error.textContent = message;
  error.hidden = !message;
}

async function requestSnapshot(url, options) {
  const response = await fetch(url, options);
  if (!response.ok) {
    const result = await response.json().catch(() => ({}));
    throw new Error(result.error || "Bench server returned HTTP " + response.status);
  }
  return response.json();
}

function showButtons() {
  get("start").disabled = submitting || activeStates.includes(runStatus);
  get("stop").disabled = submitting || runStatus !== "running";
  get("confirm-power").disabled = submitting || !powerPrompt || runStatus !== "running";
}

function applyFilter() {
  const failuresOnly = selectedFilter === "failures";
  get("show-all").setAttribute("aria-pressed", String(!failuresOnly));
  get("show-failures").setAttribute("aria-pressed", String(failuresOnly));
  let visible = 0;
  for (const line of log.children) {
    line.hidden = failuresOnly && line.dataset.failure !== "true";
    visible += !line.hidden;
  }
  emptyLog.hidden = visible > 0;
  emptyLog.textContent = failuresOnly ? "No failed checks in this run." :
    (activeStates.includes(runStatus) ? "Waiting for output…" : "Test output will appear here.");
  get("copy").disabled = log.children.length === 0;
}

function appendLines(lines) {
  if (lines.length === 0) {
    return;
  }
  const follow = consolePane.scrollHeight - consolePane.scrollTop - consolePane.clientHeight < 30;
  const fragment = document.createDocumentFragment();
  for (const text of lines) {
    const line = document.createElement("div");
    line.className = "log-line";
    line.textContent = text;
    if (text.startsWith("PASS ")) {
      line.classList.add("pass");
      failureDetail = false;
    } else if (text.startsWith("FAIL ")) {
      line.classList.add("fail");
      failureDetail = true;
    } else if (text.startsWith("     ")) {
      line.classList.add("detail");
    } else {
      failureDetail = /^(SocketCAN error:|gateway_can_bench\.py: error:|Traceback )/.test(text);
      if (failureDetail) {
        line.classList.add("fail");
      } else if (text.startsWith("===") || text === "Regression summary") {
        line.classList.add("heading");
      }
    }
    line.dataset.failure = String(failureDetail);
    fragment.appendChild(line);
  }
  log.appendChild(fragment);
  while (log.children.length > 1501) {
    log.firstElementChild.remove();
  }
  applyFilter();
  if (follow) {
    consolePane.scrollTop = consolePane.scrollHeight;
  }
}

function showRun(run) {
  if ((run.id ?? null) !== runId || run.truncated) {
    log.replaceChildren();
    failureDetail = false;
  }
  runId = run.id ?? null;
  offset = run.next ?? 0;
  runStatus = run.status;
  powerPrompt = run.prompt ?? null;
  get("power-prompt").hidden = !powerPrompt;
  if (powerPrompt) {
    const powerOff = powerPrompt.step === "off";
    get("power-instructions").textContent = powerOff
      ? "Turn the gateway off and leave the Raspberry Pi powered. Confirm while the gateway is still off."
      : "Turn the gateway back on, then confirm to check the restored MPG on CAN.";
    get("confirm-power").textContent = powerOff ? "Gateway is off" : "Gateway is back on";
  }
  get("run-label").textContent = run.label || "No run selected";
  const badge = get("run-status");
  badge.className = "badge " + run.status;
  badge.textContent = statusLabels[run.status];
  badge.title = run.exit_code == null ? "" : "Exit status " + run.exit_code;
  get("elapsed").textContent = run.elapsed == null ? "—" : run.elapsed.toFixed(1) + " s";
  get("passed").textContent = run.passed ?? "—";
  get("failed").textContent = run.failed ?? "—";
  if (run.truncated) {
    appendLines(["[Showing the latest log lines]"]);
  }
  appendLines(run.lines || []);
  applyFilter();
  showButtons();
}

async function refresh() {
  if (updating) {
    return;
  }
  updating = true;
  const indicator = get("connection");
  try {
    const query = new URLSearchParams({offset});
    if (runId !== null) {
      query.set("id", runId);
    }
    showRun(await requestSnapshot("/api/run?" + query));
    indicator.textContent = "Connected";
    indicator.className = "connection online";
  } catch {
    indicator.textContent = "Disconnected";
    indicator.className = "connection offline";
  } finally {
    updating = false;
  }
}

async function poll() {
  await refresh();
  setTimeout(poll, activeStates.includes(runStatus) ? 650 : 1500);
}

async function submitAction(url, data) {
  submitting = true;
  showButtons();
  setError("");
  try {
    await requestSnapshot(url, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(data),
    });
    await refresh();
  } catch (error) {
    setError(error.message);
  } finally {
    submitting = false;
    showButtons();
  }
}

form.addEventListener("submit", (event) => {
  event.preventDefault();
  const settings = {
    scenario: scenario.value,
    gm: get("gm").value.trim(),
    holley: get("holley").value.trim(),
    stimulus_hz: Number(get("stimulus").value),
  };
  if (!duration.disabled && duration.value) {
    settings.seconds = duration.valueAsNumber;
  }
  void submitAction("/api/run", settings);
});

get("stop").addEventListener("click", () => {
  void submitAction("/api/run/" + runId + "/stop", {});
});
get("confirm-power").addEventListener("click", () => {
  if (powerPrompt) {
    void submitAction("/api/run/" + runId + "/confirm-power", {prompt_id: powerPrompt.id});
  }
});
scenario.addEventListener("change", updateScenario);
get("show-all").addEventListener("click", () => {
  selectedFilter = "all";
  applyFilter();
});
get("show-failures").addEventListener("click", () => {
  selectedFilter = "failures";
  applyFilter();
});
get("copy").addEventListener("click", () => {
  const contents = Array.from(log.children, (line) => line.textContent).join("\n") + "\n";
  const url = URL.createObjectURL(new Blob([contents], {type: "text/plain;charset=utf-8"}));
  const link = document.createElement("a");
  link.href = url;
  link.download = "gateway-bench-" + runId + ".txt";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});

updateScenario();
void poll();
