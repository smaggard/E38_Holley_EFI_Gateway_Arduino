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

function updateScenario() {
  const fullSuite = scenario.value === "all";
  get("duration-field").hidden = fullSuite;
  duration.disabled = fullSuite;
  duration.min = scenario.selectedOptions[0].dataset.minimum;
  duration.placeholder = duration.min ? "Default" : "";
  get("scenario-note").hidden = !fullSuite;
  get("stimulus-note").hidden = !fullSuite;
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
