// The logic of the urdf-lint dashboard.
//
// 1. collect the dropped files (or a typed path)
// 2. send them to the local server and ask it to run the checks
// 3. draw the answer: tiles, check list, comparison table, 3D view, downloads
//
// Text from the robot file is always written with textContent, never as
// HTML, so a strange link name cannot inject markup into the page.

import { RobotViewer } from "/static/viewer.js";

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

// Shortcut for document.getElementById
const $ = (id) => document.getElementById(id);
// The secret the server wrote into the page
const TOKEN = document.querySelector('meta[name="lint-token"]').content;
// Status and severity: always an icon plus a word
const STATUS_TEXT = { PASS: "✓ Pass", WARN: "⚠ Warning", FAIL: "✕ Fail", SKIP: "⏭ Skipped" };
const SEVERITY_TEXT = { ERROR: "✕ Error", WARN: "⚠ Warn", INFO: "ℹ Info" };
// The tabs and the check-id prefix that belongs to each
const GROUPS = [
  { key: "general", label: "General" },
  { key: "mujoco", label: "MuJoCo" },
  { key: "gazebo", label: "Gazebo" },
];

// Create an element: el("td", {class: "num"}, "text or child", ...)
function el(tag, attributes = {}, ...children) {
  const node = document.createElement(tag);
  for (const [name, value] of Object.entries(attributes)) {
    if (value === false || value === null || value === undefined) continue;
    node.setAttribute(name, value === true ? "" : value);
  }
  for (const child of children) {
    if (child === null || child === undefined) continue;
    node.append(child instanceof Node ? child : document.createTextNode(String(child)));
  }
  return node;
}

// A coloured status pill
const pill = (status) => el("span", { class: "pill " + status }, STATUS_TEXT[status] || status);

// Talk to the server.  Returns the fetch Response, throws an Error with the server's message.
async function request(path, options = {}) {
  const response = await fetch(path, { ...options, headers: { "X-Lint-Token": TOKEN, ...(options.headers || {}) } });
  if (!response.ok) {
    let message = "request failed (" + response.status + ")";
    try { message = (await response.json()).error || message; } catch (error) { /* not JSON */ }
    throw new Error(message);
  }
  return response;
}

// Number with unit, or a dash when the value is missing
const number = (value, digits, unit) => (value === null || value === undefined ? "–" : value.toFixed(digits) + (unit ? " " + unit : ""));

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

const state = {
  files: [],        // dropped files waiting for upload: {file, path}
  session: null,    // upload id on the server, kept so a second run needs no new upload
  result: null,     // the last answer of the server
  group: "general", // the open tab
  viewer: null,     // the 3D viewer (created on first use)
  linkOf: {},       // link or joint name -> link name, for clicking on findings
};

function showError(message) {
  $("error").textContent = message || "";
  $("error").hidden = !message;
}

function setBusy(text) {
  $("busy").hidden = !text;
  $("busy-text").textContent = text || "";
}

// ---------------------------------------------------------------------------
// Collecting files
// ---------------------------------------------------------------------------

// Remember new files and forget the old upload
function setFiles(files) {
  state.files = files;
  state.session = null;
  $("candidate-field").hidden = true;
  $("path-input").value = "";
  showError("");
  if (!files.length) { $("drop-status").textContent = ""; return; }
  const megabytes = files.reduce((sum, entry) => sum + entry.file.size, 0) / 1e6;
  $("drop-status").textContent = files.length === 1
    ? files[0].path + " (" + megabytes.toFixed(1) + " MB)"
    : files.length + " files (" + megabytes.toFixed(1) + " MB), first: " + files[0].path;
}

// Read a dropped folder with all its sub folders
async function readEntry(entry, prefix, out) {
  if (entry.isFile) {
    const file = await new Promise((resolve, reject) => entry.file(resolve, reject));
    out.push({ file, path: prefix + entry.name });
  } else if (entry.isDirectory) {
    const reader = entry.createReader();
    // readEntries hands out the content in portions; an empty portion means "done"
    for (;;) {
      const portion = await new Promise((resolve, reject) => reader.readEntries(resolve, reject));
      if (!portion.length) break;
      for (const child of portion) await readEntry(child, prefix + entry.name + "/", out);
    }
  }
}

async function onDrop(event) {
  event.preventDefault();
  $("dropzone").classList.remove("over");
  // Take the entries now: the browser forgets them after the first await
  const entries = [...event.dataTransfer.items].map((item) => item.webkitGetAsEntry && item.webkitGetAsEntry()).filter(Boolean);
  const files = [];
  try {
    for (const entry of entries) await readEntry(entry, "", files);
  } catch (error) {
    return showError("Could not read the dropped files: " + error.message);
  }
  setFiles(files);
}

function wireInputs() {
  const zone = $("dropzone");
  // Highlight the zone while something is dragged over it
  zone.addEventListener("dragover", (event) => { event.preventDefault(); zone.classList.add("over"); });
  zone.addEventListener("dragleave", () => zone.classList.remove("over"));
  zone.addEventListener("drop", onDrop);
  // Dropping next to the zone must not make the browser open the file
  window.addEventListener("dragover", (event) => event.preventDefault());
  window.addEventListener("drop", (event) => event.preventDefault());
  // Keyboard: Enter or Space on the zone opens the file dialog
  zone.addEventListener("keydown", (event) => {
    if (event.target === zone && (event.key === "Enter" || event.key === " ")) { event.preventDefault(); $("file-input").click(); }
  });
  $("pick-files").addEventListener("click", () => $("file-input").click());
  $("pick-folder").addEventListener("click", () => $("folder-input").click());
  // Files from the dialogs; a folder dialog gives each file its relative path
  const fromInput = (input) => setFiles([...input.files].map((file) => ({ file, path: file.webkitRelativePath || file.name })));
  $("file-input").addEventListener("change", (event) => fromInput(event.target));
  $("folder-input").addEventListener("change", (event) => fromInput(event.target));
  // Typing a path replaces dropped files
  $("path-input").addEventListener("input", () => {
    if (!$("path-input").value) return;
    state.files = []; state.session = null;
    $("drop-status").textContent = ""; $("candidate-field").hidden = true;
  });
  $("path-input").addEventListener("keydown", (event) => { if (event.key === "Enter") analyze(); });
  $("analyze").addEventListener("click", () => analyze());
  // Picking one of several robot files starts the analysis right away
  $("candidate-select").addEventListener("change", () => analyze());
}

// ---------------------------------------------------------------------------
// Running the analysis
// ---------------------------------------------------------------------------

async function analyze() {
  showError("");
  const body = { targets: ["mujoco", "gazebo"].filter((target) => $("target-" + target).checked) };
  try {
    if (state.files.length || state.session) {
      // Upload once; later runs (other simulators, other file) reuse the upload
      if (!state.session) {
        const session = (await (await request("/api/session", { method: "POST" })).json()).session;
        let done = 0;
        for (const entry of state.files) {
          setBusy("Uploading " + ++done + " of " + state.files.length + "…");
          await request("/api/session/" + session + "/file?path=" + encodeURIComponent(entry.path), { method: "PUT", body: entry.file });
        }
        state.session = session;
      }
      body.session = state.session;
      if (!$("candidate-field").hidden) body.file = $("candidate-select").value;
    } else if ($("path-input").value.trim()) {
      body.path = $("path-input").value.trim();
      if (!$("candidate-field").hidden) body.file = $("candidate-select").value;
    } else {
      return showError("Drop a robot file first, or type a path.");
    }
    setBusy(body.targets.length ? "Running the checks and loading the robot into " + body.targets.join(" and ") + "…" : "Running the checks…");
    const answer = await (await request("/api/analyze", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
    })).json();
    // Several robot files: let the user pick, then run again
    if (answer.candidates) {
      const select = $("candidate-select");
      select.replaceChildren(...answer.candidates.map((name) => el("option", { value: name }, name)));
      $("candidate-field").hidden = false;
      setBusy("");
      return analyze();
    }
    state.result = answer;
    await render();
  } catch (error) {
    showError(error.message);
  } finally {
    setBusy("");
  }
}

// ---------------------------------------------------------------------------
// Drawing the results
// ---------------------------------------------------------------------------

// Which tab a check belongs to
const groupOf = (check) => (check.id.startsWith("mujoco.") ? "mujoco" : check.id.startsWith("gazebo.") ? "gazebo" : "general");

// The worst status of a list of checks
function worstStatus(checks) {
  for (const status of ["FAIL", "WARN", "PASS"]) if (checks.some((check) => check.status === status)) return status;
  return "SKIP";
}

function renderTiles() {
  const { report, scope } = state.result;
  const tile = (label, value, note) => el("div", { class: "tile" },
    el("div", { class: "tile-label" }, label), el("div", { class: "tile-value" }, value), el("div", { class: "tile-note" }, note || ""));
  const reach = report.reach;
  $("tiles").replaceChildren(
    tile("Result", pill(report.status), report.path),
    tile("Errors", report.errors, "must be fixed"),
    tile("Warnings", report.warnings, "worth a look"),
    tile("Robot", report.robot || "–", scope ? scope.moving_joints + " moving joints · " + (scope.in_scope ? "tested robot type" : "⚠ outside the tested robot type") : ""),
    tile("Reach", reach ? number(reach.max_reach, 2, "m") : "–", reach ? "to " + reach.tip : "not computed"),
    tile("Total mass", number(report.total_mass, 2, "kg"), "as written in the URDF"),
    tile("IK round trip", report.ik_success_rate === null || report.ik_success_rate === undefined ? "–" : Math.round(report.ik_success_rate * 100) + " %", "of reachable test poses solved"),
  );
}

function renderTabs() {
  const checks = state.result.report.checks;
  const tabs = GROUPS.map((group) => ({ ...group, checks: checks.filter((check) => groupOf(check) === group.key) })).filter((group) => group.checks.length);
  if (!tabs.some((tab) => tab.key === state.group)) state.group = tabs[0].key;
  $("tabs").replaceChildren(...tabs.map((tab) => {
    const button = el("button", { class: "tab", role: "tab", type: "button", "aria-selected": String(tab.key === state.group) }, tab.label, pill(worstStatus(tab.checks)));
    button.addEventListener("click", () => { state.group = tab.key; renderTabs(); });
    return button;
  }));
  renderChecks(tabs.find((tab) => tab.key === state.group).checks);
}

function renderChecks(checks) {
  $("checks").replaceChildren(...checks.map((check) => {
    // Problems are open from the start, passed checks are folded
    const details = el("details", { class: "check", open: check.status === "FAIL" || check.status === "WARN" },
      el("summary", {}, pill(check.status), el("span", { class: "title" }, check.title)));
    if (!check.findings.length) {
      details.append(el("p", { class: "nothing" }, check.status === "SKIP" ? "Not run on this computer or for this file." : "Nothing to report."));
      return details;
    }
    details.append(el("ul", { class: "findings" }, ...check.findings.map((finding) => {
      const text = el("div", { class: "message" });
      if (finding.subject) {
        // A subject that belongs to a link can be clicked to mark it in the 3D view
        const link = finding.subject.split(/,\s*|\s*<->\s*/).map((name) => state.linkOf[name]).find(Boolean);
        if (link) {
          const button = el("button", { class: "link subject", type: "button", title: "Show in the 3D view" }, finding.subject);
          button.addEventListener("click", () => state.viewer && state.viewer.select(link));
          text.append(button, ": ");
        } else {
          text.append(el("span", { class: "subject" }, finding.subject), ": ");
        }
      }
      text.append(finding.message);
      return el("li", { class: "finding" }, el("span", { class: "sev " + finding.severity }, SEVERITY_TEXT[finding.severity] || finding.severity), text);
    })));
    return details;
  }));
}

// One table cell: main text, optional small detail line, optional marker class
function cell(text, detail, mark) {
  const main = mark ? el("span", { class: mark }, text) : text;
  return el("td", {}, main, detail ? el("span", { class: "detail" }, detail) : null);
}

function renderCompare() {
  const { simulators, targets, report } = state.result;
  const { urdf, mujoco, gazebo } = simulators;
  const table = $("compare");
  if (!urdf || !targets.length) {
    table.replaceChildren(el("tr", {}, el("td", {}, urdf ? "Tick MuJoCo or Gazebo and analyze again to see the comparison." : "The file could not be loaded.")));
    $("mass-section").hidden = true;
    return;
  }
  const check = (id) => report.checks.find((entry) => entry.id === id) || { status: "SKIP", findings: [] };
  const notTested = () => cell("Not tested", "live test skipped");
  const differs = (value) => value !== null && value !== undefined && Math.abs(value - (urdf.mass || 0)) > 1e-3;
  // Each row: label, URDF cell, MuJoCo cell, Gazebo cell
  const rows = [];
  const mjLive = mujoco && mujoco.loaded !== undefined;
  const gzLive = gazebo && gazebo.links !== undefined;
  rows.push(["Loads", cell("–"),
    !mjLive ? notTested() : mujoco.loaded ? cell("✓ Loads", "with mesh paths made absolute") : cell("✕ Refused", (check("mujoco.load").findings[0] || {}).message, "bad"),
    !gzLive ? notTested() : !gazebo.links.length ? cell("✕ Empty model", "every link was deleted", "bad")
      : gazebo.valid === false ? cell("✕ Invalid model", (check("gazebo.valid").findings[0] || {}).message, "bad") : cell("✓ Converts")]);
  rows.push(["Base", cell(urdf.root, "root link"),
    cell("Fixed to the world", "always, for any root link"),
    urdf.root === "world" ? cell("Fixed to the world") : cell("⚠ Free body", "not bolted down: root is not 'world'", "differs")]);
  rows.push(["Links", cell(urdf.links + " links"),
    !mjLive || !mujoco.loaded ? cell("–") : cell(mujoco.bodies.length + " moving bodies", mujoco.merged_links.length ? "merged away: " + mujoco.merged_links.join(", ") : ""),
    !gzLive ? cell("–") : cell(gazebo.links.length + " links", [gazebo.frames.length ? "now frames: " + gazebo.frames.join(", ") : "", gazebo.dropped.length ? "deleted: " + gazebo.dropped.join(", ") : ""].filter(Boolean).join(" · "), gazebo.dropped.length ? "bad" : null)]);
  rows.push(["Total mass", cell(number(urdf.mass, 2, "kg")),
    !mjLive || !mujoco.loaded ? cell("–") : cell((differs(mujoco.mass) ? "⚠ " : "") + number(mujoco.mass, 2, "kg"), differs(mujoco.mass) ? "see the table below" : "", differs(mujoco.mass) ? "differs" : null),
    !gzLive ? cell("–") : cell((differs(gazebo.mass_sdf) ? "⚠ " : "") + number(gazebo.mass_sdf, 2, "kg"), "", differs(gazebo.mass_sdf) ? "differs" : null)]);
  rows.push(["Moving joints", cell(urdf.moving_joints),
    !mjLive || !mujoco.loaded ? cell("–") : cell(mujoco.joints, mujoco.actuators + " actuators: joints are passive until you add some"),
    !gzLive ? cell("–") : cell(gazebo.joints.length + " joints kept", "counts fixed joints to the world too")]);
  rows.push(["Contacts at start", cell("–"),
    !mjLive || !mujoco.loaded ? cell("–") : mujoco.contacts.length
      ? cell("⚠ " + mujoco.contacts.length + " touching pair(s)", mujoco.contacts.map((pair) => pair.a + " ↔ " + pair.b).join(", "), "differs") : cell("✓ None"),
    cell("–", "not measured")]);
  const simCell = (id, okText) => {
    const status = check(id).status;
    if (status === "PASS") return cell("✓ " + okText);
    if (status === "SKIP") return cell("Not run");
    return cell("✕ Problems", (check(id).findings[0] || {}).message, "bad");
  };
  rows.push(["Short simulation", cell("–"),
    simCell("mujoco.step", "1000 steps, stable"), simCell("gazebo.sim", "1000 steps, no errors")]);
  // Only the columns of the chosen simulators are shown
  const use = [true, true, targets.includes("mujoco"), targets.includes("gazebo")];
  const head = ["", "URDF file", "MuJoCo", "Gazebo"];
  table.replaceChildren(
    el("thead", {}, el("tr", {}, ...head.filter((_, index) => use[index]).map((text) => el("th", {}, text)))),
    el("tbody", {}, ...rows.map((row) => el("tr", {}, ...[el("th", {}, row[0]), ...row.slice(1)].filter((_, index) => use[index])))),
  );
  // --- mass per body -----------------------------------------------------------
  const massRows = (mujoco && mujoco.mass_table) || [];
  // The table only makes sense when MuJoCo really loaded the robot
  $("mass-section").hidden = !massRows.length || !mujoco.loaded;
  $("mass-table").replaceChildren(
    el("thead", {}, el("tr", {}, ...["Body", "URDF links in it", "URDF", "MuJoCo", ""].map((text) => el("th", { class: text === "URDF" || text === "MuJoCo" ? "num" : null }, text)))),
    el("tbody", {}, ...massRows.map((row) => {
      const changed = row.mujoco !== null && Math.abs(row.mujoco - row.urdf) > 1e-3;
      return el("tr", {},
        el("td", {}, row.body), el("td", {}, row.links.join(", ")),
        el("td", { class: "num" }, number(row.urdf, 3, "kg")),
        el("td", { class: "num" }, changed ? el("span", { class: "differs" }, "⚠ " + number(row.mujoco, 3, "kg")) : number(row.mujoco, 3, "kg")),
        el("td", {}, row.note || (changed && row.urdf === 0 ? "invented from the collision shape" : "")));
    })),
  );
}

// Download a file through fetch, so the secret token stays out of the address bar
async function download(kind, note) {
  note.textContent = "";
  try {
    const response = await request("/api/result/" + state.result.id + "/export/" + kind);
    const name = (response.headers.get("Content-Disposition") || "").match(/filename="(.+)"/);
    const link = el("a", { href: URL.createObjectURL(await response.blob()), download: name ? name[1] : "export" });
    link.click();
    URL.revokeObjectURL(link.href);
  } catch (error) {
    note.textContent = "✕ " + error.message;
  }
}

function renderExports() {
  const { targets, simulators } = state.result;
  const items = [];
  // why: a reason the export is impossible (then the button is disabled)
  const add = (kind, label, help, why) => {
    const note = el("small", {}, why || help);
    const button = el("button", { type: "button", disabled: Boolean(why) }, label);
    button.addEventListener("click", () => download(kind, note));
    items.push(el("div", { class: "export" }, button, note));
  };
  if (targets.includes("mujoco")) {
    const mujoco = simulators.mujoco || {};
    add("mujoco", "MuJoCo model (.zip)", "MJCF + meshes + notes, re-loaded in MuJoCo as a test",
      mujoco.loaded === false ? "✕ MuJoCo refuses this robot, see the MuJoCo tab" : mujoco.loaded === undefined ? "✕ live test did not run" : "");
  }
  if (targets.includes("gazebo")) {
    const gazebo = simulators.gazebo || {};
    add("gazebo", "Gazebo model (.zip)", "SDF + notes",
      gazebo.links === undefined ? "✕ live test did not run" : !gazebo.links.length ? "✕ the converted model is empty, see the Gazebo tab"
        : gazebo.valid === false ? "✕ Gazebo's validator rejects the converted model, see the Gazebo tab" : "");
  }
  add("json", "Report (JSON)", "all findings, for scripts");
  add("markdown", "Report (Markdown)", "all findings, for a pull request or a wiki");
  $("exports").replaceChildren(...items);
}

async function renderViewer() {
  const message = $("viewer-message");
  $("sliders").replaceChildren();
  if (!state.viewer) state.viewer = new RobotViewer($("viewer"));
  state.linkOf = {};
  if (!state.result.has_scene) {
    state.viewer.clear();
    message.textContent = "No 3D view: the file could not be loaded.";
    return;
  }
  message.textContent = "Loading the 3D view…";
  const base = "/api/result/" + state.result.id;
  const scene = await (await request(base + "/scene")).json();
  await state.viewer.load(scene, async (index) => (await request(base + "/mesh/" + index)).arrayBuffer());
  message.textContent = scene.links.some((link) => link.visual !== null || link.collision !== null) ? "" : "This robot has no shapes that could be loaded.";
  // Findings name links or joints; a joint is shown on the link it moves
  for (const link of scene.links) state.linkOf[link.name] = link.name;
  for (const joint of scene.joints) state.linkOf[joint.name] = joint.child;
  // One slider per moving joint (joints that mimic another one follow by themselves)
  const sliders = [];
  for (const joint of scene.joints.filter((entry) => entry.movable && !entry.mimic)) {
    const prismatic = joint.type === "prismatic";
    // Show degrees for turning joints and millimetres for sliding joints
    const show = (value) => {
      const text = (prismatic ? value * 1000 : value * 180 / Math.PI).toFixed(0);
      // Rounding a tiny negative number gives "-0": show a plain 0
      return (text === "-0" ? "0" : text) + (prismatic ? " mm" : "°");
    };
    // Start at zero when the limits allow it, otherwise at the nearest limit
    const start = Math.min(Math.max(0, joint.lower), joint.upper);
    const input = el("input", { type: "range", min: joint.lower, max: joint.upper, step: (joint.upper - joint.lower) / 400, value: start, "aria-label": joint.name });
    const value = el("span", { class: "value" }, show(start));
    const apply = () => { state.viewer.setJoint(joint.name, Number(input.value)); value.textContent = show(Number(input.value)); };
    input.addEventListener("input", apply);
    sliders.push({ input, start, apply });
    $("sliders").append(el("div", { class: "slider-row" }, el("span", { class: "name", title: joint.name }, joint.name), input, value));
    apply();
  }
  $("reset-pose").onclick = () => sliders.forEach((slider) => { slider.input.value = slider.start; slider.apply(); });
  state.viewer.setReachVisible($("show-reach").checked);
  state.viewer.fitCamera();
}

async function render() {
  $("results").hidden = false;
  renderTiles();
  renderCompare();
  renderExports();
  // The viewer first fills state.linkOf, which the check list uses for its links
  await renderViewer();
  renderTabs();
  $("tiles").scrollIntoView({ behavior: "smooth", block: "start" });
}

// ---------------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------------

async function start() {
  wireInputs();
  // Viewer controls
  document.querySelectorAll('input[name="shape"]').forEach((radio) =>
    radio.addEventListener("change", () => state.viewer && state.viewer.setShape(radio.value)));
  $("show-reach").addEventListener("change", (event) => state.viewer && state.viewer.setReachVisible(event.target.checked));
  // Ask the server which simulators it has and which examples exist
  try {
    const info = await (await request("/api/info")).json();
    for (const [target, status] of Object.entries(info.targets)) {
      $("note-" + target).textContent = status.available ? "· live test ready" : "· " + status.note;
    }
    if (info.examples.length) {
      $("examples").append("or try: ", ...info.examples.flatMap((example, index) => {
        const button = el("button", { class: "link", type: "button" }, example.name);
        button.addEventListener("click", () => { setFiles([]); $("path-input").value = example.path; analyze(); });
        return index ? [", ", button] : [button];
      }));
    }
  } catch (error) {
    showError(error.message);
  }
}

start();
