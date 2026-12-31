// Scene viewer, builder and checker: render a lazydash.scene/1 file, change it with the mouse
// (builder.js) or as JSON, watch the file on disk, run the checks in common/checks.js. The JSON
// text in the editor is the scene; everything else follows from it.
import * as THREE from "three";
import { $, h, debounce, flash, initTheme, launcher, fileInput, dropFiles, fileSelect, fetchText,
  repoUrl, saveScene, query, setQuery, splitter, showTip, hideTip, clamp } from "./common/util.js";
import { createView, obstacleGroup, boxGroup, boundsLines, blockMesh, goalMesh, regionMesh, armTemplates, makeArm,
  armSpheres, handSpheres, setJoints, rpyQuaternion, vec, marker, clearGroup } from "./common/view3d.js";
import { checkScene, DEFAULT_PARAMS, ROBOT_JOINTS, robotType } from "./common/checks.js";
import { newScene, example, EXAMPLES, extent, samePart } from "./common/build.js";
import { createBuilder } from "./builder.js";

initTheme($("theme"));
const view = createView($("view"));
const mark = marker(view);
view.scene.add(mark.group);
const content = new THREE.Group();
view.scene.add(content);

let doc = null, valid = false, readable = false, source = null, gen = 0, framed = false, selected = null, watchTimer = null;
const opts = { model: "mesh", scenery: "primitives" };
const editor = $("editor"), status = $("status");
const builder = createBuilder(view, {
  content,
  get doc() { return doc; },
  get usable() { return valid && readable; },
  get selected() { return selected?.ref || null; },
  set selected(ref) { selected = ref && { ref }; },
  state: () => ({ text: editor.value, source }),
  restore(s) {
    if (s.source !== source) framed = false;
    source = s.source;
    showSource();
    this.write(s.text);
  },
  write(text) { editor.value = text; update(); },
  select: ref => (ref ? highlight(ref) : deselect()),
  mark: (ref, by) => showMark(ref, null, by),
}, $("build"));

/* ---------- loading ---------- */
// `source` is the scene's file: name, disk (the text in it), names (those it gave the scene) and, where Save can
// write it, its path in the repository or the handle from the browser's dialog. A new scene is `fresh` (the example
// it is from, or true): it has no file yet. The steps of Undo share one source, so they know when it has been saved.
const stem = file => file.split("/").pop().replace(/\.json$/i, "");
const lf = text => text.replace(/\r\n?/g, "\n"); // a textarea holds LF only
function openText(text, src) {
  if (doc) builder.remember();
  text = lf(text);
  source = { ...src, disk: text, names: new Set([stem(src.path || src.name)]) };
  framed = false;
  selected = null;
  editor.value = text;
  $("hint").hidden = true;
  $("save").disabled = $("saveAs").disabled = false;
  showSource();
  update();
}
function showSource() {
  const name = source.fresh ? "New scene, not saved yet" : source.path || source.name;
  $("file").textContent = name;
  $("file").title = name;
  $("watch").disabled = !source.path;
  if (!source.path) setWatch(false);
  $("pick").value = source.path || "";
  if ($("pick").selectedIndex < 0) $("pick").value = ""; // not in the list
  setQuery("file", source.path || null);
  setQuery("new", source.fresh === true ? "1" : source.fresh || null);
}
/** A new scene, or the example of this name. */
function openNew(name) {
  const known = Object.hasOwn(EXAMPLES, name), scene = known ? example(name) : newScene();
  openText(JSON.stringify(scene, null, 1) + "\n", { name: `${scene.name}.json`, fresh: known ? name : true });
  setSeg("scenery", "boxes");
  showTab("build");
}
async function openPath(path) {
  try { openText(await fetchText(path), { path }); }
  catch (e) { flash(`Could not open ${path}: ${e.message}`); }
}
fileInput($("open"), ".json,application/json", async f => openText(await f.text(), { name: f.name }));
dropFiles(async f => openText(await f.text(), { name: f.name }));
$("new").addEventListener("click", () => openNew());
$("newHint").addEventListener("click", () => openNew());
$("example").append(...Object.entries(EXAMPLES).map(([name, [label]]) => h("option", { value: name }, label)));
$("example").addEventListener("change", () => { openNew($("example").value); $("example").value = ""; });
addEventListener("beforeunload", ev => { if (doc && editor.value !== source?.disk) ev.preventDefault(); });

/* ---------- editing ---------- */
function parseError(e, text) {
  const m = e.message;
  let pos = null, line, col;
  const lc = m.match(/line (\d+) column (\d+)/);
  const p = m.match(/position (\d+)/);
  if (lc) { line = +lc[1]; col = +lc[2]; }
  if (p) pos = +p[1];
  if (pos != null && !lc) {
    const before = text.slice(0, pos).split("\n");
    line = before.length; col = before[before.length - 1].length + 1;
  }
  if (pos == null && lc) pos = text.split("\n").slice(0, line - 1).reduce((s, l) => s + l.length + 1, 0) + col - 1;
  const msg = m.replace(/^JSON\.parse: /, "").replace(/ in JSON at position \d+.*$/, "").replace(/ at line \d+ column \d+.*$/, "");
  return { pos, text: line ? `Line ${line}, column ${col}: ${msg}` : msg };
}
function update() {
  const text = editor.value;
  let parsed;
  try { parsed = JSON.parse(text); }
  catch (e) {
    const pe = parseError(e, text);
    status.textContent = pe.text;
    status.className = "bad";
    status.title = "Show in the editor";
    status.onclick = () => { showTab("json"); if (pe.pos != null) select(pe.pos, pe.pos + 1); };
    valid = false;
    $("solve").hidden = true;
    builder.refresh();
    return;
  }
  const same = text === source?.disk;
  status.textContent = !same ? "Valid, edited" : source.fresh ? "Valid" : "Valid, as on disk";
  status.className = "";
  status.title = "";
  status.onclick = null;
  doc = parsed;
  valid = true;
  // the command that solves the file, while the page shows what is in it
  $("solve").hidden = !same || source.fresh;
  if (!$("solve").hidden) {
    const path = source.path || `path/to/${source.name}`, grasps = doc?.lazydash?.grasps;
    // grasps without an approach, as in the scenes of the SMART paper, are only for that planner
    const smart = Array.isArray(grasps) && grasps.length && grasps.every(g => !g?.approach_translation);
    $("command").textContent = `./build/${smart ? "smart" : "lazydash"}_solve ${quote(path)} --out ${quote("results/" + path.split("/").pop())}`;
    $("folder").hidden = !!source.path;
  }
  render();
  builder.refresh();
}
const quote = path => (/^[\w./-]+$/.test(path) ? path : `'${path}'`);
editor.addEventListener("input", debounce(update, 300));
editor.addEventListener("keydown", e => {
  if (e.key === "Tab" && !e.shiftKey) { e.preventDefault(); editor.setRangeText("  ", editor.selectionStart, editor.selectionEnd, "end"); }
});
function select(from, to) {
  editor.focus();
  editor.setSelectionRange(from, to);
  const lineH = parseFloat(getComputedStyle(editor).lineHeight) || 18;
  const line = editor.value.slice(0, from).split("\n").length - 1;
  editor.scrollTop = Math.max(0, line * lineH - editor.clientHeight / 3);
}

/* ---------- rendering ---------- */
const num = v => typeof v === "number" && Number.isFinite(v);
const v3 = a => Array.isArray(a) && a.length === 3 && a.every(num);
async function render() {
  const my = ++gen;
  clearGroup(content);
  const d = doc;
  if (!d || typeof d !== "object") return runChecks();
  const ld = d.lazydash || {};
  const frame = [];
  if (v3(d.environment?.min) && v3(d.environment?.max)) content.add(boundsLines(view, d.environment));
  const obstacles = (Array.isArray(d.obstacles) ? d.obstacles : []).map(o =>
    (v3(o?.center) && num(o?.radius) && (o.type === "sphere" || (v3(o.axis) && num(o.half_height))) ? o : null));
  const hasBoxes = Array.isArray(ld.approximations) && ld.approximations.some(a => a?.box) && ld.approximations.every(a => a && (!a.box || (v3(a.box.min) && v3(a.box.max))));
  $("scenery").querySelector('[data-v="boxes"]').disabled = !hasBoxes;
  const scenery = opts.scenery === "boxes" && !hasBoxes ? "primitives" : opts.scenery;
  if (scenery === "primitives") content.add(obstacleGroup(view, obstacles));
  else if (scenery === "boxes") content.add(boxGroup(view, ld.approximations, obstacles));
  (Array.isArray(ld.placement_regions) ? ld.placement_regions : []).forEach((r, i) => {
    if (!v3(r?.min) || !v3(r?.max)) return;
    const m = regionMesh(view, r);
    m.userData.pick = { label: `parking spot ${i}${r.object != null ? ` (object ${r.object})` : ""}`, ref: { kind: "region", index: i } };
    content.add(m);
    frame.push(r.min, r.max);
  });
  (Array.isArray(ld.objects) ? ld.objects : []).forEach((o, i) => {
    const size = v3(o?.shape?.size) ? o.shape.size : [0.038, 0.038, 0.038];
    if (v3(o?.start?.position)) {
      const m = blockMesh(i, size);
      m.position.copy(vec(o.start.position));
      m.quaternion.copy(rpyQuaternion(v3(o.start.rpy) ? o.start.rpy : undefined));
      m.userData.pick = { label: `${o.name} start`, ref: { kind: "object", index: i } };
      content.add(m);
      frame.push(o.start.position);
    }
    (Array.isArray(o?.goals) ? o.goals : []).forEach((g, k) => {
      if (!v3(g?.position)) return;
      const m = goalMesh(i, size);
      m.position.copy(vec(g.position));
      m.quaternion.copy(rpyQuaternion(v3(g.rpy) ? g.rpy : undefined));
      m.userData.pick = { label: `${o.name} goal ${k}`, ref: { kind: "goal", index: i, goal: k } };
      content.add(m);
      frame.push(g.position);
    });
  });
  const robots = (Array.isArray(d.robots) ? d.robots : []).filter(r => v3(r?.base?.position));
  for (const r of robots) {
    const b = r.base.position;
    for (const dx of [-0.6, 0.6]) for (const dy of [-0.6, 0.6]) frame.push([b[0] + dx, b[1] + dy, b[2]], [b[0] + dx, b[1] + dy, b[2] + 0.9]);
  }
  if (!framed && frame.length) { view.frame(frame); framed = true; }
  runChecks();
  if (selected) showMark(selected.ref, selected.pos); else mark.hide();
  view.requestRender();
  if (!robots.length) return;
  if (robots.some(r => !sphereArms[robotType(r.type)]))
    armTemplates(robots.map(r => r.type), "spheres").then(t => { Object.assign(sphereArms, t); runChecks(); }, () => { /* checked without */ });
  let templates;
  try { templates = await armTemplates(robots.map(r => r.type), opts.model); }
  catch (e) { return flash(`Arm model did not load: ${e.message}`); }
  if (my !== gen) return;
  const failed = Object.values(templates).flatMap(t => t.failedMeshes || []).length;
  if (failed) flash(`${failed} arm meshes did not load.`);
  (Array.isArray(d.robots) ? d.robots : []).forEach((r, i) => {
    if (!v3(r?.base?.position)) return;
    const q = Array.isArray(r.base.quaternion_xyzw) && r.base.quaternion_xyzw.length === 4 ? r.base.quaternion_xyzw : undefined;
    const type = robotType(r.type);
    const arm = makeArm(view, templates[type], opts.model, { position: r.base.position, quaternion_xyzw: q },
      `${r.name ?? "robot " + i} (base ${r.base.position.map(v => +v.toFixed(3)).join(", ")})`);
    arm.userData.pick.ref.index = i;
    if (Array.isArray(r.start)) setJoints(arm, ROBOT_JOINTS[type], r.start.map(Number));
    content.add(arm);
  });
  view.requestRender();
}

/* ---------- checks and highlighting ---------- */
const sphereArms = {}, spheres = new Map(); // the arm models of collision spheres by type, and lists taken from them
const once = (key, type, make) => {
  if (!sphereArms[type]) return []; // not loaded yet
  if (!spheres.has(key)) spheres.set(key, make(sphereArms[type]));
  return spheres.get(key);
};
const model = {
  body: (type, q) => once(`${type} ${q}`, type, arm => armSpheres(arm, type, q)),
  hand: () => once("hand", "ur5e_hande", handSpheres),
};
function runChecks() {
  const list = $("checks");
  const found = doc === null ? [] : checkScene(doc, model);
  readable = doc !== null && !found.some(f => f.unreadable);
  if (builder.on && selected?.ref) { selected.ref = builder.part(selected.ref); if (!selected.ref) selected = null; } // gone, as after Undo
  const errors = found.filter(f => f.severity === "error").length, warnings = found.length - errors;
  $("summary").textContent = doc ? (found.length ? `${errors} errors, ${warnings} warnings` : "") : "";
  list.replaceChildren(...(found.length ? found.map(f => h("li", {}, h("button", {
    type: "button", title: f.ref ? "Show in the view and the editor" : null,
    "aria-current": selected && samePart(selected.ref, builder.part(f.ref)) ? "true" : null,
    onclick: ev => { highlight(f.ref, f.pos, true); markCurrent(ev.currentTarget); },
  }, h("span", { class: `dot ${f.severity}`, "aria-label": f.severity }), h("span", {}, f.text))))
    : [h("li", { class: "ok" }, doc ? "No problems found." : "")]));
}
function markCurrent(btn) {
  for (const b of $("checks").querySelectorAll("button")) b.setAttribute("aria-current", b === btn ? "true" : "false");
}

/** Where an item is, and the editor text that names it. */
function locate(ref) {
  const d = doc, ld = d?.lazydash || {};
  if (!ref) return null;
  if (ref.kind === "object" || ref.kind === "goal") {
    const o = ld.objects?.[ref.index];
    if (!o) return null;
    const goals = (o.goals || []).filter(g => v3(g?.position)).map(g => g.position);
    const pos = ref.kind === "goal" ? o.goals?.[ref.goal]?.position : o.start?.position;
    const links = v3(o.start?.position) ? (ref.kind === "goal" ? [o.start.position] : goals) : [];
    return { pos, r: 0.06, links, name: o.name };
  }
  if (ref.kind === "robot") {
    const r = d.robots?.[ref.index];
    const range = num(ld.params?.robot_range) ? ld.params.robot_range : DEFAULT_PARAMS.robot_range;
    return r && { pos: r.base?.position, r: 0.12, reach: range, name: r.name };
  }
  if (ref.kind === "obstacle") {
    const o = d.obstacles?.[ref.index];
    return o && { pos: o.center, r: Math.min(0.3, (o.radius || 0.05) + 0.02), id: o.id };
  }
  if (ref.kind === "box") {
    const a = ld.approximations?.[ref.index];
    return a?.box && { pos: a.box.min.map((v, k) => (v + a.box.max[k]) / 2), box: [a.box.min, a.box.max], label: a.label };
  }
  if (ref.kind === "region") {
    const r = ld.placement_regions?.[ref.index];
    return r && { pos: r.min.map((v, k) => (v + r.max[k]) / 2), r: 0.06 + Math.hypot(...r.min.map((v, k) => r.max[k] - v)) / 2 };
  }
  return null;
}
/** The outline of a part in the builder: just outside of it, and up an arm's foot. */
function around(ref) {
  const [lo, hi] = extent(doc, ref), gap = ref.kind === "box" || ref.kind === "obstacle" ? 0 : 0.008;
  return [lo.map(v => v - gap), hi.map((v, k) => v + (ref.kind === "robot" && k === 2 ? 0.15 : gap))];
}
/** Outline a part, or a position if there is none, moved `by` as much. */
function showMark(ref, pos, by = [0, 0, 0]) {
  const at = locate(ref), p = (at && v3(at.pos) ? at.pos : null) || (v3(pos) ? pos : null), to = q => q.map((v, k) => v + by[k]);
  if (p) mark.show(to(p), at?.r ?? 0.06, builder.on ? 0 : at?.reach, at?.links, (builder.on && ref ? around(ref) : at?.box)?.map(to)); else mark.hide();
  return p && { p, at };
}
function deselect() {
  selected = null;
  mark.hide();
  builder.refresh();
}
/** Select a part. `show` also brings it to the middle of the view and up in the JSON. */
function highlight(ref, pos, show) {
  selected = { ref: builder.on ? builder.part(ref) : ref, pos };
  const found = showMark(selected.ref, pos);
  builder.refresh();
  if (!found || !show) return;
  view.focus(found.p);
  const [key, name] = ["name", "id", "label"].map(k => [k, found.at?.[k]]).find(([, v]) => v != null) || [];
  if (!key || builder.on) return;
  const m = new RegExp(`"${key}"\\s*:\\s*"${String(name).replace(/[.*+?^${}()|[\]\\]/g, "\\$&")}"`).exec(editor.value);
  if (m) {
    select(m.index, m.index + m[0].length);
  }
}

/* ---------- 3D hover and click ---------- */
const canvas = view.renderer.domElement;
let pending = null;
canvas.addEventListener("pointermove", ev => {
  if (builder.dragging()) return;
  if (ev.buttons) return hideTip();
  if (pending) { pending = ev; return; }
  pending = ev;
  requestAnimationFrame(() => {
    const e = pending; pending = null;
    const hit = view.pickAt(e);
    if (hit) showTip(hit.label, e.clientX, e.clientY); else hideTip();
    canvas.style.cursor = builder.cursor(hit?.ref);
  });
});
canvas.addEventListener("pointerleave", hideTip);
let downAt = null;
canvas.addEventListener("pointerdown", ev => { downAt = [ev.clientX, ev.clientY]; });
canvas.addEventListener("click", ev => {
  if (!downAt || Math.hypot(ev.clientX - downAt[0], ev.clientY - downAt[1]) > 4) return;
  const hit = view.pickAt(ev);
  if (hit?.ref?.index != null) { highlight(hit.ref, null, !builder.on); markCurrent(null); }
  else deselect();
});

/* ---------- toolbar ---------- */
function seg(id) {
  const box = $(id);
  box.addEventListener("click", e => {
    const b = e.target.closest("button");
    if (b && !b.disabled) setSeg(id, b.dataset.v);
  });
}
function setSeg(id, value) {
  opts[id] = value;
  for (const x of $(id).querySelectorAll("button")) x.setAttribute("aria-pressed", x.dataset.v === value);
  render();
}
seg("model");
seg("scenery");

const TAB_KEY = "lazydash-scene-tab";
function showTab(name) {
  for (const b of $("tab").querySelectorAll("button")) b.setAttribute("aria-pressed", b.dataset.v === name);
  editor.hidden = name !== "json";
  builder.show(name === "build");
  if (selected) highlight(selected.ref, selected.pos);
  try { localStorage.setItem(TAB_KEY, name); } catch (e) { /* storage blocked */ }
}
$("tab").addEventListener("click", e => { const b = e.target.closest("button"); if (b) showTab(b.dataset.v); });

function setWatch(on) {
  $("watch").setAttribute("aria-pressed", on);
  clearInterval(watchTimer);
  watchTimer = null;
  if (!on || !source?.path) return;
  watchTimer = setInterval(async () => {
    const from = source;
    let text;
    try { text = lf(await fetchText(from.path)); } catch (e) { return; }
    if (from !== source || text === from.disk) return;
    const edited = editor.value !== from.disk;
    from.disk = text;
    editor.value = text;
    update();
    flash(edited ? "File changed on disk. Reloaded; in-page edits were replaced." : "File changed on disk. Reloaded.");
  }, 1000);
}
$("watch").addEventListener("click", () => setWatch($("watch").getAttribute("aria-pressed") !== "true"));

/* ---------- saving ---------- */
const MINE = "scenes/mine/"; // left out of git
async function listScenes(current) {
  const files = await fileSelect($("pick"), "scenes", p => p.endsWith(".json"), openPath, current);
  return files.map(f => f.path);
}
/** The place to offer: the scene's own if it is in MINE, else its name there. A new scene gets a free name. */
async function offer() {
  const path = source.path?.startsWith(MINE) ? source.path : MINE + (source.path || source.name).split("/").pop();
  if (!source.fresh) return path;
  const taken = await listScenes();
  for (let i = 1; ; i++) { const p = i > 1 ? path.replace(/\.json$/, `-${i}.json`) : path; if (!taken.includes(p)) return p; }
}
/** Ask where to put the scene: with the browser's dialog (Chrome, Edge), which takes any folder, or else for a
 *  path in the repository. Gives {handle, name}, {path}, or only {name} for a download; null if cancelled. */
async function askWhere() {
  const path = await offer(), name = path.split("/").pop();
  if (window.showSaveFilePicker) {
    try {
      const handle = await showSaveFilePicker({ id: "scene", suggestedName: name, startIn: source.handle,
        types: [{ description: "Scene", accept: { "application/json": [".json"] } }] });
      return { handle, name: handle.name };
    } catch (e) { if (e.name === "AbortError") return null; } // any other: not allowed here, so ask the other way
  }
  if (!(await launcher())) return { name };
  const to = prompt("Save the scene to (a path under scenes/). An existing file is overwritten.", path)?.trim();
  return to ? { path: to } : null;
}
/** The browser's dialog tells the name of a file but not its folder. If it is in the repository, this finds its
 *  path: the scene of that name that was written in the same second. */
async function inRepository(handle, paths) {
  const { name, lastModified } = await handle.getFile();
  for (const path of paths.filter(p => p.endsWith("/" + name))) {
    const { headers } = await fetch(repoUrl(path), { method: "HEAD", cache: "no-store" });
    if (Math.abs(Date.parse(headers.get("Last-Modified")) - lastModified) < 1000) return path;
  }
}
let saving = false;
/** Write the scene to its file. Asks where if it has none yet, if it is a shipped scene, or if told to. */
async function save(ask) {
  if (saving) return;
  const before = editor.value;
  let scene, text = before;
  try { scene = JSON.parse(text); } catch (e) { return flash("Fix the JSON before saving."); }
  saving = true;
  try {
    const to = !ask && (source.handle || source.path?.startsWith(MINE)) ? source : await askWhere();
    if (!to) return;
    const name = stem(to.path || to.name); // a scene is named after its file, unless it was given another name
    if (scene?.name !== name && (source.fresh || source.names.has(scene?.name))) text = JSON.stringify({ ...scene, name }, null, 1);
    if (!text.endsWith("\n")) text += "\n";
    let { path, handle } = to;
    if (handle) {
      const file = await handle.createWritable();
      await file.write(text);
      await file.close();
    } else if (path) path = await saveScene(path, text);
    else {
      const a = h("a", { href: URL.createObjectURL(new Blob([text], { type: "application/json" })), download: to.name });
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1000);
      return flash("Downloaded. Saving in place needs Chrome or Edge, or interface/viewer/serve.py.");
    }
    const paths = await listScenes();
    if (handle) path = await inRepository(handle, paths);
    Object.assign(source, { name: to.name || path, path, handle, fresh: false, disk: text });
    source.names.add(name);
    if (editor.value === before) editor.value = text;
    showSource();
    update();
    flash(`Saved ${path || source.name}`);
  } catch (e) { flash(`Not saved: ${e.message}`); } finally { saving = false; }
}
$("save").addEventListener("click", () => save(false));
$("saveAs").addEventListener("click", () => save(true));
addEventListener("keydown", ev => {
  if (!(ev.ctrlKey || ev.metaKey) || ev.key.toLowerCase() !== "s") return;
  ev.preventDefault(); // the browser would save the web page
  if (document.activeElement !== editor) document.activeElement?.blur(); // take over a number being typed
  if (source) save(ev.shiftKey);
});
$("copy").addEventListener("click", () => navigator.clipboard.writeText($("command").textContent).then(() => flash("Copied."), () => flash("The browser did not allow copying.")));

/* ---------- layout ---------- */
const app = $("app"), side = $("side");
splitter($("gv"), app, "x", (x, b) => app.style.setProperty("--side", clamp(b.width - x, 260, b.width - 260) + "px"));
splitter($("gh"), side, "y", (y, b) => side.style.setProperty("--editor", clamp(y, 80, b.height - 80) + "px"));

/* ---------- start ---------- */
const initial = query("file");
let tab = "build";
try { tab = localStorage.getItem(TAB_KEY) || tab; } catch (e) { /* storage blocked */ }
showTab(tab);
listScenes(initial);
if (initial) openPath(initial);
else if (query("new")) openNew(query("new"));
else launcher().then(ok => { if (!ok) $("hint").querySelector("p").append(h("br"), "Run interface/viewer/serve.py to list the repository scenes."); });
runChecks();
