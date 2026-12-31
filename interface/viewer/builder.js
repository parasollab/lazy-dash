// The scene builder of scene.html: buttons that add parts, dragging in the 3D view, and the numbers
// of the selected part. A change edits a copy of the scene and writes it back as JSON text.
import * as THREE from "three";
import { h, flash, showTip, hideTip } from "./common/util.js";
import { pickRange } from "./common/checks.js";
import * as build from "./common/build.js";

const ADD = [
  ["Arm", d => build.addArm(d), "A UR5e, 1.2 m from another arm"],
  ["Block", d => build.addBlock(d), "A block at its start, and its goal"],
  ["Wall", d => build.addScenery(d, "wall"), "A thin wall, between the arms"],
  ["Box", d => build.addScenery(d, "box"), "A solid box: blocks can stand on it"],
  ["Pillar", d => build.addScenery(d, "pillar"), "An upright cylinder"],
  ["Parking spot", d => build.addRegion(d), "Where to put a block down first when it is in the way (placement_regions). After that, any free surface in reach is used."],
];
const HELP = [
  "Drag blocks, goals (dashed) and parking spots. Click an arm or scenery first, then drag it.",
  "A block dragged over a box or another block goes on top. Rings show where an arm can pick one up from above.",
];

/** `app` is what scene.js lends: the scene (doc, whether it is usable, its meshes in content), the
 *  selected part, state() and restore(state) for Undo, write(text), select(ref) and mark(ref, by)
 *  for the outline. */
export function createBuilder(view, app, panel) {
  const canvas = view.renderer.domElement, past = [], future = [];
  let on = false, drag = null, shown = null, fields = [];

  /* ---------- changes ---------- */
  /** Run `edit` on a copy of the scene. It may return the part to select. */
  function change(edit) {
    const doc = structuredClone(app.doc);
    let ref;
    try { ref = edit(doc); } catch (e) { flash(`Not changed: ${e.message}.`); return refresh(); }
    remember();
    if (ref !== undefined) app.selected = ref;
    app.write(JSON.stringify(doc, null, 1) + "\n");
  }
  /** Keep the scene as it is for Undo. */
  function remember() {
    past.push(app.state());
    if (past.length > 50) past.shift();
    future.length = 0;
  }
  function step(from, to) {
    if (!from.length) return;
    to.push(app.state());
    app.restore(from.pop());
  }

  /* ---------- the panel ---------- */
  const tool = (text, onclick, title) => h("button", { class: "btn", type: "button", onclick, title }, text);
  const adders = ADD.map(([text, add, title]) => tool(text, () => change(add), title));
  const undo = tool("Undo", () => step(past, future), "Ctrl+Z"), redo = tool("Redo", () => step(future, past), "Ctrl+Y");
  const body = h("div", { class: "part" });
  panel.replaceChildren(
    h("div", { class: "tools", role: "group", "aria-label": "Add a part" }, h("span", {}, "Add"), adders, h("span", { class: "grow" }), undo, redo), body);

  /** A row of number fields; each is [label, value(doc), set(doc, value), step]. */
  function row(title, cells) {
    return h("fieldset", {}, h("legend", {}, title), cells.map(([label, get, set, by = 0.01]) => {
      const input = h("input", { type: "number", step: by, "aria-label": `${title} ${label}` });
      const field = { typing: false, show: () => { input.value = +get(app.doc).toFixed(label.endsWith("°") ? 1 : 4); } };
      input.addEventListener("input", () => { field.typing = true; });
      input.addEventListener("change", () => {
        const v = input.valueAsNumber;
        field.typing = false;
        if (Number.isFinite(v)) change(d => { set(d, v); }); else field.show();
      });
      fields.push(field);
      return h("label", {}, h("span", {}, label), input);
    }));
  }
  const xyz = ref => [0, 1, 2].map(k => ["xyz"[k], d => build.position(d, ref)[k], (d, v) => {
    const p = [...build.position(d, ref)];
    p[k] = v;
    if (k < 2) build.placeAt(d, ref, p[0], p[1]); else build.moveTo(d, ref, p);
  }]);
  const turn = ref => ["turn°", d => (build.yawOf(d, ref) * 180) / Math.PI, (d, v) => build.setYaw(d, ref, (v * Math.PI) / 180), 15];
  const size = (ref, names, over = [0, 1, 2]) => over.map((k, i) => [names[i], d => { const [lo, hi] = build.extent(d, ref); return hi[k] - lo[k]; }, (d, v) => {
    if (v < 0.005) throw new Error("5 mm is the smallest size");
    const [lo, hi] = build.extent(d, ref), s = hi.map((w, j) => w - lo[j]);
    s[k] = v;
    if (names[i] === "across") s[1] = v;
    build.setSize(d, ref, s);
  }]);

  /** What the panel says about the selected part. */
  function describe(ref) {
    const { doc } = app, table = build.isTable(doc, ref), block = ref.kind === "object" || ref.kind === "goal";
    const o = ref.kind === "obstacle" && doc.obstacles[ref.index], upright = o && o.type === "cylinder" && Math.abs(o.axis[2]) > 0.999;
    const what = block ? "Block" : { robot: "Arm", region: "Parking spot", obstacle: "Obstacle", box: table ? "Table" : "Scenery" }[ref.kind];
    const name = h("input", { type: "text", "aria-label": "Name", spellcheck: "false" });
    const field = { typing: false, show: () => { name.value = build.nameOf(app.doc, ref); } };
    name.addEventListener("input", () => { field.typing = true; });
    name.addEventListener("change", () => {
      const to = name.value.trim();
      field.typing = false;
      if (to !== build.nameOf(app.doc, ref)) change(d => build.rename(d, ref, to)); else field.show();
    });
    fields.push(field);
    const rows = [];
    if (block) {
      const start = { kind: "object", index: ref.index }, goals = build.parts(doc).filter(q => q.kind === "goal" && q.index === ref.index);
      rows.push(row("Start", [...xyz(start), turn(start)]));
      goals.forEach((g, i) => {
        const box = h("input", { type: "checkbox" });
        box.addEventListener("change", () => change(d => build.setEitherWayUp(d, g, box.checked)));
        fields.push({ show: () => { box.checked = build.eitherWayUp(app.doc, g); } });
        rows.push(row(goals.length > 1 ? `Goal ${i}` : "Goal", [...xyz(g), turn(g)]),
          h("label", { class: "check" }, box, "Either way up. Each handover turns the block over."));
      });
    } else if (ref.kind === "robot") rows.push(row("Base", [...xyz(ref), turn(ref)]));
    else if (ref.kind === "region") rows.push(row("Middle", xyz(ref)), row("Size", size(ref, ["x", "y"], [0, 1])));
    else {
      if (!table) rows.push(row("Middle", xyz(ref)));
      if (ref.kind === "box") rows.push(row("Size", table ? size(ref, ["x", "y"], [0, 1]) : size(ref, ["x", "y", "height"])));
      else if (upright) rows.push(row("Size", size(ref, ["across", "height"], [0, 2])));
      else if (o.type === "sphere") rows.push(row("Size", size(ref, ["across"], [0])));
    }
    const swap = ref.kind === "box" && !table && tool("Turn 90°", () => change(d => {
      const [lo, hi] = build.extent(d, ref);
      build.setSize(d, ref, [hi[1] - lo[1], hi[0] - lo[0], hi[2] - lo[2]]);
    }));
    const copy = (upright || (ref.kind === "box" && !table)) && tool("Copy", () => change(d => build.copy(d, ref)));
    return [h("div", { class: "title" }, h("h3", {}, what), ref.kind === "region" ? null : name),
      ...rows, h("div", { class: "tools" }, swap || null, copy || null, tool("Delete", removeSelected, "Delete key"))];
  }

  function refresh() {
    if (!on) return rings(null);
    const { usable } = app;
    for (const b of adders) b.disabled = !usable;
    undo.disabled = !past.length;
    redo.disabled = !future.length;
    const all = usable ? build.parts(app.doc) : [], ref = all.find(q => build.samePart(q, app.selected)) || null;
    const goals = ref && all.filter(q => q.kind === "goal" && q.index === ref.index).length, key = JSON.stringify([usable, !!app.doc, ref, goals]);
    if (key !== shown) { // another part: other fields
      shown = key;
      fields = [];
      body.replaceChildren(...(ref ? describe(ref) : [h("div", { class: "help" }, (usable ? HELP : [app.doc ? "The JSON has errors. Fix them to go on building." : "Start with New scene, or open one."]).map(t => h("p", {}, t)))]));
    }
    for (const f of fields) if (!f.typing) f.show();
    rings(ref);
  }
  function removeSelected() {
    const ref = app.selected;
    if (ref && app.usable) change(d => { build.remove(d, ref); return null; });
  }

  /* ---------- where an arm picks from above ---------- */
  const reach = new THREE.Group();
  view.scene.add(reach);
  /** Rings on the surface below the part: around the arm itself, or around every arm for a block. */
  function rings(ref) {
    for (const m of reach.children) m.geometry.dispose();
    reach.clear();
    view.requestRender();
    if (!ref || ref.kind === "box" || ref.kind === "obstacle") return;
    const arms = app.doc.robots.filter((a, i) => a.type === "ur5e_hande" && (ref.kind !== "robot" || i === ref.index));
    for (const a of arms) {
      const [x, y, z] = a.base.position, at = ref.kind === "robot" ? z : build.position(app.doc, ref)[2], range = pickRange(at - z);
      if (!range) continue;
      const m = new THREE.Mesh(new THREE.RingGeometry(range[0], range[1], 72),
        view.material("reach", () => new THREE.MeshBasicMaterial({ side: THREE.DoubleSide, depthWrite: false }), "--accent", 0.13));
      m.position.set(x, y, at - 0.017);
      m.userData.nopick = true;
      reach.add(m);
    }
  }

  /* ---------- dragging ---------- */
  const light = ref => ["object", "goal", "region"].includes(ref.kind); // moves without being selected first
  /** The part under the pointer if it can be dragged now. */
  function draggable(hit) {
    if (!on || !app.usable || hit?.index == null) return null;
    const ref = build.partOf(app.doc, hit);
    return ref && !build.isTable(app.doc, ref) && (light(ref) || build.samePart(ref, app.selected)) ? ref : null;
  }
  /** Where the pointer's ray meets height z: [x, y, distance]. */
  function onPlane(ev, z) {
    const { origin: o, direction: d } = view.rayAt(ev), t = (z - o.z) / d.z;
    return Number.isFinite(t) && t > 0 && t < 40 ? [o.x + t * d.x, o.y + t * d.y, t] : null;
  }
  canvas.addEventListener("pointerdown", () => document.activeElement?.blur(), true); // take over a number being typed
  canvas.addEventListener("pointerdown", ev => { // before the orbit controls see it
    if (ev.button !== 0 || !ev.isPrimary) return;
    const ref = draggable(view.pickAt(ev)?.ref);
    if (!ref) return;
    const from = [...build.position(app.doc, ref)], grip = onPlane(ev, from[2]);
    if (!grip) return;
    const moving = [ref, ...build.riders(app.doc, ref)], meshes = [];
    app.content.traverse(o => {
      const r = o.userData.pick?.ref;
      if (r?.index != null && moving.some(q => build.samePart(q, build.partOf(app.doc, r)))) meshes.push([o, o.position.clone()]);
    });
    view.controls.enabled = false;
    canvas.setPointerCapture(ev.pointerId);
    drag = { ref, from, to: null, meshes, at: [ev.clientX, ev.clientY], off: [from[0] - grip[0], from[1] - grip[1]],
      spots: build.resting(app.doc, ref) ? build.rests(app.doc, ref) : [] };
  }, true);
  canvas.addEventListener("pointermove", ev => {
    if (!drag || (!drag.to && Math.hypot(ev.clientX - drag.at[0], ev.clientY - drag.at[1]) < 4)) return;
    if (!drag.to && !build.samePart(drag.ref, app.selected)) app.select(drag.ref);
    // the nearest surface under the pointer that the part can rest on, else its own height
    let best = null;
    const cm = v => Math.round(v * 100) / 100;
    for (const s of [...drag.spots, null]) {
      if (!s && best) break;
      const p = onPlane(ev, s ? s.z : drag.from[2]);
      if (!p) continue;
      const x = cm(p[0] + drag.off[0]), y = cm(p[1] + drag.off[1]), at = s ? s.at(x, y) : [x, y];
      if (at && (!best || p[2] < best.t)) best = { t: p[2], to: [...at, s ? s.z : drag.from[2]] };
    }
    if (!best) return;
    drag.to = best.to;
    const d = drag.to.map((v, k) => v - drag.from[k]);
    for (const [m, p] of drag.meshes) m.position.set(p.x + d[0], p.y + d[1], p.z + d[2]);
    app.mark(drag.ref, d);
    showTip(`x ${drag.to[0].toFixed(2)}  y ${drag.to[1].toFixed(2)}  z ${drag.to[2].toFixed(3)}`, ev.clientX, ev.clientY);
    view.requestRender();
  });
  function drop(keep) {
    if (!drag) return;
    const { ref, from, to, meshes } = drag;
    drag = null;
    view.controls.enabled = true;
    hideTip();
    if (keep && to && to.some((v, k) => Math.abs(v - from[k]) > 1e-9)) return change(d => { build.moveTo(d, ref, to); });
    for (const [m, p] of meshes) m.position.copy(p);
    if (to) app.mark(ref);
    view.requestRender();
  }
  canvas.addEventListener("pointerup", () => drop(true));
  canvas.addEventListener("pointercancel", () => drop(false));

  /* ---------- keys ---------- */
  addEventListener("keydown", ev => {
    if (!on || ev.target.closest?.('input:not([type="checkbox"]), textarea, select')) return;
    const ctrl = ev.ctrlKey || ev.metaKey, key = ev.key.toLowerCase();
    if (drag && key !== "escape") return;
    if (ctrl && key === "z" && !ev.shiftKey) step(past, future);
    else if (ctrl && (key === "y" || key === "z")) step(future, past);
    else if (key === "delete" || key === "backspace") removeSelected();
    else if (key === "escape") { if (drag) drop(false); else app.select(null); }
    else return;
    ev.preventDefault();
  });

  return {
    refresh, remember,
    get on() { return on; },
    show(v) { on = v; panel.hidden = !v; shown = null; refresh(); },
    /** The part that something in the scene belongs to, for the panel and the outline. */
    part: ref => (app.usable && ref?.index != null ? build.partOf(app.doc, ref) : ref),
    cursor: hit => (draggable(hit) ? "move" : hit?.index != null && on ? "pointer" : ""),
    dragging: () => !!drag,
  };
}
