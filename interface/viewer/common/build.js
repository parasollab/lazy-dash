// Building a scene: a new one, and adding, moving and removing its parts. Works on a parsed scene
// that checks.js finds readable, and writes what interface/python/lazydash/scene.py would; nothing here
// touches the page.
//
// A part is named by {kind, index}. The kinds are "robot"; "object", a block at its start; "goal"
// (with `goal`, the first of the goals at one place); "box", scenery recorded in
// lazydash.approximations with the cylinders that stand for it; "obstacle", any other sphere or
// cylinder; and "region", where a block may be put down for a while.
import { FORMAT, DEFAULT_PARAMS, inBox } from "./checks.js";

const BLOCK = 0.038, TABLE_TOP = 0.685, BASE_LIFT = 0.02; // an arm's base is 2 cm above the table
// A sphere inside the cube and 2 mm padding, so blocks can rest on a surface and on each other.
const BLOCK_RADIUS = 0.016, PADDING = 0.002;
const TOLERANCE = 0.01; // how far the cylinders of a box may stick out of its sides
const HOME = [0, -Math.PI / 2, Math.PI / 2, Math.PI / 2, Math.PI / 2, 0];
const GRASPS = [["upright", [0, -1.57, 0]], ["flipped", [1.57, 0, 1.57]]].map(([name, rpy]) =>
  ({ name, link: "flange", translation: [0.15, 0, 0], rpy, approach_translation: [0.22, 0, 0] }));

const r = v => Math.round(v * 1e6) / 1e6 || 0; // no negative zero
const near = (a, b) => Math.abs(a - b) < 1e-4;
const mid = (lo, hi) => lo.map((v, k) => (v + hi[k]) / 2);
const samePlace = (a, b) => a.position.every((v, k) => near(v, b.position[k]));
const sizeOf = o => o.shape?.size || [BLOCK, BLOCK, BLOCK];

/* ---------- a new scene ---------- */
/** A table with two arms and two blocks to swap: a scene that solves as it is. */
export function newScene() {
  const doc = {
    format: FORMAT, name: "my-scene", environment: { min: [-2, -2, 0], max: [2, 2, 2.5] }, obstacles: [], robots: [],
    lazydash: { objects: [], grasps: GRASPS, params: { planning_padding: PADDING }, approximations: [],
      source: { generator: "interface/viewer/scene.html" } },
  };
  putBox(doc, "table", [-2, -2, 0], [2, 2, TABLE_TOP], true);
  putArm(doc, -0.7, 0, TABLE_TOP + BASE_LIFT, 0);
  putArm(doc, 0.7, 0, TABLE_TOP + BASE_LIFT, 0);
  addBlock(doc);
  addBlock(doc);
  return doc;
}
/** Larger scenes to start from, by name: a label and what they add to a new one. They solve as they are, too. */
export const EXAMPLES = {
  "wall": ["Two arms pass blocks over a wall", doc => {
    addScenery(doc, "wall");
    carry(doc, [-0.7, 0.5], [0.7, 0.5]);
  }],
  "tower": ["Two arms move a tower", doc => {
    doc.lazydash.objects = [];
    for (let i = 0; i < 3; i++) carry(doc, [-1.1, 0.3], [1.1, -0.3]);
  }],
  "four-arms": ["Four arms around a pillar", doc => {
    doc.lazydash.objects = [];
    for (const x of [-0.7, 0.7]) { const arm = addArm(doc); placeAt(doc, arm, x, 1.3); }
    addScenery(doc, "pillar");
    for (const x of [-1, 1]) for (const y of [-1, 1]) // from every arm to the one across
      carry(doc, [1.05 * x, 0.65 + 0.9 * y], [-1.05 * x, 0.65 - 0.6 * y]);
  }],
};
export function example(name) {
  const doc = newScene();
  EXAMPLES[name][1](doc);
  doc.name = name;
  return doc;
}
/** Add a block that goes from one place (x, y) to another, each on top of what is there. */
function carry(doc, from, to) {
  const { index } = addBlock(doc);
  placeAt(doc, { kind: "object", index }, ...from);
  placeAt(doc, { kind: "goal", index, goal: 0 }, ...to);
}

/* ---------- parts and where they are ---------- */
export function parts(doc) {
  const ld = doc.lazydash, out = [];
  const add = (kind, list, keep = () => true) => (list || []).forEach((v, index) => keep(v) && out.push({ kind, index }));
  add("robot", doc.robots);
  add("box", ld.approximations, a => a.box);
  add("obstacle", doc.obstacles, o => boxOf(doc, o) < 0);
  add("object", ld.objects);
  ld.objects.forEach((o, index) => o.goals.forEach((g, goal) => {
    if (o.goals.findIndex(q => samePlace(q, g)) === goal) out.push({ kind: "goal", index, goal });
  }));
  add("region", ld.placement_regions);
  return out;
}
export const samePart = (a, b) => !!a && !!b && a.kind === b.kind && a.index === b.index && a.goal === b.goal;

/** The number of the box an obstacle belongs to, or -1. */
function boxOf(doc, obstacle) {
  return (doc.lazydash.approximations || []).findIndex(a => a.box && inBox(obstacle.id, a.label));
}
/** The part that something picked in the view belongs to, or null if it is gone. */
export function partOf(doc, { kind, index, goal }) {
  const ld = doc.lazydash, it = { robot: doc.robots, obstacle: doc.obstacles, box: ld.approximations, region: ld.placement_regions }[kind] || ld.objects;
  if (!it?.[index]) return null;
  if (kind === "goal") {
    const { goals } = it[index], g = goals[goal];
    return g ? { kind, index, goal: goals.findIndex(q => samePlace(q, g)) } : null;
  }
  const box = kind === "obstacle" ? boxOf(doc, it[index]) : -1;
  return box < 0 ? { kind, index } : { kind: "box", index: box };
}
const goalsAt = (doc, ref) => {
  const { goals } = doc.lazydash.objects[ref.index];
  return goals.filter(g => samePlace(g, goals[ref.goal]));
};
const cylindersOf = (doc, index) => doc.obstacles.filter(o => inBox(o.id, doc.lazydash.approximations[index].label));
/** A table: one flat cylinder around the box (add_slab in scene.py). */
export const isTable = (doc, ref) => ref.kind === "box" && cylindersOf(doc, ref.index)[0]?.id === doc.lazydash.approximations[ref.index].label;

/** The axis-aligned box around a part: [low corner, high corner]. */
export function extent(doc, ref) {
  const ld = doc.lazydash, around = (c, h) => [c.map((v, k) => v - h[k]), c.map((v, k) => v + h[k])];
  if (ref.kind === "box") return [ld.approximations[ref.index].box.min, ld.approximations[ref.index].box.max];
  if (ref.kind === "robot") {
    const [x, y, z] = doc.robots[ref.index].base.position;
    return [[x - 0.1, y - 0.1, z - BASE_LIFT], [x + 0.1, y + 0.1, z]];
  }
  if (ref.kind === "region") {
    const { min, max } = ld.placement_regions[ref.index], h = restHeight(doc);
    return [[min[0], min[1], min[2] - h], [max[0], max[1], max[2]]];
  }
  if (ref.kind === "obstacle") {
    const o = doc.obstacles[ref.index];
    if (o.type === "sphere") return around(o.center, [o.radius, o.radius, o.radius]);
    const n = Math.hypot(...o.axis) || 1;
    return around(o.center, o.axis.map(a => Math.abs(a / n) * o.half_height + o.radius * Math.sqrt(Math.max(0, 1 - (a / n) ** 2))));
  }
  const o = ld.objects[ref.index];
  return around((ref.kind === "goal" ? o.goals[ref.goal] : o.start).position, sizeOf(o).map(v => v / 2));
}
/** The point that a part is moved by: an arm's base, or the middle of anything else. */
export function position(doc, ref) {
  if (ref.kind === "robot") return doc.robots[ref.index].base.position;
  if (ref.kind === "region") { const g = doc.lazydash.placement_regions[ref.index]; return mid(g.min, g.max); }
  return mid(...extent(doc, ref));
}

/** Height of a block's centre over what it rests on. Where the planner's sphere and padding are
 *  larger than the block (the paper's scenes), blocks have to float a little. */
function restHeight(doc) {
  const { objects, params } = doc.lazydash;
  const need = (objects[0]?.collision_radius ?? BLOCK_RADIUS) + (params?.planning_padding ?? DEFAULT_PARAMS.planning_padding);
  return need <= BLOCK / 2 ? BLOCK / 2 : r(need + 0.001);
}
/** Where a block or a region can rest, as [{z, at}]: at(x, y) is the place there, or null.
 *  Starts rest on starts and goals on goals, in line with the block below. */
export function rests(doc, ref) {
  const h = restHeight(doc), up = riders(doc, ref), out = [];
  for (const q of parts(doc)) {
    if (up.some(u => samePart(u, q))) continue;
    const [lo, hi] = extent(doc, q);
    if (q.kind === "box") out.push({ z: r(hi[2] + h), at: (x, y) => (x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1] ? [x, y] : null) });
    else if (q.kind === "obstacle") {
      const o = doc.obstacles[q.index];
      if (o.type === "cylinder" && Math.abs(o.axis[2]) > 0.999)
        out.push({ z: r(hi[2] + h), at: (x, y) => (Math.hypot(x - o.center[0], y - o.center[1]) <= o.radius ? [x, y] : null) });
    } else if (q.kind === ref.kind && q.index !== ref.index && ref.kind !== "region" && h === BLOCK / 2) {
      const [cx, cy] = position(doc, q);
      out.push({ z: r(hi[2] + h), at: (x, y) => (Math.max(Math.abs(x - cx), Math.abs(y - cy)) < 0.034 ? [cx, cy] : null) });
    }
  }
  return out;
}
/** Does it rest on something where it is? */
export function resting(doc, ref) {
  if (!["object", "goal", "region"].includes(ref.kind)) return false;
  const [x, y, z] = position(doc, ref);
  return rests(doc, ref).some(s => near(s.z, z) && s.at(x, y));
}
/** What stands on a part, and on that. */
export function riders(doc, ref) {
  const all = parts(doc).map(q => ({ q, box: extent(doc, q) })), out = [], todo = [ref];
  while (todo.length) {
    const below = todo.pop(), [lo, hi] = extent(doc, below);
    if (below.kind === "robot" || below.kind === "region") continue;
    for (const { q, box: [a, b] } of all) {
      const c = mid(a, b), block = k => k === "object" || k === "goal";
      if (samePart(q, ref) || out.includes(q) || !near(a[2], hi[2]) || c[0] < lo[0] || c[0] > hi[0] || c[1] < lo[1] || c[1] > hi[1]) continue;
      if (block(below.kind) && q.kind !== below.kind) continue;
      out.push(q);
      todo.push(q);
    }
  }
  return out;
}

/* ---------- moving and changing ---------- */
function shift(doc, ref, d) {
  const ld = doc.lazydash, move = p => p.forEach((v, k) => { p[k] = r(v + d[k]); });
  if (ref.kind === "robot") move(doc.robots[ref.index].base.position);
  else if (ref.kind === "object") move(ld.objects[ref.index].start.position);
  else if (ref.kind === "goal") goalsAt(doc, ref).forEach(g => move(g.position));
  else if (ref.kind === "obstacle") move(doc.obstacles[ref.index].center);
  else {
    const b = ref.kind === "box" ? ld.approximations[ref.index].box : ld.placement_regions[ref.index];
    if (ref.kind === "box") cylindersOf(doc, ref.index).forEach(o => move(o.center));
    move(b.min);
    move(b.max);
  }
}
/** Move a part with everything that stands on it. */
export function moveTo(doc, ref, p) {
  const d = position(doc, ref).map((v, k) => p[k] - v);
  for (const q of [ref, ...riders(doc, ref)]) shift(doc, q, d);
  if (ref.kind === "robot") growTable(doc, ref);
  fitBounds(doc);
}
/** Move to (x, y). What rests on something is put on top of what is there. */
export function placeAt(doc, ref, x, y) {
  const on = resting(doc, ref) ? rests(doc, ref).filter(s => s.at(x, y)).sort((a, b) => b.z - a.z)[0] : null;
  moveTo(doc, ref, on ? [...on.at(x, y), on.z] : [x, y, position(doc, ref)[2]]);
}
export function yawOf(doc, ref) {
  if (ref.kind === "robot") { const [, , z, w] = doc.robots[ref.index].base.quaternion_xyzw || [0, 0, 0, 1]; return 2 * Math.atan2(z, w); }
  const o = doc.lazydash.objects[ref.index];
  return ((ref.kind === "goal" ? o.goals[ref.goal] : o.start).rpy || [0, 0, 0])[2];
}
export function setYaw(doc, ref, yaw) {
  if (ref.kind === "robot") doc.robots[ref.index].base.quaternion_xyzw = [0, 0, r(Math.sin(yaw / 2)), r(Math.cos(yaw / 2))];
  else for (const p of ref.kind === "goal" ? goalsAt(doc, ref) : [doc.lazydash.objects[ref.index].start]) p.rpy = [...(p.rpy || [0, 0]).slice(0, 2), r(yaw)];
}
/** Give a box, an upright cylinder or a region a new size. It keeps its middle and its bottom. */
export function setSize(doc, ref, size) {
  const [lo, hi] = extent(doc, ref), c = mid(lo, hi), up = riders(doc, ref);
  const a = [c[0] - size[0] / 2, c[1] - size[1] / 2], b = [c[0] + size[0] / 2, c[1] + size[1] / 2];
  if (ref.kind === "region") {
    const g = doc.lazydash.placement_regions[ref.index];
    [g.min, g.max] = [[...a.map(r), g.min[2]], [...b.map(r), g.max[2]]];
  } else if (ref.kind === "obstacle") {
    const o = doc.obstacles[ref.index];
    o.radius = r(size[0] / 2);
    if (o.type === "cylinder") { o.half_height = r(size[2] / 2); o.center = [c[0], c[1], lo[2] + size[2] / 2].map(r); }
  } else putBox(doc, doc.lazydash.approximations[ref.index].label, [...a, lo[2]], [...b, lo[2] + size[2]], isTable(doc, ref), ref.index);
  if (ref.kind !== "region") for (const q of up) shift(doc, q, [0, 0, extent(doc, ref)[1][2] - hi[2]]);
  fitBounds(doc);
}
/** May the block end upside down here? A handover turns it over, so usually it has to. */
export const eitherWayUp = (doc, ref) => goalsAt(doc, ref).length > 1;
export function setEitherWayUp(doc, ref, on) {
  const o = doc.lazydash.objects[ref.index], here = goalsAt(doc, ref);
  const up = here.find(g => Math.abs(g.rpy?.[0] || 0) < 1) || here[0], [roll, pitch, yaw] = up.rpy || [0, 0, 0];
  const over = { position: [...up.position], rpy: [Math.abs(roll) < 1 ? r(Math.PI) : 0, pitch, yaw] };
  o.goals = o.goals.flatMap(g => (g === here[0] ? (on ? [up, over] : [up]) : here.includes(g) ? [] : [g]));
}
/** Rename a part, unless the name is taken: names are how the plan and the checks tell parts apart. */
export function rename(doc, ref, name) {
  if (!name || namesOf(doc).includes(name)) throw new Error(name ? `the name ${name} is taken` : "a part needs a name");
  if (ref.kind === "robot") doc.robots[ref.index].name = name;
  else if (ref.kind === "obstacle") doc.obstacles[ref.index].id = name;
  else if (ref.kind === "box") {
    const a = doc.lazydash.approximations[ref.index];
    for (const o of cylindersOf(doc, ref.index)) o.id = name + o.id.slice(a.label.length);
    a.label = name;
  } else doc.lazydash.objects[ref.index].name = name;
}
export const nameOf = (doc, ref) => ({
  robot: () => doc.robots[ref.index].name,
  obstacle: () => String(doc.obstacles[ref.index].id ?? `obstacle ${ref.index}`),
  box: () => doc.lazydash.approximations[ref.index].label,
  region: () => `parking spot ${ref.index}`,
}[ref.kind] || (() => doc.lazydash.objects[ref.index].name))();

/** Remove a part (with a block's start its goals, and the other way round). What stood on it comes down. */
export function remove(doc, ref) {
  const ld = doc.lazydash, i = ref.index;
  const gone = ref.kind === "object" || ref.kind === "goal" ? parts(doc).filter(q => (q.kind === "object" || q.kind === "goal") && q.index === i) : [ref];
  for (const part of gone) {
    const [lo, hi] = extent(doc, part);
    for (const q of riders(doc, part)) shift(doc, q, [0, 0, lo[2] - hi[2]]);
  }
  if (ref.kind === "robot") doc.robots.splice(i, 1);
  else if (ref.kind === "region") ld.placement_regions.splice(i, 1);
  else if (ref.kind === "obstacle") doc.obstacles.splice(i, 1);
  else if (ref.kind === "box") {
    const cylinders = cylindersOf(doc, i);
    doc.obstacles = doc.obstacles.filter(o => !cylinders.includes(o));
    ld.approximations.splice(i, 1);
  } else {
    ld.objects.splice(i, 1);
    // regions name their block by its number
    if (ld.placement_regions) ld.placement_regions = ld.placement_regions.filter(g => g.object !== i).map(g => (g.object > i ? { ...g, object: g.object - 1 } : g));
  }
}

/* ---------- boxes as cylinders ---------- */
/** Upright cylinders that cover a rectangle, as [x, y, radius], none more than `tol` outside it. */
function cover(x0, y0, x1, y1, tol) {
  const w = x1 - x0, d = y1 - y0;
  let nx = 1, ny = 1;
  while ((Math.hypot(w / nx, d / ny) - Math.min(w / nx, d / ny)) / 2 > tol) { if (w / nx > d / ny) nx++; else ny++; }
  const a = w / nx, b = d / ny, out = [];
  const hollow = nx > 3 && ny > 3; // larger ones do for the inside
  for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++)
    if (!hollow || i % (nx - 1) === 0 || j % (ny - 1) === 0) out.push([x0 + (i + 0.5) * a, y0 + (j + 0.5) * b, Math.hypot(a, b) / 2]);
  return hollow ? [...out, ...cover(x0 + a, y0 + b, x1 - a, y1 - b, tol + Math.min(a, b))] : out;
}
/** Write a box, as add_slab (`table`) or add_plate in scene.py: a new one, or in place of number `index`. */
function putBox(doc, label, lo, hi, table = false, index = doc.lazydash.approximations.length) {
  const c = mid(lo, hi), old = index < doc.lazydash.approximations.length ? cylindersOf(doc, index) : [];
  const circles = table ? [[c[0], c[1], Math.hypot(hi[0] - lo[0], hi[1] - lo[1]) / 2]] : cover(lo[0], lo[1], hi[0], hi[1], TOLERANCE);
  const at = old.length ? doc.obstacles.indexOf(old[0]) : doc.obstacles.length;
  doc.obstacles = doc.obstacles.filter(o => !old.includes(o));
  doc.obstacles.splice(at, 0, ...circles.map(([x, y, radius], i) => cylinder(table ? label : `${label}_${i}`, [x, y, c[2]], radius, (hi[2] - lo[2]) / 2)));
  doc.lazydash.approximations[index] = {
    label, box: { min: lo.map(r), max: hi.map(r) }, primitives: circles.length,
    max_outward_error: r(Math.max(...circles.map(([x, y, R]) => Math.max(x + R - hi[0], lo[0] - x + R, y + R - hi[1], lo[1] - y + R)))),
    ...(table ? { note: "top/bottom exact; side error only beyond the slab edges" } : {}),
  };
  return { kind: "box", index };
}
const cylinder = (id, center, radius, halfHeight) =>
  ({ id, type: "cylinder", center: center.map(r), axis: [0, 0, 1], radius: r(radius), half_height: r(halfHeight) });

/* ---------- adding ---------- */
const namesOf = doc => parts(doc).filter(q => q.kind !== "region").map(q => nameOf(doc, q));
/** `stem`_0, or the next number that is free. */
function freeName(doc, stem) {
  const used = namesOf(doc);
  for (let i = 0; ; i++) if (!used.includes(`${stem}_${i}`)) return `${stem}_${i}`;
}
/** The free place nearest to (x, y), on a 5 cm grid, for something of half size (hx, hy). */
function freeSpot(doc, [x, y], hx, hy, fits = () => true) {
  const taken = parts(doc).filter(q => !isTable(doc, q)).map(q => extent(doc, q));
  const free = (px, py) => fits(px, py) && taken.every(([a, b]) => px + hx <= a[0] || px - hx >= b[0] || py + hy <= a[1] || py - hy >= b[1]);
  let best = null;
  for (let i = -40; i <= 40; i++) for (let j = -40; j <= 40; j++) {
    const d = i * i + j * j;
    if ((!best || d < best.d) && free(x + i * 0.05, y + j * 0.05)) best = { d, at: [r(x + i * 0.05), r(y + j * 0.05)] };
  }
  return best?.at || [r(x), r(y)];
}
const centre = doc => { // of the arms
  const n = doc.robots.length || 1;
  return [0, 1].map(k => r(doc.robots.reduce((s, a) => s + a.base.position[k], 0) / n));
};
/** Height of the table, or of what the arms stand on. */
function floor(doc) {
  const table = parts(doc).find(q => isTable(doc, q));
  return table ? extent(doc, table)[1][2] : doc.robots.length ? r(doc.robots[0].base.position[2] - BASE_LIFT) : TABLE_TOP;
}
/** The table reaches 1 m beyond an arm that stands on it. */
function growTable(doc, ref) {
  const [x, y, z] = position(doc, ref), table = parts(doc).find(q => isTable(doc, q));
  if (!table) return;
  const [lo, hi] = extent(doc, table);
  if (!near(z - BASE_LIFT, hi[2])) return;
  const a = [Math.min(lo[0], x - 1), Math.min(lo[1], y - 1), lo[2]], b = [Math.max(hi[0], x + 1), Math.max(hi[1], y + 1), hi[2]];
  if ([0, 1].some(k => a[k] < lo[k] || b[k] > hi[k])) putBox(doc, nameOf(doc, table), a, b, true, table.index);
}
/** The bounds hold every part. */
function fitBounds(doc) {
  const { min, max } = doc.environment;
  for (const q of parts(doc)) {
    if (isTable(doc, q)) continue;
    const [lo, hi] = extent(doc, q);
    for (let k = 0; k < 3; k++) {
      if (lo[k] < min[k] - 1e-9) min[k] = r(lo[k] - 0.5);
      if (hi[k] > max[k] + 1e-9) max[k] = r(hi[k] + 0.5);
    }
  }
}
function putArm(doc, x, y, z, yaw) {
  const limit = Math.PI; // the joint range of the paper's runs
  doc.robots.push({ type: "ur5e_hande", name: freeName(doc, "ur5e"), base: { position: [r(x), r(y), r(z)], quaternion_xyzw: [0, 0, r(Math.sin(yaw / 2)), r(Math.cos(yaw / 2))] },
    start: HOME.map(r), joint_limits: { lower: HOME.map(() => -limit), upper: HOME.map(() => limit) } });
  return { kind: "robot", index: doc.robots.length - 1 };
}
/** An arm 1.2 m from another one, close to the middle of all. */
export function addArm(doc) {
  const [cx, cy] = centre(doc), like = doc.robots.findLastIndex(a => a.type === "ur5e_hande"); // stands and faces like this one
  const at = doc.robots.map(a => a.base.position), taken = parts(doc).filter(q => !isTable(doc, q)).map(q => extent(doc, q));
  const spots = at.flatMap(([x, y]) => [[1.2, 0], [0, 1.2], [0, -1.2], [-1.2, 0]].map(([dx, dy]) => [x + dx, y + dy]))
    .filter(([x, y]) => at.every(p => Math.hypot(p[0] - x, p[1] - y) > 1) && taken.every(([a, b]) => x < a[0] - 0.15 || x > b[0] + 0.15 || y < a[1] - 0.15 || y > b[1] + 0.15))
    .sort((p, q) => Math.hypot(p[0] - cx, p[1] - cy) - Math.hypot(q[0] - cx, q[1] - cy));
  const [x, y] = spots[0] || freeSpot(doc, [cx, cy], 0.5, 0.5);
  const ref = like < 0 ? putArm(doc, x, y, floor(doc) + BASE_LIFT, 0) : putArm(doc, x, y, doc.robots[like].base.position[2], yawOf(doc, { kind: "robot", index: like }));
  growTable(doc, ref);
  fitBounds(doc);
  return ref;
}
/** A free place on the table that arm `a` picks from, on its side away from the other arms. */
function spotNear(doc, a, side = 0) {
  const [cx, cy] = centre(doc), [x, y] = a ? a.base.position : [cx, cy];
  const out = Math.hypot(x - cx, y - cy) > 0.05 ? Math.atan2(y - cy, x - cx) : side;
  const round = v => Math.round(v * 20) / 20;
  return freeSpot(doc, [round(x + 0.45 * Math.cos(out + side)), round(y + 0.45 * Math.sin(out + side))], 0.08, 0.08,
    (px, py) => !a || (Math.hypot(px - x, py - y) > 0.28 && Math.hypot(px - x, py - y) < 0.8));
}
/** A block near one arm, bound for the next. */
export function addBlock(doc) {
  const { objects } = doc.lazydash, arms = doc.robots, k = objects.length, z = r(floor(doc) + restHeight(doc));
  const o = { name: freeName(doc, "block"), shape: { type: "box", size: [BLOCK, BLOCK, BLOCK] },
    collision_radius: objects[0]?.collision_radius ?? BLOCK_RADIUS, start: { position: [...spotNear(doc, arms[k % arms.length], 0.6), z], rpy: [0, 0, 0] }, goals: [] };
  objects.push(o);
  const position = [...spotNear(doc, arms[(k + 1) % arms.length], -0.6), z];
  o.goals = [{ position, rpy: [0, 0, 0] }, { position: [...position], rpy: [r(Math.PI), 0, 0] }];
  fitBounds(doc);
  return { kind: "object", index: k };
}
/** Scenery on the table, between the arms: a "wall", a "box" or a "pillar", named `stem`_<number>. */
export function addScenery(doc, what, [w, d, h] = { wall: [0.02, 1, 0.5], box: [0.3, 0.3, 0.15], pillar: [0.2, 0.2, 0.8] }[what], stem = what) {
  const z = floor(doc);
  const clear = (x, y) => doc.robots.every(({ base: { position: p } }) => // of an arm that turns
    Math.hypot(Math.max(0, Math.abs(p[0] - x) - w / 2), Math.max(0, Math.abs(p[1] - y) - d / 2)) > 0.35);
  const [x, y] = freeSpot(doc, centre(doc), w / 2 + 0.05, d / 2 + 0.05, clear), name = freeName(doc, stem);
  let ref;
  if (what === "pillar") {
    doc.obstacles.push(cylinder(name, [x, y, z + h / 2], w / 2, h / 2));
    ref = { kind: "obstacle", index: doc.obstacles.length - 1 };
  } else {
    doc.lazydash.approximations ||= [];
    ref = putBox(doc, name, [x - w / 2, y - d / 2, z], [x + w / 2, y + d / 2, z + h]);
  }
  fitBounds(doc);
  return ref;
}
/** Another box or pillar of the same size. */
export function copy(doc, ref) {
  const [lo, hi] = extent(doc, ref);
  return addScenery(doc, ref.kind === "obstacle" ? "pillar" : "box", hi.map((v, k) => v - lo[k]), nameOf(doc, ref).replace(/_\d+$/, ""));
}
/** A place where a block may be put down when it is in the way. */
export function addRegion(doc) {
  const [x, y] = spotNear(doc, doc.robots[0], 0), z = r(floor(doc) + restHeight(doc));
  (doc.lazydash.placement_regions ||= []).push({ min: [r(x - 0.05), r(y - 0.05), z], max: [r(x + 0.05), r(y + 0.05), z], yaw: [0, 0] });
  return { kind: "region", index: doc.lazydash.placement_regions.length - 1 };
}
