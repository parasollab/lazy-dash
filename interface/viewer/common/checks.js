// Quick sanity checks of a scene (format lazydash.scene/1). Schema as read by
// interface/json/SceneJson.cpp; the rest are tests with the planner's collision spheres and an arm's
// picking range (not IK). Each finding: {severity: "error"|"warning", text, ref, pos}.

export const FORMAT = "lazydash.scene/1";
// TaskParams defaults (Scene.h).
export const DEFAULT_PARAMS = { robot_range: 1.5, handover_max_base_distance: 1.6, planning_padding: 0.01 };
const BASE_CLEARANCE = 0.15; // UR5e base footprint diameter (m); a gantry stands on its rails
/** Robot types and their joints, in the order of a configuration. Models: src/core/robot/models/<type>/<type>.urdf. */
export const ROBOT_JOINTS = {
  ur5e_hande: ["ur5e_shoulder_pan_joint", "ur5e_shoulder_lift_joint", "ur5e_elbow_joint",
    "ur5e_wrist_1_joint", "ur5e_wrist_2_joint", "ur5e_wrist_3_joint"],
  gantry_hande: ["joint_x", "joint_y", "joint_z"],
  iiwa14_suction: [1, 2, 3, 4, 5, 6, 7].map(i => `iiwa_joint_${i}`),
};
/** The type a robot is shown and checked as: its own, or the UR5e if there is no such type. */
export const robotType = t => (ROBOT_JOINTS[t] ? t : "ur5e_hande");

/** Is an obstacle one of the cylinders of box `label`? They are named label or label_<number>. */
export const inBox = (id, label) => id === label || (String(id).startsWith(`${label}_`) && /^\d+$/.test(String(id).slice(label.length + 1)));

// A UR5e's links (m): shoulder height, upper arm and forearm, and the offsets of the wrist joints.
const SHOULDER = 0.1625, ARM = 0.425 + 0.3922, WRIST = [0.1333, 0.0997, 0.0996];
/** How far from its base axis a UR5e can be to pick a block `dz` above its base from above, as
 *  [nearest, farthest], or null. `flange`: its heights over the block, holding it and coming to it. */
export function pickRange(dz, flange = [0.15, 0.22]) {
  const farthest = Math.min(...flange.map(t => { // the arm stretched out to the wrist over the block
    const out = ARM ** 2 - (dz + t + WRIST[2] - SHOULDER) ** 2;
    return out < 0 ? 0 : Math.hypot(WRIST[0], Math.sqrt(out) + WRIST[1]);
  }));
  const nearest = dz > -0.2 && dz < 0.22 ? 0.166 - 0.13 * Math.max(0, dz) : WRIST[0]; // measured: at that height the arm is in its own way
  return farthest > nearest ? [nearest, farthest] : null;
}

/** URDF-style rpy as a matrix, R = Rz(yaw) Ry(pitch) Rx(roll). */
function rpyMatrix([a, b, c]) {
  const [ca, sa, cb, sb, cc, sc] = [Math.cos(a), Math.sin(a), Math.cos(b), Math.sin(b), Math.cos(c), Math.sin(c)];
  return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa], [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa], [-sb, cb * sa, cb * ca]];
}
const turn = (m, v) => m.map(row => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]);
const turnBack = (m, v) => [0, 1, 2].map(k => m[0][k] * v[0] + m[1][k] * v[1] + m[2][k] * v[2]);

const isNum = v => typeof v === "number" && Number.isFinite(v);
const isVec = (v, n = 3) => Array.isArray(v) && v.length === n && v.every(isNum), isVec3 = v => isVec(v);
const isObject = v => !!v && typeof v === "object" && !Array.isArray(v);
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const p3 = p => p.map(v => +v.toFixed(3)).join(", ");

/** Signed distance from point p to a sphere or finite cylinder obstacle. */
export function obstacleDistance(o, p) {
  // called a million times on a large scene: no arrays, no Math.hypot
  const length = (x, y, z) => Math.sqrt(x * x + y * y + z * z);
  const x = p[0] - o.center[0], y = p[1] - o.center[1], z = p[2] - o.center[2];
  if (o.type === "sphere") return length(x, y, z) - o.radius;
  const n = length(o.axis[0], o.axis[1], o.axis[2]) || 1, u = o.axis[0] / n, v = o.axis[1] / n, w = o.axis[2] / n;
  const along = x * u + y * v + z * w;
  const dr = length(x - along * u, y - along * v, z - along * w) - o.radius, dh = Math.abs(along) - o.half_height;
  return dr <= 0 && dh <= 0 ? Math.max(dr, dh) : length(Math.max(dr, 0), Math.max(dh, 0), 0);
}

/** `model`, if given, has the collision spheres [x, y, z, radius] of the arms: body(type, start) from
 *  an arm's base, and hand(), a UR5e's gripper from its flange. A finding marked `unreadable` keeps
 *  the planner from loading the file; the tests in space wait until there is none. */
export function checkScene(doc, model) {
  const out = [];
  const add = (severity, text, ref, pos) => out.push({ severity, text, ref, pos });
  const err = (text, ref, pos) => add("error", text, ref, pos);
  const warn = (text, ref, pos) => add("warning", text, ref, pos);
  const bad = (text, ref, pos) => out.push({ severity: "error", text, ref, pos, unreadable: true });

  // ---- schema (what parseScene requires)
  if (!isObject(doc)) { bad("Not a JSON object."); return out; }
  const list = (v, name) => (Array.isArray(v) ? v : (bad(`${name} must be an array.`), []));
  const given = (v, test) => v === undefined || test(v);
  if (doc.format !== FORMAT) bad(`format must be "${FORMAT}" (got ${JSON.stringify(doc.format)}).`);
  if (!given(doc.name, v => typeof v === "string")) bad("name must be a string.");
  if (!isVec(doc.environment?.min) || !isVec(doc.environment?.max)) bad("environment.min and environment.max must be 3-vectors.");
  const obstacles = list(doc.obstacles, "obstacles");
  obstacles.forEach((o, i) => {
    const ref = { kind: "obstacle", index: i }, name = `Obstacle ${o?.id ?? i}`;
    if (o?.type === "sphere") {
      if (!isVec(o.center) || !isNum(o.radius)) bad(`${name}: a sphere needs center and radius.`, ref);
    } else if (o?.type === "cylinder") {
      if (!isVec(o.center) || !isVec(o.axis) || !isNum(o.radius) || !isNum(o.half_height))
        bad(`${name}: a cylinder needs center, axis, radius and half_height.`, ref);
    } else bad(`${name}: type must be sphere or cylinder (got ${JSON.stringify(o?.type)}).`, ref);
  });
  const names = new Set();
  const named = (name, what, i, ref) => {
    if (typeof name !== "string") bad(`${what} ${i}: name missing.`, ref);
    else if (names.has(name)) err(`${what} name "${name}" is used twice.`, ref);
    names.add(name);
  };
  const arms = [];
  list(doc.robots, "robots").forEach((r, i) => {
    const ref = { kind: "robot", index: i }, name = r?.name ?? `robot ${i}`;
    named(r?.name, "Robot", i, ref);
    if (!ROBOT_JOINTS[r?.type]) bad(`${name}: type must be one of ${Object.keys(ROBOT_JOINTS).join(", ")} (got ${JSON.stringify(r?.type)}).`, ref);
    const type = robotType(r?.type), dof = ROBOT_JOINTS[type].length;
    const pos = r?.base?.position, q = r?.base?.quaternion_xyzw;
    if (!isVec(pos)) bad(`${name}: base.position must be a 3-vector.`, ref);
    if (!given(q, v => isVec(v, 4))) bad(`${name}: base.quaternion_xyzw must have 4 numbers.`, ref, pos);
    else if (q) {
      const [x, y, z, w] = q, nn = Math.hypot(x, y, z, w) || 1;
      const zz = 1 - 2 * ((x * x + y * y) / (nn * nn)); // world z of the base z axis
      if (zz < 1 - 1e-9) bad(`${name}: the base is not upright (the planner requires a yaw-only base).`, ref, pos);
    }
    const start = r?.start, lo = r?.joint_limits?.lower, hi = r?.joint_limits?.upper;
    if (!isVec(start, dof)) bad(`${name}: start must have ${dof} joint values.`, ref, pos);
    if (!isVec(lo, dof) || !isVec(hi, dof)) bad(`${name}: joint_limits.lower and .upper must have ${dof} values.`, ref, pos);
    else if (isVec(start, dof)) {
      for (let j = 0; j < dof; j++) {
        if (lo[j] > hi[j]) err(`${name}: joint ${j + 1} lower limit is above the upper limit.`, ref, pos);
        else if (start[j] < lo[j] - 1e-9 || start[j] > hi[j] + 1e-9)
          err(`${name}: start joint ${j + 1} = ${start[j].toFixed(3)} is outside [${lo[j].toFixed(3)}, ${hi[j].toFixed(3)}].`, ref, pos);
      }
    }
    arms.push({ i, name, pos, type, yaw: q ? 2 * Math.atan2(q[2], q[3]) : 0, start });
  });
  const ld = doc.lazydash;
  if (!isObject(ld)) { bad("lazydash block missing."); return out; }
  const objects = list(ld.objects, "lazydash.objects"), graspList = list(ld.grasps, "lazydash.grasps");
  if (ld.grasps?.length === 0) err("lazydash.grasps is empty: no arm can hold a block.");
  graspList.forEach((g, i) => {
    if (typeof g?.name !== "string" || typeof g?.link !== "string" || !isVec(g?.translation) || !isVec(g?.rpy) || !given(g.approach_translation, isVec3))
      bad(`Grasp ${i}: needs name, link, translation and rpy.`);
  });
  if (!given(ld.params, isObject)) bad("lazydash.params must be an object.");
  const params = { ...DEFAULT_PARAMS, ...ld.params };
  for (const k of Object.keys(DEFAULT_PARAMS)) if (!isNum(params[k])) bad(`params.${k} must be a number.`);
  list(ld.placement_regions ?? [], "lazydash.placement_regions").forEach((r, i) => {
    const ref = { kind: "region", index: i };
    if (!isVec(r?.min) || !isVec(r?.max) || !isVec(r?.yaw, 2)) bad(`Placement region ${i}: needs min, max and yaw [lo, hi].`, ref);
    else if (!given(r.object, k => k === -1 || (Number.isInteger(k) && k >= 0 && k < objects.length))) bad(`Placement region ${i}: object ${r.object} does not exist.`, ref);
  });
  const boxes = list(ld.approximations ?? [], "lazydash.approximations").filter(a => a?.box);
  for (const a of boxes) if (typeof a.label !== "string" || !isVec(a.box.min) || !isVec(a.box.max)) bad(`Approximation ${a.label ?? ""}: needs label, box.min and box.max.`); // for this page only
  objects.forEach((o, i) => {
    const ref = { kind: "object", index: i }, name = o?.name ?? `object ${i}`;
    const pose = (p, what, at) => {
      if (!isVec(p?.position) || !given(p.rpy, isVec3)) bad(`${name}: ${what} needs a position, and rpy if any, of 3 numbers.`, at);
    };
    named(o?.name, "Object", i, ref);
    if (!isNum(o?.collision_radius) || o.collision_radius <= 0) bad(`${name}: collision_radius must be a positive number.`, ref);
    if (!given(o?.shape, v => isVec(v?.size))) bad(`${name}: shape.size must be a 3-vector.`, ref);
    pose(o?.start, "start", ref);
    if (!Array.isArray(o?.goals) || !o.goals.length) bad(`${name}: needs at least one goal.`, ref, o?.start?.position);
    else o.goals.forEach((g, k) => pose(g, `goal ${k}`, { kind: "goal", index: i, goal: k }));
  });
  if (out.some(f => f.unreadable)) return out;

  // ---- geometry
  const blocks = objects.map((o, i) => ({ i, name: o.name, r: o.collision_radius, start: o.start.position, goals: o.goals.map((g, k) => [k, g.position]) }));
  const env = doc.environment, pad = params.planning_padding, mm = v => `${(v * 1000).toFixed(0)} mm`;
  const called = o => boxes.find(a => inBox(o.id, a.label))?.label ?? o.id ?? `obstacle ${obstacles.indexOf(o)}`; // a wall by its name, not its cylinder's
  const inEnv = p => p.every((v, k) => v >= env.min[k] && v <= env.max[k]);
  const same = (a, b) => a.every((v, k) => Math.abs(v - b[k]) < 1e-6);
  const poses = blocks.flatMap(b => {
    const places = b.goals.filter(([, p], i) => b.goals.findIndex(([, q]) => same(p, q)) === i); // goals at one place differ in rpy
    return [{ b, p: b.start, what: "start", ref: { kind: "object", index: b.i } },
      ...places.map(([k, p]) => ({ b, p, what: places.length > 1 ? `goal ${k}` : "goal", ref: { kind: "goal", index: b.i, goal: k } }))];
  });
  for (const { b, p, what, ref } of poses) {
    if (!inEnv(p)) err(`${b.name} ${what} (${p3(p)}) is outside the environment bounds.`, ref, p);
    const need = b.r + pad; // the planner pads an arm and what it holds
    for (const o of obstacles) {
      const d = obstacleDistance(o, p);
      if (d < 0) { err(`${b.name} ${what} is inside ${called(o)}.`, ref, p); break; }
      if (d < need - 1e-6) { warn(`${b.name} ${what} is ${mm(d)} from ${called(o)}. The planner needs ${mm(need)} (collision_radius + planning_padding).`, ref, p); break; }
    }
  }
  // blocks too close to each other: starts (an error), goals of different objects (they cannot all be used)
  for (let a = 0; a < blocks.length; a++)
    for (let c = a + 1; c < blocks.length; c++) {
      const A = blocks[a], C = blocks[c], lim = A.r + C.r + pad, close = (p, q) => dist(p, q) < lim - 1e-6;
      if (close(A.start, C.start))
        err(`${A.name} and ${C.name} are ${mm(dist(A.start, C.start))} apart at the start, centre to centre. The planner needs ${mm(lim)}.`, { kind: "object", index: A.i }, A.start);
      const hit = A.goals.find(([, p]) => C.goals.some(([, q]) => close(p, q)));
      if (hit) {
        const allA = A.goals.every(([, p]) => C.goals.some(([, q]) => close(p, q)));
        (allA ? err : warn)(`Goals of ${A.name} and ${C.name} overlap${allA ? "; both cannot be placed" : ""}.`, { kind: "goal", index: A.i, goal: hit[0] }, hit[1]);
      }
    }

  // ---- moving the blocks. An arm reaches robot_range at most (Capabilities::reaches). If every grasp
  // holds a block by its top or bottom, as the paper's do, a UR5e also has to come from above (or
  // below), and each handover turns the block over.
  const R = params.robot_range, vertical = graspList.length > 0 && graspList.every(g => Math.abs(rpyMatrix(g.rpy)[0][2]) > 0.99); // the block's z along the hand
  const up = rpy => rpyMatrix(rpy || [0, 0, 0])[2][2]; // 1: upright, -1: upside down
  const level = rpy => vertical && Math.abs(up(rpy)) > 0.99;
  const rangeOf = (a, p) => graspList.map(g => pickRange(p[2] - a.pos[2], [g.translation[0], (g.approach_translation ?? g.translation)[0]]))
    .reduce((m, q) => (q && !(m?.[1] > q[1]) ? q : m), null); // of the grasp that reaches farthest
  const floats = p => [0.05, 0.1, 0.15, 0.2].every(h => obstacles.every(o => obstacleDistance(o, [p[0], p[1], p[2] - h]) > 0.03)); // a hand fits below
  const above = new Set(blocks.flatMap(b => [b.start, ...b.goals.map(([, p]) => p)]).filter(p => !floats(p))); // held from above only
  const picks = (a, p, rpy) => {
    if (dist(a.pos, p) > R) return false;
    if (a.type !== "ur5e_hande" || !level(rpy) || !above.has(p)) return true;
    const range = rangeOf(a, p), d = Math.hypot(p[0] - a.pos[0], p[1] - a.pos[1]);
    return !!range && d > range[0] - 0.0005 && d < range[1] + 0.0005;
  };
  const why = p => {
    const near = arms.reduce((m, a) => (dist(a.pos, p) < dist(m.pos, p) ? a : m)), range = rangeOf(near, p), m = v => v.toFixed(3);
    return dist(near.pos, p) > R || near.type !== "ur5e_hande" ? `is out of every arm's reach (${R} m)`
      : `cannot be gripped from above: ${range ? `at this height an arm does so ${m(range[0])} to ${m(range[1])} m from its base, not ${m(Math.hypot(p[0] - near.pos[0], p[1] - near.pos[1]))} m` : "it is too high or too low"}`;
  };
  // A block in a hand is [arm, whether it has been turned over]: once picked, and once passed on, in a
  // handover or put down where both arms reach. lands: how that arm can put it down at each goal it
  // reaches (turned over or not, null if both will do).
  const picked = b => arms.flatMap((a, i) => (picks(a, blocks[b].start, objects[b].start.rpy) ? [[i, false]] : []));
  const far = (a, b) => (a.type !== "ur5e_hande" || !vertical ? R : Math.max(0, ...[blocks[b].start, ...blocks[b].goals.map(([, p]) => p)].map(p => rangeOf(a, p)?.[1] ?? 0)));
  const passed = (b, [i, over]) => arms.flatMap((c, j) => {
    const a = arms[i], apart = Math.hypot(a.pos[0] - c.pos[0], a.pos[1] - c.pos[1]);
    return j === i ? [] : [...(dist(a.pos, c.pos) <= params.handover_max_base_distance ? [[j, !over]] : []), ...(apart < far(a, b) + far(c, b) ? [[j, over]] : [])];
  });
  const lands = (b, i) => blocks[b].goals.flatMap(([k, p]) => {
    const from = objects[b].start.rpy, to = objects[b].goals[k].rpy;
    return picks(arms[i], p, to) ? [level(from) && level(to) ? up(from) * up(to) < 0 : null] : [];
  });
  if (arms.length) for (const b of blocks) {
    const o = objects[b.i], ref = { kind: "object", index: b.i };
    const lost = b.goals.filter(([k, p]) => !arms.some(a => picks(a, p, o.goals[k].rpy)));
    if (!picked(b.i).length) { err(`${b.name} start ${why(b.start)}.`, ref, b.start); continue; }
    if (lost.length === b.goals.length) { err(`${b.name}: ${b.goals.length > 1 ? "every goal" : "the goal"} ${why(lost[0][1])}.`, { ...ref, kind: "goal", goal: lost[0][0] }, lost[0][1]); continue; }
    for (const [k, p] of lost) warn(`${b.name} goal ${k} ${why(p)}.`, { ...ref, kind: "goal", goal: k }, p);
    const seen = new Set(), todo = [...picked(b.i)];
    let arrives = false, wrongWay = false;
    while (todo.length && !arrives) { // from arm to arm
      const held = todo.pop();
      if (seen.has(`${held}`)) continue;
      seen.add(`${held}`);
      for (const way of lands(b.i, held[0])) if (way === null || way === held[1]) arrives = true; else wrongWay = true;
      todo.push(...passed(b.i, held));
    }
    if (!arrives) err(wrongWay ? `${b.name} gets to its goal only the other way up: each handover turns it over. Allow both ways up there.`
      : `${b.name}: the arms are too far apart to pass it on from its start to a goal. Handovers need their bases within ${params.handover_max_base_distance} m.`, ref, b.start);
  }
  // ---- room for the gripper: a block needs a grasp where the hand, on the block and where it comes
  // from, touches no scenery, and that a block next to it leaves free.
  const hand = model && arms.every(a => a.type === "ur5e_hande") ? model.hand() : [];
  const grasps = !hand.length ? [] : graspList.filter(g => g.link === "flange").map(g => [g.translation, g.approach_translation ?? g.translation]
    .flatMap(t => hand.map(([x, y, z, r]) => ({ p: turnBack(rpyMatrix(g.rpy), [x - t[0], y - t[1], z - t[2]]), r: r + pad })))); // from the block
  const span = Math.max(0, ...grasps.flat().map(s => Math.hypot(...s.p) + s.r));
  const room = (p, rpy) => {
    const m = rpyMatrix(rpy || [0, 0, 0]), near = obstacles.filter(o => obstacleDistance(o, p) < span), open = [];
    let blocker = null, height = -Infinity;
    for (const g of grasps) {
      const at = g.map(s => ({ p: turn(m, s.p).map((v, k) => v + p[k]), r: s.r }));
      const hit = near.find(o => at.some(s => obstacleDistance(o, s.p) < s.r - 1e-6));
      if (!hit) open.push(at); else if (at[0].p[2] > height) { height = at[0].p[2]; blocker = hit; } // the one from above says most
    }
    return { p, open, blocker };
  };
  const rooms = !grasps.length ? [] : blocks.map(b => ({ start: room(b.start, objects[b.i].start.rpy), goals: b.goals.map(([k, p]) => room(p, objects[b.i].goals[k].rpy)) }));
  const shut = (at, b, from) => at.open.length > 0 && at.open.every(g => g.some(s => dist(s.p, from.p) < s.r + b.r - 1e-6)); // by b
  rooms.forEach((A, a) => {
    const b = blocks[a], ref = { kind: "object", index: b.i }, tight = A.goals.filter(g => !g.open.length);
    if (!A.start.open.length) err(`${b.name} start: no room for the gripper, it runs into ${called(A.start.blocker)}.`, ref, b.start);
    if (tight.length && tight.length === A.goals.length) err(`${b.name} goal: no room for the gripper, it runs into ${called(tight[0].blocker)}.`, { ...ref, kind: "goal", goal: b.goals[0][0] }, tight[0].p);
    for (let c = a + 1; c < blocks.length; c++) {
      const C = rooms[c], d = blocks[c], text = `${b.name} and ${d.name} leave no room for the gripper between them`;
      if (dist(b.start, d.start) < 0.3 && shut(A.start, d, C.start) && shut(C.start, b, A.start)) err(`${text} at the start.`, ref, b.start);
      if (A.goals.every(g => C.goals.every(h => dist(g.p, h.p) < 0.3 && shut(g, d, h) && shut(h, b, g))))
        err(`${text} at their goals.`, { ...ref, kind: "goal", goal: b.goals[0][0] }, b.goals[0][1]);
    }
  });
  // arm bases
  for (let a = 0; a < arms.length; a++)
    for (let c = a + 1; c < arms.length; c++) {
      const d = dist(arms[a].pos, arms[c].pos);
      if (d < BASE_CLEARANCE && arms[a].type === "ur5e_hande" && arms[c].type === "ur5e_hande") err(`Bases of ${arms[a].name} and ${arms[c].name} overlap (${(d * 1000).toFixed(0)} mm apart).`, { kind: "robot", index: arms[a].i }, arms[a].pos);
    }
  // arms in their start poses, with the planner's spheres: padded, against scenery, blocks and each other
  if (model) {
    const bodies = arms.map(a => model.body(a.type, a.start).map(([x, y, z, r]) => {
      const c = Math.cos(a.yaw), t = Math.sin(a.yaw);
      return { p: [a.pos[0] + c * x - t * y, a.pos[1] + t * x + c * y, a.pos[2] + z], r: r + pad };
    }));
    arms.forEach((a, i) => {
      const ref = { kind: "robot", index: a.i };
      const wall = obstacles.find(o => obstacleDistance(o, a.pos) < 1.5 && bodies[i].some(s => obstacleDistance(o, s.p) < s.r - 1e-6));
      if (wall) err(`${a.name} runs into ${called(wall)} in its start pose.`, ref, a.pos);
      const block = blocks.find(b => bodies[i].some(s => dist(s.p, b.start) < s.r + b.r - 1e-6));
      if (block) err(`${a.name} touches ${block.name} in its start pose.`, ref, a.pos);
      for (let j = i + 1; j < arms.length; j++)
        if (dist(a.pos, arms[j].pos) < 3 && bodies[i].some(s => bodies[j].some(t => dist(s.p, t.p) < s.r + t.r - 1e-6)))
          err(`${a.name} and ${arms[j].name} run into each other in their start poses.`, ref, a.pos);
    });
  }
  for (const a of arms) if (!inEnv(a.pos)) warn(`${a.name} base is outside the environment bounds.`, { kind: "robot", index: a.i }, a.pos);
  return out;
}
