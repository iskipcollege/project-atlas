/**
 * Generic collision-free route planner (no hardcoded scenario coordinates).
 *
 * Idea: build a 3D grid of candidate gripper positions, then run A* search.
 * An "edge" between two positions is only allowed if
 *   1. inverse kinematics finds joint angles for the new position (starting from the
 *      parent's joints so the arm does not flip to a different elbow/wrist branch), and
 *   2. the simulator's swept collision check says the joint-space move is clear
 *      (it includes the carried box when one is held).
 * The result is a list of joint configurations the robot can safely move through.
 */

const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const key = (p) => p.map((v) => Math.round(v * 1000)).join(',');
const maxJointJump = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));

function buildGrid(workspace, step = { x: 0.08, y: 0.1, z: 0.1 }) {
  const pts = [];
  // Stay inside the reachable annulus and well inside the workspace box.
  for (let x = 0.2; x <= Math.min(0.72, workspace.xMax - 0.1) + 1e-9; x += step.x)
    for (let y = Math.max(-0.6, workspace.yMin + 0.2); y <= Math.min(0.6, workspace.yMax - 0.2) + 1e-9; y += step.y)
      for (let z = 0.12; z <= Math.min(0.95, workspace.zMax - 0.2) + 1e-9; z += step.z)
        pts.push([x, y, z]);
  return pts;
}

/**
 * @returns {{ ok: boolean, waypoints?: number[][], joints?: number[][] }}
 */
export function planPath(tools, { startJoints, startPos, goalPos, yaw = 0, workspace, safetyMargin = 0.015 }) {
  const grid = buildGrid(workspace);
  const nodes = [startPos, goalPos, ...grid];
  const jointsAt = new Map(); // node key -> joints at which it was first reached
  jointsAt.set(key(startPos), startJoints);

  const open = [{ pos: startPos, g: 0, f: dist(startPos, goalPos), parent: null }];
  const best = new Map([[key(startPos), 0]]);
  const closed = new Set();
  const parentOf = new Map();
  const ikFail = new Set();
  const goalK = key(goalPos);

  // Connection radius: neighbours within ~0.21 m (covers diagonal grid steps).
  const RADIUS = 0.21;

  while (open.length) {
    open.sort((a, b) => a.f - b.f);
    const cur = open.shift();
    const ck = key(cur.pos);
    if (closed.has(ck)) continue;
    closed.add(ck);
    if (ck === goalK) {
      const path = [];
      let k = ck;
      while (k) {
        path.unshift({ pos: parentOf.get(k)?.pos ?? startPos, k });
        k = parentOf.get(k)?.parentKey;
      }
      const keys = [];
      let kk = ck;
      while (kk) { keys.unshift(kk); kk = parentOf.get(kk)?.parentKey; }
      return {
        ok: true,
        waypoints: keys.map((k) => k.split(',').map((v) => Number(v) / 1000)),
        joints: keys.map((k) => jointsAt.get(k)),
      };
    }
    const curJoints = jointsAt.get(ck);
    for (const n of nodes) {
      const nk = key(n);
      if (closed.has(nk) || nk === ck) continue;
      const d = dist(cur.pos, n);
      if (d > RADIUS) continue;
      const g = cur.g + d;
      if (best.has(nk) && best.get(nk) <= g) continue;
      // Lazy validation: only test the edge when it could improve the path.
      const ik = tools.solveIK({ position: n, yaw }, { seedJoints: curJoints });
      if (!ik.ok) continue;
      const j = ik.data.joints;
      if (maxJointJump(j, curJoints) > 1.2) continue;
      const col = tools.checkCollision({ fromJoints: curJoints, toJoints: j }, { safetyMargin });
      if (!col.ok || col.data.colliding) continue;
      best.set(nk, g);
      jointsAt.set(nk, j);
      parentOf.set(nk, { parentKey: ck, pos: n });
      open.push({ pos: n, g, f: g + dist(n, goalPos) });
    }
  }
  return { ok: false };
}

/** Remove unnecessary waypoints: jump straight to the furthest waypoint that is still collision-free. */
export function shortcut(tools, joints, safetyMargin = 0.015) {
  const out = [joints[0]];
  let i = 0;
  while (i < joints.length - 1) {
    let j = joints.length - 1;
    for (; j > i + 1; j--) {
      const col = tools.checkCollision({ fromJoints: joints[i], toJoints: joints[j] }, { safetyMargin });
      if (col.ok && !col.data.colliding) break;
    }
    out.push(joints[j]);
    i = j;
  }
  return out;
}
