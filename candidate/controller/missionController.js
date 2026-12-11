/**
 * PROJECT ATLAS — Level 1 mission controller (JavaScript).
 *
 * Flow:  scan -> plan to above module -> descend -> grasp (retry on slip) -> lift
 *        -> plan collision-free transfer -> descend -> release -> retreat.
 * Nothing about a scenario is hardcoded: object, destination and obstacles are read from
 * scanEnvironment(), and routes come from a planner that asks the simulator's own
 * swept-collision checker (arm links + gripper + carried box) whether each move is safe.
 */
import { planPath, shortcut } from '../strategies/planner.js';

const SPEED = 0.8;
const HOVER_ABOVE = 0.2;   // hover height above the module / destination
const MAX_GRASP_TRIES = 4;

function must(res, what) {
  if (!res.ok) throw new Error(`${what} failed: ${res.code} ${res.message}`);
  return res.data;
}

function tcp(tools) {
  return tools.getEndEffectorPose().data.position;
}

/** Plan + execute a collision-free move of the gripper tip to `goalPos`. */
function travelTo(tools, env, goalPos, yaw) {
  const startJoints = tools.getJointPositions().data;
  const startPos = tcp(tools);
  const plan = planPath(tools, { startJoints, startPos, goalPos, yaw, workspace: env.workspace });
  if (!plan.ok) throw new Error(`No collision-free route found to [${goalPos.map((v) => v.toFixed(3))}]`);
  tools.setPlannedPath(plan.waypoints);
  for (const j of shortcut(tools, plan.joints).slice(1)) must(tools.moveJoints(j, { speedScale: SPEED }), 'moveJoints');
}

/** Straight vertical (or short linear) move; used for descending/lifting near stations. */
function linearTo(tools, pos, yaw, speedScale = 0.5) {
  return tools.moveToPose({ position: pos, yaw }, { mode: 'linear', speedScale });
}

export async function runMission(tools, context = {}) {
  const env = must(tools.scanEnvironment(), 'scanEnvironment');
  const objInfo = env.objects[0];
  const dest = env.destination;
  const objId = dest.targetObjectId || objInfo.id;

  // ---------- 1. Move above the module ----------
  let obj = must(tools.getObjectPose(objId), 'getObjectPose');
  const yaw = 0; // module is square, so any gripper yaw can grasp it; keep IK well-conditioned
  travelTo(tools, env, [obj.position[0], obj.position[1], obj.position[2] + HOVER_ABOVE], yaw);

  // ---------- 2. Descend + grasp, retrying on slip / noise ----------
  let grasped = false;
  let attempts = 0;
  const log = [];
  while (!grasped && attempts < MAX_GRASP_TRIES) {
    attempts++;
    obj = must(tools.getObjectPose(objId), 'getObjectPose'); // fresh (noisy) reading each attempt
    const hover = [obj.position[0], obj.position[1], obj.position[2] + HOVER_ABOVE];
    const grasp = [obj.position[0], obj.position[1], obj.position[2]];
    must(tools.openGripper(), 'openGripper');
    // Re-centre above the (new) reading, then go straight down.
    const hv = linearTo(tools, hover, yaw, 0.6);
    if (!hv.ok) throw new Error(`hover move failed: ${hv.code} ${hv.message}`);
    const dn = linearTo(tools, grasp, yaw, 0.4);
    if (!dn.ok) throw new Error(`descend failed: ${dn.code} ${dn.message}`);

    const res = tools.closeGripper();
    log.push(res.code);
    if (res.ok) {
      const g = tools.inspectGripper().data;
      grasped = g.state === 'closed' && g.holdingObjectId === objId;
    } else if (res.code === 'GRIPPER_SLIP_FAULT') {
      tools.openGripper(); // release jaws and go again
    } else {
      tools.openGripper();
    }
  }
  if (!grasped) throw new Error(`Could not grasp ${objId}: ${log.join(',')}`);

  // ---------- 3. Lift straight up ----------
  const here = tcp(tools);
  const lift = linearTo(tools, [here[0], here[1], here[2] + HOVER_ABOVE], yaw, 0.5);
  if (!lift.ok) throw new Error(`lift failed: ${lift.code} ${lift.message}`);

  // Once held, the module reports its TRUE pose (no sensor noise), so measure where it sits
  // relative to the gripper and compensate when placing (removes any grasp offset).
  const held = must(tools.getObjectPose(objId), 'getObjectPose(held)');
  const now = tcp(tools);
  const off = [held.position[0] - now[0], held.position[1] - now[1], held.position[2] - now[2]];

  // ---------- 4. Carry to above the destination (collision-free, with the box) ----------
  const placeObjPos = dest.position; // module centre when resting on the platform
  const placeTcp = [placeObjPos[0] - off[0], placeObjPos[1] - off[1], placeObjPos[2] - off[2]];
  travelTo(tools, env, [placeTcp[0], placeTcp[1], placeTcp[2] + HOVER_ABOVE], yaw);

  // ---------- 5. Descend, release, retreat ----------
  const settle = [placeTcp[0], placeTcp[1], placeTcp[2] + 0.004]; // 4 mm above contact, well under 45 mm
  const dn2 = linearTo(tools, settle, yaw, 0.35);
  if (!dn2.ok) throw new Error(`place descent failed: ${dn2.code} ${dn2.message}`);
  must(tools.openGripper(), 'openGripper(release)');
  linearTo(tools, [placeTcp[0], placeTcp[1], placeTcp[2] + HOVER_ABOVE], yaw, 0.5);

  const status = tools.getMissionStatus().data;
  return { controller: 'astar-collision-planner', graspAttempts: attempts, graspLog: log, missionStatus: status };
}

export default runMission;
