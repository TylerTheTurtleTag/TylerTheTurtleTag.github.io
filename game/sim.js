// TurtleTag simulator: a JavaScript port of the team's ROS 2 nodes
// (github.com/leena1122/TurtleTag, src/tag_game). No DOM in this file; game/ui.js
// draws it. Each function names the Python function it ports, and keeps its logic,
// constants and messages, so the browser game plays by the same rules as the robots.

// ---------------------------------------------------------------------------
// Parameters: tag_test.launch.py defaults and node defaults
// ---------------------------------------------------------------------------
export const ARENA_WIDTH = 2.0;            // m
export const ARENA_HEIGHT = 2.0;           // m
// sense_opponent.py uses fixed constants (its parameters are commented out), so the
// real robot starts on the arena corner with odometry zero there.
export const START = { x: 0.0, y: 0.0, yaw: 0.0 };
export const HUMAN_START = { x: 1.6, y: 1.6, yaw: -0.75 * Math.PI };
export const ROOM_MARGIN = 0.30;          // m of carpet outside the tape (room walls)

// Geometry measured from the Onshape screenshots by tools/make_sprites.py (metres,
// in each robot's own frame: +x forward from the wheel axle, +y left).
export const HAT = { cx: -0.0341, cy: -0.0014, a: 0.109, b: 0.0839 };   // hat brim ellipse
export const TYLER_BODY = { cx: -0.0345, r: 0.095 };                     // collision disc
export const HUMAN_BODY = { cx: -0.0341, r: 0.10 };
export const LIDAR_OFFSET = -0.032;        // base_scan x on a TurtleBot3 Burger
export const SPRITES = {
  tyler: { src: 'img/game/tyler.png', pxPerM: 1000, anchor: [106.1, 90.8] },
  human: { src: 'img/game/hat-robot.png', pxPerM: 1000, anchor: [144.0, 90.8] },
};

// common.py
export const SPIN_SPEED = 2.0;
export const SPIN_TURNS = 2;
export const SPIN_SEC = SPIN_TURNS * 2.0 * Math.PI / SPIN_SPEED;
export const GAME_STATES = ['HOLD', 'PLAYING', 'TAG', 'SEPARATING'];

// path_planning_node.py
const PATH_WALL_MARGIN = 0.03;
const GOAL_WALL_CLEARANCE = 0.04;
const SAFE_CELL_SPACING = 0.05;
const CORNER_WEIGHT = 0.8;
const CORNER_RADIUS = 0.6;
const CELL_STICKINESS = 0.15;              // launch: cell_stickiness
const TURN_WEIGHT = 0.05;                  // launch: turn_weight
const PATH_LENGTH = 0.5;
const STANDOFF = 0.1;
const SENSOR_TIMEOUT = 10.0;
const V_CRUISE = 0.20;                     // launch: v_max -> cruise_speed
const PURSUER_SPEED = 0.16;
const EVADER_SPEED = 0.2;
const V_MIN = 0.04;
const A_MAX = 5.0;
const MAX_ANGULAR = 2.0;
const WAYPOINT_SPACING = 0.02;
const CONTROLLED_POINT_OFFSET = 0.08;
const PIVOT_ANGLE = 1.3;
const MIN_TRAJ_LENGTH = 0.01;
const HALF_SEPARATION = 0.08;
const WHEEL_SPEED_LIMIT = 0.22;

// actuation_node.py
const K1 = 1.0, K2 = 1.0, L_OFFSET = 0.08;
const W_MAX = 2.0;
const PLAN_TIMEOUT = 0.5;
const TURN_IN_PLACE_ANGLE = 1.0;
const K_TURN = 2.0;
const RESET_FOOTPRINT = 0.15;
const RESET_SCAN_TIMEOUT = 0.35;
const CONTROL_HZ = 20.0;

// game_node.py (launch values where the launch file sets them)
const TAG_RADIUS = 0.3;
const HOLD_SEC = 3.0;
const TAG_HOLD_SEC = 1.0;
const SEPARATION_FACTOR = 1.25;
const SEPARATION_CONFIRM_SEC = 0.25;
const RANGE_TIMEOUT_SEC = 10.0;
const RESET_TIMEOUT = 90.0;
const GAME_SEC = 75.0;
const COUNTDOWN_SEC = 5.0;
export const TIMING = { TAG_RADIUS, HOLD_SEC, TAG_HOLD_SEC, SEPARATION_FACTOR, GAME_SEC, COUNTDOWN_SEC, RANGE_TIMEOUT_SEC };

// human_teleop.py
export const BINDINGS = {
  w: [1, 0], x: [-1, 0],
  a: [0, 1], d: [0, -1],
  q: [1, 1], e: [1, -1],
  z: [-1, -1], c: [-1, 1],
};
const MAX_LIN_VEL = 0.22;
const MAX_ANG_VEL = 2.84;
const RULED_STATES = ['COUNTDOWN', 'HOLD', 'SEPARATING', 'TAG', 'PLAYING'];
const TELEOP_NORMAL = [Math.min(0.2, MAX_LIN_VEL), Math.min(1.5, MAX_ANG_VEL)];
const TELEOP_PURSUER = [Math.min(0.16, MAX_LIN_VEL), Math.min(1.0, MAX_ANG_VEL)];

// LDS LiDAR model
const SCAN_BEAMS = 360, RANGE_MIN = 0.12, RANGE_MAX = 3.5, RANGE_NOISE = 0.01;

// ---------------------------------------------------------------------------
// Small Python-compatible helpers
// ---------------------------------------------------------------------------
const hypot = Math.hypot;
export function wrapAngle(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
function pyRound(x) {                 // Python round(): halves go to the even integer
  const f = Math.floor(x), d = x - f;
  if (d > 0.5) return f + 1;
  if (d < 0.5) return f;
  return f % 2 === 0 ? f : f + 1;
}
function pyMod(a, m) { return ((a % m) + m) % m; }
function sinc(x) { if (x === 0) return 1; const p = Math.PI * x; return Math.sin(p) / p; }
function median(values) {
  const v = Float64Array.from(values).sort();
  const n = v.length, h = n >> 1;
  return n % 2 ? v[h] : 0.5 * (v[h - 1] + v[h]);
}
function interp(x, xp, fp) {          // numpy.interp for increasing xp
  const n = xp.length;
  if (x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (xp[mid] <= x) lo = mid; else hi = mid; }
  return fp[lo] + (x - xp[lo]) * (fp[hi] - fp[lo]) / (xp[hi] - xp[lo]);
}
export function pyFloat(x) {          // repr() of a Python float
  if (Number.isInteger(x) && Math.abs(x) < 1e16) return x.toFixed(1);
  const ax = Math.abs(x);
  if (ax !== 0 && (ax < 1e-4 || ax >= 1e16)) {
    const [m, e] = x.toExponential().split('e');
    const sign = e[0] === '-' ? '-' : '+';
    const digits = e.replace(/^[+-]/, '').padStart(2, '0');
    return `${m}e${sign}${digits}`;
  }
  return String(x);
}
function pyTuple(values) { return `(${values.map(pyFloat).join(', ')})`; }
function fmtSigned(x, digits) {       // Python f"{x:+.{digits}f}"
  const s = Math.abs(x).toFixed(digits);
  const neg = x < 0 || Object.is(x, -0);
  return (neg ? '-' : '+') + s;
}

// ---------------------------------------------------------------------------
// path_planning_node.py
// ---------------------------------------------------------------------------
export function arenaToOdom(x, y, sx, sy, syaw) {
  const dx = x - sx, dy = y - sy, c = Math.cos(syaw), s = Math.sin(syaw);
  return [c * dx + s * dy, -s * dx + c * dy];
}
export function odomToArena(x, y, sx, sy, syaw) {
  const c = Math.cos(syaw), s = Math.sin(syaw);
  return [sx + c * x - s * y, sy + s * x + c * y];
}

// clip_path_to_arena(waypoints, offset, width, height, start_x, start_y, start_yaw, margin)
export function clipPathToArena(waypoints, offset, width, height, sx, sy, syaw, margin = PATH_WALL_MARGIN) {
  const wallDistance = ([x, y, th]) => {
    const [ax, ay] = odomToArena(x + offset * Math.cos(th), y + offset * Math.sin(th), sx, sy, syaw);
    return Math.min(ax, width - ax, ay, height - ay);
  };
  const limit = Math.min(margin, wallDistance(waypoints[0])) - 1e-3;
  for (let i = 0; i < waypoints.length; i++) {
    if (wallDistance(waypoints[i]) < limit) return [waypoints.slice(0, i), true];
  }
  return [waypoints, false];
}

// score_of() inside safe_region_goal, exposed so the UI can draw the grid
export function cellScore(cx, cy, rx, ry, ox, oy, width, height, cornerWeight, cornerRadius, heading, turnWeight) {
  const toRobot = hypot(cx - rx, cy - ry);
  const toOpponent = hypot(cx - ox, cy - oy);
  if (toRobot >= toOpponent) return null;
  let score = toOpponent;
  if (cornerWeight > 0.0 && cornerRadius > 0.0) {
    const fromCorner = hypot(Math.min(cx, width - cx), Math.min(cy, height - cy));
    score -= cornerWeight * Math.max(0.0, 1.0 - fromCorner / cornerRadius);
  }
  if (heading !== null && heading !== undefined && turnWeight > 0.0 && toRobot > 1e-6) {
    const turn = Math.atan2(cy - ry, cx - rx) - heading;
    score -= turnWeight * Math.abs(Math.atan2(Math.sin(turn), Math.cos(turn)));
  }
  return score;
}

// safe_region_goal(robot, opponent, width, height, clearance, ...)
export function safeRegionGoal(robot, opponent, width, height, clearance, {
  maxLength = PATH_LENGTH, spacing = SAFE_CELL_SPACING,
  cornerWeight = CORNER_WEIGHT, cornerRadius = CORNER_RADIUS,
  heading = null, turnWeight = 0.0, previousCell = null, stickiness = 0.0,
} = {}) {
  const spanX = width - 2.0 * clearance;
  const spanY = height - 2.0 * clearance;
  if (spanX < 0.0 || spanY < 0.0) return null;
  const nx = Math.max(pyRound(spanX / spacing), 1);
  const ny = Math.max(pyRound(spanY / spacing), 1);
  const [rx, ry] = robot, [ox, oy] = opponent;
  const scoreOf = (cx, cy) => cellScore(cx, cy, rx, ry, ox, oy, width, height, cornerWeight, cornerRadius, heading, turnWeight);
  let best = null, bestScore = 0.0;
  for (let i = 0; i <= nx; i++) {
    const cx = clearance + spanX * i / nx;
    for (let j = 0; j <= ny; j++) {
      const cy = clearance + spanY * j / ny;
      const score = scoreOf(cx, cy);
      if (score !== null && (best === null || score > bestScore)) { bestScore = score; best = [cx, cy]; }
    }
  }
  if (best === null) return null;
  if (previousCell !== null && stickiness > 0.0) {
    const previousScore = scoreOf(previousCell[0], previousCell[1]);
    if (previousScore !== null && bestScore <= previousScore + stickiness) best = [previousCell[0], previousCell[1]];
  }
  const dx = best[0] - rx, dy = best[1] - ry, distance = hypot(dx, dy);
  if (distance < 1e-6) return [rx, ry, best];
  const length = Math.min(maxLength, distance);
  return [rx + length * dx / distance, ry + length * dy / distance, best];
}

// calculate_goal(robot_x, robot_y, opponent_x, opponent_y, role, arena, robot_yaw, ...)
export function calculateGoal(rx, ry, ox, oy, role, arena = null, {
  robotYaw = null, turnWeight = 0.0, previousCell = null, stickiness = 0.0,
} = {}) {
  let dx = ox - rx, dy = oy - ry;
  const distance = hypot(dx, dy);
  if (!Number.isFinite(distance) || distance < 1e-6) return null;
  let length;
  if (role === 'pursuer') {
    length = Math.min(PATH_LENGTH, Math.max(0.0, distance - STANDOFF));
  } else if (role === 'evader') {
    dx = -dx; dy = -dy;
    length = PATH_LENGTH;
    if (arena !== null) {
      const [width, height, clearance, sx, sy, syaw, cornerWeight, cornerRadius] = arena;
      const robot = odomToArena(rx, ry, sx, sy, syaw);
      const opponent = odomToArena(ox, oy, sx, sy, syaw);
      const heading = robotYaw === null ? null : robotYaw + syaw;
      const target = safeRegionGoal(robot, opponent, width, height, clearance, {
        cornerWeight, cornerRadius, heading, turnWeight, previousCell, stickiness,
      });
      if (target !== null) {
        const [gx, gy] = arenaToOdom(target[0], target[1], sx, sy, syaw);
        const step = hypot(gx - rx, gy - ry);
        const gyaw = step > 1e-6 ? Math.atan2(gy - ry, gx - rx) : Math.atan2(dy, dx);
        return [gx, gy, gyaw, target[2]];
      }
    }
  } else {
    return null;
  }
  return [rx + length * dx / distance, ry + length * dy / distance, Math.atan2(dy, dx), null];
}

// bezier_curve(p0, p1, p2, p3, t)
function bezierCurve(p0, p1, p2, p3, t) {
  const a = (1 - t) ** 3, b = 3 * (1 - t) ** 2 * t, c = 3 * (1 - t) * t ** 2, d = t ** 3;
  return [a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0], a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1]];
}

// bezier_waypoints(start, yaw, goal, offset)
export function bezierWaypoints(start, yaw, goal, offset = CONTROLLED_POINT_OFFSET) {
  const [gx, gy, gyaw] = goal;
  const end = [gx - offset * Math.cos(gyaw), gy - offset * Math.sin(gyaw)];
  const chord = hypot(end[0] - start[0], end[1] - start[1]);
  const h = chord / 3.0;
  const p1 = [start[0] + h * Math.cos(yaw), start[1] + h * Math.sin(yaw)];
  const p2 = [end[0] - h * Math.cos(gyaw), end[1] - h * Math.sin(gyaw)];
  const n = Math.max(Math.ceil(chord / WAYPOINT_SPACING), 2);
  const step = 1.0 / n;                     // numpy.linspace(0, 1, n + 1)
  const vertices = [];
  for (let i = 0; i <= n; i++) vertices.push(bezierCurve(start, p1, p2, end, i === n ? 1.0 : i * step));
  return waypointsFromVertices(vertices);
}

// waypoints_from_vertices(vertices, spacing)
export function waypointsFromVertices(vertices, spacing = WAYPOINT_SPACING) {
  const points = [];
  for (let i = 0; i < vertices.length - 1; i++) {
    const a = vertices[i], b = vertices[i + 1];
    const length = hypot(b[0] - a[0], b[1] - a[1]);
    const steps = Math.max(Math.trunc(length / spacing), 1);
    for (let s = 0; s < steps; s++) {
      const f = s / steps;
      points.push([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]);
    }
  }
  points.push([vertices[vertices.length - 1][0], vertices[vertices.length - 1][1]]);
  const minGap = 0.25 * spacing;
  const deduped = [points[0]];
  for (const p of points.slice(1)) {
    const q = deduped[deduped.length - 1];
    if (hypot(p[0] - q[0], p[1] - q[1]) > minGap) deduped.push(p);
  }
  const last = points[points.length - 1], dl = deduped[deduped.length - 1];
  if (hypot(last[0] - dl[0], last[1] - dl[1]) > 1e-9) deduped.push(last);
  const thetas = [];
  for (let i = 0; i < deduped.length - 1; i++) {
    thetas.push(Math.atan2(deduped[i + 1][1] - deduped[i][1], deduped[i + 1][0] - deduped[i][0]));
  }
  thetas.push(thetas.length ? thetas[thetas.length - 1] : 0.0);
  return deduped.map((p, i) => [p[0], p[1], thetas[i]]);
}

// path_curvature(points)
export function pathCurvature(points) {
  const n = points.length, kappa = new Array(n).fill(0);
  for (let i = 1; i < n - 1; i++) {
    const bx = points[i][0] - points[i - 1][0], by = points[i][1] - points[i - 1][1];
    const ax = points[i + 1][0] - points[i][0], ay = points[i + 1][1] - points[i][1];
    const lb = hypot(bx, by), la = hypot(ax, ay);
    if (lb < 1e-9 || la < 1e-9) continue;
    let turn = Math.atan2(ay, ax) - Math.atan2(by, bx);
    turn = pyMod(turn + Math.PI, 2.0 * Math.PI) - Math.PI;
    kappa[i] = Math.abs(turn) / (0.5 * (lb + la));
  }
  if (n > 2) { kappa[0] = kappa[1]; kappa[n - 1] = kappa[n - 2]; }
  return kappa;
}

// time_parameterise(waypoints, v0, v_cruise, a_max, w_max, v_min, half_sep, wheel_max)
export function timeParameterise(waypoints, {
  v0 = 0.0, vCruise = V_CRUISE, aMax = A_MAX, wMax = MAX_ANGULAR, vMin = V_MIN,
  halfSep = HALF_SEPARATION, wheelMax = WHEEL_SPEED_LIMIT,
} = {}) {
  const points = waypoints.map((w) => [w[0], w[1]]);
  const n = points.length;
  if (n < 2) return [[0.0, waypoints[0][0], waypoints[0][1], waypoints[0][2], 0.0]];
  const ds = [];
  for (let i = 0; i < n - 1; i++) ds.push(hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]));
  const kappa = pathCurvature(points);
  const lo = Math.min(vMin, vCruise);
  const v = kappa.map((kp) => {
    const k = Math.max(kp, 1e-9);
    const lim = kp > 1e-9 ? Math.min(wMax / k, wheelMax / (1.0 + k * halfSep)) : vCruise;
    return Math.min(Math.max(lim, lo), vCruise);
  });
  v[0] = Math.min(v0, v[0]);
  for (let i = 1; i < n; i++) v[i] = Math.min(v[i], Math.sqrt(v[i - 1] ** 2 + 2.0 * aMax * ds[i - 1]));
  v[n - 1] = 0.0;
  for (let i = n - 2; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] ** 2 + 2.0 * aMax * ds[i]));
  const t = new Array(n).fill(0);
  for (let i = 1; i < n; i++) t[i] = t[i - 1] + ds[i - 1] / Math.max(0.5 * (v[i - 1] + v[i]), 1e-6);
  return points.map((p, i) => [t[i], p[0], p[1], waypoints[i][2], v[i]]);
}

// ---------------------------------------------------------------------------
// actuation_node.py
// ---------------------------------------------------------------------------
export function headingError(x, y, theta, xd, yd) {
  const dx = xd - x, dy = yd - y;
  let bearing = Math.atan2(dy, dx) - theta;
  bearing = Math.atan2(Math.sin(bearing), Math.cos(bearing));
  return [bearing, hypot(dx, dy)];
}

export function pointOffsetControl(x, y, theta, xd, yd, xdDot, ydDot, k1, k2, offset) {
  const c = Math.cos(theta), s = Math.sin(theta);
  const a = x + offset * c, b = y + offset * s;
  const ux = xdDot + k1 * (xd - a);
  const uy = ydDot + k2 * (yd - b);
  return [c * ux + s * uy, (-s * ux + c * uy) / offset];
}

export function clampTwist(v, omega, vMax, wMax, halfSep = null, wheelMax = null) {
  let scale = 1.0;
  if (Math.abs(v) > vMax) scale = Math.min(scale, vMax / Math.abs(v));
  if (Math.abs(omega) > wMax) scale = Math.min(scale, wMax / Math.abs(omega));
  if (halfSep !== null && wheelMax !== null) {
    const fastest = (Math.abs(v) + Math.abs(omega) * halfSep) * scale;
    if (fastest > wheelMax) scale *= wheelMax / fastest;
  }
  return [v * scale, omega * scale];
}

export function samplePlan(times, xs, ys, t) {
  if (times.length === 1 || t <= times[0]) return [xs[0], ys[0], 0.0, 0.0];
  if (t >= times[times.length - 1]) return [xs[xs.length - 1], ys[ys.length - 1], 0.0, 0.0];
  let lo = 0, hi = times.length;            // bisect_right
  while (lo < hi) { const mid = (lo + hi) >> 1; if (t < times[mid]) hi = mid; else lo = mid + 1; }
  const i = lo, t0 = times[i - 1], t1 = times[i], dt = t1 - t0;
  if (dt <= 0.0) return [xs[i], ys[i], 0.0, 0.0];
  const f = (t - t0) / dt;
  return [xs[i - 1] + f * (xs[i] - xs[i - 1]), ys[i - 1] + f * (ys[i] - ys[i - 1]),
    (xs[i] - xs[i - 1]) / dt, (ys[i] - ys[i - 1]) / dt];
}

// advance_unicycle(poses, v, w, dt) for one pose
export function advanceUnicycle(pose, v, w, dt) {
  const mid = pose[2] + 0.5 * w * dt;
  const travel = v * dt * sinc(w * dt / (2 * Math.PI));
  const yaw = pose[2] + w * dt;
  return [pose[0] + travel * Math.cos(mid), pose[1] + travel * Math.sin(mid), Math.atan2(Math.sin(yaw), Math.cos(yaw))];
}

// scan_arc_safe(points, v, w, footprint, dt, latency, accel): points in the base frame
export function scanArcSafe(points, v, w, footprint, dt, latency, accel) {
  if (!points.length || !points.every((p) => Number.isFinite(p[0]) && Number.isFinite(p[1]))) return false;
  const reserve = footprint + 0.025;
  const dur = dt + latency + Math.abs(v) / (2 * accel);
  const m = Math.max(2, Math.ceil(dur / 0.025) + 1);
  const step = dur / (m - 1);
  const padding = Math.abs(v) * step / 2;
  for (let i = 0; i < m; i++) {
    const ts = i === m - 1 ? dur : i * step;
    const pose = advanceUnicycle([0, 0, 0], v, w, ts);
    for (const p of points) if (hypot(p[0] - pose[0], p[1] - pose[1]) < reserve + padding) return false;
  }
  return true;
}

// ReturnHome: V7 turn-drive-turn reset controller
export class ReturnHome {
  constructor(goal) {
    if (!Array.isArray(goal) || goal.length !== 3 || !goal.every(Number.isFinite)) throw new Error('invalid reset goal');
    this.goal = goal.slice();
    this.settled = 0;
    this.braked = false;
  }
  step(pose, twist) {
    const [x, y, a] = pose, [mv, mw] = twist;
    const quiet = Math.abs(mv) < 0.025 && Math.abs(mw) < 0.12;
    if (!this.braked) {
      if (!quiet) return [0.0, 0.0, 'running'];
      this.braked = true;
    }
    const dx = this.goal[0] - x, dy = this.goal[1] - y, dist = hypot(dx, dy);
    if (dist > 0.025) {
      this.settled = 0;
      const err = wrapAngle(Math.atan2(dy, dx) - a);
      let v = Math.min(0.08, Math.max(0.025, 0.65 * dist)) * Math.max(0.0, Math.cos(err)) ** 3;
      if (Math.abs(err) > 0.65) v = 0.0;
      return [v, Math.max(-0.85, Math.min(0.85, 2.0 * err)), 'running'];
    }
    const err = wrapAngle(this.goal[2] - a);
    if (Math.abs(err) > 0.07) {
      this.settled = 0;
      return [0.0, Math.sign(err || 1) * Math.min(0.65, Math.max(0.16, 1.8 * Math.abs(err))), 'running'];
    }
    this.settled = quiet ? this.settled + 1 : 0;
    return [0.0, 0.0, this.settled >= 3 ? 'done' : 'running'];
  }
}

export function resetWallDistances(pose, size) { return [pose[0], pose[1], size[0] - pose[0], size[1] - pose[1]]; }

export function resetWallFloor(pose, home, size, radius) {
  const current = resetWallDistances(pose, size), target = resetWallDistances(home, size);
  if (Math.min(...target) < -1e-8 || Math.min(...current) < -0.03) return null;
  return current.map((c, i) => Math.min(Math.min(radius, Math.max(target[i], 0.0)), c));
}

export function resetWallSafe(pose, v, w, dt, latency, accel, size, floor) {
  const duration = dt + latency + Math.abs(v) / (2 * accel);
  const times = [0.0, duration];
  if (Math.abs(w) > 1e-9) {
    const [lo, hi] = [pose[2], pose[2] + w * duration].sort((p, q) => p - q);
    for (let k = Math.ceil(lo / (Math.PI / 2)); k <= Math.floor(hi / (Math.PI / 2)); k++) {
      const t = (k * Math.PI / 2 - pose[2]) / w;
      if (t > 0.0 && t < duration) times.push(t);
    }
  }
  return times.every((t) => {
    const d = resetWallDistances(advanceUnicycle(pose, v, w, t), size);
    return d.every((di, i) => di >= floor[i] - 1e-8);
  });
}

export function resetSafeCommand(v, w, safe) {
  if (safe(v, w)) return [v, w];
  let lo = 0.0, hi = 1.0;
  for (let i = 0; i < 12; i++) { const mid = (lo + hi) / 2; if (safe(v * mid, w * mid)) lo = mid; else hi = mid; }
  if (Math.abs(v * lo) >= 0.01 && safe(v * lo, w * lo)) return [v * lo, w * lo];
  if (Math.abs(w) >= 0.05 && safe(0.0, w)) return [0.0, w];
  return [0.0, 0.0];
}

// ---------------------------------------------------------------------------
// common.py and human_teleop.py rules
// ---------------------------------------------------------------------------
export function canMove(state, role) {
  if (state === 'PLAYING') return role === 'pursuer' || role === 'evader';
  return (state === 'HOLD' || state === 'SEPARATING') && role === 'evader';
}

export function driveLimits(state, role, enforceRules, normal, pursuer) {
  if (!RULED_STATES.includes(state)) return normal;
  if (enforceRules && !canMove(state, role)) return null;
  return role === 'pursuer' ? pursuer : normal;
}

export function mmss(seconds) {
  const s = Math.max(0, Math.ceil(seconds));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}

const BOLD = '\x1b[1m', RED = '\x1b[91m', GREEN = '\x1b[92m', YELLOW = '\x1b[93m', RESET = '\x1b[0m';

// ---------------------------------------------------------------------------
// Nodes
// ---------------------------------------------------------------------------

// sense_opponent.py OpponentDetector
class OpponentDetector {
  constructor(sim) { this.sim = sim; this.pose = null; this.poseRx = null; this.debug = null; }
  onOdom(odom, t) {
    const [px, py, yawOdom] = odom;
    const c = Math.cos(START.yaw), s = Math.sin(START.yaw);
    this.pose = [START.x + c * px - s * py, START.y + s * px + c * py, START.yaw + yawOdom];
    this.poseRx = t;
  }
  onScan(ranges, t) {
    const inc = 2 * Math.PI / ranges.length;
    const valid = [];
    for (let i = 0; i < ranges.length; i++) {
      const r = ranges[i];
      if (Number.isFinite(r) && r >= RANGE_MIN && r <= RANGE_MAX) valid.push([r, i * inc]);
    }
    this.debug = null;
    if (!valid.length || this.pose === null) return;
    const age = t - this.poseRx;
    if (!(age >= 0.0 && age <= 0.5) || !this.pose.every(Number.isFinite)) return;
    const [rx, ry, ryaw] = this.pose;
    const kept = [], rejected = [];
    for (const [r, ang] of valid) {
      const wa = ryaw + ang, x = rx + r * Math.cos(wa), y = ry + r * Math.sin(wa);
      (x >= 0 && x <= ARENA_WIDTH && y >= 0 && y <= ARENA_HEIGHT ? kept : rejected).push([x, y]);
    }
    this.debug = { kept, rejected, median: null };
    if (!kept.length) return;
    const mx = median(kept.map((p) => p[0])), my = median(kept.map((p) => p[1]));
    this.debug.median = [mx, my];
    this.sim.publishOpponent(mx, my, hypot(mx - rx, my - ry), t);
  }
}

// path_planning_node.py PathPlanningNode
class PathPlanner {
  constructor(sim) {
    this.sim = sim;
    this.safeCell = null; this.opponent = null; this.lastOpponentTime = null;
    this.gameState = 'IDLE'; this.role = 'idle';
    this.prev = null; this.debug = { goal: null, cell: null, kind: 'empty' };
  }
  onOpponent(ax, ay, t) { this.opponent = arenaToOdom(ax, ay, START.x, START.y, START.yaw); this.lastOpponentTime = t; }
  onState(s) { this.gameState = s; }
  onRole(r) { if (r !== this.role) { this.prev = null; this.safeCell = null; } this.role = r; }
  roleSpeed() { return Math.min(V_CRUISE, this.role === 'pursuer' ? PURSUER_SPEED : EVADER_SPEED, WHEEL_SPEED_LIMIT); }
  referenceSpeed(t) { return this.prev ? interp(t - this.prev.start, this.prev.t, this.prev.v) : 0.0; }
  empty(t) { this.prev = null; this.safeCell = null; this.debug = { goal: null, cell: null, kind: 'empty' }; return { stamp: t, poses: [] }; }
  clip(waypoints, offset) { return clipPathToArena(waypoints, offset, ARENA_WIDTH, ARENA_HEIGHT, START.x, START.y, START.yaw, PATH_WALL_MARGIN); }
  pivot(t, pose, goal) {
    const [rx, ry, ryaw] = pose;
    let [gx, gy, gyaw] = goal;
    const [line, clipped] = this.clip(waypointsFromVertices([[rx, ry], [gx, gy]]), 0.0);
    if (clipped) { gx = line[line.length - 1][0]; gy = line[line.length - 1][1]; }
    this.prev = null;
    this.debug.kind = 'pivot';
    return { stamp: t, poses: [{ t, x: rx, y: ry, yaw: ryaw }, { t, x: gx, y: gy, yaw: gyaw }] };
  }
  step(t, pose) {                                   // planning_callback()
    if (!canMove(this.gameState, this.role)) return this.empty(t);
    if (pose === null || this.opponent === null) return this.empty(t);
    const age = t - this.lastOpponentTime;
    if (!(age >= 0.0 && age <= SENSOR_TIMEOUT)) return this.empty(t);
    const [rx, ry, ryaw] = pose, [ox, oy] = this.opponent;
    const arena = [ARENA_WIDTH, ARENA_HEIGHT, GOAL_WALL_CLEARANCE, START.x, START.y, START.yaw, CORNER_WEIGHT, CORNER_RADIUS];
    const goal = calculateGoal(rx, ry, ox, oy, this.role, arena, {
      robotYaw: ryaw, turnWeight: TURN_WEIGHT, previousCell: this.safeCell, stickiness: CELL_STICKINESS,
    });
    if (goal === null) return this.empty(t);
    const [gx, gy, gyaw] = goal;
    this.safeCell = goal[3];
    this.debug = { goal: [gx, gy, gyaw], cell: goal[3], kind: 'timed' };
    const endX = gx - L_OFFSET * Math.cos(gyaw), endY = gy - L_OFFSET * Math.sin(gyaw);
    const along = (endX - rx) * Math.cos(gyaw) + (endY - ry) * Math.sin(gyaw);
    const bearing = wrapAngle(Math.atan2(endY - ry, endX - rx) - ryaw);
    if (along < MIN_TRAJ_LENGTH || Math.abs(bearing) > PIVOT_ANGLE) return this.pivot(t, pose, [gx, gy, gyaw]);
    let [waypoints] = this.clip(bezierWaypoints([rx, ry], ryaw, [gx, gy, gyaw], L_OFFSET), L_OFFSET);
    if (waypoints.length < 2) return this.pivot(t, pose, [gx, gy, gyaw]);
    const speed = this.roleSpeed();
    const timed = timeParameterise(waypoints, {
      v0: Math.min(this.referenceSpeed(t), speed), vCruise: speed, wMax: MAX_ANGULAR,
      halfSep: HALF_SEPARATION, wheelMax: WHEEL_SPEED_LIMIT,
    });
    this.prev = { t: timed.map((r) => r[0]), v: timed.map((r) => r[4]), start: t };
    return {
      stamp: t,
      poses: timed.map(([ti, x, y, th]) => ({ t: t + ti, x: x + L_OFFSET * Math.cos(th), y: y + L_OFFSET * Math.sin(th), yaw: th })),
    };
  }
}

// actuation_node.py ActuationNode
class Actuation {
  constructor(sim) {
    this.sim = sim;
    this.role = 'idle'; this.state = 'IDLE';
    this.plan = null; this.planRx = null; this.spinUntil = null;
    this.resetRequest = {}; this.requestTime = null; this.resetId = null; this.resetAction = null;
    this.completedIds = new Set(); this.resetSettleSince = null; this.resetPrevCmd = [0, 0];
    this.odom = null; this.twist = null; this.odomTime = null;
    this.scanPoints = null; this.scanTime = null;
  }
  onRole(r) { if (r !== this.role) { this.plan = null; this.planRx = null; } this.role = r; }
  onState(s, t) {
    if (s !== this.state) {
      if (this.state === 'RESETTING') this.clearReset();
      if (s === 'GAME_OVER' && GAME_STATES.includes(this.state)) this.spinUntil = t + SPIN_SEC;
      this.plan = null; this.planRx = null;
    }
    this.state = s;
  }
  onPlan(plan, t) { this.plan = plan; this.planRx = t; }
  onManeuver(req, t) {
    this.resetRequest = req || {}; this.requestTime = t;
    if (!Object.keys(this.resetRequest).length && this.state === 'RESETTING') this.clearReset();
  }
  onOdom(pose, twist, t) { this.odom = pose; this.twist = twist; this.odomTime = t; }
  onScan(points, t) { this.scanPoints = points; this.scanTime = t; }
  clearReset() {
    if (this.resetId !== null) this.completedIds.add(this.resetId);
    this.resetId = null; this.resetAction = null; this.resetSettleSince = null; this.resetPrevCmd = [0, 0];
  }
  finishReset(status, reason = '') {
    const id = this.resetId;
    this.clearReset();
    if (id !== null) this.sim.referee.onResult({ id, status, reason });
  }
  roleSpeed() { return Math.min(V_CRUISE, this.role === 'pursuer' ? PURSUER_SPEED : EVADER_SPEED, WHEEL_SPEED_LIMIT); }
  resetTick(t) {                                  // reset_tick()
    const req = this.resetRequest, token = req.id;
    const stop = () => { this.resetPrevCmd = [0, 0]; this.resetSettleSince = null; return [0, 0]; };
    if (this.requestTime === null || !(t - this.requestTime >= 0 && t - this.requestTime <= 0.5)
        || req.kind !== 'reset' || typeof token !== 'string' || this.completedIds.has(token)) return stop();
    if (this.resetId !== token) {
      this.clearReset();
      this.resetId = token;
      try { this.resetAction = new ReturnHome(req.pose); } catch (e) { this.finishReset('failed', 'invalid reset goal'); return [0, 0]; }
    }
    if (this.odom === null || !(t - this.odomTime >= 0 && t - this.odomTime <= 0.30)) return stop();
    const pose = this.odom;
    if (this.scanPoints === null || !(t - this.scanTime >= -0.10 && t - this.scanTime <= RESET_SCAN_TIMEOUT)) return stop();
    const points = this.scanPoints;
    const [ax, ay] = odomToArena(pose[0], pose[1], START.x, START.y, START.yaw);
    const ap = [ax, ay, pose[2] + START.yaw];
    const goal = this.resetAction.goal;
    const [hx, hy] = odomToArena(goal[0], goal[1], START.x, START.y, START.yaw);
    const home = [hx, hy, goal[2] + START.yaw];
    const size = [ARENA_WIDTH, ARENA_HEIGHT], latency = 0.15, accel = 0.65;
    const floor = resetWallFloor(ap, home, size, RESET_FOOTPRINT);
    if (floor === null) { this.finishReset('failed', 'home/current pose outside virtual arena; check calibration'); return [0, 0]; }
    const [mv, mw] = this.twist;
    const wallOk = (v, w, dt) => resetWallSafe(ap, v, w, dt, latency, accel, size, floor);
    const lidarOk = (v, w, dt) => scanArcSafe(points, v, w, RESET_FOOTPRINT, dt, latency, accel);
    if (!wallOk(mv, mw, 0.0) || !lidarOk(mv, mw, 0.0)) return stop();
    const posErr = hypot(goal[0] - pose[0], goal[1] - pose[1]);
    const yawErr = Math.abs(wrapAngle(goal[2] - pose[2]));
    const settled = posErr <= 0.025 && yawErr <= 0.07 && Math.abs(mv) < 0.025 && Math.abs(mw) < 0.12;
    if (settled) {
      this.resetPrevCmd = [0, 0];
      if (this.resetSettleSince === null) this.resetSettleSince = this.odomTime;
      if (this.odomTime - this.resetSettleSince >= 0.25) this.finishReset('done');
      return [0, 0];
    }
    this.resetSettleSince = null;
    let [v, w, status] = this.resetAction.step(pose, this.twist);
    if (status === 'done') { this.resetPrevCmd = [0, 0]; return [0, 0]; }
    [v, w] = clampTwist(v, w, Math.min(V_CRUISE, 0.08), W_MAX, HALF_SEPARATION, WHEEL_SPEED_LIMIT);
    const dt = 1.0 / CONTROL_HZ;
    if (Math.abs(v) + Math.abs(w) < 1e-9) { this.resetPrevCmd = [0, 0]; return [0, 0]; }
    const [pv, pw] = this.resetPrevCmd, dv = v - pv, dw = w - pw;
    const scale = Math.max(1.0, Math.abs(dv) / (0.65 * dt), Math.abs(dw) / (4.5 * dt));
    v = v === 0.0 ? 0.0 : pv + dv / scale;
    w = pw + dw / scale;
    const [sv, sw] = resetSafeCommand(v, w, (u, r) => wallOk(u, r, dt) && lidarOk(u, r, dt));
    if (Math.abs(v) + Math.abs(w) > 1e-6 && Math.abs(sv) + Math.abs(sw) < 1e-6) { this.resetPrevCmd = [0, 0]; return [0, 0]; }
    this.resetPrevCmd = [sv, sw];
    return [sv, sw];
  }
  tick(t) {                                       // tick()
    if (this.state === 'RESETTING') return this.resetTick(t);
    if (this.state === 'GAME_OVER' && this.spinUntil !== null && t < this.spinUntil) return [0.0, SPIN_SPEED];
    if (!canMove(this.state, this.role)) return [0, 0];
    if (this.plan === null || !this.plan.poses.length || this.planRx === null) return [0, 0];
    const age = t - this.planRx;
    if (!(age >= 0.0 && age <= PLAN_TIMEOUT)) return [0, 0];
    if (this.odom === null) return [0, 0];
    const [x, y, theta] = this.odom;
    const P = this.plan.poses;
    const times = P.map((p) => p.t), xs = P.map((p) => p.x), ys = P.map((p) => p.y);
    let timed = times.length > 1;
    for (let i = 1; timed && i < times.length; i++) if (!(times[i] > times[i - 1])) timed = false;
    const [xd, yd, xdDot, ydDot] = timed ? samplePlan(times, xs, ys, t) : [xs[xs.length - 1], ys[ys.length - 1], 0.0, 0.0];
    const [bearing, dist] = headingError(x, y, theta, xd, yd);
    let v, omega;
    if (dist > 0.05 && Math.abs(bearing) > TURN_IN_PLACE_ANGLE) {
      v = 0.0;
      omega = Math.max(-W_MAX, Math.min(W_MAX, K_TURN * bearing));
    } else {
      [v, omega] = pointOffsetControl(x, y, theta, xd, yd, xdDot, ydDot, K1, K2, L_OFFSET);
      v = Math.max(v, 0.0);
    }
    if (!Number.isFinite(v) || !Number.isFinite(omega)) return [0, 0];
    return clampTwist(v, omega, this.roleSpeed(), W_MAX, HALF_SEPARATION, WHEEL_SPEED_LIMIT);
  }
}

// human_teleop.py HoldTeleop.step / show_status + GameListener (keys come from the browser:
// the held key is the last one pressed, as with the terminal's auto-repeat)
class HumanTeleop {
  constructor() {
    this.state = null; this.role = null; this.spinUntil = 0; this.wasSpinning = false;
    this.key = null; this.status = ''; this.twist = [0, 0]; this.waiting = false;
  }
  onState(s, t) {
    if (s === 'GAME_OVER' && GAME_STATES.includes(this.state)) this.spinUntil = t + SPIN_SEC;
    this.state = s;
  }
  onRole(r) { this.role = r; }
  limits() { return driveLimits(this.state, this.role, true, TELEOP_NORMAL, TELEOP_PURSUER); }
  step(t) {
    let twist = [0, 0], limits;
    const spinning = t < this.spinUntil;
    if (spinning || this.wasSpinning) {            // end-of-game spin: keys ignored
      if (spinning) twist = [0, SPIN_SPEED];
      this.wasSpinning = spinning;
      limits = spinning ? null : this.limits();
    } else {
      limits = this.limits();
      if (this.key !== null && limits !== null) {
        const [lin, ang] = BINDINGS[this.key];
        twist = [lin * limits[0], ang * limits[1]];
      }
    }
    this.showStatus(twist, limits);
    this.twist = twist;
    return twist;
  }
  showStatus(twist, limits) {
    const game = this.state === null ? 'game: not heard (free drive)' : `game: ${this.state} / you are ${this.role || '?'}`;
    const drive = limits === null ? 'WAIT - stay still'
      : `linear ${fmtSigned(twist[0], 2)} m/s   angular ${fmtSigned(twist[1], 2)} rad/s`;
    this.waiting = limits === null;
    this.status = `${game}   |   ${drive}`;
  }
}

// game_node.py GameNode
class Referee {
  constructor(sim, playerName) {
    this.sim = sim;
    this.botA = 'tyler'; this.botB = 'tb2'; this.firstPursuer = 'tyler'; this.autonomousBot = 'tyler';
    this.names = { tyler: 'Tyler', tb2: playerName || 'Human' };
    this.state = 'IDLE'; this.stateSince = 0; this.reason = '';
    this.latestRange = null; this.lastRangeTime = null;
    this.pursuer = this.firstPursuer;
    this.score = { tyler: 0, tb2: 0 };
    this.afterTag = false; this.apartSince = null;
    this.timeLeft = GAME_SEC; this.lastTick = null; this.tags = []; this.lastPrint = null; this.lastCount = null;
    this.homePose = null; this.latestPose = null; this.poseTime = null; this.odomStamp = null; this.homeInvalid = false;
    this.actionId = null; this.actionPayload = null; this.actionCounter = 0;
    this.autoStartPending = true;
    this.sim.publishAction({});
    this.publishState(); this.publishRoles();
    this.info(`buzzer services: {'tyler': 'sound'}`);
    this.info(`game_node up. bots=tyler/tb2, tag_radius=${pyFloat(TAG_RADIUS)} m. Send 'start' on game/command.`);
  }
  now() { return this.sim.t; }
  elapsed() { return this.now() - this.stateSince; }
  other(bot) { return bot === this.botB ? this.botA : this.botB; }
  print(text) { this.sim.emit('print', text); }
  info(text) { this.sim.emit('log', { level: 'INFO', text }); }
  warn(text) { this.sim.emit('log', { level: 'WARN', text }); }
  setState(s, reason = '') {
    if (s === this.state) return;
    this.info(`${this.state} -> ${s}` + (reason ? `  (${reason})` : ''));
    this.state = s; this.stateSince = this.now(); this.reason = reason;
    this.publishState(); this.publishRoles(); this.printStatus();
  }
  publishState() { this.sim.publishState(this.state); }
  roles() {
    if (['COUNTDOWN', 'HOLD', 'PLAYING', 'TAG', 'SEPARATING'].includes(this.state)) {
      const r = {}; r[this.pursuer] = 'pursuer'; r[this.other(this.pursuer)] = 'evader'; return r;
    }
    return { tyler: 'idle', tb2: 'idle' };
  }
  publishRoles() { this.sim.publishRoles(this.roles()); }
  playSound(bot, value) { if (bot === 'tyler') this.sim.emit('sound', value); }
  cancelAction() { this.actionId = null; this.actionPayload = null; this.sim.publishAction({}); }
  beginReset() {
    this.actionId = `reset-${++this.actionCounter}`;
    this.actionPayload = { id: this.actionId, kind: 'reset', pose: this.homePose.slice() };
    this.sim.publishAction(this.actionPayload);
    this.setState('RESETTING', 'return home');
  }
  onOdom(pose, stamp) {
    if (this.homePose !== null && this.latestPose !== null && this.odomStamp !== null) {
      const dt = stamp - this.odomStamp;
      if (dt === 0) return;
      const prev = this.latestPose;
      const angle = Math.atan2(Math.sin(pose[2] - prev[2]), Math.cos(pose[2] - prev[2]));
      if (dt < 0 || dt > 1.0 || hypot(pose[0] - prev[0], pose[1] - prev[1]) > 0.06 + 0.5 * dt || Math.abs(angle) > 0.20 + 4.5 * dt) {
        if (!this.homeInvalid) this.warn('RESET home invalidated: odometry jump or gap; recalibrate before resetting');
        this.homeInvalid = true;
      }
    }
    this.latestPose = pose; this.odomStamp = stamp; this.poseTime = this.now();
  }
  freshPose() { return this.latestPose !== null && this.poseTime !== null && this.now() - this.poseTime >= 0 && this.now() - this.poseTime <= 0.30; }
  onResult(result) {
    if (this.state !== 'RESETTING' || !this.actionId || result.id !== this.actionId) return;
    if (result.status === 'started') return;
    this.cancelAction();
    if (result.status !== 'done') { this.setState('ERROR', 'reset failed: ' + (result.reason || 'unknown')); return; }
    if (this.homeInvalid || !this.freshPose()) { this.setState('ERROR', 'reset completion not verified: odometry invalid'); return; }
    const [x, y, yaw] = this.latestPose, [hx, hy, hyaw] = this.homePose;
    const error = hypot(x - hx, y - hy), heading = Math.abs(Math.atan2(Math.sin(yaw - hyaw), Math.cos(yaw - hyaw)));
    if (error > 0.025 || heading > 0.07) {
      this.setState('ERROR', `reset completion rejected: error=${error.toFixed(3)} m, yaw_error=${heading.toFixed(3)} rad`);
      return;
    }
    this.info(`Verified reset (odom): home=${pyTuple(this.homePose)}, actual=${pyTuple(this.latestPose)}`);
    this.score = { tyler: 0, tb2: 0 }; this.pursuer = this.firstPursuer; this.afterTag = false;
    this.apartSince = null; this.latestRange = null; this.lastRangeTime = null;
    this.setState('IDLE', 'return home complete; send start when ready');
  }
  onRange(r) { this.latestRange = r; this.lastRangeTime = this.now(); }
  onCommand(raw) {
    const cmd = raw.trim().toLowerCase();
    if (cmd === 'start') {
      if (['IDLE', 'GAME_OVER', 'ERROR'].includes(this.state)) { this.autoStartPending = false; this.startGame(); }
      else this.warn(`ignoring 'start': a game is already running (${this.state}). Send 'stop' first.`);
    } else if (cmd === 'stop') {
      this.cancelAction(); this.autoStartPending = false;
      this.setState('IDLE', 'stop command');
      this.print(`\n${BOLD}Match stopped.${RESET} Send 'start' for a new one.`);
    } else if (cmd === 'reset') {
      if (this.state === 'RESETTING') return;
      if (this.homePose === null || this.homeInvalid) { this.warn('No valid calibrated home; reset refused. Recalibrate and restart nodes.'); return; }
      if (!this.freshPose()) { this.cancelAction(); this.setState('ERROR', 'reset needs fresh odometry'); return; }
      this.cancelAction(); this.beginReset();
    } else {
      this.warn(`unknown command: '${cmd}' (start, stop, reset)`);
    }
  }
  startGame() {
    if (!this.freshPose()) { this.warn('Start refused: no fresh odometry to validate home.'); return; }
    this.cancelAction();
    if (this.homePose === null && !this.homeInvalid) {
      if (this.freshPose() && hypot(this.latestPose[0], this.latestPose[1]) <= 0.05 && Math.abs(this.latestPose[2]) <= 0.15) {
        this.homePose = [0.0, 0.0, 0.0];
        this.info(`Armed calibrated RESET target ${pyTuple(this.homePose)}; start odom=${pyTuple(this.latestPose)}`);
      } else {
        this.warn(`RESET not armed: first start must be at calibrated odom zero; actual=${pyTuple(this.latestPose)}`);
      }
    }
    this.score = { tyler: 0, tb2: 0 }; this.pursuer = this.firstPursuer; this.afterTag = false;
    this.timeLeft = GAME_SEC; this.tags = []; this.lastCount = null;
    this.setState('COUNTDOWN', 'start');
    const a = this.names.tyler, b = this.names.tb2;
    this.print(`\n${BOLD}${'='.repeat(50)}\n  MATCH: ${a}  vs  ${b}   (${mmss(GAME_SEC)})\n  ${this.names[this.pursuer]} chases first\n${'='.repeat(50)}${RESET}`);
  }
  endGame(reason) {
    this.setState('GAME_OVER', reason);
    const sa = this.score.tyler, sb = this.score.tb2;
    const result = sa === sb ? `${YELLOW}DRAW${RESET}${BOLD}` : `${GREEN}WINNER: ${this.names[sa > sb ? 'tyler' : 'tb2']}${RESET}${BOLD}`;
    const lines = [`GAME OVER  (${reason})`, result, `Final: ${this.names.tyler} ${sa} - ${sb} ${this.names.tb2}`,
      `Played: ${mmss(GAME_SEC - this.timeLeft)}`, this.tags.length ? 'Tags:' : 'Tags: none'];
    for (const [tt, tagger, tagged] of this.tags) lines.push(`  ${mmss(tt)}  ${this.names[tagger]} caught ${this.names[tagged]}`);
    this.print(`\n${BOLD}${'#'.repeat(50)}\n` + lines.map((s) => `  ${s}`).join('\n') + `\n${'#'.repeat(50)}${RESET}\n`);
  }
  clockRunning() {
    if (this.state === 'PLAYING') return true;
    return this.state === 'HOLD' && !this.afterTag && this.pursuer !== this.autonomousBot;
  }
  printStatus() {
    if (!['HOLD', 'PLAYING', 'TAG', 'SEPARATING'].includes(this.state)) return;
    const evader = this.other(this.pursuer), role = {};
    role[this.pursuer] = 'PURSUER'; role[evader] = 'EVADER';
    const mode = this.clockRunning() ? this.state : `${this.state} (clock paused)`;
    this.print(`[${mmss(this.timeLeft)} left] ${mode.padEnd(26)} | ${this.names.tyler} (${role.tyler}) ${this.score.tyler} - ${this.score.tb2} ${this.names.tb2} (${role.tb2})`);
    this.lastPrint = this.now();
  }
  rangeAge() { return this.lastRangeTime === null ? null : this.now() - this.lastRangeTime; }
  tick() {
    const now = this.now();
    const dt = this.lastTick === null ? 0.0 : now - this.lastTick;
    this.lastTick = now;
    if (this.autoStartPending && this.state === 'IDLE') {
      if (this.freshPose()) { this.autoStartPending = false; this.startGame(); }
      return;
    }
    if (this.state === 'COUNTDOWN') {
      const left = COUNTDOWN_SEC - this.elapsed();
      if (left <= 0.0) { this.print(`${BOLD}${GREEN}  GO!${RESET}`); this.setState('HOLD', 'countdown done'); return; }
      const count = Math.ceil(left);
      if (count !== this.lastCount) { this.print(`${BOLD}  Starting in ${count}...${RESET}`); this.lastCount = count; }
      return;
    }
    if (this.clockRunning()) {
      this.timeLeft -= dt;
      if (this.timeLeft <= 0.0) { this.timeLeft = 0.0; this.endGame('time up'); return; }
    }
    if (this.lastPrint === null || now - this.lastPrint >= 1.0) this.printStatus();
    if (this.state === 'RESETTING') {
      if (this.homeInvalid) { this.cancelAction(); this.setState('ERROR', 'reset cancelled: odometry reference invalid'); return; }
      if (this.elapsed() > RESET_TIMEOUT) { this.cancelAction(); this.setState('ERROR', 'return home timed out'); return; }
      if (this.actionPayload) this.sim.publishAction(this.actionPayload);
      return;
    }
    if (this.state === 'HOLD') {
      if (this.elapsed() >= (this.afterTag ? TAG_HOLD_SEC : HOLD_SEC)) this.setState('PLAYING', 'hold done');
    } else if (this.state === 'PLAYING') {
      const age = this.rangeAge();
      if (age !== null && age > RANGE_TIMEOUT_SEC) { this.setState('ERROR', 'lost sensing (range went stale)'); return; }
      if (this.latestRange !== null && this.latestRange < TAG_RADIUS) this.doTag();
    } else if (this.state === 'TAG') {
      this.apartSince = null;
      this.setState('SEPARATING', 'wait until far enough apart');
    } else if (this.state === 'SEPARATING') {
      const age = this.rangeAge();
      if (age !== null && age > RANGE_TIMEOUT_SEC) { this.setState('ERROR', 'lost sensing (range went stale)'); return; }
      const release = SEPARATION_FACTOR * TAG_RADIUS;
      const fresh = age !== null && age <= 1.0 && this.lastRangeTime > this.stateSince;
      if (fresh && this.latestRange >= release) {
        if (this.apartSince === null) this.apartSince = this.now();
        if (this.now() - this.apartSince >= SEPARATION_CONFIRM_SEC) {
          this.afterTag = true;
          this.setState('HOLD', `${this.latestRange.toFixed(2)} m apart (>= ${release.toFixed(2)} m)`);
        }
      } else {
        this.apartSince = null;
      }
    }
  }
  doTag() {
    const tagger = this.pursuer, tagged = this.other(tagger);
    this.score[tagger] += 1;
    this.info(`TAG! ${tagger} tagged ${tagged} at ${this.latestRange.toFixed(2)} m  [tyler:${this.score.tyler} tb2:${this.score.tb2}]`);
    this.playSound(tagger, 1); this.playSound(tagged, 0);
    this.tags.push([GAME_SEC - this.timeLeft, tagger, tagged]);
    const a = 'tyler', b = 'tb2';
    this.print(`\n${BOLD}${RED}${'*'.repeat(50)}\n  TAG!!!  ${this.names[tagger]} caught ${this.names[tagged]}!\n`
      + `  Score: ${this.names[a]} ${this.score[a]} - ${this.score[b]} ${this.names[b]}    (${mmss(this.timeLeft)} left)\n`
      + `  Roles swap: ${this.names[tagged]} now chases ${this.names[tagger]}\n${'*'.repeat(50)}${RESET}\n`);
    this.sim.emit('tag', { tagger, tagged });
    this.setState('TAG', `${tagger} tagged ${tagged}`);
    this.pursuer = tagged;
    this.publishRoles();
  }
}

// ---------------------------------------------------------------------------
// World: two unicycle robots, the LiDAR, and the fixed-rate node scheduler
// ---------------------------------------------------------------------------
function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// distance along a ray to an ellipse (centre c, rotation th, semi-axes a, b); Infinity if missed
function rayEllipse(ox, oy, dx, dy, cx, cy, th, a, b) {
  const c = Math.cos(th), s = Math.sin(th);
  const px = (c * (ox - cx) + s * (oy - cy)) / a, py = (-s * (ox - cx) + c * (oy - cy)) / b;
  const qx = (c * dx + s * dy) / a, qy = (-s * dx + c * dy) / b;
  const A = qx * qx + qy * qy, B = 2 * (px * qx + py * qy), C = px * px + py * py - 1;
  const disc = B * B - 4 * A * C;
  if (disc < 0) return Infinity;
  const sq = Math.sqrt(disc), t1 = (-B - sq) / (2 * A), t2 = (-B + sq) / (2 * A);
  if (t1 > 1e-9) return t1;
  if (t2 > 1e-9) return C < 0 ? Infinity : t2;     // origin inside the hat: no return
  return Infinity;
}

// distance along a ray to the room walls (the ray starts inside the room)
function rayRoom(ox, oy, dx, dy) {
  const lo = -ROOM_MARGIN, hiX = ARENA_WIDTH + ROOM_MARGIN, hiY = ARENA_HEIGHT + ROOM_MARGIN;
  let t = Infinity;
  if (dx > 1e-12) t = Math.min(t, (hiX - ox) / dx); else if (dx < -1e-12) t = Math.min(t, (lo - ox) / dx);
  if (dy > 1e-12) t = Math.min(t, (hiY - oy) / dy); else if (dy < -1e-12) t = Math.min(t, (lo - oy) / dy);
  return t;
}

export class Sim {
  // Creating a Sim is "ros2 launch": robots on their marks, every node starts, and the
  // referee's auto_start counts down as soon as Tyler's odometry is fresh.
  constructor({ playerName = 'Human', seed = 1 } = {}) {
    this.t = 0; this.step = 0; this.dt = 0.01;
    this.listeners = {};
    this.rand = mulberry32(seed);
    this.tyler = { x: START.x, y: START.y, yaw: START.yaw, v: 0, w: 0, cmd: [0, 0] };
    this.human = { x: HUMAN_START.x, y: HUMAN_START.y, yaw: HUMAN_START.yaw, v: 0, w: 0, cmd: [0, 0] };
    this.state = 'IDLE'; this.roles = { tyler: 'idle', tb2: 'idle' };
    this.detector = new OpponentDetector(this);
    this.planner = new PathPlanner(this);
    this.actuation = new Actuation(this);
    this.teleop = new HumanTeleop();
    this.referee = null;
    this.scanDebug = { origin: [0, 0], hits: [] };
    this.lastScanTime = null;
    this.pendingLogs = [];
    this.referee = new Referee(this, playerName);
  }
  on(type, fn) { (this.listeners[type] ||= []).push(fn); return this; }
  emit(type, data) {
    const fns = this.listeners[type];
    if (fns && fns.length) fns.forEach((fn) => fn(data));
    else if (type === 'print' || type === 'log') this.pendingLogs.push([type, data]);
  }
  flushPending() { const p = this.pendingLogs; this.pendingLogs = []; p.forEach(([ty, d]) => this.emit(ty, d)); }

  // "topics"
  publishState(s) {
    this.state = s;
    this.planner.onState(s);
    if (this.actuation) this.actuation.onState(s, this.t);
    this.teleop.onState(s, this.t);
  }
  publishRoles(r) {
    this.roles = r;
    this.planner.onRole(r.tyler);
    if (this.actuation) this.actuation.onRole(r.tyler);
    this.teleop.onRole(r.tb2);
  }
  publishAction(payload) { if (this.actuation) this.actuation.onManeuver(payload, this.t); }
  publishOpponent(ax, ay, range, t) {
    this.planner.onOpponent(ax, ay, t);
    this.referee.onRange(range);
  }
  command(cmd) { this.referee.onCommand(cmd); }
  setName(name) { this.referee.names.tb2 = name || 'Human'; }
  setHumanKey(key) { this.teleop.key = key && BINDINGS[key] ? key : null; }

  tylerOdom() {
    const [ox, oy] = arenaToOdom(this.tyler.x, this.tyler.y, START.x, START.y, START.yaw);
    return [ox, oy, wrapAngle(this.tyler.yaw - START.yaw)];
  }
  scan() {
    const T = this.tyler, H = this.human;
    const ox = T.x + LIDAR_OFFSET * Math.cos(T.yaw), oy = T.y + LIDAR_OFFSET * Math.sin(T.yaw);
    const c = Math.cos(H.yaw), s = Math.sin(H.yaw);
    const hcx = H.x + c * HAT.cx - s * HAT.cy, hcy = H.y + s * HAT.cx + c * HAT.cy;
    const ranges = new Float64Array(SCAN_BEAMS), hits = [];
    const inc = 2 * Math.PI / SCAN_BEAMS;
    for (let i = 0; i < SCAN_BEAMS; i++) {
      const a = T.yaw + i * inc, dx = Math.cos(a), dy = Math.sin(a);
      const tHat = rayEllipse(ox, oy, dx, dy, hcx, hcy, H.yaw, HAT.a, HAT.b);
      const tWall = rayRoom(ox, oy, dx, dy);
      let r = Math.min(tHat, tWall);
      const u1 = Math.max(this.rand(), 1e-12), u2 = this.rand();
      r += RANGE_NOISE * Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
      if (!(r >= RANGE_MIN && r <= RANGE_MAX)) r = Infinity;
      ranges[i] = r;
      if (Number.isFinite(r)) hits.push([ox + r * dx, oy + r * dy]);
    }
    this.scanDebug = { origin: [ox, oy], hits };
    // the same scan in Tyler's base frame, for the return-home obstacle check
    const cb = Math.cos(T.yaw), sb = Math.sin(T.yaw);
    const basePts = hits.map(([hx, hy]) => [cb * (hx - T.x) + sb * (hy - T.y), -sb * (hx - T.x) + cb * (hy - T.y)]);
    return { ranges, basePts };
  }
  integrate(robot, dt) {
    const LIN_ACC = 2.5, ANG_ACC = 15.0;            // motor response; the nodes set the speed
    robot.v += Math.max(-LIN_ACC * dt, Math.min(LIN_ACC * dt, robot.cmd[0] - robot.v));
    robot.w += Math.max(-ANG_ACC * dt, Math.min(ANG_ACC * dt, robot.cmd[1] - robot.w));
    const p = advanceUnicycle([robot.x, robot.y, robot.yaw], robot.v, robot.w, dt);
    robot.x = p[0]; robot.y = p[1]; robot.yaw = p[2];
  }
  collide() {
    const lo = -ROOM_MARGIN, hiX = ARENA_WIDTH + ROOM_MARGIN, hiY = ARENA_HEIGHT + ROOM_MARGIN;
    const disc = (R, B) => [R.x + B.cx * Math.cos(R.yaw), R.y + B.cx * Math.sin(R.yaw), B.r];
    for (const [R, B] of [[this.tyler, TYLER_BODY], [this.human, HUMAN_BODY]]) {
      const [cx, cy, r] = disc(R, B);
      R.x += Math.max(lo + r - cx, 0) - Math.max(cx - (hiX - r), 0);
      R.y += Math.max(lo + r - cy, 0) - Math.max(cy - (hiY - r), 0);
    }
    const [ax, ay, ar] = disc(this.tyler, TYLER_BODY), [bx, by, br] = disc(this.human, HUMAN_BODY);
    const d = hypot(bx - ax, by - ay), overlap = ar + br - d;
    if (overlap > 0 && d > 1e-9) {
      const ux = (bx - ax) / d, uy = (by - ay) / d;
      this.tyler.x -= ux * overlap / 2; this.tyler.y -= uy * overlap / 2;
      this.human.x += ux * overlap / 2; this.human.y += uy * overlap / 2;
    }
  }
  tick() {
    // Each ROS node has its own timer, so their phases differ (a node that sampled a
    // plan at the exact instant it was stamped would see zero feed-forward).
    const k = this.step, t = this.t;
    if (k % 5 === 0) {                                    // odometry at 20 Hz
      const odom = this.tylerOdom();
      this.detector.onOdom(odom, t);
      this.actuation.onOdom(odom, [this.tyler.v, this.tyler.w], t);
      this.referee.onOdom(odom, t);
    }
    if (k % 20 === 7) {                                   // LiDAR at 5 Hz
      const { ranges, basePts } = this.scan();
      this.actuation.onScan(basePts, t);
      this.detector.onScan(ranges, t);
    }
    if (k % 10 === 3) this.actuation.onPlan(this.planner.step(t, this.tylerOdom()), t);  // planner, 10 Hz
    if (k % 5 === 1) this.referee.tick();                 // game_node, 20 Hz
    if (k % 5 === 0) this.tyler.cmd = this.actuation.tick(t);   // actuation_node, 20 Hz
    if (k % 5 === 2) this.human.cmd = this.teleop.step(t);      // human_teleop, 20 Hz
    this.integrate(this.tyler, this.dt);
    this.integrate(this.human, this.dt);
    this.collide();
    this.step += 1;
    this.t = +(this.step * this.dt).toFixed(6);
  }
  advance(seconds) {
    const n = Math.round(seconds / this.dt);
    for (let i = 0; i < n; i++) this.tick();
  }
  // The planner's safe-region grid as Tyler sees it now (score null = the opponent is closer)
  evasionGrid() {
    const P = this.planner;
    if (P.role !== 'evader' || P.opponent === null) return null;
    const [rx, ry, ryaw] = this.tylerOdom();
    const robot = odomToArena(rx, ry, START.x, START.y, START.yaw);
    const opp = odomToArena(P.opponent[0], P.opponent[1], START.x, START.y, START.yaw);
    const c = GOAL_WALL_CLEARANCE, spanX = ARENA_WIDTH - 2 * c, spanY = ARENA_HEIGHT - 2 * c;
    const nx = Math.max(pyRound(spanX / SAFE_CELL_SPACING), 1), ny = Math.max(pyRound(spanY / SAFE_CELL_SPACING), 1);
    const cells = [];
    for (let i = 0; i <= nx; i++) {
      for (let j = 0; j <= ny; j++) {
        const cx = c + spanX * i / nx, cy = c + spanY * j / ny;
        cells.push([cx, cy, cellScore(cx, cy, robot[0], robot[1], opp[0], opp[1], ARENA_WIDTH, ARENA_HEIGHT,
          CORNER_WEIGHT, CORNER_RADIUS, ryaw + START.yaw, TURN_WEIGHT)]);
      }
    }
    return { cells, best: P.safeCell, spacing: SAFE_CELL_SPACING };
  }
  humanInArena() {
    const H = this.human, c = Math.cos(H.yaw), s = Math.sin(H.yaw);
    const hx = H.x + c * HAT.cx, hy = H.y + s * HAT.cx;
    return hx >= 0 && hx <= ARENA_WIDTH && hy >= 0 && hy <= ARENA_HEIGHT;
  }
}
