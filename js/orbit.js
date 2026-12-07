/** 360° 环绕位姿生成、Look-At 姿态与逐点 IK/限位/碰撞预检。 */

const EPS = 1e-10;
const sub = (a, b) => a.map((v, i) => v - b[i]);
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const scale = (a, k) => a.map((v) => v * k);
const norm = (a) => Math.hypot(...a);

export function normalizeVector(value, name = '向量') {
  if (!Array.isArray(value) || value.length !== 3 || !value.every(Number.isFinite)) {
    throw new TypeError(`${name} 必须是 3 个有限数字`);
  }
  const length = norm(value);
  if (length < EPS) throw new RangeError(`${name} 不能是零向量`);
  return scale(value, 1 / length);
}

function quaternionFromRotationMatrix(m) {
  const trace = m[0] + m[4] + m[8];
  let q;
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    q = [(m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s, s / 4];
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
    q = [s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s, (m[7] - m[5]) / s];
  } else if (m[4] > m[8]) {
    const s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
    q = [(m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s, (m[2] - m[6]) / s];
  } else {
    const s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
    q = [(m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4, (m[3] - m[1]) / s];
  }
  const length = Math.hypot(...q);
  return q.map((v) => v / length);
}

/**
 * 构造 TCP Look-At 四元数。约定工具局部 +Z 指向目标、局部 +Y 尽量贴合 worldUp。
 * 接近万向锁时自动换备用上向量。
 */
export function lookAtQuaternion(position, target, worldUp = [0, 1, 0]) {
  const forward = normalizeVector(sub(target, position), '观察方向');
  let up = normalizeVector(worldUp, '上方向');
  if (Math.abs(dot(forward, up)) > 0.985) {
    up = Math.abs(forward[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  }
  const right = normalizeVector(cross(up, forward), '右方向');
  const correctedUp = normalizeVector(cross(forward, right), '校正上方向');
  // 列向量依次为局部 X/Y/Z 在世界坐标中的方向；数组按行主序。
  return quaternionFromRotationMatrix([
    right[0], correctedUp[0], forward[0],
    right[1], correctedUp[1], forward[1],
    right[2], correctedUp[2], forward[2],
  ]);
}

/** 生成闭合 360° 环绕位姿；最后一点与第一点位置相同，便于闭环验证/绘制。 */
export function generateOrbitPoses({
  center,
  radius,
  elevation = 0,
  samples = 36,
  startAngle = 0,
  clockwise = false,
  worldUp = [0, 1, 0],
  closed = true,
} = {}) {
  if (!Array.isArray(center) || center.length !== 3 || !center.every(Number.isFinite)) {
    throw new TypeError('center 必须是 3 个有限数字');
  }
  if (!(radius > 0) || !Number.isFinite(radius)) throw new TypeError('radius 必须是有限正数');
  if (!Number.isInteger(samples) || samples < 3) throw new TypeError('samples 至少为 3');
  if (!Number.isFinite(elevation) || !Number.isFinite(startAngle)) {
    throw new TypeError('elevation / startAngle 必须是有限数字');
  }

  const count = closed ? samples + 1 : samples;
  const sign = clockwise ? -1 : 1;
  const poses = [];
  for (let i = 0; i < count; i += 1) {
    const fraction = i / samples;
    const theta = startAngle + sign * Math.PI * 2 * fraction;
    const position = [
      center[0] + radius * Math.cos(theta),
      center[1] + elevation,
      center[2] + radius * Math.sin(theta),
    ];
    poses.push({
      position,
      quaternion: lookAtQuaternion(position, center, worldUp),
      theta,
      frame: i,
    });
  }
  return poses;
}

function withinLimits(model, joints, tolerance = 1e-9) {
  return joints.every((value, i) =>
    value >= model.lower[i] - tolerance && value <= model.upper[i] + tolerance
  );
}

function collisionVerdict(checkCollision, joints) {
  if (!checkCollision) return { free: true };
  const result = checkCollision(joints);
  if (typeof result === 'boolean') return { free: result };
  if (result?.free != null) return result;
  if (result?.collision != null) return { ...result, free: result.ok !== false && !result.collision };
  return { free: false, message: '碰撞检测器返回格式无效' };
}

/**
 * 通用位姿序列预检。solveIK(pose,{initialJoints}) 可同步或异步。
 * 每一点使用上一点解作种子，抑制 IK 解分支跳变。
 */
export async function preflightPoses({
  model,
  poses,
  solveIK,
  checkCollision,
  initialJoints,
  ikOptions = {},
} = {}) {
  const dim = model?.joints?.length;
  if (!Number.isInteger(dim) || dim < 1) throw new TypeError('缺少有效机器人模型');
  if (!Array.isArray(poses) || poses.length < 1) throw new TypeError('poses 不能为空');
  if (typeof solveIK !== 'function') throw new TypeError('缺少 solveIK');
  if (!Array.isArray(initialJoints) || initialJoints.length !== dim || !initialJoints.every(Number.isFinite)) {
    throw new TypeError(`initialJoints 必须是 ${dim} 个有限弧度值`);
  }

  let seed = initialJoints.slice();
  const path = [];
  const diagnostics = [];
  let totalIterations = 0;
  for (let i = 0; i < poses.length; i += 1) {
    const result = await solveIK(poses[i], { ...ikOptions, initialJoints: seed });
    totalIterations += Number(result?.iterations) || 0;
    if (!result?.ok || !Array.isArray(result.joints) || result.joints.length !== dim ||
        !result.joints.every(Number.isFinite)) {
      return {
        ok: false,
        path,
        failedIndex: i,
        failedPose: poses[i],
        message: `第 ${i + 1}/${poses.length} 个位姿 IK 失败：${result?.message ?? '目标不可达'}`,
        metrics: { checked: i, total: poses.length, ikIterations: totalIterations },
      };
    }
    if (!withinLimits(model, result.joints)) {
      return {
        ok: false, path, failedIndex: i, failedPose: poses[i],
        message: `第 ${i + 1}/${poses.length} 个位姿超出关节限位`,
        metrics: { checked: i, total: poses.length, ikIterations: totalIterations },
      };
    }
    const collision = collisionVerdict(checkCollision, result.joints);
    if (!collision.free) {
      return {
        ok: false, path, failedIndex: i, failedPose: poses[i], collision,
        message: `第 ${i + 1}/${poses.length} 个位姿碰撞：${collision.message ?? collision.obstacle ?? '未知障碍'}`,
        metrics: { checked: i, total: poses.length, ikIterations: totalIterations },
      };
    }
    seed = result.joints.slice();
    path.push(seed);
    diagnostics.push({ index: i, iterations: result.iterations, error: result.error });
  }
  return {
    ok: true,
    path,
    diagnostics,
    message: `${poses.length} 个环绕位姿均通过 IK、限位与碰撞预检`,
    metrics: { checked: poses.length, total: poses.length, ikIterations: totalIterations },
  };
}

export async function preflightOrbit(options = {}) {
  return preflightPoses(options);
}
