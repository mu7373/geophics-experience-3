/** 三段式抓取位姿：pre-grasp → grasp → lift，并提供逐段 IK/限位/碰撞预检。 */
import { normalizeVector, preflightPoses } from './orbit.js';

const add = (a, b) => a.map((v, i) => v + b[i]);
const scale = (a, k) => a.map((v) => v * k);

function normalizeQuaternion(q) {
  if (!Array.isArray(q) || q.length !== 4 || !q.every(Number.isFinite)) {
    throw new TypeError('抓取姿态 quaternion 必须是 [x,y,z,w]');
  }
  const length = Math.hypot(...q);
  if (length < 1e-10) throw new RangeError('抓取四元数不能为零');
  return q.map((v) => v / length);
}

/**
 * approachAxis 指向物体（夹爪接近运动方向）；pre-grasp 位于其反方向。
 * liftAxis 默认为世界 +Y，与本项目场景的竖直轴一致。
 */
export function createGraspPlan({
  objectPosition,
  graspQuaternion = [0, 0, 0, 1],
  approachAxis = [0, -1, 0],
  liftAxis = [0, 1, 0],
  pregraspDistance = 1.2,
  liftDistance = 1,
  effort = 50,
} = {}) {
  if (!Array.isArray(objectPosition) || objectPosition.length !== 3 ||
      !objectPosition.every(Number.isFinite)) {
    throw new TypeError('objectPosition 必须是 3 个有限数字');
  }
  if (!(pregraspDistance > 0) || !(liftDistance > 0) ||
      !Number.isFinite(pregraspDistance) || !Number.isFinite(liftDistance)) {
    throw new TypeError('pregraspDistance / liftDistance 必须是有限正数');
  }
  const approach = normalizeVector(approachAxis, '接近轴');
  const lift = normalizeVector(liftAxis, '提升轴');
  const quaternion = normalizeQuaternion(graspQuaternion);
  const grasp = { position: objectPosition.slice(), quaternion: quaternion.slice(), stage: 'grasp' };
  const pregrasp = {
    position: add(objectPosition, scale(approach, -pregraspDistance)),
    quaternion: quaternion.slice(),
    stage: 'pre-grasp',
  };
  const lifted = {
    position: add(objectPosition, scale(lift, liftDistance)),
    quaternion: quaternion.slice(),
    stage: 'lift',
  };

  return {
    poses: { pregrasp, grasp, lift: lifted },
    sequence: [
      { type: 'GRIP', command: 'OPEN' },
      { type: 'MOVL', stage: 'pre-grasp', pose: pregrasp },
      { type: 'MOVL', stage: 'grasp', pose: grasp },
      { type: 'GRIP', command: 'CLOSE', effort },
      { type: 'MOVL', stage: 'lift', pose: lifted },
    ],
  };
}

/** 三个位姿依次预检；每段以前一段 IK 解作为下一段初值。 */
export async function preflightGrasp({ plan, ...options } = {}) {
  const resolved = plan?.poses ? plan : createGraspPlan(plan ?? {});
  const poses = [resolved.poses.pregrasp, resolved.poses.grasp, resolved.poses.lift];
  const result = await preflightPoses({ ...options, poses });
  return {
    ...result,
    sequence: result.ok ? resolved.sequence : [],
    message: result.ok
      ? 'pre-grasp、grasp、lift 均通过 IK、限位与碰撞预检'
      : result.message,
  };
}
