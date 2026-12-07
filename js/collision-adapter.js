/**
 * 碰撞检测适配层：把实验二的 checkCollision 包装成规划器要用的 isFree / isSegmentFree，
 * 并统计碰撞查询次数（报告里的对比指标之一）。
 */
import { checkCollision } from './collision.js';
import { chebyshev, interpolate } from './cspace.js';

/**
 * @param {object} init
 * @param {object} init.model                createModel() 的结果
 * @param {object[]} init.obstacles          [{ id, min:[x,y,z], max:[x,y,z] }]，单位同模型
 * @param {number} [init.linkRadius]         连杆包络半径（模型单位；0.25 u = 25 mm）
 * @param {number} [init.segmentStep]        两点之间离散的关节步长（弧度）
 */
export function createCollisionChecker({
  model,
  obstacles = [],
  linkRadius = 0.25,
  segmentStep = 0.05,
} = {}) {
  const stats = { queries: 0, collisionHits: 0, invalid: 0 };

  /** 单个位形是否自由（无碰撞且检测本身有效）。 */
  function isFree(q) {
    stats.queries += 1;
    const result = checkCollision(model, q, obstacles, { linkRadius });
    if (!result.ok) {
      stats.invalid += 1;
      return false;
    }
    if (result.collision) {
      stats.collisionHits += 1;
      return false;
    }
    return true;
  }

  /**
   * 两点之间的整段是否自由：按 segmentStep 离散逐点检测。
   * 这是 RRT 家族「延伸段必须逐点检测」的落点。
   */
  function isSegmentFree(a, b) {
    const n = Math.max(1, Math.ceil(chebyshev(a, b) / segmentStep));
    for (let k = 0; k <= n; k += 1) {
      const q = k === 0 ? a : k === n ? b : interpolate(a, b, k / n);
      if (!isFree(q)) return { free: false, index: k, of: n };
    }
    return { free: true, index: n, of: n };
  }

  /** 一条离散路径是否全程自由。 */
  function isPathFree(path) {
    for (let i = 0; i < path.length; i += 1) {
      if (i > 0) {
        const seg = isSegmentFree(path[i - 1], path[i]);
        if (!seg.free) return { free: false, index: i };
      } else if (!isFree(path[i])) {
        return { free: false, index: 0 };
      }
    }
    return { free: true, index: path.length - 1 };
  }

  return {
    obstacles,
    linkRadius,
    segmentStep,
    stats,
    isFree,
    isSegmentFree,
    isPathFree,
    resetStats() {
      stats.queries = 0;
      stats.collisionHits = 0;
      stats.invalid = 0;
    },
  };
}
