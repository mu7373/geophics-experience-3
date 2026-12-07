/**
 * RRT：在六轴关节空间里快速找一条可行路径。
 *
 * 关键点都在任务书里点名过：
 *  - 目标偏置（goalBias）——纯均匀采样在 6 维里几乎撞不到目标；
 *  - 局部延伸（steer）——每次只走 stepSize，别一步跨到采样点；
 *  - 延伸段离散采样逐点检测（check.isSegmentFree）——只查两端会漏掉中间的碰撞；
 *  - 固定随机种子与预算（maxIterations / maxTimeMs），避免规划长期无响应。
 */
import { distance } from './cspace.js';
import { nowMs } from './astar.js';

/**
 * @param {object} init
 * @param {object} init.space            createCSpace() 的结果
 * @param {object} init.check            createCollisionChecker() 的结果
 * @param {number[]} init.start
 * @param {number[]} init.goal
 * @param {number} [init.stepSize]       局部延伸步长（弧度）
 * @param {number} [init.goalBias]       采到目标的概率
 * @param {number} [init.maxIterations]
 * @param {number} [init.maxTimeMs]
 * @param {number} [init.goalTolerance]  距目标多近就直接连过去
 */
export function planRRT({
  space,
  check,
  start,
  goal,
  stepSize = 0.12,
  goalBias = 0.12,
  maxIterations = 3000,
  maxTimeMs = 5000,
  goalTolerance = null,
} = {}) {
  const t0 = nowMs();
  const tol = goalTolerance ?? stepSize;

  if (!check.isFree(start)) {
    return fail('起点本身处于碰撞状态', t0, 0, check);
  }
  if (!check.isFree(goal)) {
    return fail('目标本身处于碰撞状态', t0, 0, check);
  }

  const nodes = [{ q: start.slice(), parent: -1 }];
  let iterations = 0;

  for (let it = 0; it < maxIterations; it += 1) {
    iterations = it + 1;
    if (nowMs() - t0 > maxTimeMs) break;

    const sample = space.sampleGoalBiased(goal, goalBias);
    const nearest = nearestIndex(nodes, sample);
    const q = space.steer(nodes[nearest].q, sample, stepSize);
    if (distance(nodes[nearest].q, q) < 1e-9) continue;

    const seg = check.isSegmentFree(nodes[nearest].q, q);
    if (!seg.free) continue;

    const index = nodes.push({ q, parent: nearest }) - 1;

    // 已经到目标附近，就直接连一下试试
    if (distance(q, goal) <= tol) {
      const last = check.isSegmentFree(q, goal);
      if (last.free) {
        const goalIndex = nodes.push({ q: goal.slice(), parent: index }) - 1;
        const path = reconstructPath(nodes, goalIndex);
        return ok(path, 'rrt', t0, iterations, nodes.length, check, space);
      }
    }
  }

  return fail('达到迭代/时间预算仍未连到目标', t0, iterations, check, nodes.length);
}

/** 最近邻（线性扫描；六维几千个节点足够，RRT* 的 near 也用它）。 */
export function nearestIndex(nodes, q) {
  let best = 0;
  let bestD = Infinity;
  for (let i = 0; i < nodes.length; i += 1) {
    const d = distance(nodes[i].q, q);
    if (d < bestD) {
      bestD = d;
      best = i;
    }
  }
  return best;
}

/** 半径内的所有节点（RRT* 选父/重连用）。 */
export function nearIndices(nodes, q, radius) {
  const out = [];
  for (let i = 0; i < nodes.length; i += 1) {
    if (distance(nodes[i].q, q) <= radius) out.push(i);
  }
  return out;
}

/** 从目标节点沿 parent 回溯成位形序列。 */
export function reconstructPath(nodes, index) {
  const path = [];
  let i = index;
  while (i >= 0) {
    path.push(nodes[i].q);
    i = nodes[i].parent;
  }
  path.reverse();
  return path;
}

export function ok(path, algorithm, t0, iterations, nodeCount, check, space) {
  const dense = space.densify(path, check.segmentStep);
  if (!check.isPathFree(dense).free) {
    return fail('回溯路径复检发现碰撞', t0, iterations, check, nodeCount);
  }
  return {
    ok: true,
    path,
    metrics: {
      algorithm,
      planningTimeMs: Math.round((nowMs() - t0) * 10) / 10,
      pathLength: Math.round(space.pathLength(path) * 10000) / 10000,
      nodes: nodeCount,
      iterations,
      collisionQueries: check.stats.queries,
    },
    message: `${algorithm.toUpperCase()} 找到可行路径（${iterations} 次迭代）`,
  };
}

export function fail(message, t0, iterations, check, nodeCount = 0) {
  return {
    ok: false,
    path: [],
    metrics: {
      planningTimeMs: Math.round((nowMs() - t0) * 10) / 10,
      nodes: nodeCount,
      iterations,
      collisionQueries: check.stats.queries,
    },
    message,
  };
}
