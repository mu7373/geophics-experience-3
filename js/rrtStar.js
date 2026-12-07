/**
 * RRT*：在 RRT 的基础上做「选父 + 重连」，同样迭代次数下路径更短。
 *
 * 与 rrt.js 的差别只有三处，报告里正好可以对着讲：
 *  1. 新节点不从最近邻挂上，而是在半径 r 内挑一个「代价 + 连接距离」最小的父节点；
 *  2. 挂上之后，再把半径内已有节点试着改挂到新节点下面（重连），把树越拉越短；
 *  3. 接目标时不只看「能不能连上」，还要持续记录更便宜的连接。
 * r 随样本数衰减 r = min(rMax, gamma * (ln n / n)^(1/d))，早期大范围找好路，后期精修。
 */
import { distance } from './cspace.js';
import { nowMs } from './astar.js';
import { nearestIndex, nearIndices, reconstructPath, fail } from './rrt.js';

/**
 * @param {object} init
 * @param {object} init.space
 * @param {object} init.check
 * @param {number[]} init.start
 * @param {number[]} init.goal
 * @param {number} [init.stepSize]
 * @param {number} [init.goalBias]
 * @param {number} [init.maxIterations]
 * @param {number} [init.maxTimeMs]
 * @param {number} [init.rewireRadius]   重连半径上限（弧度）
 */
export function planRRTStar({
  space,
  check,
  start,
  goal,
  stepSize = 0.12,
  goalBias = 0.12,
  maxIterations = 4000,
  maxTimeMs = 8000,
  rewireRadius = null,
} = {}) {
  const t0 = nowMs();
  const rMax = rewireRadius ?? stepSize * 4;
  const dim = space.dim;

  if (!check.isFree(start)) return fail('起点本身处于碰撞状态', t0, 0, check);
  if (!check.isFree(goal)) return fail('目标本身处于碰撞状态', t0, 0, check);

  const nodes = [{ q: start.slice(), parent: -1, cost: 0 }];
  let iterations = 0;
  let bestGoal = null; // { index, cost }

  const radiusFor = (n) =>
    Math.min(rMax, 2 * (Math.log(Math.max(2, n)) / Math.max(2, n)) ** (1 / dim) * rMax);

  for (let it = 0; it < maxIterations; it += 1) {
    iterations = it + 1;
    if (nowMs() - t0 > maxTimeMs) break;

    const sample = space.sampleGoalBiased(goal, goalBias);
    const nearest = nearestIndex(nodes, sample);
    const q = space.steer(nodes[nearest].q, sample, stepSize);
    if (distance(nodes[nearest].q, q) < 1e-9) continue;
    if (!check.isSegmentFree(nodes[nearest].q, q).free) continue;

    const radius = radiusFor(nodes.length);
    const near = nearIndices(nodes, q, radius);

    // ① 选父：先默认挂在最近邻上，再在半径内找更便宜的
    let parent = nearest;
    let bestCost = nodes[nearest].cost + distance(nodes[nearest].q, q);
    for (const i of near) {
      if (i === nearest) continue;
      const c = nodes[i].cost + distance(nodes[i].q, q);
      if (c >= bestCost) continue;
      if (!check.isSegmentFree(nodes[i].q, q).free) continue;
      parent = i;
      bestCost = c;
    }

    const index = nodes.push({ q, parent, cost: bestCost }) - 1;

    // ② 重连：半径内已有节点改挂到新节点更短的话就换父
    for (const i of near) {
      if (i === index || i === parent) continue;
      const c = bestCost + distance(q, nodes[i].q);
      if (c >= nodes[i].cost) continue;
      if (!check.isSegmentFree(q, nodes[i].q).free) continue;
      nodes[i].parent = index;
      nodes[i].cost = c;
      if (bestGoal && bestGoal.index === i) bestGoal.cost = c;
    }

    // ③ 接目标
    const dGoal = distance(q, goal);
    if (dGoal <= stepSize * 1.5 && check.isSegmentFree(q, goal).free) {
      const cost = bestCost + dGoal;
      if (!bestGoal || cost < bestGoal.cost) {
        bestGoal = { index: nodes.push({ q: goal.slice(), parent: index, cost }) - 1, cost };
      }
    }
  }

  if (!bestGoal) {
    return fail('达到迭代/时间预算仍未连到目标', t0, iterations, check, nodes.length);
  }

  const path = reconstructPath(nodes, bestGoal.index);
  const dense = space.densify(path, check.segmentStep);
  if (!check.isPathFree(dense).free) {
    return fail('回溯路径复检发现碰撞', t0, iterations, check, nodes.length);
  }

  return {
    ok: true,
    path,
    metrics: {
      algorithm: 'rrtStar',
      planningTimeMs: Math.round((nowMs() - t0) * 10) / 10,
      pathLength: Math.round(space.pathLength(path) * 10000) / 10000,
      nodes: nodes.length,
      iterations,
      collisionQueries: check.stats.queries,
      cost: Math.round(bestGoal.cost * 10000) / 10000,
    },
    message: `RRT* 找到路径（${iterations} 次迭代，代价 ${bestGoal.cost.toFixed(3)}）`,
  };
}
