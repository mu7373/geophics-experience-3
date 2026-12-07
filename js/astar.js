/**
 * 低维关节网格 A*。
 *
 * 六轴直接上网格会爆炸（每个关节 30 格就是 30^6），所以这里按任务书的说法做
 * 「低维对比」：只对 dims 选中的 2~3 个关节建网格，其余关节固定在 start 的值上。
 * 启发函数用 ∞ 范数除以步长，保证乐观（可采纳），因此 A* 第一次弹出目标即为最优。
 */
import { chebyshev } from './cspace.js';

/**
 * @param {object} init
 * @param {object} init.space          createCSpace() 的结果
 * @param {object} init.check          createCollisionChecker() 的结果
 * @param {number[]} init.start        起点（弧度）
 * @param {number[]} init.goal         终点（弧度）
 * @param {number[]} [init.dims]       建网格的关节下标，默认 [1,2,3]
 * @param {number} [init.gridStep]     每个关节的格宽（弧度），默认 0.25
 * @param {number} [init.maxExpansions] 扩展上限，防跑飞
 */
export function planAStar({
  space,
  check,
  start,
  goal,
  dims = [1, 2, 3],
  gridStep = 0.25,
  maxExpansions = 200000,
} = {}) {
  const t0 = nowMs();
  const dim = space.dim;
  const active = dims.slice().sort((a, b) => a - b);
  /** 被动关节：整条路径保持不变 */
  const frozen = [...Array(dim).keys()].filter((i) => !active.includes(i));

  const origin = active.map((i) => space.lower[i]);
  const cells = active.map((i) => Math.max(1, Math.round((space.upper[i] - space.lower[i]) / gridStep)));

  /** 关节角 → 网格下标（已夹到合法范围） */
  const toIndex = (q) =>
    active.map((i, k) => {
      const v = Math.round((q[i] - origin[k]) / gridStep);
      return Math.min(cells[k], Math.max(0, v));
    });
  /** 网格下标 → 关节角 */
  const toConfig = (idx) => {
    const q = start.slice();
    active.forEach((i, k) => {
      q[i] = origin[k] + idx[k] * gridStep;
    });
    q.forEach((v, i) => {
      q[i] = Math.min(space.upper[i], Math.max(space.lower[i], v));
    });
    return q;
  };
  const key = (idx) => idx.join(',');

  const startIdx = toIndex(start);
  const goalIdx = toIndex(goal);

  // 邻居：每个活跃关节 -1/0/+1，去掉全 0
  const strides = [];
  const total = 3 ** active.length;
  for (let n = 0; n < total; n += 1) {
    let rest = n;
    const delta = [];
    let any = false;
    for (let k = 0; k < active.length; k += 1) {
      const v = (rest % 3) - 1;
      rest = Math.floor(rest / 3);
      delta.push(v);
      if (v !== 0) any = true;
    }
    if (any) strides.push(delta);
  }

  const h = (idx) => {
    let m = 0;
    for (let k = 0; k < active.length; k += 1) {
      const d = Math.abs(idx[k] - goalIdx[k]) * gridStep;
      if (d > m) m = d;
    }
    return m;
  };

  const open = new MinHeap();
  const gScore = new Map();
  const cameFrom = new Map();
  const closed = new Set();
  let expansions = 0;

  const startKey = key(startIdx);
  gScore.set(startKey, 0);
  open.push({ idx: startIdx, f: h(startIdx), g: 0 });

  let found = false;
  while (open.size > 0) {
    const node = open.pop();
    const k = key(node.idx);
    if (closed.has(k)) continue;
    closed.add(k);
    expansions += 1;
    if (expansions > maxExpansions) {
      return fail('超出扩展上限，未能找到路径', t0, expansions, check);
    }

    if (node.idx.every((v, i) => v === goalIdx[i])) {
      found = true;
      break;
    }

    const current = toConfig(node.idx);
    if (!check.isFree(current)) continue;

    for (const delta of strides) {
      const next = node.idx.map((v, i) =>
        Math.min(cells[i], Math.max(0, v + delta[i])));
      const nk = key(next);
      if (closed.has(nk)) continue;
      const nextConfig = toConfig(next);
      const straight = straightLineCost(active, current, nextConfig);
      if (straight === 0) continue;
      const seg = check.isSegmentFree(current, nextConfig);
      if (!seg.free) continue;
      const tentative = node.g + straight;
      const prev = gScore.get(nk);
      if (prev != null && tentative >= prev) continue;
      gScore.set(nk, tentative);
      cameFrom.set(nk, k);
      open.push({ idx: next, f: tentative + h(next), g: tentative });
    }
  }

  if (!found) return fail('没有找到无碰撞路径', t0, expansions, check);

  // 回溯
  const idxPath = [];
  let cursor = key(goalIdx);
  idxPath.push(goalIdx);
  while (cameFrom.has(cursor)) {
    cursor = cameFrom.get(cursor);
    idxPath.push(cursor.split(',').map(Number));
  }
  idxPath.reverse();

  // 网格点 + 真实起终点。首末两段是「真实起点→第一个格点」「最后一个格点→真实终点」，
  // 格点与真实点最多差半格，这两段必须单独复检，不能直接替换端点（否则复检会报碰撞）。
  const path = [start.slice(), ...idxPath.map(toConfig), goal.slice()];
  const dense = space.densify(path, check.segmentStep);
  const verified = check.isPathFree(dense);
  if (!verified.free) {
    return fail(
      `网格路径复检失败（第 ${verified.index} 个采样点）：多半是 gridStep=${gridStep} 太粗，末端接不进真实终点`,
      t0, expansions, check,
    );
  }

  return {
    ok: true,
    path,
    metrics: {
      algorithm: 'astar',
      planningTimeMs: round1(nowMs() - t0),
      pathLength: round4(space.pathLength(path, null)),
      nodes: expansions,
      collisionQueries: check.stats.queries,
      gridStep,
      dims: active,
      frozen,
    },
    message: `A* 在 ${active.length} 维网格上找到路径`,
  };
}

function straightLineCost(active, a, b) {
  let sum = 0;
  for (const i of active) {
    const d = b[i] - a[i];
    sum += d * d;
  }
  return Math.sqrt(sum);
}

function fail(message, t0, expansions, check) {
  return {
    ok: false,
    path: [],
    metrics: {
      algorithm: 'astar',
      planningTimeMs: round1(nowMs() - t0),
      nodes: expansions,
      collisionQueries: check.stats.queries,
    },
    message,
  };
}

export function nowMs() {
  if (typeof performance !== 'undefined' && typeof performance.now === 'function') {
    return performance.now();
  }
  return Date.now();
}

const round1 = (v) => Math.round(v * 10) / 10;
const round4 = (v) => Math.round(v * 10000) / 10000;

/** 只有 push/pop/size 的二叉堆；键是 f 值。 */
export class MinHeap {
  constructor() {
    this.items = [];
  }
  get size() {
    return this.items.length;
  }
  push(item) {
    const a = this.items;
    a.push(item);
    let i = a.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (a[p].f <= a[i].f) break;
      [a[p], a[i]] = [a[i], a[p]];
      i = p;
    }
  }
  pop() {
    const a = this.items;
    const top = a[0];
    const last = a.pop();
    if (a.length && last) {
      a[0] = last;
      let i = 0;
      for (;;) {
        const l = i * 2 + 1;
        const r = l + 1;
        let m = i;
        if (l < a.length && a[l].f < a[m].f) m = l;
        if (r < a.length && a[r].f < a[m].f) m = r;
        if (m === i) break;
        [a[m], a[i]] = [a[i], a[m]];
        i = m;
      }
    }
    return top;
  }
}

export { chebyshev };
