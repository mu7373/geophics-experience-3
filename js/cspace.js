/**
 * 配置空间（C-space）：关节限位、距离度量、采样与局部延伸。
 *
 * 只依赖 createModel() 之后模型上的 lower / upper（弧度）与 joints 数组，
 * 不 import three、不碰 DOM，因此浏览器和 node 里都能直接用。
 */

/** 32 位确定性伪随机数发生器（mulberry32）；固定种子 → 可复现的实验数据。 */
export function mulberry32(seed) {
  let a = seed >>> 0;
  return function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export const DEFAULT_OPTIONS = {
  seed: 42,
  /** 局部延伸的默认步长（弧度）；0.12 rad ≈ 6.9°，对六轴够细也够快 */
  stepSize: 0.12,
  /** 单段碰撞检测的离散精度（弧度），应 ≤ stepSize/2 */
  segmentStep: 0.05,
};

/** 取出模型的关节数与限位，便于算法层统一使用。 */
export function jointLimits(model) {
  const dim = model.joints.length;
  const lower = new Array(dim).fill(0);
  const upper = new Array(dim).fill(0);
  for (let i = 0; i < dim; i += 1) {
    lower[i] = model.lower[i];
    upper[i] = model.upper[i];
  }
  return { dim, lower, upper };
}

/** 把一个关节向量夹到限位内（返回新数组，不改入参）。 */
export function clampConfig(config, lower, upper) {
  return config.map((v, i) => Math.min(upper[i], Math.max(lower[i], v)));
}

/** 欧氏距离：六轴同量纲（都是弧度），所以直接开方即可。 */
export function distance(a, b) {
  let sum = 0;
  for (let i = 0; i < a.length; i += 1) {
    const d = a[i] - b[i];
    sum += d * d;
  }
  return Math.sqrt(sum);
}

/** 最大关节差（∞ 范数）：A* 的启发函数用它才是乐观的。 */
export function chebyshev(a, b, dims = null) {
  let m = 0;
  const idx = dims ?? a.map((_, i) => i);
  for (const i of idx) m = Math.max(m, Math.abs(a[i] - b[i]));
  return m;
}

/** 线性插值：t=0 得 a，t=1 得 b。 */
export function interpolate(a, b, t) {
  return a.map((v, i) => v + (b[i] - v) * t);
}

/** 从 start 朝 target 走不超过 step 的一步；返回新位形。 */
export function steer(start, target, step, lower, upper) {
  const d = distance(start, target);
  if (d <= step) return clampConfig(target.slice(), lower, upper);
  const k = step / d;
  return clampConfig(start.map((v, i) => v + (target[i] - v) * k), lower, upper);
}

/** 路径长度（各段欧氏距离之和）。 */
export function pathLength(path, start = null) {
  const pts = start ? [start, ...path] : path;
  let total = 0;
  for (let i = 1; i < pts.length; i += 1) total += distance(pts[i - 1], pts[i]);
  return total;
}

/** 把一条路径按最大关节差离散成密集采样，用于复碰撞验证。 */
export function densify(path, maxDelta = 0.05, start = null) {
  const pts = start ? [start, ...path] : path;
  const out = [];
  for (let i = 1; i < pts.length; i += 1) {
    const a = pts[i - 1];
    const b = pts[i];
    const n = Math.max(1, Math.ceil(chebyshev(a, b) / maxDelta));
    for (let k = 0; k < n; k += 1) out.push(interpolate(a, b, k / n));
  }
  if (pts.length) out.push(pts[pts.length - 1]);
  return out;
}

/**
 * 配置空间对象。
 *
 * @param {object} init
 * @param {object} init.model        createModel() 的结果
 * @param {number[]} [init.lower]    自定义限位（弧度）；默认取模型限位
 * @param {number[]} [init.upper]
 * @param {number} [init.seed]
 */
export function createCSpace({ model, lower, upper, seed = DEFAULT_OPTIONS.seed } = {}) {
  const limits = jointLimits(model);
  const lo = lower ?? limits.lower;
  const hi = upper ?? limits.upper;
  const dim = limits.dim;
  const rand = mulberry32(seed);

  return {
    dim,
    lower: lo,
    upper: hi,
    /** 均匀采样一个位形（盒式均匀；六轴均匀采样对 RRT* 已足够）。 */
    sample() {
      const q = new Array(dim);
      for (let i = 0; i < dim; i += 1) q[i] = lo[i] + (hi[i] - lo[i]) * rand();
      return q;
    },
    /** 目标偏置采样：以 goalBias 的概率直接返回目标。 */
    sampleGoalBiased(goal, goalBias = 0.1) {
      return rand() < goalBias ? goal.slice() : this.sample();
    },
    /** 以 center 为中心、边长 2*radius 的局部采样（RRT* 的重连搜索用）。 */
    sampleBall(center, radius) {
      const q = new Array(dim);
      for (let i = 0; i < dim; i += 1) {
        const d = (rand() * 2 - 1) * radius;
        q[i] = Math.min(hi[i], Math.max(lo[i], center[i] + d));
      }
      return q;
    },
    distance,
    chebyshev,
    interpolate,
    steer: (a, b, step) => steer(a, b, step, lo, hi),
    clamp: (q) => clampConfig(q, lo, hi),
    pathLength,
    densify,
    /** 供外部注入自己的随机源（例如跑对比实验时复现别人的种子）。 */
    random: rand,
  };
}
