/**
 * 规划器门面：把 C-space + 碰撞适配 + 三种算法组装成 plannerApi.plan 的实现。
 *
 * 对外只暴露两件事（与 js/contracts.js 的 plannerApi 对齐）：
 *   plan(task, options)      → { ok, path, actions, metrics, message? }
 *   validatePath(path)       → { ok, message, metrics }
 * path 是关节向量数组（弧度），驱动层可以直接喂给实验二的 IK/插值/执行器。
 */
import { createCSpace } from './cspace.js';
import { createCollisionChecker } from './collision-adapter.js';
import { planAStar } from './astar.js';
import { planRRT } from './rrt.js';
import { planRRTStar } from './rrtStar.js';
import { createModel } from './fk.js';

/**
 * 演示场景：两根立柱挡在起点与终点之间，用于 A* / RRT / RRT* 的对比与页面演示。
 * 坐标单位与模型一致（1 u = 100 mm），y 是竖直方向，地面在 y≈1.095。
 */
export const DEMO_SCENE = {
  start: [0, -0.35, 0.55, 0, 0.35, 0],
  goal: [1.4, 0.4, -0.5, 0.6, -0.4, 1.0],
  // 三个方块摆在「起点→终点直线插值」的 30%/50%/70% 处 TCP 所在位置：
  // 用最少的体积把直连路径切断，又不会把自由空间切成互不连通的两块（否则任何算法都会失败）。
  obstacles: [
    { id: 'blk_a', min: [-3.224, 13.976, -3.207], max: [-2.324, 14.876, -2.307] },
    { id: 'blk_b', min: [-5.278, 12.212, -4.559], max: [-4.378, 13.112, -3.659] },
    { id: 'blk_c', min: [-7.340, 9.914, -4.441], max: [-6.440, 10.814, -3.541] },
  ],
};

/**
 * 规划一条关节空间路径。
 *
 * @param {object} init
 * @param {object} init.model
 * @param {object[]} [init.obstacles]
 * @param {number[]} init.start
 * @param {number[]} init.goal
 * @param {object} [init.options]   { algorithm, seed, maxIterations, stepSize, maxTimeMs, dims, gridStep }
 */
export function planJointPath({ model, obstacles = [], start, goal, options = {} }) {
  const {
    algorithm = 'rrtStar',
    seed = 42,
    maxIterations = 3000,
    maxTimeMs = 6000,
    stepSize = 0.12,
    goalBias = 0.12,
    // A* 用哪几个关节建网格。选 [0,1,2] = 底座偏航 + 肩 + 肘：这三个关节对末端位置影响最大。
    // 换成 [0,1,3] 会因为网格里没有足够的自由度绕障而直接失败（报告里正好对比这一点）。
    dims = [0, 1, 2],
    gridStep = 0.25,
    linkRadius = 0.25,
    segmentStep = 0.05,
  } = options;

  if (!Array.isArray(start) || !Array.isArray(goal)) {
    return { ok: false, path: [], actions: [], metrics: {}, message: 'start / goal 必须是关节角数组' };
  }
  if (start.length !== model.joints.length || goal.length !== model.joints.length) {
    return {
      ok: false,
      path: [],
      actions: [],
      metrics: {},
      message: `关节数不匹配：模型 ${model.joints.length} 个，start ${start.length} 个，goal ${goal.length} 个`,
    };
  }

  const space = createCSpace({ model, seed });
  const check = createCollisionChecker({ model, obstacles, linkRadius, segmentStep });

  let result;
  if (algorithm === 'astar') {
    result = planAStar({ space, check, start, goal, dims, gridStep, maxExpansions: maxIterations * 20 });
  } else if (algorithm === 'rrt') {
    result = planRRT({ space, check, start, goal, stepSize, goalBias, maxIterations, maxTimeMs });
  } else if (algorithm === 'rrtStar') {
    result = planRRTStar({ space, check, start, goal, stepSize, goalBias, maxIterations, maxTimeMs });
  } else {
    return { ok: false, path: [], actions: [], metrics: {}, message: `未知规划算法：${algorithm}` };
  }

  return {
    ok: result.ok,
    path: result.path,
    actions: result.ok ? pathToActions(result.path) : [],
    metrics: { ...result.metrics, seed, obstacles: obstacles.length },
    message: result.message,
  };
}

/** 路径点 → 驱动层的动作序列（MOVJ 逐段执行）。成员 1 可以在这里接指令系统。 */
export function pathToActions(path) {
  const actions = [];
  for (let i = 1; i < path.length; i += 1) {
    actions.push({ type: 'MOVJ', from: i - 1, to: i, joints: path[i] });
  }
  return actions;
}

/**
 * 复碰撞验证：把路径按 segmentStep 重新离散，逐点检测。
 * 路径后处理（成员 3）改完路径后必须过这一关才允许执行。
 */
export function validateJointPath({ model, obstacles = [], path, options = {} }) {
  const { linkRadius = 0.25, segmentStep = 0.05 } = options;
  if (!Array.isArray(path) || path.length < 2) {
    return { ok: false, message: '路径至少要有 2 个点', metrics: {} };
  }
  const space = createCSpace({ model });
  const check = createCollisionChecker({ model, obstacles, linkRadius, segmentStep });
  const dense = space.densify(path, segmentStep);
  const verdict = check.isPathFree(dense);
  return {
    ok: verdict.free,
    message: verdict.free ? '全段无碰撞' : `第 ${verdict.index} 段附近发生碰撞`,
    metrics: { samples: dense.length, collisionQueries: check.stats.queries },
  };
}

/**
 * 按契约返回一个可以 Object.assign 到 plannerApi 的对象。
 * 成员 1 在 app.js 里拿到模型和障碍物后调用一次即可。
 */
export function createPlannerApi({ model, obstacles = DEMO_SCENE.obstacles } = {}) {
  let currentModel = model ?? null;
  let currentObstacles = obstacles;
  /** 页面里没人给模型时，自己去 images/robot-model.json 取一份（只在浏览器里发生）。 */
  let modelPromise = null;

  async function ensureModel() {
    if (currentModel) return currentModel;
    if (!modelPromise) {
      modelPromise = (async () => {
        const url = new URL('../images/robot-model.json', import.meta.url);
        const response = await fetch(url);
        if (!response.ok) throw new Error(`取模型失败：${response.status} ${url}`);
        currentModel = createModel(await response.json());
        return currentModel;
      })();
    }
    return modelPromise;
  }

  return {
    setScene(next) {
      if (next?.model) {
        currentModel = next.model;
        modelPromise = null;
      }
      if (next?.obstacles) currentObstacles = next.obstacles;
    },
    async plan(task = {}, options = {}) {
      let m;
      try {
        m = await ensureModel();
      } catch (error) {
        return { ok: false, path: [], actions: [], metrics: {}, message: `规划器还没有拿到模型：${error.message}` };
      }
      const start = task.start ?? DEMO_SCENE.start;
      const goal = task.goal ?? DEMO_SCENE.goal;
      const obs = task.obstacles ?? currentObstacles;
      return planJointPath({ model: m, obstacles: obs, start, goal, options });
    },
    async validatePath(path, options = {}) {
      let m;
      try {
        m = await ensureModel();
      } catch (error) {
        return { ok: false, message: `规划器还没有拿到模型：${error.message}` };
      }
      return validateJointPath({ model: m, obstacles: currentObstacles, path, options });
    },
  };
}

