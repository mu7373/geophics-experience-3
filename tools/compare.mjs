/**
 * 成员 2 的性能对比脚本：同一场景、同一预算，三种算法各跑 30 次（每次换随机种子）。
 *
 * 输出：
 *   report/planner-comparison.json   —— 原始逐次数据 + 统计量（报告和页面都能读）
 *   终端表格                          —— 成功率 / 耗时 / 路径长度 / 节点数 / 碰撞查询
 *
 * 运行：node tools/compare.mjs [每次迭代上限]
 * 说明：A* 和 RRT 家族的公平比较很难——A* 只在低维网格里搜、RRT* 用概率采样收敛到最优。
 * 这里固定 maxIterations 与场景，比较的是「同样预算下谁更快、谁的路径更短、谁更稳」。
 */
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createModel } from '../js/fk.js';
import { planJointPath, DEMO_SCENE } from '../js/planner.js';

const here = dirname(fileURLToPath(import.meta.url));
const RUNS = 30;
const budget = Number(process.argv[2] ?? 6000);
const algorithms = ['astar', 'rrt', 'rrtStar'];

const modelJson = JSON.parse(await readFile(join(here, '../images/robot-model.json'), 'utf8'));
const model = createModel(modelJson);
const { start, goal, obstacles } = DEMO_SCENE;

const stats = (values) => {
  if (!values.length) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const mean = values.reduce((a, b) => a + b, 0) / values.length;
  const variance = values.reduce((a, b) => a + (b - mean) ** 2, 0) / values.length;
  const pick = (p) => sorted[Math.min(sorted.length - 1, Math.max(0, Math.round((sorted.length - 1) * p)))];
  return {
    n: values.length,
    mean: +mean.toFixed(4),
    std: +Math.sqrt(variance).toFixed(4),
    min: +sorted[0].toFixed(4),
    p50: +pick(0.5).toFixed(4),
    max: +sorted.at(-1).toFixed(4),
  };
};

const results = {};
for (const algorithm of algorithms) {
  const runs = [];
  for (let i = 0; i < RUNS; i += 1) {
    const seed = 1000 + i;
    const r = planJointPath({
      model, obstacles, start, goal,
      options: { algorithm, seed, maxIterations: budget, maxTimeMs: 20000 },
    });
    runs.push({
      seed,
      ok: r.ok,
      planningTimeMs: r.metrics.planningTimeMs,
      pathLength: r.metrics.pathLength,
      nodes: r.metrics.nodes,
      collisionQueries: r.metrics.collisionQueries,
      message: r.message,
    });
    process.stdout.write('.');
  }
  const okRuns = runs.filter((r) => r.ok);
  results[algorithm] = {
    algorithm,
    runs,
    successRate: +(okRuns.length / RUNS).toFixed(3),
    planningTimeMs: stats(okRuns.map((r) => r.planningTimeMs)),
    pathLength: stats(okRuns.map((r) => r.pathLength)),
    nodes: stats(okRuns.map((r) => r.nodes)),
    collisionQueries: stats(okRuns.map((r) => r.collisionQueries)),
  };
  console.log('');
}

const report = {
  generatedAt: new Date().toISOString(),
  runsPerAlgorithm: RUNS,
  budget,
  scene: { start, goal, obstacles },
  algorithms: results,
};
await mkdir(join(here, '../report'), { recursive: true });
const outPath = join(here, '../report/planner-comparison.json');
await writeFile(outPath, `${JSON.stringify(report, null, 2)}\n`, 'utf8');

const pad = (v, w) => String(v).padStart(w);
console.log('\n算法        成功率   耗时(ms) 平均/p50/最大      路径长度 平均/p50      节点数  碰撞查询');
for (const algorithm of algorithms) {
  const r = results[algorithm];
  const t = r.planningTimeMs;
  const l = r.pathLength;
  console.log(
    `${algorithm.padEnd(10)}${pad((r.successRate * 100).toFixed(0) + '%', 7)}   `
    + `${pad(t ? t.mean : '-', 8)}/${pad(t ? t.p50 : '-', 6)}/${pad(t ? t.max : '-', 6)}   `
    + `${pad(l ? l.mean : '-', 8)}/${pad(l ? l.p50 : '-', 6)}   `
    + `${pad(r.nodes ? r.nodes.mean : '-', 7)}  ${pad(r.collisionQueries ? r.collisionQueries.mean : '-', 8)}`,
  );
}
console.log(`\n已写入 ${outPath}`);
