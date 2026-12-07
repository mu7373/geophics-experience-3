/**
 * 单模块自检：不依赖浏览器，直接验证
 *   1) 起点/终点无碰撞、两点之间确实被障碍物挡死（否则对比没有意义）
 *   2) A* / RRT / RRT* 都能在演示场景下规划成功
 *   3) 规划出的路径经复碰撞验证全程自由
 *   4) 退化输入（关节数不对、起点在障碍里）要给出可读的失败原因
 *
 * 运行：node tools/selfcheck.mjs
 */
import { readFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { createModel, forwardKinematics } from '../js/fk.js';
import { createCSpace, densify } from '../js/cspace.js';
import { createCollisionChecker } from '../js/collision-adapter.js';
import { planJointPath, validateJointPath, DEMO_SCENE } from '../js/planner.js';

const here = dirname(fileURLToPath(import.meta.url));
const modelJson = JSON.parse(await readFile(join(here, '../images/robot-model.json'), 'utf8'));
const model = createModel(modelJson);

const { start, goal, obstacles } = DEMO_SCENE;
const space = createCSpace({ model, seed: 1 });
const check = createCollisionChecker({ model, obstacles, linkRadius: 0.25, segmentStep: 0.05 });

const line = (label, value) => console.log(`  ${label.padEnd(22)}${value}`);

console.log('模型');
line('关节数', model.joints.length);
line('限位(度)', model.joints.map((j) => `${Math.round(model.lower[model.joints.indexOf(j)] * 180 / Math.PI)}`).join(' / '));

console.log('\n场景自检');
line('起点自由', check.isFree(start));
line('终点自由', check.isFree(goal));
const straight = check.isSegmentFree(start, goal);
line('起终点直连', straight.free ? '畅通（对比无意义！）' : '被挡住 ✓');
if (!straight.free) line('首次碰撞比例', `${straight.index}/${straight.of}`);

console.log('\n三种算法（同一起终点与障碍，种子 42）');
const results = {};
for (const algorithm of ['astar', 'rrt', 'rrtStar']) {
  check.resetStats();
  const t0 = Date.now();
  const r = planJointPath({ model, obstacles, start, goal, options: { algorithm, seed: 42, maxIterations: 3000 } });
  const wall = Date.now() - t0;
  results[algorithm] = r;
  line(algorithm, r.ok
    ? `ok  路径点 ${r.path.length}  长度 ${r.metrics.pathLength}  节点 ${r.metrics.nodes}  碰撞查询 ${r.metrics.collisionQueries}  ${r.metrics.planningTimeMs} ms (墙钟 ${wall} ms)`
    : `失败 ${r.message}`);
  if (r.ok) {
    const dense = densify(r.path, 0.05);
    const v = check.isPathFree(dense);
    line('  复检', v.free ? `通过（${dense.length} 个采样点）` : `碰撞于第 ${v.index} 点`);
    const err = Math.max(...r.path[r.path.length - 1].map((v2, i) => Math.abs(v2 - goal[i])));
    line('  终点误差', err.toExponential(2));
  }
}

console.log('\n路径验证接口');
const p = results.rrtStar.ok ? results.rrtStar.path : results.rrt.ok ? results.rrt.path : null;
if (p) {
  const v = validateJointPath({ model, obstacles, path: p, options: {} });
  line('validatePath', `${v.ok}  ${v.message}  采样 ${v.metrics.samples}`);
}

console.log('\n退化输入');
line('关节数不对', planJointPath({ model, obstacles, start: [0, 0], goal, options: {} }).message);
line('未知算法', planJointPath({ model, obstacles, start, goal, options: { algorithm: 'dijkstra' } }).message);
{
  // 在起点 TCP 处摆一个 2×2×2 的方块，起点必定落在里面
  const fk = forwardKinematics(model, start);
  const p = [fk.tcp.p[0], fk.tcp.p[1], fk.tcp.p[2]];
  const trap = { id: 'trap', min: p.map((v) => v - 1), max: p.map((v) => v + 1) };
  line('起点埋在障碍里', planJointPath({ model, obstacles: [trap], start, goal, options: { algorithm: 'rrt' } }).message);
}

