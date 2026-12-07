#!/usr/bin/env node
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createModel } from '../js/fk.js';
import { createCollisionChecker } from '../js/collision-adapter.js';
import { DEMO_SCENE, planJointPath, validateJointPath } from '../js/planner.js';
import { postprocessPath, resampleJointPath, smoothPathBSpline } from '../js/path-postprocess.js';
import { generateOrbitPoses, lookAtQuaternion, preflightOrbit } from '../js/orbit.js';
import { createGraspPlan, preflightGrasp } from '../js/grasp-planner.js';

const here = dirname(fileURLToPath(import.meta.url));
const modelJson = JSON.parse(await readFile(join(here, '../images/robot-model.json'), 'utf8'));
const model = createModel(modelJson);
const line = (label, value) => console.log(`  ${label.padEnd(22)}${value}`);

console.log('路径后处理（真实规划场景）');
const planned = planJointPath({
  model,
  obstacles: DEMO_SCENE.obstacles,
  start: DEMO_SCENE.start,
  goal: DEMO_SCENE.goal,
  options: { algorithm: 'rrt', seed: 42, maxIterations: 6000 },
});
assert.equal(planned.ok, true, planned.message);
const checker = createCollisionChecker({ model, obstacles: DEMO_SCENE.obstacles, segmentStep: 0.04 });
const post = await postprocessPath({
  path: planned.path,
  isSegmentFree: checker.isSegmentFree,
  validatePath: (path, options) => validateJointPath({
    model, obstacles: DEMO_SCENE.obstacles, path, options,
  }),
  options: { seed: 42, maxDelta: 0.04, samplesPerSegment: 6 },
});
assert.equal(post.ok, true, post.message);
assert.ok(post.metrics.finalLength <= post.metrics.originalLength + 1e-8);
assert.equal(validateJointPath({ model, obstacles: DEMO_SCENE.obstacles, path: post.path }).ok, true);
line('原始长度', post.metrics.originalLength.toFixed(4));
line('最终长度', post.metrics.finalLength.toFixed(4));
line('缩短率', `${post.metrics.reductionPercent.toFixed(1)}%`);
line('平滑接受', post.metrics.smoothingAccepted);
line('最终采样点', post.path.length);

console.log('\nB 样条与重采样边界');
const simple = [[0, 0], [0, 1], [1, 1], [2, 1], [2, 0]];
const smooth = smoothPathBSpline(simple, { samplesPerSegment: 4 });
const dense = resampleJointPath(smooth, 0.1);
assert.deepEqual(smooth[0], simple[0]);
assert.deepEqual(smooth.at(-1), simple.at(-1));
assert.ok(dense.length > smooth.length);
line('端点保持', '通过');
line('重采样点数', dense.length);

console.log('\n360° 环绕与 Look-At');
const orbit = generateOrbitPoses({ center: [1, 2, 3], radius: 2, elevation: 0.5, samples: 36 });
assert.equal(orbit.length, 37);
assert.ok(Math.hypot(...orbit[0].position.map((v, i) => v - orbit.at(-1).position[i])) < 1e-9);
for (const pose of orbit) assert.ok(Math.abs(Math.hypot(...pose.quaternion) - 1) < 1e-9);
const gimbalSafe = lookAtQuaternion([0, 2, 0], [0, 0, 0], [0, 1, 0]);
assert.ok(gimbalSafe.every(Number.isFinite));
line('闭环帧数', orbit.length);
line('万向锁备用轴', '通过');

console.log('\n环绕/抓取预检接口');
const stubModel = { joints: [{}, {}], lower: [-1, -1], upper: [1, 1] };
const stubPoses = orbit.slice(0, 5);
const stubSolve = async (pose) => ({ ok: true, joints: [pose.frame / 10, 0], iterations: 2, error: 0 });
const orbitCheck = await preflightOrbit({
  model: stubModel, poses: stubPoses, initialJoints: [0, 0], solveIK: stubSolve,
  checkCollision: () => ({ ok: true, collision: false }),
});
assert.equal(orbitCheck.ok, true);
assert.equal(orbitCheck.path.length, 5);

const grasp = createGraspPlan({
  objectPosition: [1, 2, 3], approachAxis: [0, -1, 0], liftAxis: [0, 1, 0],
  pregraspDistance: 0.5, liftDistance: 0.8,
});
assert.deepEqual(grasp.poses.pregrasp.position, [1, 2.5, 3]);
assert.deepEqual(grasp.poses.lift.position, [1, 2.8, 3]);
const graspCheck = await preflightGrasp({
  plan: grasp,
  model: stubModel,
  initialJoints: [0, 0],
  solveIK: async () => ({ ok: true, joints: [0.2, -0.2], iterations: 1 }),
  checkCollision: () => true,
});
assert.equal(graspCheck.ok, true);
assert.equal(graspCheck.sequence.at(-2).command, 'CLOSE');
line('环绕逐点预检', `${orbitCheck.metrics.checked}/${orbitCheck.metrics.total}`);
line('抓取动作数', graspCheck.sequence.length);

console.log('\n成员 3 自检全部通过。');
