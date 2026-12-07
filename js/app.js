import { gatewayApi, plannerApi } from './contracts.js';
import { createModel, forwardKinematics } from './fk.js';
import { solveIK } from './ik.js';
import { checkCollision } from './collision.js';
import { createCollisionChecker } from './collision-adapter.js';
import { DEMO_SCENE, validateJointPath } from './planner.js';
import { postprocessPath } from './path-postprocess.js';
import { generateOrbitPoses, preflightOrbit } from './orbit.js';
import { createGraspPlan, preflightGrasp } from './grasp-planner.js';
import { createSimulationView } from './visualization.js';

const byId = (id) => document.getElementById(id);
const state = byId('task-state');
const taskMessage = byId('task-message');
const metrics = {
  time: byId('metric-time'), length: byId('metric-length'),
  collision: byId('metric-collision'), nodes: byId('metric-nodes'),
  reduction: byId('metric-reduction'), validation: byId('metric-validation'),
};

let model = null;
let view = null;
let currentTask = null;
let currentResult = null;
let currentPath = null;
let currentObstacles = DEMO_SCENE.obstacles;

function readOptions() {
  return {
    algorithm: byId('planner-select').value,
    seed: Number(byId('seed-input').value),
    maxIterations: Number(byId('iteration-input').value),
  };
}

function readTask() {
  const task = JSON.parse(byId('task-input').value);
  currentTask = task;
  currentObstacles = task.obstacles ?? DEMO_SCENE.obstacles;
  return task;
}

function setStatus(next) {
  state.textContent = next;
  view?.setStatus(next, state);
}

function showMetrics(data = {}, post = null) {
  metrics.time.textContent = data.planningTimeMs == null ? '—' : `${data.planningTimeMs} ms`;
  metrics.length.textContent = post?.finalLength == null
    ? (data.pathLength == null ? '—' : Number(data.pathLength).toFixed(3))
    : Number(post.finalLength).toFixed(3);
  metrics.collision.textContent = post?.validation?.collisionQueries ?? data.collisionQueries ?? '—';
  metrics.nodes.textContent = data.nodes ?? data.samples ?? '—';
  metrics.reduction.textContent = post?.reductionPercent == null ? '—' : `${post.reductionPercent.toFixed(1)}%`;
  metrics.validation.textContent = post ? (post.smoothingAccepted ? '平滑通过' : '安全回退') : '—';
}

function describeError(prefix, error) {
  setStatus('ERROR');
  taskMessage.textContent = `${prefix}：${error?.message ?? error}`;
}

async function ensureReady() {
  if (model && view) return;
  const response = await fetch('./images/robot-model.json');
  if (!response.ok) throw new Error(`机器人模型配置加载失败：${response.status}`);
  model = createModel(await response.json());
  plannerApi.setScene({ model, obstacles: DEMO_SCENE.obstacles });
  view = await createSimulationView(byId('scene-root'), {
    obstacles: DEMO_SCENE.obstacles,
    modelUrl: './images/robot_articulated.glb',
    jointMapUrl: './images/joint_map.json',
  });
  setStatus('IDLE');
  taskMessage.textContent = '场景已就绪：可规划、后处理、环绕/抓取预检和执行预览。';
}

byId('submit-task').addEventListener('click', async () => {
  try {
    const task = readTask();
    setStatus('PLANNING');
    taskMessage.textContent = '向任务网关提交中…';
    const result = await gatewayApi.submitTask(task, readOptions());
    setStatus(result.state ?? (result.ok ? 'DONE' : 'ERROR'));
    taskMessage.textContent = result.message ?? (result.ok ? '任务完成。' : '成员 1 网关尚未接入。');
    showMetrics(result.metrics);
  } catch (error) {
    describeError('任务提交失败', error);
  }
});

byId('plan-only').addEventListener('click', async () => {
  try {
    await ensureReady();
    const task = readTask();
    setStatus('PLANNING');
    taskMessage.textContent = '正在规划关节空间路径…';
    const result = await plannerApi.plan(task, readOptions());
    currentResult = result;
    currentPath = result.ok ? result.path : null;
    setStatus(result.ok ? 'DONE' : 'ERROR');
    taskMessage.textContent = result.message ?? (result.ok ? '规划完成。' : '规划失败。');
    showMetrics(result.metrics);
    if (result.ok) view.setJointPath(result.path, model, { color: 0x54b8ff });
  } catch (error) {
    describeError('规划失败', error);
  }
});

byId('postprocess-path').addEventListener('click', async () => {
  try {
    await ensureReady();
    if (!currentPath) throw new Error('请先成功规划一条路径');
    setStatus('PLANNING');
    taskMessage.textContent = '正在捷径裁剪、B 样条平滑并全段复碰撞验证…';
    const checker = createCollisionChecker({ model, obstacles: currentObstacles, linkRadius: 0.25, segmentStep: 0.04 });
    const result = await postprocessPath({
      path: currentPath,
      isSegmentFree: checker.isSegmentFree,
      validatePath: (path, options) => validateJointPath({ model, obstacles: currentObstacles, path, options }),
      options: { seed: readOptions().seed, maxDelta: 0.04, samplesPerSegment: 6 },
    });
    if (!result.ok) throw new Error(result.message);
    currentPath = result.path;
    setStatus('DONE');
    taskMessage.textContent = result.message;
    showMetrics(currentResult?.metrics ?? {}, result.metrics);
    view.setJointPath(result.path, model, { color: 0x45d6a0 });
  } catch (error) {
    describeError('路径后处理失败', error);
  }
});

byId('preview-orbit').addEventListener('click', async () => {
  try {
    await ensureReady();
    const task = readTask();
    const goal = task.goal ?? DEMO_SCENE.goal;
    const fallbackCenter = forwardKinematics(model, goal).tcp.p;
    const center = task.target?.position ?? fallbackCenter;
    const poses = generateOrbitPoses({
      center,
      radius: task.orbit?.radius ?? 2,
      elevation: task.orbit?.elevation ?? 0.8,
      samples: task.orbit?.samples ?? 36,
    });
    view.setPoseTrack(poses);
    setStatus('PLANNING');
    taskMessage.textContent = '正在逐点进行环绕轨迹 IK、限位和碰撞预检…';
    const initialJoints = currentPath?.at(-1) ?? goal;
    const result = await preflightOrbit({
      model, poses, initialJoints,
      solveIK: (pose, options) => solveIK(model, pose, {
        ...options, positionTolerance: 0.03, orientationTolerance: 0.05,
      }),
      checkCollision: (q) => checkCollision(model, q, currentObstacles, { linkRadius: 0.25 }),
    });
    setStatus(result.ok ? 'DONE' : 'ERROR');
    taskMessage.textContent = result.message;
    if (result.ok) {
      currentPath = result.path;
      view.setJointPath(result.path, model, { color: 0x54b8ff });
    } else if (result.failedPose) {
      view.showCollisionPoint(result.failedPose.position, result.message);
    }
  } catch (error) {
    describeError('环绕轨迹生成失败', error);
  }
});

byId('preview-grasp').addEventListener('click', async () => {
  try {
    await ensureReady();
    const task = readTask();
    const goal = task.goal ?? DEMO_SCENE.goal;
    const goalPose = forwardKinematics(model, goal).tcp;
    const plan = createGraspPlan({
      objectPosition: task.target?.position ?? goalPose.p,
      graspQuaternion: task.target?.quaternion ?? goalPose.quat,
      approachAxis: task.grasp?.approachAxis ?? [0, -1, 0],
      liftAxis: task.grasp?.liftAxis ?? [0, 1, 0],
      pregraspDistance: task.grasp?.pregraspDistance ?? 1,
      liftDistance: task.grasp?.liftDistance ?? 1.2,
    });
    view.setPoseTrack([plan.poses.pregrasp, plan.poses.grasp, plan.poses.lift], { color: 0xefb84d });
    setStatus('PLANNING');
    const result = await preflightGrasp({
      plan, model, initialJoints: currentPath?.at(-1) ?? goal,
      solveIK: (pose, options) => solveIK(model, pose, {
        ...options, positionTolerance: 0.03, orientationTolerance: 0.05,
      }),
      checkCollision: (q) => checkCollision(model, q, currentObstacles, { linkRadius: 0.25 }),
    });
    setStatus(result.ok ? 'DONE' : 'ERROR');
    taskMessage.textContent = result.message;
    if (result.ok) {
      currentPath = result.path;
      view.setJointPath(result.path, model, { color: 0xefb84d });
    } else if (result.failedPose) {
      view.showCollisionPoint(result.failedPose.position, result.message);
    }
  } catch (error) {
    describeError('抓取规划失败', error);
  }
});

byId('execute-path').addEventListener('click', async () => {
  try {
    await ensureReady();
    if (!currentPath) throw new Error('没有可执行路径');
    const validation = validateJointPath({ model, obstacles: currentObstacles, path: currentPath, options: { segmentStep: 0.04 } });
    if (!validation.ok) throw new Error(`执行前复检未通过：${validation.message}`);
    setStatus('EXECUTING');
    const result = await view.executeJointPath(currentPath, model, {
      onProgress: ({ progress }) => { taskMessage.textContent = `执行预览 ${(progress * 100).toFixed(0)}%`; },
    });
    setStatus(result.ok ? 'DONE' : 'IDLE');
    taskMessage.textContent = result.message;
  } catch (error) {
    describeError('执行预览失败', error);
  }
});

byId('stop-task').addEventListener('click', () => {
  gatewayApi.cancelTask();
  view?.stopExecution();
  setStatus('IDLE');
  taskMessage.textContent = '已请求停止任务。';
});

byId('clear-scene').addEventListener('click', () => {
  currentPath = null;
  currentResult = null;
  view?.clearOverlays();
  showMetrics();
  setStatus('IDLE');
  taskMessage.textContent = '已清除路径与采样点。';
});

ensureReady().catch((error) => describeError('场景初始化失败', error));
