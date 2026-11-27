import { gatewayApi, plannerApi } from './contracts.js';

const byId = (id) => document.getElementById(id);
const state = byId('task-state');
const taskMessage = byId('task-message');
const metrics = {
  time: byId('metric-time'), length: byId('metric-length'),
  collision: byId('metric-collision'), nodes: byId('metric-nodes'),
};

function readOptions() {
  return {
    algorithm: byId('planner-select').value,
    seed: Number(byId('seed-input').value),
    maxIterations: Number(byId('iteration-input').value),
  };
}

function showMetrics(data = {}) {
  metrics.time.textContent = data.planningTimeMs == null ? '—' : `${data.planningTimeMs} ms`;
  metrics.length.textContent = data.pathLength == null ? '—' : Number(data.pathLength).toFixed(3);
  metrics.collision.textContent = data.collisionQueries ?? '—';
  metrics.nodes.textContent = data.nodes ?? data.samples ?? '—';
}

byId('submit-task').addEventListener('click', async () => {
  let task;
  try { task = JSON.parse(byId('task-input').value); }
  catch (error) { state.textContent = 'ERROR'; taskMessage.textContent = `任务 JSON 格式错误：${error.message}`; return; }
  state.textContent = 'PLANNING';
  taskMessage.textContent = '任务接口尚未接入。请先完成 gatewayApi 与 plannerApi。';
  const result = await gatewayApi.submitTask(task, readOptions());
  state.textContent = result.state ?? (result.ok ? 'DONE' : 'ERROR');
  taskMessage.textContent = result.message ?? (result.ok ? '任务完成。' : '任务失败。');
  showMetrics(result.metrics);
});

byId('plan-only').addEventListener('click', async () => {
  let task;
  try { task = JSON.parse(byId('task-input').value); }
  catch (error) { taskMessage.textContent = `任务 JSON 格式错误：${error.message}`; return; }
  state.textContent = 'PLANNING';
  const result = await plannerApi.plan(task, readOptions());
  state.textContent = result.ok ? 'DONE' : 'ERROR';
  taskMessage.textContent = result.message ?? (result.ok ? '规划完成。' : '规划器尚未接入。');
  showMetrics(result.metrics);
});

byId('stop-task').addEventListener('click', () => { gatewayApi.cancelTask(); state.textContent = 'IDLE'; taskMessage.textContent = '已请求停止任务。'; });
byId('clear-scene').addEventListener('click', () => { showMetrics(); taskMessage.textContent = '路径显示模块尚未接入。'; });
