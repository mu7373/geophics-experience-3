#!/usr/bin/env node
/** 30 次路径后处理对比：原始/最终长度、缩短率、复碰撞通过率。 */
import { readFile, writeFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createModel } from '../js/fk.js';
import { createCollisionChecker } from '../js/collision-adapter.js';
import { DEMO_SCENE, planJointPath, validateJointPath } from '../js/planner.js';
import { postprocessPath } from '../js/path-postprocess.js';

const here = dirname(fileURLToPath(import.meta.url));
const model = createModel(JSON.parse(await readFile(join(here, '../images/robot-model.json'), 'utf8')));
const runs = Number(process.argv[2] ?? 30);
const records = [];

for (let i = 0; i < runs; i += 1) {
  const seed = 1000 + i;
  const planned = planJointPath({
    model, obstacles: DEMO_SCENE.obstacles, start: DEMO_SCENE.start, goal: DEMO_SCENE.goal,
    options: { algorithm: 'rrt', seed, maxIterations: 6000 },
  });
  if (!planned.ok) {
    records.push({ seed, planningOk: false, message: planned.message });
    continue;
  }
  const checker = createCollisionChecker({ model, obstacles: DEMO_SCENE.obstacles, segmentStep: 0.04 });
  const post = await postprocessPath({
    path: planned.path,
    isSegmentFree: checker.isSegmentFree,
    validatePath: (path, options) => validateJointPath({
      model, obstacles: DEMO_SCENE.obstacles, path, options,
    }),
    options: { seed, maxDelta: 0.04, samplesPerSegment: 6 },
  });
  records.push({
    seed,
    planningOk: true,
    postprocessOk: post.ok,
    originalLength: post.metrics.originalLength,
    shortcutLength: post.metrics.shortcutLength,
    finalLength: post.metrics.finalLength,
    reductionPercent: post.metrics.reductionPercent,
    smoothingAccepted: post.metrics.smoothingAccepted,
    finalPoints: post.metrics.finalPoints,
    message: post.message,
  });
}

const valid = records.filter((r) => r.postprocessOk);
const mean = (field) => valid.reduce((sum, r) => sum + r[field], 0) / Math.max(1, valid.length);
const output = {
  generatedAt: new Date().toISOString(),
  scenario: 'DEMO_SCENE / RRT / 6000 iterations / seeds 1000+',
  summary: {
    requestedRuns: runs,
    planningSuccesses: records.filter((r) => r.planningOk).length,
    postprocessPasses: valid.length,
    postprocessPassRate: records.filter((r) => r.planningOk).length
      ? valid.length / records.filter((r) => r.planningOk).length
      : 0,
    smoothingAccepted: valid.filter((r) => r.smoothingAccepted).length,
    meanOriginalLength: mean('originalLength'),
    meanFinalLength: mean('finalLength'),
    meanReductionPercent: mean('reductionPercent'),
  },
  records,
};
const json = `${JSON.stringify(output, null, 2)}\n`;
const outputPath = join(here, '../report/postprocess-comparison.json');
await writeFile(outputPath, json, 'utf8');
const chartPath = join(here, '../report/postprocess-comparison.svg');
const maxLength = Math.max(output.summary.meanOriginalLength, output.summary.meanFinalLength, 1);
const originalWidth = 520 * output.summary.meanOriginalLength / maxLength;
const finalWidth = 520 * output.summary.meanFinalLength / maxLength;
const passWidth = 520 * output.summary.postprocessPassRate;
const chart = `<svg xmlns="http://www.w3.org/2000/svg" width="760" height="330" viewBox="0 0 760 330">
  <rect width="760" height="330" rx="18" fill="#0b1220"/>
  <style>text{font-family:'Segoe UI','Microsoft YaHei',sans-serif;fill:#dcecff}.muted{fill:#8fa4bf;font-size:14px}.value{font-weight:700;font-size:16px}</style>
  <text x="32" y="42" font-size="22" font-weight="700">路径后处理对比（${runs} 次）</text>
  <text class="muted" x="32" y="68">RRT · DEMO_SCENE · 仅统计规划成功样本</text>
  <text x="32" y="115">原始平均长度</text><rect x="180" y="94" width="${originalWidth.toFixed(1)}" height="28" rx="5" fill="#54b8ff"/><text class="value" x="${Math.min(710, 190 + originalWidth).toFixed(1)}" y="115">${output.summary.meanOriginalLength.toFixed(3)}</text>
  <text x="32" y="170">最终平均长度</text><rect x="180" y="149" width="${finalWidth.toFixed(1)}" height="28" rx="5" fill="#45d6a0"/><text class="value" x="${Math.min(710, 190 + finalWidth).toFixed(1)}" y="170">${output.summary.meanFinalLength.toFixed(3)}</text>
  <text x="32" y="225">复检通过率</text><rect x="180" y="204" width="${passWidth.toFixed(1)}" height="28" rx="5" fill="#efb84d"/><text class="value" x="${Math.min(710, 190 + passWidth).toFixed(1)}" y="225">${(output.summary.postprocessPassRate * 100).toFixed(1)}%</text>
  <text class="muted" x="32" y="282">平均缩短 ${output.summary.meanReductionPercent.toFixed(1)}% · 规划成功 ${output.summary.planningSuccesses}/${runs} · 平滑接受 ${output.summary.smoothingAccepted}/${output.summary.postprocessPasses}</text>
  <text class="muted" x="32" y="308">未通过复检的轨迹不会进入执行；页面会给出失败原因或安全回退。</text>
</svg>\n`;
await writeFile(chartPath, chart, 'utf8');
console.log(json);
console.error(`已写入 ${outputPath}`);
console.error(`已写入 ${chartPath}`);
