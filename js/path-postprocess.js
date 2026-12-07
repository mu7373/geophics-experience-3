/**
 * 路径后处理：捷径裁剪、三次 B 样条平滑、密集重采样与复碰撞验证。
 *
 * 本模块不依赖 DOM / three.js，可在浏览器和 Node 中复用。所有关节角均为弧度。
 * 最终路径只有通过 validatePath 后才会以 ok:true 返回。
 */
import { chebyshev, distance, interpolate, mulberry32, pathLength } from './cspace.js';

function clonePath(path) {
  if (!Array.isArray(path) || path.length < 2) {
    throw new TypeError('路径至少需要 2 个关节点');
  }
  const dim = path[0]?.length;
  if (!Number.isInteger(dim) || dim < 1 ||
      path.some((q) => !Array.isArray(q) || q.length !== dim || !q.every(Number.isFinite))) {
    throw new TypeError('路径必须是等长的有限关节向量数组');
  }
  return path.map((q) => q.slice());
}

/** 按最大关节增量重采样，保留首尾点。 */
export function resampleJointPath(pathInput, maxDelta = 0.04) {
  const path = clonePath(pathInput);
  if (!(maxDelta > 0) || !Number.isFinite(maxDelta)) {
    throw new TypeError('maxDelta 必须是有限正数');
  }
  const out = [path[0].slice()];
  for (let i = 1; i < path.length; i += 1) {
    const a = path[i - 1];
    const b = path[i];
    const steps = Math.max(1, Math.ceil(chebyshev(a, b) / maxDelta));
    for (let k = 1; k <= steps; k += 1) out.push(interpolate(a, b, k / steps));
  }
  return out;
}

/**
 * 随机捷径裁剪。isSegmentFree(a,b) 可返回 boolean 或 {free:boolean}。
 * 固定 seed 时结果可复现，便于报告对比。
 */
export function shortcutPath(pathInput, isSegmentFree, options = {}) {
  let path = clonePath(pathInput);
  if (typeof isSegmentFree !== 'function') {
    throw new TypeError('shortcutPath 需要 isSegmentFree(a,b)');
  }
  const iterations = options.iterations ?? Math.max(80, path.length * 20);
  const random = mulberry32(options.seed ?? 42);
  let accepted = 0;

  for (let it = 0; it < iterations && path.length > 2; it += 1) {
    let i = Math.floor(random() * (path.length - 2));
    let j = i + 2 + Math.floor(random() * (path.length - i - 2));
    if (j >= path.length) j = path.length - 1;
    if (i > j) [i, j] = [j, i];
    if (j - i < 2) continue;

    const verdict = isSegmentFree(path[i], path[j]);
    const free = typeof verdict === 'boolean' ? verdict : verdict?.free === true;
    if (!free) continue;

    path = [...path.slice(0, i + 1), ...path.slice(j)];
    accepted += 1;
  }

  return { path, accepted, iterations };
}

function bsplinePoint(p0, p1, p2, p3, t) {
  const t2 = t * t;
  const t3 = t2 * t;
  const b0 = (1 - 3 * t + 3 * t2 - t3) / 6;
  const b1 = (4 - 6 * t2 + 3 * t3) / 6;
  const b2 = (1 + 3 * t + 3 * t2 - 3 * t3) / 6;
  const b3 = t3 / 6;
  return p0.map((_, axis) =>
    b0 * p0[axis] + b1 * p1[axis] + b2 * p2[axis] + b3 * p3[axis]
  );
}

/** 三次均匀 B 样条；端点重复三次，因此严格保留规划起终点。 */
export function smoothPathBSpline(pathInput, options = {}) {
  const path = clonePath(pathInput);
  if (path.length <= 2) return path;
  const samplesPerSegment = options.samplesPerSegment ?? 6;
  if (!Number.isInteger(samplesPerSegment) || samplesPerSegment < 1) {
    throw new TypeError('samplesPerSegment 必须是正整数');
  }

  const controls = [path[0], path[0], path[0], ...path.slice(1, -1),
    path.at(-1), path.at(-1), path.at(-1)];
  const out = [path[0].slice()];
  for (let i = 0; i <= controls.length - 4; i += 1) {
    for (let k = 1; k <= samplesPerSegment; k += 1) {
      out.push(bsplinePoint(
        controls[i], controls[i + 1], controls[i + 2], controls[i + 3],
        k / samplesPerSegment
      ));
    }
  }
  out[0] = path[0].slice();
  out[out.length - 1] = path.at(-1).slice();
  return out;
}

async function runValidator(validatePath, path, options) {
  if (typeof validatePath !== 'function') {
    throw new TypeError('postprocessPath 需要 validatePath(path, options)');
  }
  const result = await validatePath(path, options);
  if (typeof result === 'boolean') return { ok: result, message: result ? '验证通过' : '验证失败', metrics: {} };
  return result ?? { ok: false, message: '验证器没有返回结果', metrics: {} };
}

/**
 * 完整后处理管线。平滑路径若碰撞，会安全回退到已验证的捷径路径；绝不返回未验证轨迹。
 */
export async function postprocessPath({
  path: pathInput,
  isSegmentFree,
  validatePath,
  options = {},
} = {}) {
  const original = clonePath(pathInput);
  const originalLength = pathLength(original);
  const shortcut = shortcutPath(original, isSegmentFree, {
    iterations: options.shortcutIterations,
    seed: options.seed,
  });
  const shortcutDense = resampleJointPath(shortcut.path, options.maxDelta ?? 0.04);
  const shortcutValidation = await runValidator(validatePath, shortcutDense, options.validation);
  if (!shortcutValidation.ok) {
    // 离散碰撞查询可能因采样相位不同，让单段捷径检查与最终全段复检出现差异。
    // 此时不得放行捷径；退回原规划路径再复检，保证后处理永远是安全单调的。
    const originalDense = resampleJointPath(original, options.maxDelta ?? 0.04);
    const originalValidation = await runValidator(validatePath, originalDense, options.validation);
    if (originalValidation.ok) {
      return {
        ok: true,
        path: originalDense,
        message: `捷径复检未通过，已安全回退到原规划路径：${shortcutValidation.message ?? '未知原因'}`,
        metrics: {
          originalLength,
          shortcutLength: pathLength(shortcutDense),
          finalLength: pathLength(originalDense),
          reductionPercent: 0,
          originalPoints: original.length,
          finalPoints: originalDense.length,
          acceptedShortcuts: shortcut.accepted,
          shortcutAccepted: false,
          smoothingAccepted: false,
          validation: originalValidation.metrics ?? {},
        },
      };
    }
    return {
      ok: false,
      path: [],
      message: `捷径裁剪后复碰撞验证失败：${shortcutValidation.message ?? '未知原因'}`,
      metrics: {
        originalLength,
        shortcutLength: pathLength(shortcutDense),
        acceptedShortcuts: shortcut.accepted,
        validation: shortcutValidation.metrics ?? {},
      },
    };
  }

  const smoothed = smoothPathBSpline(shortcut.path, {
    samplesPerSegment: options.samplesPerSegment ?? 6,
  });
  const smoothDense = resampleJointPath(smoothed, options.maxDelta ?? 0.04);
  const smoothValidation = await runValidator(validatePath, smoothDense, options.validation);
  const acceptedPath = smoothValidation.ok ? smoothDense : shortcutDense;
  const finalLength = pathLength(acceptedPath);

  return {
    ok: true,
    path: acceptedPath,
    message: smoothValidation.ok
      ? '捷径裁剪、B 样条平滑与复碰撞验证均通过'
      : `平滑路径碰撞，已安全回退到捷径路径：${smoothValidation.message ?? '验证失败'}`,
    metrics: {
      originalLength,
      shortcutLength: pathLength(shortcutDense),
      finalLength,
      reductionPercent: originalLength > 0
        ? ((originalLength - finalLength) / originalLength) * 100
        : 0,
      originalPoints: original.length,
      finalPoints: acceptedPath.length,
      acceptedShortcuts: shortcut.accepted,
      shortcutAccepted: true,
      smoothingAccepted: smoothValidation.ok,
      validation: (smoothValidation.ok ? smoothValidation : shortcutValidation).metrics ?? {},
    },
  };
}

export { distance };
