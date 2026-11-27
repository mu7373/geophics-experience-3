/** 实验三三层网关的接口契约；正式实现由对应模块负责人补齐。 */
export const gatewayApi = {
  submitTask: async () => ({ ok: false, state: 'ERROR', message: '网关尚未接入' }),
  cancelTask: () => {},
};

export const plannerApi = {
  plan: async () => ({ ok: false, path: [], actions: [], metrics: {}, message: '规划器尚未接入' }),
  validatePath: async () => ({ ok: false, message: '路径验证尚未接入' }),
};

export const driverApi = {
  execute: async () => ({ ok: false, message: '实验二驱动尚未接入' }),
  emergencyStop: () => {},
};

/**
 * Task: { task, target, destination, constraints }
 * Plan: { ok, path: number[][], actions: object[], metrics, message? }
 * 关节角统一弧度；位置沿用实验二模型单位；失败必须给出可读原因。
 */
