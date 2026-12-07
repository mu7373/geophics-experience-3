/** 实验三三层网关的接口契约；正式实现由对应模块负责人补齐。 */
import { createPlannerApi } from './planner.js';

export const gatewayApi = {
  submitTask: async () => ({ ok: false, state: 'ERROR', message: '网关尚未接入' }),
  cancelTask: () => {},
};

/**
 * 规划层已经接上（成员 2）：plan / validatePath 由 js/planner.js 的 createPlannerApi 提供。
 * 页面没把模型交给规划器时，规划器会自己去 images/robot-model.json 取一份，
 * 所以这里不需要 app.js 额外配合；要换场景就调 plannerApi.setScene({ model, obstacles })。
 */
export const plannerApi = createPlannerApi();

export const driverApi = {
  execute: async () => ({ ok: false, message: '实验二驱动尚未接入' }),
  emergencyStop: () => {},
};

/**
 * Task: { task, target, destination, constraints }
 * Plan: { ok, path: number[][], actions: object[], metrics, message? }
 * 关节角统一弧度；位置沿用实验二模型单位；失败必须给出可读原因。
 */
