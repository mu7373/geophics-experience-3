import { expandTask } from "./task-planner.js";

const states = new Set([
  "IDLE",
  "PLANNING",
  "EXECUTING",
  "DONE",
  "ERROR",
]);

export function createGateway({ planner, driver, onStateChange = () => {} }) {
  let state = "IDLE";
  let cancelled = false;

  function setState(nextState, details = {}) {
    if (!states.has(nextState)) {
      throw new Error(`未知状态：${nextState}`);
    }

    state = nextState;
    onStateChange({ state, ...details });
  }

  return {
    getState() {
      return state;
    },

    cancelTask() {
      cancelled = true;
      driver.emergencyStop?.();
      setState("IDLE", { message: "任务已停止" });
    },

    async submitTask(task, options = {}) {
      cancelled = false;
      const startedAt = performance.now();

      try {
        const expanded = expandTask(task);
        if (!expanded.ok) {
          setState("ERROR", { message: expanded.message });
          return { ...expanded, state };
        }

        setState("PLANNING", { message: "正在规划任务" });

        const plan = await planner.plan({
          task,
          actions: expanded.actions,
          options,
        });

        if (cancelled) {
          return { ok: false, state, message: "任务已停止" };
        }

        if (!plan?.ok) {
          const message = plan?.message ?? "路径规划失败";
          setState("ERROR", { message });
          return { ok: false, state, message, metrics: plan?.metrics ?? {} };
        }

        setState("EXECUTING", { message: "正在执行任务" });

        const execution = await driver.execute(plan.path, {
          actions: expanded.actions,
          options,
        });

        if (cancelled) {
          return { ok: false, state, message: "任务已停止" };
        }

        if (!execution?.ok) {
          const message = execution?.message ?? "驱动执行失败";
          setState("ERROR", { message });
          return { ok: false, state, message };
        }

        const totalTimeMs = performance.now() - startedAt;
        setState("DONE", { message: "任务完成" });

        return {
          ok: true,
          state,
          message: "任务完成",
          actions: expanded.actions,
          metrics: {
            ...plan.metrics,
            totalTimeMs,
          },
        };
      } catch (error) {
        const message = error instanceof Error ? error.message : String(error);
        setState("ERROR", { message });
        return { ok: false, state, message };
      }
    },
  };
}