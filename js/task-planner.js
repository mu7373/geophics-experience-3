export function validateTask(task) {
  if (!task || typeof task !== "object") {
    return { ok: false, message: "任务必须是一个 JSON 对象" };
  }

  if (!task.task) {
    return { ok: false, message: "缺少 task 字段" };
  }

  if (!task.target) {
    return { ok: false, message: "缺少 target 字段" };
  }

  if (!task.destination) {
    return { ok: false, message: "缺少 destination 字段" };
  }

  return { ok: true };
}

export function expandTask(task) {
  const valid = validateTask(task);
  if (!valid.ok) return valid;

  if (task.task !== "pick_and_place") {
    return {
      ok: false,
      message: `暂不支持任务类型：${task.task}`,
    };
  }

  return {
    ok: true,
    actions: [
      { type: "perceive", target: task.target },
      { type: "move_to_pre_grasp", target: task.target },
      { type: "grasp", target: task.target },
      { type: "lift", target: task.target },
      {
        type: "move_to_destination",
        destination: task.destination,
        constraints: task.constraints ?? {},
      },
      { type: "place", destination: task.destination },
      { type: "return_home" },
    ],
  };
}