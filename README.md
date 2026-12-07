# 实验三 · 规划、后处理与应用可视化（成员 2 + 成员 3）

本目录包含《实验三 机械臂仿真（三）——智能网关、路径规划与避障》的**成员 2：路径规划**与
**成员 3：路径后处理、应用轨迹和可视化**实现。

负责的文件（全部是纯数学 / 纯逻辑，不 import three、不碰 DOM，可以直接在 node 里跑单元检查）：

| 文件 | 作用 |
| --- | --- |
| `js/cspace.js` | 六轴关节空间：限位、距离度量、插值、局部延伸、路径离散、可复现随机采样 |
| `js/collision-adapter.js` | 把实验二的 `checkCollision` 包成 `isFree / isSegmentFree / isPathFree`，并统计碰撞查询次数 |
| `js/astar.js` | 低维关节网格上的 A*（只对 2~3 个关节建网格，其余冻结），∞ 范数乐观启发 |
| `js/rrt.js` | 六轴 RRT：目标偏置 + 局部延伸 + 逐点碰撞检测 |
| `js/rrtStar.js` | RRT*：选父 + 重连，同预算下路径更短 |
| `js/planner.js` | 门面 `plannerApi.plan / validatePath`，演示场景，路径 → 动作序列 |
| `tools/selfcheck.mjs` | 单模块自检（场景是否成立、三种算法能否跑通、退化输入是否有可读报错） |
| `tools/compare.mjs` | 性能对比：三种算法各 30 次，产出 `report/planner-comparison.json` |
| `js/path-postprocess.js` | 捷径裁剪、三次 B 样条、密集重采样、复碰撞验证与安全回退 |
| `js/orbit.js` | 360° 环绕位姿、Look-At 姿态、逐点 IK / 限位 / 碰撞预检 |
| `js/grasp-planner.js` | pre-grasp / grasp / lift 三段抓取位姿与动作序列 |
| `js/visualization.js` | Three.js 机械臂、路径/采样点、障碍安全边界、碰撞点和执行进度 |
| `tools/member3-selfcheck.mjs` | 成员 3 纯模块与真实规划场景自检 |
| `tools/postprocess-compare.mjs` | 30 次平滑前后长度、复检通过率数据 |

`js/contracts.js` 里的 `plannerApi` 已经指向本模块（网关与驱动仍是桩，等成员 1 / 实验二驱动接）。

## 运行

```bash
node server.mjs                 # 页面：http://127.0.0.1:8124/
node tools/selfcheck.mjs        # 自检（不需要浏览器）
node tools/member3-selfcheck.mjs # 成员 3 自检（不需要浏览器）
node tools/compare.mjs 6000     # 30 次对比，参数是每次迭代上限
node tools/postprocess-compare.mjs 30 # 写入 report/postprocess-comparison.json
```

页面支持规划、后处理复检、执行预览、360° 环绕预检和三段式抓取预检；算法下拉框是
`astar / rrt / rrtStar`。后处理路径若平滑复检失败会回退到已验证的捷径路径；捷径也失败时再回退到原路径，
任何未通过最终复碰撞验证的轨迹都不会进入执行预览。

## 演示场景

三个 0.9 u 见方的方块，摆在「起点→终点直线插值」的 30% / 50% / 70% 处 TCP 所在位置：

- 起点 `[0, -0.35, 0.55, 0, 0.35, 0]`、终点 `[1.4, 0.4, -0.5, 0.6, -0.4, 1.0]`（弧度，六轴）
- 起终点本身无碰撞，但两点**直连必被挡**（自检脚本会打印这一点，否则对比没有意义）
- 障碍物放得比较小，是为了让自由空间**保持连通**：如果把三个方块连成一堵墙，A* 和 RRT 都会一起失败——那种场景只能证明"参数没调好"，不能比较算法。

## 结果（`node tools/compare.mjs 6000`，30 次 / 每种算法，种子 1000~1029）

| 算法 | 成功率 | 耗时 ms（平均 / p50 / 最大） | 路径长度（平均 / p50） | 节点数 | 碰撞查询 |
| --- | --- | --- | --- | --- | --- |
| A* | 100% | 104.1 / 101.5 / 142.1 | 3.694 / 3.694 | 112 | 12238 |
| RRT | 80% | 31.3 / 24.6 / 102.5 | 5.226 / 5.100 | 714 | 2686 |
| RRT* | 80% | 718.5 / 707.2 / 798.7 | 3.889 / 3.808 | 5006 | 48867 |

三条能写进报告的结论：

1. **A* 最快、路径也最短，但只在低维网格里成立。** 它固定住 3 个关节，把搜索空间降到 3 维、112 个格点就解完；
   一旦把网格换成 `dims=[0,1,3]`，它就直接找不到路（`selfcheck` 里可以现场演示）。维度是它的命门。
2. **RRT 快但路径糙**（同场景平均 5.23，比 RRT* 长 34%），因为它只保证"连通"，不做优化。
3. **RRT* 用 23 倍的碰撞查询把路径压到 3.89**，代价是耗时 23 倍。它在同预算下也不保证成功（80%），
   这正是"概率完备"与"完备"的区别：RRT 家族要靠更大预算或多次重试来兜底，换来的是能上高维。

单独跑一次（种子 42、3000 次迭代）三种算法都能成功，`node tools/selfcheck.mjs` 会打印这一组数据，
页面演示用这组默认参数。

## 接口

```js
import { createPlannerApi } from './js/planner.js';

const api = createPlannerApi({ model, obstacles });   // 也可以不传模型，页面里会自己去 images/ 取
const r = await api.plan(task, { algorithm: 'rrtStar', seed: 42, maxIterations: 3000 });
// → { ok, path: number[][], actions: [{type:'MOVJ', from, to, joints}], metrics, message? }
const v = await api.validatePath(r.path);             // 后处理改完的路径必须过这一关
```

`metrics` 固定含 `planningTimeMs / pathLength / nodes / collisionQueries`，A* 额外给 `gridStep / dims / frozen`，
RRT* 额外给 `cost`。失败时 `ok:false` 且 `message` 是人话（"起点本身处于碰撞状态""未知规划算法：dijkstra"等）。

## 已知限制

- 碰撞用的是实验二的**连杆 AABB 粗检测**（每段连杆包一个轴对齐包围盒 + 0.25 u 半径），
  比真实碰撞保守很多：一个斜着的连杆会占掉一大块本来空的区域。所以本实验的"无碰撞"是偏安全的结论，
  不能当成精确几何判断。要更准就得换 OBB / 球扫掠，那是实验二的扩展话题。
- A* 只在网格上走，最后一步要把冻结的关节拉回目标值，这一段是单独复检的；`gridStep` 太粗时会明确报
  "网格路径复检失败（第 N 个采样点）"而不是假装成功。
- RRT* 没有做路径捷径裁剪与平滑——那是成员 3 的 `path-postprocess.js`，我这边的 `validatePath` 就是给他们复检用的。
- 没有做"先规划再执行"的闭环：路径给出去以后由驱动层决定怎么插值。
