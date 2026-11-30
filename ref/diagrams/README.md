# VoxelWorld 技术图解

本目录是 `../../readme-detail.md` 配套的矢量图解（SVG，浏览器/编辑器可直接打开）。
图号与正文章节一一对应；生成脚本在仓库 `temp/gen_diagrams.py`（临时产物，不入库）。

| 图 | 文件 | 对应章节 | 说明 |
| --- | --- | --- | --- |
| 图 1 总体架构 | [01-architecture.svg](01-architecture.svg) | §1 项目定位 | 一条程序化字段，分字段直接碰撞与 MC 网格两条对照链路 |
| 图 2 坐标精度链路 | [02-coordinates.svg](02-coordinates.svg) | §8 大世界坐标 | CPU double → 拆分 hi/lo → df64 → 相机相对消减 → float 投影，reverse Z |
| 图 3 八叉树 LOD | [03-octree-lod.svg](03-octree-lod.svg) | §5.1–5.3 LOD/平衡 | 层级间距翻倍、2:1 平衡、边界粗一致插值与滚动发布 |
| 图 4 块与网格提取 | [04-chunk-mesh.svg](04-chunk-mesh.svg) | §3.5–3.7 Chunk/MC/缝合 | 八角值 → 符号 mask → MC 边表 → 交点 → 三角形；27 邻接与接缝缝合 |
| 图 5 四种存储后端 | [05-storage.svg](05-storage.svg) | §4 存储 | Constant / Dense(Morton) / HashDag / OpenVDB 内部结构与边界 |
| 图 6 分批流式状态机 | [06-streaming.svg](06-streaming.svg) | §5.4–5.6 流式 | queued→center→complete 状态机；plan→build→publish 原子发布 |
| 图 7 RayCast | [07-raycast.svg](07-raycast.svg) | §6.2–6.3 射线查询 | DDA 步进 + 行掩码；单元内三次方程单调区间求首根 |
| 图 8 ShapeCast | [08-sweep.svg](08-sweep.svg) | §6.4 扫掠查询 | 候选盒 → 支撑轴剪枝 → 场分离下界 → 约束收紧 → 细分三态 |
| 图 9 Bullet 对接 | [09-physics.svg](09-physics.svg) | §7 物理 | 探针点 → 牛顿投影零面 → 接触去重 → 持久 manifold → Bullet 求解 |
| 图 10 渲染帧流程 | [10-render-pipeline.svg](10-render-pipeline.svg) | §9.1 管线 | GBuffer → 材质 → 云积分时域 → 延迟 HDR → TAA → 后处理 |
| 图 11 体积云 | [11-clouds.svg](11-clouds.svg) | §9.6 云 | 三层噪声、壳区间积分、近密远大步光照、双缓冲时域 |
| 图 12 图集流水线 | [12-atlas-pipeline.svg](12-atlas-pipeline.svg) | §11.5–11.6 图集 | 可见性收集 → 边哈希 → union-find 连通域 → 投影裁剪 → 装箱 → 回采 |
| 图 13 Dense/Morton 布局 | [13-dense-layout.svg](13-dense-layout.svg) | §4.2 Dense 后端 | 线性展平索引公式；4×4×4 块内 Morton Z 序；八角批量读取 |
| 图 14 HashDAG 结构 | [14-hashdag-layout.svg](14-hashdag-layout.svg) | §4.3 HashDAG | 叶哈希/分支哈希表、leafTag 位、共享子树与递归终止 |
| 图 15 VDB 树层级 | [15-vdb-tree.svg](15-vdb-tree.svg) | §4.4 OpenVDB | Root/Internal/Leaf 4 叉树、写入 prune、读取 accessor 直读 |
| 图 16 Chunk 内存结构 | [16-chunk-layout.svg](16-chunk-layout.svg) | §3 Chunk 模型 | 块字段、Cell 八角、内部网格跨度表、邻接与 revision |
| 图 17 TAA 状态机 | [17-taa-state.svg](17-taa-state.svg) | §10.1 场景 TAA | 历史有效/拒绝条件/裁剪混合/全局失效事件 |
| 图 18 云稀疏采样 | [18-cloud-sampling.svg](18-cloud-sampling.svg) | §10.2 云时域 | 全采样/二相/四相模式与相位轮换；sentinel 与缺失像素回退 |
| 图 19 云时域状态 | [19-cloud-temporal.svg](19-cloud-temporal.svg) | §10.2 云时域 | 历史接受条件、拒绝条件、补采样与双缓冲写入 |
| 图 20 MC 单元级 | [20-mc-cell.svg](20-mc-cell.svg) | §3.6 MC 提取 | 8 角符号掩码 → 12 边交叉 → 案例表边三元组 → 线性插值交点与法向绕序 |
| 图 21 CSM 级联阴影 | [21-csm.svg](21-csm.svg) | §9.4 CSM | 四级视锥切片、包围球拟合、影轴坐标系、纹素对齐与偏差口径 |

## 查看方式

- 直接双击 SVG，用 Edge / Chrome / VS Code 打开即可缩放查看。
- 在 Markdown 中引用（相对路径）：

```markdown
![图 1 总体架构](ref/diagrams/01-architecture.svg)
```

> 图解是正文的视觉辅助；算法细节、数值阈值与边界以 `readme-detail.md` 对应章节为准。
