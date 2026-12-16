# VoxelWorld 技术原理深析（readme-detail）

> 本文是 `README.md` 的展开版，面向需要通读代码、二次开发或技术评审的读者。
> `README.md` 仍由 Codex 使用，本文不替代它；命令行与快捷键以两份文档一致为准。
> 内容依据 `src/`、`tests/`、`scripts/`、`CMakeLists.txt` 与 `PLAN.md` / `MATERIALS.md` / `BENCHMARK.md` 整理；外部链接归类见 [`ref/references.md`](ref/references.md)。
>
> 阅读方式：**Part I** 逐模块讲技术路径与数学原理（数据结构 → 算法 → 代码流 → 不变量 → 边界）；**Part II** 是目录、构建、CLI、快捷键、默认参数等速查附录。
>
> 配套矢量图解统一放在 [`ref/diagrams/`](ref/diagrams/README.md)，共 21 张，按章节嵌入下文；SVG 可直接用浏览器打开缩放。

---

# Part I 技术原理深析

## 1. 项目定位与两条对照链路

![图 1 总体架构](ref/diagrams/01-architecture.svg)

VoxelWorld 是一个 **C++17 + Bullet3（双精度）的行星尺度体素地形实验**。最初计划是读取第三方 UE 体素插件的字段做对照（`PLAN.md`），插件源码不可得后，改为独立工程：用同一套程序化星球字段，复现“网格碰撞基线”和“字段直接碰撞”两条链路。

七种方案共享同一个程序化星球、同一套 SDF 采样与同一套 MC 网格提取流程，差别只在**字段存储方式**和**碰撞查询入口**：

| 方案 | `--scheme` | 字段存储 | 渲染几何 | 碰撞路径 |
| --- | --- | --- | --- | --- |
| 1 Mesh BVH | `mesh` | `Dense`（仅拷贝采样值，碰撞后释放字段） | SDF 采样 → MC 三角形 | 同一批三角形建 Bullet 静态三角网格 + BVH |
| 2 Grid | `grid` | `Dense`（线性 / Morton） | 读均匀体素块 → MC 三角形 | 直接访问均匀体素块 |
| 3 HashDAG | `dag` | 块内哈希 DAG 去重 | 读 HashDAG → MC 三角形 | 遍历块内 DAG |
| 4 OpenVDB | `vdb` | 每块独立 OpenVDB 树 | 读 VDB → MC 三角形 | OpenVDB accessor 直接取值 |
| 5 Brick | `brick` | 8³ 砖标签表 + band 内 float | 读砖 → MC 三角形 | 查标签表；band 外只给 `±band` |
| 6 Quant | `quant` | band 内 int16 量化 + 共享调色板槽 | 读量化槽 → MC 三角形 | 同上，量化误差 ≤ `band/32767` |
| 7 TileQuant | `tilequant` | 2³ 瓦片去重 + 4/8/16/16 位窄表 | 读瓦片表 → MC 三角形 | 同上，先查瓦片再用整砖折叠 |
| 8 TileAdaptive | `tileadaptive` | 自适应 float 叶子（4 格 half / 2 格 plate / 逐样本）+ 三套共享调色板 | 读自适应叶子 → MC 三角形 | 同上，误差 ≤ `tolerance × 间距`（默认 0.02 格），符号保证不变 |

```
程序化星球 Planet（seed + preset）
        │  SDF(radial) + 梯度 + 材质权重
        ▼
Storage 抽象（Constant / Dense / HashDag / Vdb / Brick / Quant / TileQuant / TileAdaptive）
   ├── 三线性采样 ──► fieldRay / fieldSweep ──► Bullet 接触（方案 2–8）
   └── Marching Cubes ──► Chunk.mesh ──► Mesh BVH（方案 1）/ DX12 渲染
```

**核心设计约束**：CPU 坐标、相机、变换、查询全部 `double`；体素里只存 `float` 局部距离；GPU 用双 float（df64）做相机相对消减。星球参考半径 `6,371,000 m`，场边界 `±8,388,608 m`（边长 `16,777,216 m`）。

---

## 2. 程序化星球：SDF 是怎么算出来的

### 2.1 符号约定与解析 SDF

`Planet::sdf(p)`（`terrain.cpp:145`）：

```cpp
float Planet::sdf(Vec p) {
    const double r = length(p);
    return float(r - planetRadius - elevation(unit(p)));
}
```

- 场值是**沿径向的有符号高度差**：`r - (R + h(方向))`。负号表示在地表内部，正号表示在空气里。
- 注意这不是几何意义上严格的欧氏 SDF（径向高度差在陡坡处不严格等于最近距离），但作为 MC 零等值面和三线性查询的场值足够；`background = ±2400 m` 是远离零面时的钳制带。
- `elevation(direction)` 返回沿单位方向的地形高度；`sampleSurface` 同时返回切线扰动后的法线和坑缘材质权重。

### 2.2 Classic：正弦起伏 + 解析撞击坑

`sampleElevation<withGradient>`（`terrain.cpp:88`）：

1. **三个方向正弦波**：固定方向向量与频率（`planetRadius/25600`），相位由种子生成，叠加出大尺度起伏；梯度由方向向量 × 振幅 × 频率 × cos(phase) 解析给出。
2. **撞击坑**：80 个坑存为 `{axis, width(单位球弦长平方), depth, rim}`。
   - 按卦限（octant）分桶：只把轴方向符号落在该卦限的坑索引存入 `craterOctants_[8]`，查询时只遍历当前方向所在卦限。
   - 弦长 `chord = 1 - dot(d, axis)`；超截止角 `1.96*width` 跳过。
   - 坑剖面：`depth*(1-r²)³`（碗底）与 `rim*(1-|r-0.99|/0.4)²`（坑缘脊），取最深碗与最高脊。
   - 梯度沿坑轴方向按深度/脊高导数给出。

### 2.3 Mars / Volcanic：分形噪声 + 多级撞击坑

`planet_geology.cpp` 的 `sampleGeology`：

**(a) 格点值噪声 `geologyNoise`**：32³ 周期格点存 `[-1,1]` 随机值；查询点拆成格点坐标与小数相位，小数位用 `t²(3-2t)` smoothstep 平滑，三线性插值。6 个 `thread_local` 晶格缓存按层号 + 原点失效复用八角值；梯度由三线性差分 × smoothstep 导数 `6f(1-f)` 解析给出。

**(b) 分形叠加 `layer` / `ridge`**：
- `layer`：多层不同频率/振幅的格点噪声叠加（Mars 五层，频率从 11.5 到 `planetRadius/310`）。
- `ridge`：`crest = 1-|noise|`，再 `crest³-0.35` 形成山脊线；梯度按 `sign·3·crest²` 链式求导。

**(c) 两级撞击坑**：
- **显式大坑 `impacts_`**：`buildGeology` 按幂律半径分带生成（Mars 四带：18 / 96 / 680 / 3850 个；Classic 三带 + 着陆点周围小坑群）。存 `axis, along(横向椭圆方向), width, depth, rim, peak`。
- **方向网格分桶加速**：128³ 方向格点 `impactCells`，按坑的支撑角把索引挂到覆盖桶；查询只遍历当前方向所在桶（`impactOffsets_/impactIndices_` 是 CSR 邻接表）。
- 坑剖面分量：碗 `bowl`、坑缘 `wall`、外侧抛射 `ejecta`、中央峰 `peak`、盾形山 `shield`（Classic 大坑）。每个分量用 `ramp(lower,upper,x)`（smoothstep 0→1）开关；最深碗与最高脊分别记录梯度。
- **椭球度**：距离平方 `(0.5|d-axis|² + ellipticity·transverse²)/width`，沿横向方向拉长/压扁。
- **精度处理**：先减单位方向再平方（`offset = d - axis`），避免百万米球面上几十米小坑的相减损失。
- **中小坑 `craterTiles`**：把球面方向投影到最近立方体面（face axis + u/v），按分辨率分格；每格用哈希派生半径/中心/年龄/是否存在，坑缘完全落在格内以保证面边界零高连续。三层分辨率叠加，第二层先旋转坑网格再反旋转梯度。
- **材质权重**：坑碗/坑缘按可见度（随体素间距 ramp 淡出小坑）累积到 `craterMaterial`。

### 2.4 保守表面判定 `mayContainSurface`

不是只看角点：用同一套梯度界限估计包围盒内地形可能变化的幅度：

```
variation = radius·(1 + 12·R/minRadius) + 0.01
```

- `12 m/m` 是所有预设在参考球面上的 Relief 梯度上界；沿盒内线段，归一化方向会把该界限最多放大 `R/minRadius` 倍。
- 中心 SDF 绝对值 ≤ `variation + margin` 才认为盒内可能含表面；否则整盒判为纯空/纯实。
- 同一界限同时用于：布局剪枝、字段采样前的常量认证（`certifyUniform`，§3.5）。

---

## 3. 体素场数据模型：Key、Chunk、Layout、邻接

![图 4 块与网格提取](ref/diagrams/04-chunk-mesh.svg)

### 3.1 坐标与层级换算（`terrain.hpp`）

- `gridChunkSize(shift) = ldexp(32, shift)`：基础砖块边长（1 m 间距时 32 m）。
- `gridSpacing(shift) = ldexp(1, shift)`：LOD0 采样间距。
- `Key{x,y,z,level,densityShift}`：低位角点（基础砖块坐标），边长 `chunkSize·2^level`；`level` 越大越粗。
- `bounds(key)`：世界 AABB。
- `Chunk`：一个已发布体素块，含 `key/lod/cells/box/spacing/neighborhood[27]/field/mesh/surfaceBounds/rows/fieldBytes/revision`。
- `Layout = map<Key,int>`：理想/已平衡叶子集合，值为 LOD 号。

间距档位 `densityShift`：0.125/0.25/0.5/1/2 m 对应 shift `-3/-2/-1/0/1`（`grid_density.hpp`）。

### 3.2 三线性单元 `Cell`

`Cell{origin, spacing, values[8]}`：
- `value(p)`：标准 x→y→z 三线性。
- `gradient(p)`：对每个轴，用相邻两角差分乘另外两轴的小数权重，再除以 spacing。
- 后端批量供值走 `Storage::corners(key)`：一次取单元八角，避免八次独立查询。

### 3.3 27 邻接关系 `neighborhood`

`neighborhood(layout, key)`（`terrain.cpp:254`）：对 3×3×3 每个方向，从盒面/边/角外探 1e-4 找叶子；只记录**更粗**邻居的 LOD（`max(lod, neighborLod)`），因为只有粗邻居会约束细块边界采样或接缝缝合。邻接表随块缓存，布局不变则不变。

### 3.4 边界采样器 `BoundarySampler`

细块贴到粗块轮廓时，边界上的采样点必须与粗层一致插值到同一粗格点，否则接缝开裂。

- `value(grid, level)`：哈希缓存（4096 槽，按生成代际失效）；先探八角找到周围最粗邻居 `coarsest`，再 `interpolate`。
- `interpolate(grid, coarsest)`：按 `stride=2^coarsest` 向下取整到粗格点，三线性插值八个粗格点；格点本身直接取 `planet.sdf`。
- 不变量：同一构建内邻居与粗格点不可变，缓存安全；边界值与细网格内部使用同一解析场。

### 3.5 块构建 `buildChunk` 流程（`terrain.cpp:614`）

![图 16 Chunk 内存结构](ref/diagrams/16-chunk-layout.svg)

```
1. 盒与星球壳求交 intersectsPlanetShell；不相交 → 常量背景块（内实/外空）。
2. 常量认证 certifyUniform（八叉递归到 depth 1~3）：
     中心有符号距离 - variation > margin → 整盒认证为同侧，记录 certifiedDistance。
   若有粗边，再逐个边界采样点复查粗插值是否仍在认证侧。
   通过 → 存 Constant 存储 + 行掩码，返回。
3. 否则逐角采样：
     边界点且邻粗边 → BoundarySampler 粗一致插值；
     同格点对齐的旧块 → 复用 previous 字段值（VDB 活 accessor 除外）；
     其余 → planet.sdf 解析采样。
4. 最终八角复查：全正/全负 → 再压成常量。
5. makeStorage 建后端；meshChunk 提 MC 三角形；有粗边 → stitchFaces 缝合；
   mesh/interiorMesh shrink_to_fit；Mesh 方案释放字段。
```

**内部网格复用**：同格点、同间距重发时，`meshChunk` 保留旧块内部三角形（`interiorMesh` 跨度表 `{row, first, count}`），只重建最外层一圈；行掩码内部位保留、边界位重算。这避免流式更新时整块网格重建。

### 3.6 Marching Cubes 提取 `meshChunk`

- 角点重排 `corner[8]` 适配 VTK 角序；12 条边 `edge[12][2]`。
- 每单元八角符号组 8-bit mask；查 `marching_cases.hpp`（VTK 9.3.1 表）得三角形边索引列表。
- 边上交点按线性插值 `f = v_a/(v_a-v_b)`；三角形法向与单元梯度反向则交换后两点（保证朝外）。

![图 20 MC 单元级：8 角符号 → 12 边表 → 交点插值](ref/diagrams/20-mc-cell.svg)

- **行位掩码** `CellRow{surface, solid}`：
  - 八角全负且最大角 `< -1e-6` → `solid` 位；整行可被查询跳过。
  - 全正且最小角 `> 1e-6` → 不入 `surface`。
  - 其余 → `surface` 位，并累积 `surfaceBounds`（表面包围盒，供宽相裁剪）。
- 退化三角形（面积 < 1e-16）剔除；`interiorMesh` 只记录内部行跨度。

### 3.7 层级接缝缝合 `stitchFaces / stitchHierarchicalFaces`

目标：细块边界折线贴到无歧义的粗网格轮廓上。

- **同层直边情形 `stitchFaces`**：对每个面方向，按粗邻居步长 `step=2^level` 切粗格；四邻点符号跨零时算边交点，存成粗轮廓线段。细块边界点投影到最近粗线段（边线上固定另一共享面参数）；法向翻转检查后剔除退化三角形。
- **层级情形 `stitchHierarchicalFaces`**：对粗邻居现场建一个临时粗块提 MC，取其落在公共面上的轮廓线段；细块点吸附到这些线段。按 `Face{axis,side,grid.x,grid.y,grid.z}` 分组缓存线段。
- 选择只依赖布局、不依赖构建顺序；鞍形面（交错符号）仍可能留缝（§13 边界）。

---

## 4. 八种存储后端内部结构（`storage.cpp`）

![图 5 四种存储后端](ref/diagrams/05-storage.svg)

上图仍只画了最早的 Constant/Dense/HashDag/Vdb 四个；Brick、Quant、TileQuant 是 2026-12-14 从 UE 版移植进来的窄带后端，结构见 4.5–4.7。

统一接口：

```cpp
class Storage {
    virtual float get(int x,int y,int z) const = 0;
    virtual std::array<float,8> corners(Key) const;   // 批量八角
    virtual std::size_t bytes() const = 0;
};
```

`makeStorage` 前置短路：所有值相同 → 直接 `Constant`（单 float，不进下列后端）。

### 4.1 `Constant`

整块常量场：`get` 恒返回值；`corners` 填同值；字节近似单值。纯空气/实心区域在进入后端前就被压成它，四种后端共享此优化。

### 4.2 `Dense`（Mesh / Grid）

![图 13 Dense/Morton 布局](ref/diagrams/13-dense-layout.svg)

- 线性布局 `(z·n+y)·n+x`。
- **Morton 模式**：按 4×4×4 切块，块内 64 单元按 Z 序穿插低位；`index` 把 x/y/z 低位交错到 Morton 码，块坐标走线性。改善局部访问连续性。
- `corners`：对齐到偶数角时可连续拷 8 个值，否则退回逐角 `get`。

### 4.3 `HashDag`

![图 14 HashDAG 结构](ref/diagrams/14-hashdag-layout.svg)

块内八叉 DAG，两层哈希去重：

- **叶子哈希**：float 位模式（规范化 -0）→ 叶节点 ID；同值共享同一叶。
- **分支哈希**：`Children[8]` 数组 FNV-1a 哈希 → 节点 ID；八子树完全相同的分支共享。
- 构建递归到 size=1；八子全同直接收成叶子，不再建分支。
- 节点 ID 第 31 位作 `leafTag` 区分叶/分支；叶索引入 `values_`，分支入 `nodes_`。
- `corners`：先沿根下降到八角共同祖先，再按叶/层节点批量或逐点采样。
- **现状边界**：只在单块内去重；连续距离值重复少时，节点索引本身带来额外开销；未做跨块共享。

### 4.4 `Vdb`（OpenVDB）

![图 15 VDB 树层级](ref/diagrams/15-vdb-tree.svg)

- 每块独立 `Grid<Tree4<float,3,2,2>>`；线性变换 `spacing` + 平移 `origin`。
- accessor 逐格写入：背景值跳过；负背景用 `setValueOff`；写完 `tree().prune()` 剪枝。
- 持 `ConstAccessor` 供主线程碰撞查询；`corners` 在叶子节点内直接按 `coordToOffset` 取八角，跨叶子边界退回逐角。
- **现状边界**：每块单独建树、写完整采样数组，尚未窄带化；活 accessor 带遍历缓存，因此重发复用时不复用其旧采样（`buildChunk` 注释）。

### 4.5 `Brick`（窄带砖表）

![图 5 四种存储后端](ref/diagrams/05-storage.svg)

把 `(cells+1)³` 的采样格点切成 8³ 砖，用一张 4 字节标签表寻址：

- 砖内只要有任一采样落在 `±band` 内，就把该砖 512 个采样全部按 float 存下；整块落在 band 外则折成一个符号标签，查询直接返回 `±band`，不占 payload。
- band 取值保证**所有零交叉单元 bit-exact**：含零交叉的单元，八个角都在表面 `√3·spacing` 以内；band 同时覆盖 `collision.cpp` 的 0.04 m 接触余量，因为接触探针会读到离表面这么远的角。
- 远处采样只丢幅值、保符号——网格、射线步进和接触判定消费的正是符号。
- **现状边界**：band 外是常量 `±band`，因此不能把它的旧采样复制进更细的 LOD 格点（`terrain.cpp` 的 `priorStride` 只对 `Grid`/`Dag` 打开）；砖标签表按 `count > 9` 才启用，很小的块直接回落 `Dense`。

### 4.6 `Quant`（int16 量化 + 调色板）

![图 5 四种存储后端](ref/diagrams/05-storage.svg)

在 Brick 的窄带与符号标签之上，换成**内容寻址的调色板槽**：

- payload 放在 append-only 的 `QuantPalette` 里，砖本身只记槽号。身份在构建期一次性解析（32 位签名 + `memcmp`），所以块和查询路径都不带哈希表，读走无锁 `View` 直接取。
- 幅值在 band 上做 int16 量化，最坏误差 `band/32767`；量化后强制保符号，所以没有采样换边，MC 看到的表面不变。
- 构建期 `reserveForReferences(blocks³)` 按引用上界预开表（装载率 50%），不是实际发生次数。
- 调色板是**世界级共享**的：一个 `World` 内所有块共用一个 `QuantPalette`，`terrainMemory()` 只计一次。append-only 意味着跨帧、跨 LOD 代重建会继续追加 payload，长时运行的内存高于首次构建。
- **现状边界**：1 KiB 整砖身份的字节级去重在连续距离场上几乎不命中，砖内结构被整体丢弃——这是 4.7 的动机。

### 4.7 `TileQuant`（瓦片粒度去重 + 四档窄表）

把 band 切成 64 个 2³ 瓦片（16 B），每片独立 intern，于是不同砖之间的平台区可以共用：

- 每砖挑**最窄的四种布局**之一，用块标签里的两位 class 选择：≤4 种不同瓦片时 8 B 调色板 + 16 B 2 位索引（24 B）；≤8 时 3 位索引（40 B）；≤16 时 4 位索引（64 B）；超过 16 则退回 64 项 16 位 id（128 B）。band 砖平均只引用约 17 种不同瓦片，所以窄档实际命中率很高。
- 标签打包为 `tagData | class << 26 | index << 2`，让 `outside / inside / data` 三个低位值与任何表索引互不重叠。
- 两种进一步折叠：八个采样量化后同值的瓦片直接内联进表项（置高位、低位存 int16），不占调色板槽；64 片都同值的砖整体折进块标签，只花 4 字节、连表都不要。
- 读路径是一次调色板查槽 + 一次槽查找，所有表都是定长、无指针、trivially copyable。
- 实测（17³ 球面、单块）：1728 个瓦片位置里只有 8 块砖进入 band 遍历（512 个位置真正走循环），每砖平均约 21 种不同 id；重复瓦片先被块内 `unordered_map` 字典拦下，跨块复用才落到调色板。

### 4.8 `TileAdaptive`（自适应 float 叶子，非量化）

沿用 4.7 的标签 / 表 / 共享调色板骨架，但把“一个瓦片 = 2³ 个 int16”这个固定假设拆开，并去掉量化：

- **粒度**：brick 固定 8 格（9 个采样），保证一个 cell 的 8 个角点读不会跑出 brick；叶子里先按 4 格八分区（half）走阶梯——`stride4` 只存 2³ 个角点（32 B），`stride2` 存 3³（108 B）；两者都不过判据时下沉到 2 格板（plate），板优先 `stride2`（32 B，29 个 float→见下）；实在不行才逐样本 `stride1`（27 个 float，108 B）。全部 8 个板都要逐样本时，改用整个 half 的 5³=125 float（500 B），比 8×27 更省，同时省掉一层 node。
- **负载与调色板**：负载是 float 原值，没有量化步长；三套世界级调色板分别存 2³（32 B）、3³（108 B）、5³（500 B）三种形状，按位精确相等 intern。因为 float 位模式几乎不重复，实测去重率是 0%（这与 TileQuant 的 59.8% 相反），压缩完全来自“叶子变粗”，不是来自跨块重复。
- **接受判据**：`|三线性重建 − 实测| ≤ tolerance` **且** 符号必须一致。符号这一条不能省：细脊上 0.02 格的幅度误差会把零面挪掉，Marching Cubes 的拓扑就变了。`tolerance = 0.02 × 间距`（`--tileadaptive-tolerance` 可调，0 表示逐样本精确）。
- **为什么默认 0.02 而不是 0.05**：0.05 能把字段内存压到 63.8 MiB（低于 TileQuant），但代价是碰撞误差升到 5% 格（1 m 间距下 5 cm、0.05 个体素），而且实测三角形数相对 Grid 的偏移也会变大。0.02 落在“位移误差小于 0.02 体素、Marching Cubes 拓扑与 Dense 几乎一致”的位置，同时字段已经从 brick 的 187.8 降到 143.6 MiB，属于保留精度前提下的稳健档位；要更省可以按场景显式传 `--tileadaptive-tolerance 0.05`。
- **读路径**：1 次块标签 + 至多 2 层描述符下降 + 1 次负载读取，`latticeValue` 用 stride 参数做三线性插值（`stride=1` 时退化为直接索引）。
- **代价**：`corners()` 必须按 8 个角点逐个采样——cell 在 brick 的最后一个局部坐标处，远端角点落在邻居 brick 里，而邻居可能只有 `±band` 标签。这是实现期实测踩到的问题（8 个角点整块返回 `-band`），与 Quant／TileQuant 的做法一致。
- **内存实测**（classic、1 m、range=128、2 invoker、`--memory-test --memory-kind voxel`）：tolerance 0 / 0.02 / 0.05 / 0.1 格 → 234.6 / 143.6 / 63.8 / 38.1 MiB；同场 brick 187.8、quant 96.8、tilequant 71.3、dag 499.4 MiB。逐样本精确（tolerance=0）时，精确 half 要存 1.95 float/格，反而比 Dense 的 brick 后端更占内存——这个后端只在“能接受几十分之一格偏差”时才划算，设计上不该被说成无损更省。
- **正确性验证**：`tests/tile_adaptive.cpp`（`ctest -R voxel_tile_adaptive`）对 4 个预设 × 2 种间距 × 4 档 tolerance 逐样本对比 Dense，检查误差界、符号一致、以及角点路径；tolerance=0 时要求逐位相同。

### 4.9 后端内存实测（2026-11-27）

Mars / 种子 42 / 2 Invoker + 1 相机 / 1 m / range=256 / 无刚体；CPU 地形驻留估算（不含 GPU 顶点、后台峰值、分配器开销）：

| 后端 | 字段 MiB | CPU 网格 MiB | 合计 MiB |
| --- | ---: | ---: | ---: |
| Grid | 1149.8 | 995.5 | 2169.3 |
| HashDAG | 2553.2 | 995.5 | 3572.7 |
| OpenVDB | 1846.7 | 995.5 | 2866.2 |

同场景网格释放向量空余容量后从 1242.3 → 995.5 MiB（三角形与采样值不变）；尚未合并重复顶点。

三种窄带后端的字段成本要在**另一个小场景**（17³ 球面 SDF、单块地形）里看：同一台机器 `voxel_world --scheme all --frames 20 --warmup 2 --queries 4 --bodies 1 --invokers 1` 的 peak collision 为 brick 2.17、quant 3.43、tilequant 2.39 MiB，对照 grid 4.48、dag 5.95、vdb 8.69 MiB；band 内最大误差 3.0e-5（Quant／TileQuant）、Brick 为 0，符号翻转与零值翻转均为 0。这组数字不含 range=256 的多区域驻留，不能直接与上表相减。

---

## 5. LOD 八叉树、Clipmap 与流式发布

![图 3 八叉树 LOD 与 2:1 平衡](ref/diagrams/03-octree-lod.svg)

### 5.1 理想布局递归 `updatePlanetLayout`（`lod.cpp:65`）

输入：各源（Invoker + 相机）的窗口 `windows{invoker,lod,box}`，脏片 `dirty`。

1. **按窗口求期望 LOD**：`requestedLod(box, surface)`——非表面节点直接给最粗回退层；与某 LOD 窗口相交则取该 LOD；都不相交给回退层。
2. **递归选择 `select`**：从 8 个根开始。
   - 节点自身或更粗的脏片覆盖不到时不再下钻（改动只依赖更细层）。
   - 当前层比期望粗 → 若是叶子则摘除，继续八分；否则按期望插入叶子。
   - 非重建且节点未被强制时，先擦除子树再落叶子。
3. **补丁式更新**：非重建时只记录被改动叶子及其平衡闭包；`previous` 快照用于最后算 `changed` 集合。

### 5.2 2:1 平衡（相邻层最多差一级）

平衡队列松弛：

- 对每个叶子取相交邻居；目标 LOD = `min(自身, 邻居+1)`。
- 若目标更细：粗叶子摘除，八分成为子叶子，邻居入队。
- 若目标更粗（基底层）：直接改 LOD，邻居入队。
- **局部归并 `relax`**：一个理想空气/实节点里可能混着多个源的过渡叶子；检查父节点八子齐全、外部邻居不更粗后，把兄弟子树收成父节点叶子，邻居入队。

不变量：平衡只在被补丁触及的局部闭包内进行；不整体重建。

### 5.3 窗口锚点与滚动预测（`world.cpp: Clipmap::update`）

每个源 × 每个 LOD 层一个窗口：

- 名义半边长 `lodSideLength = N·s·2^lod / 2`；锚点按 `step = min(radius/2, chunkStride)` 对齐到块网格，留 `margin = step/8` 滞回。
- **运动预测**：有位移预测时，目标位置 = 当前位置 + 位移 × 前瞻系数（主源 LOD0 0.78，其余 0.65）；位移分量达阈值才进入预测。
- **分相滚动**：已发布且同范围时，每个源每批最多滚一个窗口、一个轴（选最逾期轴）；近层/外层公平独立。`nearRolls_` 限制连续近层滚动次数。
- **脏片差分**：新窗口与旧窗口做三维差集（`appendDifference`），只把进出窗口的切片加入 `dirty`；回退层变化时推全场片。
- 未被选中滚动的窗口原样保留旧锚点与旧盒，避免整星球重排。

### 5.4 分批流式状态机 `streamingPlan`

![图 6 分批流式状态机与发布时序](ref/diagrams/06-streaming.svg)

多 Invoker 增量加载，状态 `0 queued → 1 center(LOD0) → 2 complete range`：

- 非全局或关闭渐进流式：全部直接 `2`。
- 数量 ≤ 2：全部 `2`。
- 否则：每批先补齐 4 个 `0→1`（完整 LOD0 中心）；中心齐后按上批耗时预算（<2.5s 补 4 个，<5s 补 2 个，否则 1 个）把 `1→2` 扩外层。
- 预测下发：`minimumLod[i]` 未就绪源只给回退层；`centerOnly[i]` 只保留 LOD0 与最外层，中间过渡环由 2:1 平衡补。
- 换密度/range 时已有中心保留在 `1`，不退回 `0`。

### 5.5 计划 → 后台构建 → 原子发布

`World` 三阶段：

1. **`planUpdate`**：clipmap 出新布局；changed 叶子 + 邻接探针入 `dirty`；与已发布块比较，LOD/邻接/壳相交不变则跳过；分出 `build`（新建/重建）与 `remove`（卸载）。
2. **`build`**：TBB `parallel_for`（线程数 `concurrency·3/4`，夹 1..16）逐块 `buildChunk` + `Physics::prepareTerrain`；产物进 `staged` 与 `colliders`，统计采样/存储/网格毫秒与暂存字节。
3. **`publish`**：主线程原子替换——卸载旧块、挂载新块、更新 LOD 计数与字节、注册/移除碰撞体；旧场旧网格留到替换完成。`prepareTerrain_` 回调把 staged/removed 交给查看器打包 GPU。

异常时回滚 clipmap 为新空布局并标记 `recoverPlan_`，下批全量恢复。

### 5.6 GPU 侧可见性剔除

CPU 体素与网格全部驻留；GPU 只保留可能可见的页面及附近阴影投射体：完全位于地表内部的保守球体排除被星球遮挡的远端页面；大全球页面保守保留。切跟随目标时从已发布 CPU 网格恢复 GPU 页面，不等新体素请求。该优化不降远端体素精度。

---

## 6. 射线与扫掠查询（`collision.cpp`）

![图 7 RayCast](ref/diagrams/07-raycast.svg)

![图 8 ShapeCast](ref/diagrams/08-sweep.svg)

### 6.1 候选块遍历 `forChunks`

- **层级布局**：从根八叉递归，射线/扫掠管与块 AABB 求交（`clip` slab 法），命中已发布块则回调；未命中继续八分。
- **局部布局**：按起点终点 ± extents 定块坐标范围；长斜向查询按扫掠管逐轴切片，把每行裁剪到时间区间，避免遍历整个三维包围盒。
- 扫掠体 extents 由形状半径/半 extents 给出。

### 6.2 单元枚举：掩码 + 时间片

- `forCells`：按区域枚举单元。
- `forIndexedCells`：用行掩码 `surface | solid` 与 x 区间位掩码相交，`ctz` 逐个取位跳过空/实单元。
- `forSweptCells`：z→y→x 逐 slab 裁剪时间区间；y/x 行先查 `row.surface` 掩码，再对表面位逐个做 x 轴时间片裁剪。

### 6.3 RayCast：DDA + 三线性三次方程求首根

`rayChunk`：

1. 起点在块内且单元为表面/实体：起点场值 ≤ ε → 初始重叠 `t=0` 返回。
2. 用 `surfaceBounds` 先做射线-盒裁剪；DDA 初始化各轴出口时间与步长。
3. 每步只在 `surface` 位单元调用 `firstRoot`；命中即返回；否则推进到最近出口面，越界退出。

**单元内求根 `firstRoot`**：射线代入三线性多项式得到关于 t 的三次式 `a·t³+b·t²+c·t+f0`。

- 系数由三线性交叉项 `xy/xz/yz/xyz` 与射线方向导出；`c` 含梯度点乘方向。
- 先求驻点（判别式 ≥0 取二次/一次导数根）把 `[0,1]` 分成单调区间；逐区间：符号不变跳过，符号变化则先割线/牛顿（5 次），不收敛再二分（28 次）。
- 覆盖单元内两次交叉与擦边；法线取命中点梯度，退化梯度降级到径向。

### 6.4 ShapeCast：球 / 胶囊 / 定向盒

`SweepSearch` 递归区间细分：

**形状支撑几何**：
- `projectToShape`：把点投影到形状（盒夹到半 extents；胶囊先夹轴向再补径向半径；球取径向）。
- `support(direction)` / `supportRadius(axis)`：凸支撑点与方向上的支撑半径（盒 = 半 extents 点乘轴绝对值之和；胶囊 = 球半径 + 半轴向投影）。

**剪枝轴系**：
- 盒：三个本地轴 + 各轴与世界基叉积（覆盖面与边）。
- 胶囊：轴向 + 轴向与世界基叉积。
- `clipAxis`：沿支撑轴把扫掠体与单元 AABB 的 Minkowski 和裁剪到时间区间。
- `clipRounded`：球/胶囊用当前位姿到盒的分离方向再补一条轴裁剪。

**场分离下界（证伪接触）**：
- 单元中心场值 + 梯度 + 三线性余项 `lower(p,half)`：`lower` 估计切平面在盒角上的最坏偏离（交叉项 ± 组合 + `|xyz|` 角立方项）。
- `centerValue - |grad|·half + residual > ε` → 盒内全场为正，排除。
- `clipPlane`：梯度平面按支撑半径裁剪时间；`clipConstrainedPlane` 结合单元面不等式收紧切平面（两轮：盒用本地轴约束，胶囊/球用切向 + 轴向约束），把支撑点限制在单元内。

**细分与判定**：
- 预算 `sweepBudget=12000`；超预算记 `unknown`（→ `Unresolved`）。
- 先在支撑点/最深角/中心点采样；种子单元先用支撑点射线求出已确认命中上界。
- 时间跨度 > 2×0.75 m 容差且区间被压窄 → 递归当前区间；否则按时间中点二分，或按最大空间轴切盒。
- 终止：旅行距离 ≤ 0.75 m 且盒尺寸 ≤ 0.75 m → 记录未判定上界；否则时间二分或空间切分。
- 采样点 `sample`：投影回形状内、盒内、场值 ≤ 2ε 才记接触；法线归一化梯度，`t==0` 标初始重叠。

### 6.5 查询结果语义

`Hit{state, fraction, position, normal, initial}`：
- `Miss` / `Contact` / `Unresolved`；`initial` 起点在实区返回 `t=0`。
- 容差 `sweepTolerance=0.75 m`；已确认命中后，前序搜索保留 `hit.fraction - tolerance/speed` 的余量。
- 与网格基线逐条对照：命中分类、初始重叠、TOI（容差 1e-8 m）；起始重叠组字段返回 `t=0`，Bullet 三角网格回调语义可能不同。

---

## 7. Bullet 刚体对接（`collision.cpp` 后半）

![图 9 Bullet 接触生成](ref/diagrams/09-physics.svg)

### 7.1 世界与形状

- 独立 `btDiscreteDynamicsWorld`；分组 `terrainGroup=1 / bodyGroup=2` 过滤。
- 动态体用 `btSphereShape / btCapsuleShapeZ / btBoxShape`；盒 `contactMargin=0.04`。
- 地形每块包成 `FieldShape : btConcaveShape`：AABB 取 `surfaceBounds ± margin`；`processAllTriangles` 空实现（不走三角回调），惯性零。

### 7.2 自定义碰撞算法 `FieldAlgorithm`

注册两种对象顺序（`swapped` 处理法线反向）。`processCollision`：

1. 从 Bullet 变换读回本地 `Shape`（类型、半径/半 extents、三轴基）。
2. **探针点**：
   - 盒：26 个面/边/角方向点。
   - 球：中心一点；胶囊：轴向两端点。
   - `probe(seed)`：取单元场值与梯度；梯度退化或值超出 `margin·|grad|` 跳过；否则 `surface = seed - n·(value/|grad|)`，再做 3 次牛顿投影到零面；落在盒内则记接触。
3. **特征间补点**：对重叠盒内跨零单元，把盒中心夹到单元后做 6 次梯度投影；场值绝对值 < 0.01 记接触，穿透深度 = 形状中心到点的 `shape.distance`。
4. **接触去重**：0.10 m 内合并，保留更深点；深度 > margin 丢弃。
5. 写入持久 manifold：`addContactPoint(normal, point, depth)`；Bullet 最多留 4 点，按面积与深度约简 manifold。积分、刚体间碰撞、摩擦/堆叠/休眠与约束求解全部复用 Bullet。

### 7.3 模拟步进

- 60 Hz 固定步长；可选径向重力（每个刚体独立施加指向星心）或全局 `-9.81`。
- `prepareTerrain`：Mesh 方案建 `btTriangleMesh + btBvhTriangleMeshShape`；字段方案存查询所需元数据。
- 地形随流式发布增删；接触缓存按块 `revision` 失效。
- **边界**：离散接触；高速或小于采样间距的特征可能穿透；CCD 未实现。

---

## 8. 大世界坐标与 GPU 扩展精度（df64）

![图 2 坐标精度链路](ref/diagrams/02-coordinates.svg)

### 8.1 为什么需要 double + df64

地球尺度坐标（10⁶~10¹² m）进 float 会损失近米级精度。链路：

```
CPU double (Vec/相机/变换/查询)
   │ 上传拆分 hi=float(v), lo=float(v-double(hi))
   ▼
GPU df3{hi,lo}  ──df3Sub──► 相机相对 df3 ──hi+lo──► float 相机相对空间 ──► 投影
```

- 地形、刚体、标记、窗口线框共用此链路。
- 深度用 reverse Z，避免远平面压缩近处深度精度。

### 8.2 df64 运算（`df64.hlsli`，Thall 2007 双 float 分支）

- `twoSum` / `quickTwoSum`：无补偿/有补偿浮点和，分出主值与误差项。
- `dfSplit`：4097 分裂，把一个 float 拆成 hi/lo。
- `twoProduct`：分裂乘法 + 交叉误差项。
- `dfAdd/dfSub/dfMul/dfDiv/dfSqrt`：双 float 加减乘除与校正平方根；`dfDiv` 用剩余误差二次修正，`dfSqrt` 用牛顿校正。
- `DF3`：三维双精度向量；`dfDot` 点积；`dfAltitude` 到参考球半径差；`dfRaySphere` 二次方程稳定求根（`-b` 按符号选 q 避免相近数相消，`r0=q/a, r1=c/q`）。
- 约 48 位有效数字、float 指数范围；**不是** IEEE double，也不用硬件 FP64。
- 所有误差变换标 HLSL `precise`，编译开 IEEE strictness，禁止 FMA 融合/重排破坏误差项。

### 8.3 相机相对消减代码流（`atmosphere.hlsl: surfaceVS`）

```hlsl
DF3 translated = df3Sub(df3(hi,lo), df3(cameraEyeHi, cameraEyeLo));
float3 relative = translated.hi + translated.lo;
// 深度 = relative·forward；再投影到右/上得裁剪坐标
```

前帧位置：`translated + eyeDelta(hi/lo)` 得行星相对旧位姿，再用旧相机基向量重投影。刚体/标记走 `previousObjectPositions[id]` 稳定标识通道。

---

## 9. 延迟着色渲染管线（DX12）

![图 10 渲染帧流程](ref/diagrams/10-render-pipeline.svg)

### 9.1 帧流程

```
GBuffer 填充（地形/刚体/标记/线框）
  → 地表材质求值（直接 / 图集烘焙+回采）
  → 云积分（半分辨率）+ 云时域重建
  → 延迟 HDR 光照（方向光/环境/镜面/CSM/大气透视）
  → 场景 TAA（重投影 + 邻域裁剪 + 历史混合）
  → 输出锐化 → 曝光 → 色调映射 → sRGB
```

场景颜色 `R16G16B16A16_FLOAT` 保留 >1 亮度；最终输出色调映射后 sRGB/SDR。

### 9.2 GBuffer 通道（`deferred.hlsl`）

| 缓冲 | 格式 | 内容 |
| --- | --- | --- |
| `gAlbedo` | RGBA8 | 地形高度/坡度/坑缘权重；其他物体线性颜色 + 材质标记码 |
| `gNormal` | RGBA16F | 世界法线 + 粗糙度（编码在 w） |
| `gMotion` | RGBA32F | 前帧屏幕位置、前帧视图深度、材质标记码 |
| 深度 | D32 | 反向深度，可读取 |
| 图元标识 | R32_UINT | `primitiveBase+primitive+1`，供图集可见性收集与回采 |

地形顶点按空间分组缓存 GPU；主视图与每级阴影各自剔除组外分组。

### 9.3 延迟光照

全屏从深度重建相机相对位置（`cameraRay · projection.z/depth`）；算方向光、环境光、镜面高光、CSM 可见度、大气空气透视。材质阶段输出两张 RGBA16F（颜色、法线/粗糙度），可直接求值或走图集。

地形着色：程序化海拔 + 梯度生成平滑法线；随采样间距/每像素覆盖增大，细节过渡到星球径向法线与基准色；远景大气光程平滑过渡到参考球面深度。

### 9.4 CSM 级联阴影

- 四张深度图，默认 1024²，可选 1024/2048/4096²。
- **视锥分割**：对数与均匀混合后，近景范围约束——最近级最多覆盖 64 m 视深，其余逐级扩到最远阴影距离；避免公里级远景把人类尺寸近景压成几个纹素。
- **纹素对齐**：CPU double 拟合包围球，星球坐标系内对齐阴影纹素；GPU 在相机相对坐标系算阴影。
- **偏移与过滤**：法线偏移按坡度变化（`0.35+0.65(1-|n·sun|)`）；3×3 PCF；级联末尾 10% 混合到下一层。
- **距离策略**：阴影距离随相机高度 10–200 km 调整；末级向无阴影光照渐变；轨道视角超出局部距离关闭局部 CSM。
- 显存：四张贴图约 16 / 64 / 256 MiB（1024² / 2048² / 4096²）；切分辨率重建资源。

![图 21 CSM 四级视锥划分与纹素对齐几何](ref/diagrams/21-csm.svg)

### 9.5 大气单次散射（`atmosphere.hlsl`）

**数值路径**：
1. `dfRaySphere` 求视线-外层大气球壳区间 `[start,end]`；锚点在 df64 中加入射线起点，内部积分只沿局部径向差推进，不重建绝对位置。
2. 高度用 `(r²-R²)/(r+R)` 求，避免两个相近大半径相消；密度 `exp(-h/scaleHeight)`。
3. **16 个余弦 spaced 积分样本**（节点表 `sampleEdges`，两端加密）；每样本 6 个太阳光路径样本（`sunlightDepth`）。
4. 消光：Rayleigh `betaR` + Mie `betaM/0.9` 沿累积光深指数衰减；相函数 Rayleigh `(1+μ²)`，Mie 用 Cornette-Shanks 各向异性 `g`。
5. 太阳遮挡：地心-disc 判定太阳被星球遮挡；顶部 disc 求到壳顶光程。
6. 输出散射光 + 透射率；地形空气透视乘透射率混入远景。

光谱系数按预设切换（地球蓝 / 火星红 / 火山灰）。厚度变化时外边界与密度垂直尺度等比缩放，尺度高度按 100 km 参考 profile 填。

### 9.6 行星体积云（`clouds.hlsl`）

![图 11 行星体积云](ref/diagrams/11-clouds.svg)

**分层尺度**：

| 层 | 尺度（默认） | 作用 |
| --- | --- | --- |
| 天气场 | 1400 km 级球面分布 | 云区/晴空掩膜 |
| 主体场 | 45 km 三维场 | 云团形状 |
| 细节 Worley 带 | 1.4 km / 370 m / 155 m | 仅改边缘部分密度，扣均值后衰减 |

**采样路径**：
1. `cloudIntervals`：外球减内球，保留空心云层两个交段（含相机在云内情形）。
2. `cloudWeather`：方向坐标 + 种子，三层噪声加权 + 正弦前缘；`smoothstep(threshold±0.11, weather)` 得覆盖率。
3. `cloudSample`：高度剖面（底部 10% 升起、顶部按天气云顶压下）；主体形噪声；细节带只在部分占据边缘用 `amount·(1-amount)` 包络叠加，保留晴空与密实核心。
4. mip 选择 `cloudLod(footprint, period)=log2(footprint·64/period)`；远处细节带按可见度淡出，避免轨道视角铺满天细碎云。
5. **光照 `cloudSun`**：按壳内有效区间分近段（≤1600 m 密采）/远段（3–6 步）累积 Beer–Lambert 消光；云相函数各向异性。
6. 渲染：半分辨率积分 → 独立时域重建 → 深度感知上采样合成线性 HDR；地形接低频天气阴影，前景不透明物体遮挡云。
7. 风：统一球面切向风（Rodrigues 旋转位移 `cloudRotationOffset`），历史按同一旋转回溯前帧。

噪声纹理 64³ RGBA 含完整 mip，约 1.14 MiB。

---

## 10. 时域：场景 TAA 与云时域重建

### 10.1 场景 TAA

![图 17 TAA 逐像素历史状态机](ref/diagrams/17-taa-state.svg)

- **抖动**：Halton(2,3) 亚像素偏移；周期 8/16/32 帧，默认 16、1 像素范围。
- **历史空间**：未曝光线性 HDR 累积；深度/材质拒绝、YCoCg 邻域方差裁剪、亮度加权混合；运动时降低历史权重；锐化只作用最终输出，不回灌历史。
- **输出网格修正（关键）**：当前投影偏移重建抖动 HDR 输入，再扣除上一帧投影偏移并补偿选中深度样本的亚像素位置；历史与输出统一在不抖动像素网格上。否则整幅画面跟随 Halton 序列高频晃动，即使重投影正确。
- **重投影目标**：
  - 地形：前后帧相机基向量 + CPU double 行星相对位移（拆分后传入），避免大世界坐标转 float。
  - 刚体/标记：稳定标识 + 顶点序号存上一帧位置（含平移旋转）；新物体/拓扑变化不继承无效运动。
  - 天空：方向重投影；线框：高响应覆盖层。
- **历史失效**：切场景、改渲染参数、窗口缩放、相机瞬移/大角度转向清空；正常流式发布靠逐像素深度与材质检查。

### 10.2 云时域重建（`temporal_resolve.hlsl`）

![图 18 云稀疏采样模式](ref/diagrams/18-cloud-sampling.svg)

![图 19 云时域逐像素状态](ref/diagrams/19-cloud-temporal.svg)

- 独立半分辨率双缓冲历史；按贡献加权平均深度重投影，补偿局部云形风位移（`cloudPreviousPosition/cloudCurrentPosition` 正反风旋转）。
- **采样模式**：全采样 / 二相棋盘格（约 1/2 像素）/ 四相 2×2（约 1/4 像素），默认二相；相位周期间轮换。
- **历史接受条件**：UV 有效、历史有限、不透明度合法；深度误差比、足迹比（log2 尺度变化）、前景遮挡（旧深度 ≤ 旧近截面 + 余量）逐项拒绝。
- **稀疏裁剪**：只对当帧真正积分过的像素做当前邻域分布裁剪；未采样像素保留通过检查的自身历史，避免四相模式下退化邻居框污染颜色。
- **冷启动/失效**：历史越界、遮挡变化、无邻域 → 当帧补做完整射线积分（`fallbackSteps` 记录补采样）。
- 关闭 TAA 或云时域自动回全采样并关闭射线时间抖动；场景 TAA 按云不透明度降低二次累积，减少云拖影。

### 10.3 内存与稳定性度量

- 1920×1080：场景历史约 48 B/全分辨率像素，云历史约 12 B/像素，合计约 119 MiB（不含对齐、原 GBuffer、云原始目标）。
- 稳定性：固定机位冻结模拟，预热 64 帧采 32 帧，检查历史连续有效、数值有限、亮度帧间二阶差分 RMS。实测高频变化相对修复前：无云 6.020→0.229（−96%），二相云轨道 6.266→0.788（−87%），四相云地平线 0.772→0.140（−82%）。

---

## 11. 地表材质、去重复与图集装箱

### 11.1 五种材质方式（投影/生成）

| 方式 | 原理 |
| --- | --- |
| Legacy procedural | 原程序化高度/坡度着色，基线 |
| Triplanar | 三轴投影，混合三组颜色与梯度 |
| Biplanar | 两个主要投影方向 |
| Stochastic | 每像素选一个投影，依赖 TAA 累积；关 TAA 自动回三轴 |
| Solid 3D | 分层管线无 UV 三维实体噪声（解析梯度）；旧管线保留 128³ 实体纹理 |

### 11.2 分层纹理库（`terrain_material_data.cpp`）

- 四层程序化材质：细土/尘沙/火山灰、碎石、裸岩、暗色岩石；三预设分别配色与三维地质分布。
- `Texture2DArray` 存完整 mip 链；颜色/粗糙度、梯度/梯度平方矩、高度、二阶矩分开存。
- 高度图参与交界；默认主要两层，可选 1 / 4 层；第三大权重作连续裁剪阈值再高度加权。
- 宏观变化：米级细节 + 48 m 斑块 + 八倍尺度区域；`Screen-footprint detail LOD` 按世界导数/纹理周期淡出高频（默认 0.08→0.65 周期/像素）。
- 梯度扰动法线；mip 梯度方差补偿远处粗糙度、抑制细高光闪烁（实时近似，非完整 LEAN BRDF）。

### 11.3 空间去重复三档

- **Periodic**：对照基准，保留周期重复。
- **Random tiles**：三角格内取三个固定随机偏移/旋转片段；梯度逆旋转回投影基；颜色/梯度/粗糙度/高度共用同一变换。
- **Histogram-preserving**：对内置灰度细节做 CDF 高斯化、加权方差归一化、逆 CDF 还原、逐 mip 预过滤，减少线性混合的对比度损失。

- 铺贴身份由 CPU double 拆整数格点 + 小数相位，GPU 只叠加附近位移；28 位周期哈希保证负坐标/包裹边界一致；最小 0.125 m 周期下重复域仍大于地球直径。
- 随机铺贴不依赖 TAA；Stochastic 投影轴随机是另一回事。

### 11.4 三维涂刷覆盖

`P` 屏幕中心射线命中已加载地形，在星球局部三维空间加球形材质覆盖；`Ctrl+P` 清除。覆盖存独立 CPU 数据，按相机相对坐标传 GPU；网格重发/LOD 替换/新切面都不依赖旧三角形编号；各星球分别保留。当前无保存/加载，查询为顺序体积查询。

### 11.5 图集：可见表面分区（`atlas_graph.hlsl`）

![图 12 图集流水线](ref/diagrams/12-atlas-pipeline.svg)

1. **可见性收集**：计算着色器只收集实际出现在深度结果中的三角形；原子槽位映射 triangle→slot。
2. **顶点键与边哈希**：df64 星球位置拆格点 + 小数相位，哈希成 `uint4` 顶点键；共享边两端键排序后哈希成边键。
3. **邻接与连通域**：按对称共享边建邻接，GPU union-find 合并连通分量；每分量以最小源三角形编号为稳定根（chart）。
4. **投影包围**：先裁近裁剪面，再收紧一条最有效侧平面，得保守屏幕边界；TABI 形状代理另对完整视锥裁剪，避免大三角形逐顶点钳制误当保守形状。
5. **重绘回采**：保留原始透视投影齐次 w，重绘实际三角形做材质着色；孔洞/图块边缘无效采样直接求值，防串色。

图集逐帧按可见几何重建，不跨帧缓存，不是六面球面虚拟纹理；无稀疏页表/反馈流送/持久化失效管理。

### 11.6 两种装箱器

**FastAtlas 2025**（`atlas_fast.hlsl`）：
1. 长边竖直定向，按整数高度分桶；桶内四倍容量确定性优先淘汰哈希，再压缩顺序。
2. 64 个尺度候选各由一个 GPU workgroup 处理。
3. 并行前缀和折行，测横向溢出后中间缩放。
4. 一行从左、两行从右，逐行对列高前沿向上压紧。
5. 选不越界且实际尺度最大的候选；整数布局保留过滤间距。

**TABI 2026**（`atlas_tabi*.hlsl`）：
- 每图块 x/y 各 16 条局部 AABB 切片，合并两方向边界；测 8 个 OBB 方向。
- 按空白面积与右下角空白定反射方向；相邻块算局部 AABB/OBB 分离距离，记录竖向互锁限制。
- 每行比较左右方向、水平压紧开关；有凹口再比全宽/凹口宽（4 或 8 配置）。
- 压紧只在能放入更多块时启用；方向按前沿最大高度选；凹口方案仅在降低整体最大高度时接受。
- 紧代理上下边界推进前沿；互锁靠单调原子松弛消除；检测最大高度断层按前沿交点细化凹口。
- 无后续凹口且最高块 < 图集高 1% 时，剩余小块切到带横向间距的并行前缀和折行；按图块面积加权选最终尺度。

实现保守覆盖 texel 足迹与过滤间距，可能比论文特定平台布局多留空隙；GPU 回归直接检查变换后多边形（TABI 允许不相交形状包围框重叠）。

### 11.7 图集预算与成本

- 每帧最多 16,384 图块；超预算/装箱失败回退直接求值并记错误计数。
- 两张 RGBA16F 图集 + D32 深度约 20 B/texel：1024² / 2048² / 4096² ≈ 20 / 80 / 320 MiB，另有随可见三角形/图块/候选增长的 scratch；源材质纹理约 19 MiB。
- 本机对照（RTX 4070 Ti SUPER，Mars，range=32，1 m，周期 2 m，2048²，着色比例 1）：直接材质求值 0.028–0.050 ms；图集路径准备+回采高于节省的简单材质求值。选型需同时看材质复杂度、着色比例、图块数、装箱尺度与总管线耗时。

---

## 12. Invoker 巡航与数据请求

### 12.1 初始分布

低差异球面序列 + 对跖点成对分布，覆盖全星球；先放参考球面，解析地形引导 LOD 请求，网格就绪后径向投射到可见三角形上方 5 cm。接地查询缓存所属块与支撑三角形，离开三角形或块替换后重查；未就绪标 `Surface pending`。

### 12.2 巡航模式

- **Area patrol**：指定半径内地表往返（默认 1792 m，活动范围，与体素 LOD range 无关）。
- **Great-circle cruise**：过星心固定大圆平面持续前进，贴程序化地表，可跨经线/半球绕行星球。
- 速度：巡航 1.5 m/s、归航 3 m/s、受控 4.5 m/s；小键盘 `+/-` 乘除 1.25；Shift 临时 3×（自由相机 5×）；速度 0 暂停对应移动。
- WASD 接管暂停该路线；`Esc` 脱离后归航回暂停点再继续；改速度保留路线进度；改模式/半径从当前位置与方向建新路线。

### 12.3 数据请求语义

N 个 Invoker 各请求一套完整 LOD 层级，相机另加一个源；所有自主巡航点每 tick 推进逻辑位置，attach 状态/地形就绪都不减数量、不暂停巡航。状态栏：
- `Moving N/N`：最近 tick 实际推进的点数。
- `Invoker LOD0 X/N`：逻辑位置实际有 LOD0 数据的数量；`LOD0 data pending` 不阻止移动。

---

# Part II 速查附录

## 13. 目录与代码地图

### 13.1 `src/` 模块

| 文件 | 职责 |
| --- | --- |
| `terrain.hpp/.cpp` | 基础类型/常量、`Planet/Storage/Chunk/Layout`、采样、MC、邻接、边界缝合、常量认证 |
| `planet_geology.cpp` | 分形噪声、多级撞击坑、火星/火山地质、梯度与材质权重 |
| `lod.cpp` | 八叉树理想布局、递归选择、2:1 平衡松弛、补丁更新 |
| `storage.cpp` | Constant/Dense(Morton)/HashDag/Vdb 四后端 + Brick/Quant/TileQuant 三个窄带后端 |
| `collision.hpp/.cpp` | 形状/命中、RayCast/ShapeCast、Bullet 封装与自定义算法 |
| `world.hpp/.cpp` | 世界聚合、流式状态机、计划/后台构建/原子发布、内存统计 |
| `main.cpp` | 无窗口 CLI 基准：参数、回放、查询统计、CSV/OBJ、自检 |
| `viewer.cpp` | DX12 查看器：窗口、输入、相机、巡航、工具栏/对话框、采集入口 |
| `dx12_renderer.cpp/.hpp` | D3D12 设备/交换链/GBuffer/光照/阴影/云/大气/TAA/资源/时间戳 |
| `render_settings.hpp` | 全部渲染参数默认值、档位枚举、取值范围、参数表 |
| `render_settings_dialog.cpp` | 六页设置对话框 |
| `invoker_settings*` / `lod_range_dialog.cpp` | Invoker 与 LOD range 设置面板 |
| `terrain_material_data.cpp/.hpp` | 程序化材质纹理库（颜色/梯度/高度/mip/二阶矩） |
| `cloud_noise.cpp/.hpp` | 64³ RGBA 云噪声纹理（含 mip） |
| `free_camera.hpp` | 自由相机运动与地表防穿入 |
| `invoker_navigation.hpp` | 贴地巡航、大圆/区域路径 |
| `shadow_cascades.hpp` | CSM 划分、包围球、纹素对齐 |
| `render_coordinates.hpp` / `surface_coordinates.hpp` | 相机相对/星球表面坐标换算 |
| `temporal_math.hpp` | 时域重投影数学 |
| `terrain_visibility.hpp` | 地形页面可见性/星球遮挡剔除 |
| `grid_density.hpp` | 五档间距解析与 shift 换算 |
| `viewer_*.inl` / `renderer_*.inl` | 按主题拆分的内联实现 |

### 13.2 `src/shaders/`

| 文件 | 职责 |
| --- | --- |
| `df64.hlsli` | 双 float 扩展精度数学与 df 射线球求根 |
| `atmosphere.hlsl` | 大气单次散射、相机相对变换、天空/地形 VS、TAA 重投影公共函数 |
| `clouds.hlsl` | 云区间/天气/形状/细节/光照积分 |
| `deferred.hlsl` | GBuffer 写入、材质求值、阴影采样、延迟光照 |
| `temporal_common.hlsli` / `temporal_resolve.hlsl` | 场景/云时域重投影、裁剪、历史混合 |
| `terrain_material.hlsli` / `terrain_detail.hlsli` | 地表材质求值、细节法线/对比/mip |
| `surface_tiling.hlsli` / `surface_layers.hlsli` | 三角格铺贴、四层混合、高度加权、宏观变化 |
| `atlas_common/graph/proxy/fast/tabi/tabi_hybrid/tabi_pack/shading` | 可见性、邻接连通域、投影裁剪、两种装箱器、图集回采 |

### 13.3 测试程序

| 目标 | 源码 | 验证内容 |
| --- | --- | --- |
| `voxel_terrain_sampling` | `terrain_sampling.cpp` | 解析平面/球面采样、三线性与梯度基础 |
| `voxel_world_correctness` | `main --self-test` | 异步密度切换、RayCast、ShapeCast、刚体状态 |
| `voxel_world_global_terrain` | `main --self-test-global` | 五档密度全星球覆盖、远端碰撞、各级翻倍、独立滚动、接缝一致性 |
| `voxel_clipmap_distribution` | `clipmap_distribution.cpp` | 增量加人与全量重建布局一致、逐点接地、同批恢复 LOD0 |
| `voxel_invoker_streaming` | `invoker_streaming.cpp` | 分批构建发布、屏障前不变更、实际网格碰撞、范围一致 |
| `voxel_gpu_precision` | `gpu_precision.cpp/.hlsl` | 166 组 df64/高度/球壳求交/风往返/跨相机密度/轨道距离/10⁹·10¹² 消减/大气有限性 |
| `voxel_material_atlas` | `material_atlas.cpp` | 装箱排序/确定性/边界/两像素间距/TABI 凹口/连通域/大坐标近裁剪 |

### 13.4 校验脚本

`build-windows.ps1`、`make-preview.py`；`validate-render/shadows/clouds/cloud-flight/cloud-grazing/invoker-streaming/lod-mesh/materials/surfaces/temporal-captures/temporal-stability.py`。

## 14. 构建与依赖

### 14.1 依赖

| 依赖 | 版本 | 用途 |
| --- | --- | --- |
| C++ | C++17 | 核心库与可执行文件 |
| Bullet3 | 3.24（Debian 源码包，SHA-256 校验；可系统 SDK `VOXEL_SYSTEM_BULLET=ON`） | 刚体/宽相/接触/求解；双精度编译 |
| OpenVDB | Win 内置 13.0.0；WSL 系统包（如 6.2） | `vdb` 后端 |
| oneTBB | 2022.3.0 | 地形分块并行 |
| Imath | 3.2.1 | OpenVDB Half/数学 |
| D3D12 | Windows 原生 | 查看器；测试用 D3D11 + d3dcompiler |

### 14.2 Windows

```powershell
# Release
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1
# Debug + CTest
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1 -Configuration Debug -Test

.\build-windows-native\dist\VoxelWorldViewer.exe
.\build-windows-native\dist\voxel_world.exe --scheme all --out results-windows
```

VS 打开 `build-windows-native/VoxelWorld.sln(.slnx)`，启动项目默认 `VoxelWorldViewer`；CLI 调试把 `voxel_world` 设启动项目，参数 `--self-test`。Debug 产物在 `dist-debug/`，Release 在 `dist/`。设备创建失败回退 WARP，`--warp` 强制。

### 14.3 Linux / WSL

```bash
sudo apt-get install build-essential cmake ninja-build libopenvdb-dev libtbb-dev \
  libboost-dev libboost-iostreams-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
./build/voxel_world --scheme all --out results
```

### 14.4 CMake 目标

`voxel_core`（静态库：terrain/planet_geology/lod/storage/collision/world）、`voxel_world`（CLI）、`VoxelWorldViewer`（Win32 GUI）、`voxel_gpu_precision`、`voxel_material_atlas`、`voxel_clipmap_distribution`、`voxel_invoker_streaming`、`voxel_terrain_sampling`。HLSL 在配置期读入生成 `generated/shaders.hpp`，改着色器触发重配置。

## 15. CLI 参考

### 15.1 `voxel_world`

| 参数 | 说明 |
| --- | --- |
| `--scheme all\|mesh\|grid\|dag\|vdb\|brick\|quant\|tilequant\|tileadaptive` | 后端 |
| `--tileadaptive-tolerance R` | `tileadaptive` 粗叶子允许偏差（单位为格间距的比例，默认 0.02；0 表示逐样本精确） |
| `--seed N` | 种子 |
| `--terrain classic\|mars\|volcanic` | 预设 |
| `--frames N` / `--warmup N` | 测量帧 / 预热帧 |
| `--invokers N` | 演员数 1–10000 |
| `--queries N` | 每帧每类查询数（默认 12） |
| `--bodies N` | 动态刚体（默认 48） |
| `--stream-every N` | 帧间隔更新块覆盖（默认 6） |
| `--morton` | Grid 块内 Morton 排布 |
| `--global` | 全星球八叉树模式 |
| `--voxel-density` / `--density` | LOD0 间距 0.125/0.25/0.5/1/2 m |
| `--lod0-range N` | 每边单元数（2 的幂，≥32） |
| `--obj` | 导出 MC OBJ |
| `--out DIR` | 输出目录 |
| `--capsule-stress` | 胶囊五类压力场景 |
| `--self-test` / `--self-test-global` | 局部 / 全局集成自检 |

输出：`summary.csv`（P50/P95/P99、命中/未判定/分歧/TOI 差）、`frames.csv`（块数/扫描/阶段）、`streaming.csv`（调度/内存分项）、`capsule-cases.csv`（五类场景）。

### 15.2 Viewer 常用参数

```powershell
.\dist\VoxelWorldViewer.exe --terrain mars --exposure -0.5 --no-shadows
.\dist\VoxelWorldViewer.exe --voxel-density 0.5 --lod0-range 256
.\dist\VoxelWorldViewer.exe --cloud-coverage 0.5 --cloud-weather-km 1400 --cloud-steps 64
.\dist\VoxelWorldViewer.exe --taa --taa-samples 16 --cloud-sampling checkerboard
.\dist\VoxelWorldViewer.exe --terrain-material biplanar --material-atlas fastatlas `
  --material-atlas-resolution 1024 --material-shading-rate 0.5
```

采集入口（配对应 `validate-*.py`）：`--capture-dir`、`--capture-shadows`、`--capture-clouds`、`--replay-cloud-flight` / `--capture-cloud-flight`、`--capture-temporal`、`--capture-stability`、`--capture-surfaces`、`--capture-materials`、`--capture-invokers`、`--capture-invoker-stress` / `-contract` / `-moving-load`、`--capture-cloud-grazing`、`--capture-lod-ranges`、`--capture-clipmaps` / `-loading`。

## 16. 快捷键

| 操作 | 按键 |
| --- | --- |
| 切后端 Mesh/Grid/DAG/VDB/Brick/Quant/TileQuant | `1` `2` `3` `4` `5` `6` `7` |
| 全星球/地表视角 | `F` |
| 进入/退出自由相机 | `C` |
| 自由相机前后左右/升降 | `W` `S` `A` `D` / `Q` `E` |
| 转向/加速/调速 | 拖动 / `Shift`(5×) / 滚轮 |
| 地表防穿入 | `F4`（默认开，0.3 m） |
| 跟随下一 Invoker / 脱离 | `Tab` / `Esc` |
| 受控调速 | 小键盘 `+` / `-` |
| LOD 着色 / 窗口线框 | `L` / `K` |
| 线框 / 垂直同步 | `F2` / `F3` |
| 大气 / 云 / 阴影 | `H` / `V` / `J` |
| 曝光 ±0.5 EV | `[` / `]` |
| 涂刷 / 清除 | `P` / `Ctrl+P` |
| 投放刚体 / 暂停 / 重置 | `B` / `Space` / `R` |

## 17. 地形预设默认值

| 预设 | 地形 | 材质 | 大气/云默认 |
| --- | --- | --- | --- |
| Classic | 球面起伏 + 撞击坑 | 灰色高度坡度 | 默认 |
| Mars | 多级撞击坑（坑缘/抛射/中央峰） | 氧化铁红尘/深色坑缘/岩屑 | 大气 300 km；云底 6 km、厚 24 km、覆盖 0.35 |
| Volcanic | 山脊/熔岩沟槽/火山口 | 玄武岩/火山灰/氧化岩 | 默认 |

命令行显式参数优先于启动预设，与顺序无关；切星球恢复各自预设大气/云值。

## 18. 关键默认参数（`render_settings.hpp`）

- 阴影：1024²，距离 200 km，近级 64 m，分割混合 0.85，法线/深度偏移 1。
- 大气：100 km，Rayleigh 高 8 km / Mie 高 1.2 km，Mie 各向异性 0.76。
- 云：64 步，底 6 km、厚 8 km，覆盖 0.5，天气 1400 km、云团 45 km，风速 25，细节/自阴影 1。
- TAA：开，16 帧周期，历史 0.9，抖动 1，方差 gamma 1.25，深度拒绝 0.01，运动响应 0.2，锐化 0.15，切场景 200 km / 45°。
- 云时域：开，二相，历史 0.92，深度拒绝 0.2，射线抖动 0.85。
- HDR：曝光 0，ACES。
- 材质：Biplanar + Direct，分层表面开，去重复 histogram，两层，周期 2 m，宏观 48 m，LOD 0.08→0.65，刷径 3 m。

## 19. 浏览器离线预览

```bash
./build/voxel_world --scheme mesh --global --frames 1 --warmup 0 --bodies 0 --obj --out results-preview
python scripts/make-preview.py results-preview/mesh.obj results-preview/VoxelWorld.html
python scripts/validate-lod-mesh.py results-preview/mesh.obj
```

预览保留 double 高低位顶点与相机相对消减；是导出快照，实时碰撞/动态更新/df64 大气由原生查看器执行。

## 20. 原型边界（扩展前必读）

1. 混合 LOD 边界 SDF 插值 + 细网格贴粗轮廓；交错符号鞍形面仍可能有缝。
2. 碰撞以当前驻留块为准；未加载区域不代表空地。
3. ShapeCast 固定朝向；细分有预算；`Unresolved` 计未判定。
4. 刚体离散接触；高速/小于采样间距特征可能穿透；CCD 未实现。
5. 无交互式 SDF 挖掘；材质涂刷不改 SDF；覆盖不保存/加载。
6. 图集逐帧重建；无跨帧缓存/稀疏页表/反馈流送；投影数减少不保证帧率提升。
7. 材质梯度/方差为实时近似，非完整 LEAN BRDF；实体纹理程序生成，非样例驱动合成。
8. 云/大气单次散射 + 经验多次散射补光；低分辨率深度过滤与有限步数在复杂遮挡/掠射角有误差。
9. HashDAG 仅块内去重；VDB 未窄带化；网格未合并重复顶点；多 CPU 驻留与新旧并存峰值仍是主要内存风险。窄带后端（Brick/Quant/TileQuant）只保符号与 `±band`，跨 LOD 不复用旧采样；它们共享的调色板是 append-only，长时间运行会持续追加 payload。
10. 当前为独立 C++/DX12 实验，未接 UE；原生 LineTrace/Sweep/CharacterMovement 直接感知字段需额外适配层。

## 21. 参考资料

外部链接按主题归类见 [`ref/references.md`](ref/references.md)：UE 大世界坐标、Thall df64、Bruneton 大气、CSM、HDR/ACES、体积云（CIG/Guerrilla Nubis）、TAA（Karis/Salvi）、随机铺贴与 LEAN、FastAtlas/TABI、Bullet 碰撞接口与 SDF 接触优化、DXGI 显存统计等。Marching Cubes 查表数据来自 VTK 9.3.1，许可见 `third_party/VTK-Copyright.txt`。
