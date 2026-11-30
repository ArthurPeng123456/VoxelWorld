在 PowerShell 中进入 Dev 项目目录，运行 `VtBench.bat`：

```powershell
cd G:\VoxelWorld\VoxelWorld-Dev

.\VtBench.bat dag           # 只测 DAG
.\VtBench.bat grid          # 只测 Grid
.\VtBench.bat bvh           # 测 Mesh/BVH
.\VtBench.bat all           # 依次测所有方案
```

例如，增加碰撞查询次数：

```powershell
.\VtBench.bat dag --frames 120 --queries 500
```

默认使用 `hotspots`，运行 120 帧、每帧每种查询 16 次。结果保存在 `vtune-results\时间戳\` 下，包括 VTune 结果、`summary.txt` 和基准 CSV。

运行前建议在 Visual Studio 选择 **x64-RelWithDebInfo-VTune** 配置并重新生成 `voxel_world`，否则脚本会使用旧的可执行文件。


用法：

```powershell
.\VtBench.bat <方案> [options]
```

方案：`dag`、`grid`、`grid-morton`、`vdb`、`bvh`（对应 mesh）或 `all`。

### 脚本参数

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `--analysis` | `hotspots` | VTune 分析类型：`hotspots` 热点、`threading` 线程、`memory-access` 内存、`uarch-exploration` 微架构 |
| `--exe` | VTune 配置下的 `voxel_world.exe` | 指定测试程序 |
| `--vtune` | oneAPI 默认安装路径 | 指定 `vtune.exe` |
| `--frames` | 120 | 正式测试帧数 |
| `--queries` | 16 | 每帧**每种**查询的次数；普通模式有 ray、sphere、capsule、box 四种 |
| `--seed` | 42 | 随机种子；相同种子便于对比 |
| `--bodies` | 48 | 物理刚体数量 |
| `--stream-every` | 2 | 每隔多少帧更新一次地形；值越大更新越少 |
| `--warmup` | 12 | 预热帧数；不计入正式基准统计，但仍在 VTune 采集范围内 |
| `--out` | `.\vtune-results` | 结果根目录，脚本会在其下创建时间戳目录 |

`--frames × --queries` 不能超过 **1,000,000**。

### 传给测试程序的其他参数

| 参数 | 作用 |
|---|---|
| `--global` | 使用全局行星 Clipmap |
| `--capsule-stress` | 只运行胶囊体压力查询，并输出 `capsule-cases.csv` |
| `--invokers N` | 移动 Invoker 数量，默认 2，范围 1–10000 |
| `--voxel-density N` / `--density N` | LOD0 体素间距，单位米；可选 `0.125`、`0.25`、`0.5`、`1`、`2` |
| `--lod0-range N` | 全局 Clipmap 的 LOD0 每边单元数，默认 128，须为不小于 32 的 2 的幂 |
| `--terrain` | 地形类型：`classic`、`mars`、`volcanic` |
| `--obj` | 导出地形 OBJ |
| `--morton` | 对 Grid 使用 Morton 布局；也可直接选择 `grid-morton` |
| `--self-test` / `--self-test-global` | 运行自测试而非正常基准 |
| `--help` / `-h` | 显示测试程序帮助，而非正常基准 |

例如，增加碰撞查询并减少地形更新：

```powershell
.\VtBench.bat dag --frames 120 --queries 500 --stream-every 10000
```

参数实现见 `VtBench.bat` 和 `main.cpp`。


基准模拟了 **Invoker 和相机移动**：移动后需要加载附近地形、调整 LOD，并卸载远处区块，同时更新对应的碰撞数据。这是在测试真实运行时的流式加载开销，并不是地形本身每次都发生变化。

如果只想观察碰撞热点，可以减少更新：

```powershell
.\VtBench.bat dag --frames 120 --queries 500 --stream-every 10000
```

120 帧内不会触发定期更新，但**启动时仍会构建一次地形**。另外，查询位置仍会移动；长时间不更新可能让查询偏离已加载区域，导致命中率下降。相关逻辑在 `main.cpp`。

在 **VtBench 基准中，两者都会移动**：

- **Invoker**：预热时固定；正式测试时每帧沿预设路径往返移动，位置由帧数计算，见 `invokerDirection`。
- **相机**：跟随第一个 Invoker，并按预设轨迹偏移；但只在触发地形更新时重新计算位置，见 `replayCamera`。

`--stream-every 10000` 不会停止 Invoker 移动，只是让 120 帧测试期间不触发定期地形更新；此时相机位置也保持初始值。

这里的相机只是地形 LOD 的参考位置，VtBench 不会打开 Viewer 窗口。


VtBench 默认的 Ray 和 Sweep **不是从相机或刚体发射**，而是在 Invoker 附近随机选取起点，具体逻辑见 `queries`：

1. 轮流选择一个 Invoker，在其附近两个切线方向各随机偏移约 **±550 米**。
2. 找到该方向的解析地表点 `surface`。
3. 从地表沿径向向上 **130 米**发射；每 5 组中有 1 组从 **750 米**高度发射。
4. 同一组 Ray、Sphere、Capsule、Box 使用相同的起点和终点。Sweep 的起点是形状的中心位置。

大部分终点位于地表以下并带有切向偏移；约四分之一是从起点沿切线移动的横向查询。

如果加 `--capsule-stress`，则改用另外五种胶囊体测试场景，起点规则不同。