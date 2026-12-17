# VoxelWorld

一个独立的 C++17 / Bullet3 星球碰撞实验。方案 1 按第三方插件的工作方式搭建基线。四种方案共享带撞击坑、坑缘和起伏的程序化星球，基准半径为 **6,371,000 米（地球尺度）**。种子控制地形和查询回放。场值是沿星球径向测得的有符号高度差，形状查询按三线性场的零等值面计算。

在 Windows 上运行 `scripts\build-windows.ps1` 构建原生 DX12 查看器，再打开 `build-windows-native\dist\VoxelWorldViewer.exe`。按 `F` 切换地表视角，按 `K` 显示各 Invoker 的数据范围。完整命令见[在 Windows 上重新构建](#在-windows-上重新构建)。

## 大世界坐标与大气

CPU 的 `Vec`、相机、网格顶点、变换、LOD 和碰撞查询均使用 double；Bullet 源码也以 `BT_USE_DOUBLE_PRECISION` 编译。使用 `VOXEL_SYSTEM_BULLET=ON` 时，必须提供以同一宏编译的双精度 SDK。体素存储中的 float 是局部有符号距离值，不承载世界坐标。

原生 GPU 上传边界将 double 拆成 `hi=float(value)`、`lo=float(value-double(hi))`。顶点着色器用 df64 先减去摄像机高低位，再转为 float 做相机相对空间投影，参考 [UE Large World Coordinates 的 DoubleFloat 和 translated world space](https://dev.epicgames.com/documentation/en-us/unreal-engine/large-world-coordinates-rendering-in-unreal-engine-5)。地形、刚体、标记和窗口线框共用此链路。深度使用 reverse Z，避免地球尺度远平面压缩近处深度精度。

`src/shaders/df64.hlsli` 实现 Andrew Thall《Extended-Precision Floating-Point Numbers for GPU Computation》的 Two-Sum、Fast-Two-Sum、4097 Split、Two-Product，以及 df64 加减乘除、校正平方根。所有误差变换使用 HLSL `precise`，编译启用 IEEE strictness，避免乘加融合或重排破坏误差项。采用论文的双 float 分支（约 48 位有效数字、float 指数范围），没有实现四 float 的完整 qf128 数学库，也不依赖硬件 FP64。

`src/shaders/atmosphere.hlsl` 用 df64 求大气射线区间和起点高度，然后沿局部射线求半径平方差，由 `(r² - R²) / (r + R)` 求各积分点的高度。大气默认厚度为 100 公里，采用 Rayleigh/Mie 单次散射、太阳遮挡、视线消光和地形空气透视。每条视线使用 16 个积分样本，每个样本使用 6 个太阳光路径样本。相机与星心先在 CPU double 中相减再拆分，支持带巨大公共平移的行星场景。 [大气散射的相函数和积分关系](https://ebruneton.github.io/precomputed_atmospheric_scattering/atmosphere/functions.glsl)

体素场使用八叉树叶节点覆盖整个星球的包围立方体，当前边界为 ±8,388,608 米，边长 16,777,216 米。每个 Invoker 和摄像机细分同一棵树，重叠区域保留最细层。默认 LOD0 采样间距为 **1 米**，可选 0.0625 / 0.125 / 0.25 / 0.5 / 1 / 2 米。全局模式每个采样块固定每边 32 个单元，LOD 每增一级，采样间隔和块边长同时翻倍；相邻块保持 2:1 接缝。纯空气或实心区域通过保守的地形梯度界限认证后保留粗节点，块内常量场和单元行掩码也使用常量存储。

相邻叶节点在面、边、角保持 2:1 采样间距平衡，边界场值从粗层一致插值，细网格边界贴合对应粗 Marching Cubes 单元的轮廓。四种后端都从这些叶节点生成网格，粗层同样参与地形查询与碰撞。原生查看器默认启用此全局分层覆盖；CLI 使用 `--global` 启用，未指定时保留局部窗口基准模式。`--global --obj` 导出的全部三角形均来自体素场，不再附加远景球网格。天空着色器只负责大气，不再绘制或写入替代地面的解析球面；线框模式先写实体网格深度，避免背面线条穿透。地形起伏、撞击坑和 Invoker 移动仍保持原来的米级空间尺度。

Release 验证命令如下。`voxel_gpu_precision` 默认在 WARP 上运行相同的发布版 HLSL，也可用 `--hardware` 验证实际显卡。

```powershell
ctest --test-dir build-windows-native -C Release --output-on-failure
.\build-windows-native\Release\voxel_gpu_precision.exe --hardware
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-dir results-earth-captures
.\build-windows-native\Release\VoxelWorldViewer.exe --warp --capture-dir results-earth-warp
```

GPU 测试包含 166 组数据，覆盖 df64 运算、毫米高度、地平线和云层球壳求交、球面风往返、跨相机云密度采样、轨道距离、10⁹/10¹² 米绝对坐标的相对消减，以及大气输出有限性和透射率范围。CPU 测试包含正负百万米坐标的射线、形状扫掠和刚体静止接触。截图验证覆盖四种后端的轨道、地表、高空地平线、线框与 LOD 窗口，另生成公共平移 `(10¹², -10¹², 10¹²)` 米前后的两张对照图。用 `python scripts/validate-render-captures.py results-earth-captures` 检查对照图。另有全局体积覆盖、32 个方向的远处地形查询、2:1 平衡、粗细块字段连续性，以及摄像机跨半球时的后台替换验证。大气采用单次散射，远处地形按粗层采样。

| 方案 | 命令参数 | 渲染几何 | 地形碰撞 |
| --- | --- | --- | --- |
| 1 | `--scheme mesh` | SDF 采样后生成 Marching Cubes 三角形 | 以同一批三角形创建 Bullet 静态三角网格与 BVH |
| 2 | `--scheme grid` | 读取均匀体素块后生成 Marching Cubes 三角形 | 直接访问均匀体素块，可用 `--morton` 切换 4×4×4 块内 Morton 排布 |
| 3 | `--scheme dag` | 读取 HashDAG 后生成 Marching Cubes 三角形 | 直接遍历块内 HashDAG，精确去重相同值及八叉子树 |
| 4 | `--scheme vdb` | 读取 OpenVDB 后生成 Marching Cubes 三角形 | 通过 OpenVDB accessor 直接访问值。使用每块独立的 float 树，节点布局为 `Tree4<float, 3, 2, 2>` |
| 5 | `--scheme brick` | 读取 8³ 砖块后生成 Marching Cubes 三角形 | 直接查 4 字节砖标签表。砖内 band 保存 float 采样，band 外只保存符号，查询返回 `±band` |
| 6 | `--scheme quant` | 读取窄带量化块后生成 Marching Cubes 三角形 | 访问 int16 Morton 量化值与共享调色板槽。量化误差上限 `band/32767`，band 外返回 `±band` |
| 7 | `--scheme tilequant` | 读取瓦片量化块后生成 Marching Cubes 三角形 | 先按 2³ 瓦片去重，再用 4／8／16／16 位四档窄表取整砖或瓦片内联值；整砖均匀时折叠为单标签 |
| 8 | `--scheme tileadaptive` | 读取自适应 float 瓦片块后生成 Marching Cubes 三角形 | 沿用 7 的标签／表／调色板机制，但叶子大小随局部曲率自适应（4 格八分区 → 2 格板 → 逐样本），负载存 float 原值不量化；`--tileadaptive-tolerance` 控制允许偏差（默认 0.02 格） |

5–8 四种是窄带后端：只在表面两侧 `±band` 内保存有意义的距离，band 外统一返回 `±band`，所以同一场景的字段内存明显低于 `grid`／`dag`／`vdb`。它们因此不吃跨 LOD 的旧采样复用（旧块 band 外的 `±band` 被复制进更细的格点会把误差固化），`terrain.cpp` 里那条 `priorStride` 复用条件只对 `grid`／`dag` 开着，窄带后端每次按自己的采样重建。`quant`／`tilequant`／`tileadaptive` 的调色板是**世界级共享**的：一个 `World` 内所有块共用一个 `Palette`，`terrainMemory()` 只计一次，跨块相同内容靠构建期 32 位签名加 `memcmp` 去重，块内则先由局部字典拦下重复瓦片。

`tileadaptive` 是对照 HashDAG（Careil 等 2020）与 SCom-DAG（Villanueva 等）做的“非量化 + 自适应粒度”后端：每个 brick 固定 8 格（9 采样），所以一个 cell 的角点读只落在一个 leaf 内；叶子按 half（4 格）→ plate（2 格）阶梯下沉，接受判据是 `|重建-实测| ≤ tolerance` **且符号不变**（保护 Marching Cubes 拓扑）。它换来的压缩全部来自“粗 leaf + 世界级去重”，代价是精度由 tolerance 决定而非比特精确：同机 `--memory-test --memory-kind voxel`（classic、间距 1 m、range 128、2 invoker）下 `tileadaptive` 在 tolerance 0／0.02／0.05／0.1 格时是 234.6／143.6／63.8／38.1 MiB，对照 brick 187.8、quant 96.8、tilequant 71.3、dag 499.4 MiB。**逐样本精确（tolerance=0）时它比 Dense 的 brick 后端更占内存**，因为精确 half 要存 5³=125 个 float 覆盖 64 格（1.95 float/格）；只有当局部场光滑到能接受几十分之一格的偏差时，粗 leaf 才把成本压到窄带量化之下。

场查询与刚体接触共用三线性场。RayCast 按 DDA 遍历单元并求第一个零点。ShapeCast 对平移的球、胶囊和定向盒做时间与空间细分，记录细分后仍不确定的结果。字段刚体碰撞通过自定义 Bullet dispatcher 算法生成持久接触，多点约束、刚体间碰撞和求解交给 Bullet。模拟使用 60 Hz 固定步长和独立施加给每个刚体的径向重力。

字段块在生成时建立零面和实心单元的行位掩码。查询用位掩码与扫掠区间跳过空单元，并在候选单元批量读取实际存储的八个角值。ShapeCast 用支撑点射线提供已确认的命中上界，再通过零等值面包围盒、分离轴和三线性切平面余项排除更早的接触，难例继续细分。行位掩码计入字段内存，构建时间计入生成网格的阶段。

## Windows 查看器

### 延迟着色、HDR 与 CSM

DX12 地形顶点按空间分组缓存到 GPU。主视图和每级阴影各自剔除落在绘制范围外的分组。

原生查看器的 RGBA8 G-buffer 保存地形高度、坡度与坑缘材质权重、其他物体的线性材质颜色及材质标记。RGBA16F G-buffer 保存世界法线与粗糙度，RGBA32F 保存前帧屏幕位置、前帧视图深度和材质标记，另有可读取的 D32 反向深度和 R32_UINT 三角形标识。独立材质阶段写入两张 RGBA16F 颜色、法线/粗糙度缓冲，可选择直接求值或按需图集。全屏光照阶段从深度重建相机相对位置，计算方向光、环境光、镜面高光、级联阴影和大气空气透视。天空和调试线框也在线性 HDR 空间合成，经过 TAA 后统一处理曝光、ACES filmic 近似曲线和 sRGB 输出转换。场景颜色使用 `R16G16B16A16_FLOAT`，可以保留大于 1 的亮度；当前显示输出为色调映射后的 sRGB/SDR。[HDR 渲染参考](https://github.com/microsoft/DirectXTK12/wiki/Using-HDR-rendering) · [色调映射曲线来源](https://knarkowicz.wordpress.com/2016/01/06/aces-filmic-tone-mapping-curve/)

地形着色使用程序化海拔与其梯度生成的平滑法线。随着网格采样间距和每像素覆盖面积增大，细节逐步过渡到星球径向法线和基准颜色。远景大气光程也平滑过渡到参考球面深度。截图验证在关闭大气和阴影的轨道画面中检查环纹及块边界。

CSM 使用四张深度图，默认每张 1024×1024。视锥分割先按对数与均匀混合，再用近景范围约束：默认最近一级最多覆盖 64 米视深，其余级联的范围上限逐级扩展到最远阴影距离。这样不会因为公里级远景把人类尺寸物体的近景投影压缩到几个纹素；改变近景范围不会缩短最远覆盖。当相机近裁剪面已经很远时，近级范围会相应放宽，以保持级联有效。CPU 使用 double 拟合包围球并在星球坐标系内对齐阴影纹素，GPU 继续在相机相对坐标系计算阴影。接收面使用法线偏移，3×3 PCF 过滤阴影边界，级联末尾 10% 混合到下一层。默认阴影距离随相机高度在 10–200 公里之间调整，末级向无阴影光照渐变，轨道视角超出局部阴影距离时关闭局部 CSM。[CSM 参考](https://learn.microsoft.com/en-us/windows/win32/dxtecharts/cascaded-shadow-maps)

`Shadows [J]` 或 J 切换阴影，`[` / `]` 每次降低／提高 0.5 EV。命令行 `--exposure EV` 接受 -10 到 10，默认 0；`--no-shadows` 关闭 CSM。例：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --exposure -0.5
.\build-windows-native\dist\VoxelWorldViewer.exe --no-shadows
```

`--capture-dir` 在可用时启用 D3D12 调试层，并采集阴影开关、三档分辨率、曝光 +1 EV、色调映射、大气调整与窗口缩放的固定场景。`.pipeline.txt` 记录 G-buffer 有效像素数、HDR 浮点最大值、阴影贴图实际分辨率和四个级联的深度像素数。`python scripts/validate-render-captures.py DIRECTORY` 检查画面对照和缓冲报告。GPU 数值测试还对照 CPU 检查曝光与色调映射结果。

`--capture-shadows DIRECTORY` 专门检查人类尺寸阴影：使用 1×1×2 米的方盒、胶囊和 Invoker 标记，保存 1024² / 2048² / 4096² 下旧分割范围、64 米近级范围及关闭阴影的对照，并包含当前地形实景、TAA 和 10¹² 米公共平移，共 15 张图。`python scripts/validate-shadow-captures.py DIRECTORY` 检查接收面投影对比度、滤波边缘随分辨率收窄、TAA 保留和公共平移一致性；报告同时记录每级实际最远视深和米/纹素。可用以下命令复测，`--warp` 可切换到软件 GPU：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-shadows results-shadow-human --terrain mars --lod0-range 32
python scripts/validate-shadow-captures.py results-shadow-human
```

2026-11-27 硬件 GPU 对照中，相同的 2048² 深度图、0.05 米近裁剪面和约 10 公里最远阴影覆盖下，最近一级从约 377 米缩到 64 米，每纹素从约 0.553 米降到 0.094 米。人类尺寸物体的接收面投影恢复，TAA 累积后仍保留；阴影图数量与显存预算不变。10¹² 米公共平移的画面对照只有 6 个边缘像素差异超过 3/255，整图每像素最大通道差的均值为 0.000711/255；验证允许少量未抗锯齿边缘的亚像素差异，并检查平坦区域和整体漂移。

### 行星体积云原型

默认开启球面体积云，工具栏 `Clouds [V]` 或 `V` 切换。自由摄像机可以从轨道连续飞到云下、云上和云内。`Render settings...` 中可调整云底高度、厚度、天气覆盖、消光强度、天气区尺度、云团尺度、风速及 32 / 64 / 96 步质量。

云场采用分层尺度。默认 1,400 公里级的连续球面天气分布决定云区与晴空，45 公里级的三维场塑造云团。约 1.4 km、370 m、155 m 的 Worley 频带只修改边缘的部分密度，扣除噪声均值后逐级衰减。每点按半分辨率像素的投影宽度和射线步长选择连续 mip，近处缩小采样点抖动幅度。天气、主体和细节使用统一的行星空间球面切向风，云历史按同一旋转回溯到前帧。

GPU 使用 df64 求视线球壳区间及积分锚点，保留空心云层的两个交段。太阳光也按壳内有效区间累积消光，逐点查询天气和云密度。每个连续路径在着色点附近密集采样，随后沿阳光方向扩大步长和过滤足迹，并在光学深度足够大时提前结束。云先以半分辨率计算 Beer–Lambert 消光、前后向散射和经验多次散射补光，再经独立时域重建和深度感知上采样合成到线性 HDR。地形接收低频天气阴影，前景不透明物体遮挡云。64³ RGBA 噪声含完整 mip，约 1.14 MiB。

每个云采样点到相机的距离决定局部云体权重，45 km 以内使用完整细节，45–145 km 逐步交接到轨道用天气场。中近景的云核、云顶高度和边缘卷曲来自不同尺度的风动三维密度场。穿云时，视线短距离内处于云缘的积分区间细分为两次密度采样，太阳光仍按同一密度场计算消光。默认的二相采样在近处逐步补齐射线格，快速移动时降低射线抖动和过时历史的权重。近距离时域重投影缩小深度容差，半分辨率上采样也加强前景遮挡约束。`--capture-clouds` 增加中距离和贴着云缘运动的连帧对照。[Nubis Evolved](https://advances.realtimerendering.com/s2022/)

Ecology 默认生成稀疏的积雨云单元，位置随种子与纬度变化，并随球面风平移。局部云体有向上的云塔、沿风向铺开的砧状云顶和较暗的云底。单元在约 126–171 km 的观察距离内淡出，轨道视图继续使用全局天气场。`--cloud-storm-strength` 或 Clouds 页的 `Cumulonimbus strength` 调整强度。`--capture-cloud-storm` 输出云塔、砧顶、入云和轨道上的同镜头开关对照。[NOAA 积雨云构造](https://www.nssl.noaa.gov/education/svrwx101/thunderstorms/)

Ecology 星球的树木和石头接入了全局模型体素场。Invoker 附近的生态瓦片生成确定性的实例 ID，由已发布的地形块决定碰撞体素何时驻留、使用哪一档 LOD。每种树共享 0.0625、0.125、0.25 m 三档模型局部体素，石头共享 0.03125、0.0625、0.125 m 三档，世界间隔随实例缩放。RayCast 与 ShapeCast 返回同一个实例 ID，`Hit::ecology` 区分生态实例和手动摆放的模型。树干与木质枝条参与碰撞，树叶用于渲染和鼠标选取。碎石簇内的石头共享该簇的实例 ID。Overview 显示树石碰撞实例数，Overview 和 Memory 都显示共享体素内存。

按 `C` 进入 Free 模式，然后左键单击树或石头，橙色轮廓会沿可见边缘高亮。`Esc` 清除选中，拖动鼠标仍控制视角。选取读取已绘制像素的实例 ID，因此会跟随风动和渲染 LOD，也遵循实际遮挡。`--capture-ecology-pick <输出目录> --terrain ecology` 可复测树和石头的选中、轮廓及取消选中。

低分辨率深度过滤和有限步数在复杂遮挡与掠射角仍有误差。多次散射、地面云影和大气耦合采用实时近似。[CIG 的轨道云报告](https://robertsspaceindustries.com/en/comm-link/transmission/18251-Star-Citizen-Monthly-Report-July-2021) · [Guerrilla 的天气与噪声建模](https://www.guerrilla-games.com/read/nubis-authoring-real-time-volumetric-cloudscapes-with-the-decima-engine)

命令行支持 `--clouds` / `--no-clouds`、`--cloud-base-km`、`--cloud-thickness-km`、`--cloud-coverage`、`--cloud-density`、`--cloud-weather-km`、`--cloud-formation-km`、`--cloud-wind-speed`、`--cloud-steps 32|64|96`。例如：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --cloud-coverage 0.5 --cloud-weather-km 1400
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-clouds results-clouds
python scripts/validate-cloud-captures.py results-clouds
```

`--capture-clouds` 生成共 18 个视图，包含轨道开关、零覆盖、零消光、两档采样质量、云下、地平线、云内、风、10¹² 米公共平移、前景遮挡、22 km 中距离与近距离穿云对照。截图附带云不透明度与 GPU 缓冲检查报告。穿云连帧开启 TAA，固定镜头和穿云参考帧关闭 TAA。

`Render settings... → Clouds` 中的 `Fine detail strength` 和 `Self-shadow strength` 默认均为 1，可设为 0 做对照。命令行分别是 `--cloud-detail` 和 `--cloud-self-shadow`。以下命令播放约 16 秒轨道往返航线，或者冻结风和曝光生成逐帧对照及 D3D12 GPU 时间戳。验证脚本依赖 NumPy。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --replay-cloud-flight
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --capture-cloud-flight results-cloud-flight
python scripts/validate-cloud-flight.py results-cloud-flight
```

回放记录五种配置各 209 帧。GPU 时间分为云积分和云重建，后者包含无效历史触发的补采样。对照固定轨道和云内镜头，以及同路线的全采样结果检测时序噪点。两组太阳方向截图验证自阴影改变光照且保持不透明度。原始数据保存在输出目录的 `cloud-flight.csv`，指标汇总在 `cloud-flight-metrics.json`。

#### 局部云海形态

局部云海可同时出现砧顶塔云、双塔、弧形云列和浅层积云簇。部分大云团附近会生成一到两簇低层伴生云，在约 55–92 km 的距离内淡出。掠过近处的云缘时，积分区间向相机侧加密，对半透明区间补采两点，并按像素和积分步长过滤密度。用 `--capture-cloud-forms <目录>` 抓取四类轮廓、混合云海与连续穿云的关键帧。

#### 行星级云海与天气种子

Classic、Mars Craters、Volcanic Highlands 和 Ecology 有各自的天气分布。加载或切换星球时，后台线程生成一张球面天气立方体纹理，记录大范围云带、云顶发展、缺口与密度。轨道、近处的体积云和云影读取同一张图。视距加大时逐步滤掉小尺度结构。

云海默认使用当前星球的种子。用 `--cloud-seed 123` 可以独立重现一个天气布局，也可以用 `--cloud-seed random` 每次启动随机生成。Rendering 页显示实际使用的种子。Clouds 页的 **Large cloud systems** 控制大范围云海的强度，对应启动参数 `--cloud-sea-strength 0.0–1.0`。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --cloud-seed random
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --cloud-seed 42 --capture-cloud-seas results-cloud-seas --clipmap off --invokers 1 --no-vsync
```

### 离线运镜导出

可将 `forest`（绕林地树木推进）、`alpine`（峡谷与雪山航线）或 `cloud`（轨道到云层往返）导出为 PNG 序列。分辨率由 `--flight-resolution` 指定，FPS 和时长由 `--flight-fps`、`--flight-seconds` 指定。导出画面不包含查看器工具栏，分辨率独立于窗口大小。相机、云和风动按帧计算，地形生成或 PNG 写盘耗时不会造成跳帧。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --export-flight results-forest-flight --flight-route forest --flight-resolution 1920x1080 --flight-fps 60 --flight-seconds 8 --clipmap off --voxel-density 0.5 --invokers 1
```

输出从 `frame-000000.png` 连续编号。帧数按时长乘 FPS 取最近整数。`flight.json` 记录实际宽高、FPS、帧数和时长，`trajectory.csv` 记录每帧时间及相机位置和朝向。可直接将 PNG 序列按清单中的 FPS 导入视频编辑器。

加上 `--flight-trajectory <trajectory.csv>` 可以复用之前导出的相机位置和朝向，用于同机位对照。

### TAA 与体积云时域重建

默认开启 TAA，流程为 G-buffer → 地表材质/可选图集 → 云积分与云时域重建 → 延迟 HDR 光照 → 场景 TAA → 输出锐化、曝光与色调映射。投影采用 Halton(2,3) 亚像素抖动，可选择 8 / 16 / 32 帧周期，默认 16 帧、1 像素范围。场景历史在未曝光的线性 HDR 空间累积，使用深度和材质拒绝、YCoCg 邻域与方差裁剪、亮度加权混合，以及随运动降低的历史权重。锐化仅作用于最终输出，不反馈到历史。

场景 TAA 的输出与历史统一保存在不抖动的像素网格上：用当前投影偏移重建抖动后的 HDR 输入，再从运动数据中扣除上一帧投影偏移，并补偿选中深度样本的亚像素位置。天空也使用同一套坐标约定。直接把抖动后的栅格颜色输出到固定屏幕，会使整个画面跟随 Halton 序列高频晃动，即使历史重投影本身是正确的。这里保留投影抖动的抗锯齿采样作用，在重建阶段去掉它对最终画面位置的影响。

地形重投影使用前后帧相机基向量和 CPU double 计算后拆分的行星相对位移，避免把巨大世界坐标转成 float。刚体和 Invoker 标记通过稳定标识及顶点序号保存上一帧位置，包含自身平移与旋转；新增物体或拓扑变化不会继承无效运动。天空使用方向重投影，调试线框作为高响应覆盖层。切换场景、修改渲染参数、窗口缩放、相机瞬移或大角度转向都会清空历史；正常地形流式发布通过逐像素深度与材质检查处理。

云具有独立的半分辨率双缓冲历史，按贡献加权平均深度重投影，并补偿局部云形的风位移。采样方式可选全采样、二相棋盘格（每帧约 1/2 像素）或四相 2×2（约 1/4 像素），默认二相。相位在周期之间轮换，避免长期只使用 Halton 序列的一个子集；积分点随机偏移随时间变化，由历史累积降低条带和噪声。历史越界、遮挡变化、无可用邻域或冷启动时，缺失像素当帧补做完整射线积分。关闭 TAA 或云时域重建会自动回到全采样，并关闭云射线的时间抖动。最终场景 TAA 根据云不透明度降低二次累积，减少与地面运动不同的云拖影。

稀疏云只对当帧真正积分过的像素做当前邻域裁剪。未采样像素保留通过深度、遮挡及风重投影检查的自身历史，避免把四相模式下仅有一个有效邻居的退化裁剪框当成当前像素颜色，导致云图案随相位跳动。无效历史仍即时补采样。

参考：[Karis 的 High Quality Temporal Supersampling](https://www.advances.realtimerendering.com/s2014/index.html)、[Salvi 的 Temporal Supersampling 与方差裁剪](https://developer.download.nvidia.com/gameworks/events/GDC2016/msalvi_temporal_supersampling.pdf)。当前云重投影用单一平均深度近似整个体积，复杂多层云、快速移动与掠射角仍可能有误差。提高历史权重可降低闪烁，也可能增加残影；降低历史权重、提高 Motion response 可以提高运动响应。TAA 对极细特征可能产生软化，可调整裁剪、历史和输出锐化。

TAA 的运动目标和场景历史合计约为每个全分辨率像素 48 字节，云历史约为 12 字节，总计在 1920×1080 下约 119 MiB（不含资源对齐、原有 G-buffer 和云原始目标）。这些资源随窗口尺寸预分配；关闭时域过滤会跳过相关渲染与棋盘格流程，但保留分配。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --taa --taa-samples 16 --taa-history 0.9 --taa-sharpen 0.15 --cloud-sampling checkerboard
.\build-windows-native\dist\VoxelWorldViewer.exe --cloud-sampling quarter --cloud-history 0.92 --cloud-ray-jitter 0.85
.\build-windows-native\dist\VoxelWorldViewer.exe --no-taa
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-temporal results-temporal
python scripts/validate-temporal-captures.py results-temporal
.\build-windows-native\dist\VoxelWorldViewer.exe --warp --capture-temporal results-temporal-warp
python scripts/validate-temporal-captures.py results-temporal-warp
```

`--capture-temporal` 生成 36 个视图及 GPU 报告。它用 16 个独立抖动样本的线性 HDR 均值验证静态边缘误差，检查移动刚体的运动数据与色彩拖影、平移视角、相机切换、窗口缩放、10¹² 米公共平移、云采样档位、关闭／重启 TAA、前景遮挡出现和移除后的补采样，以及风驱动重投影。测试也输出中央 256² 像素的原始与累积 HDR 数据，避免仅凭色调映射后的截图判断抗锯齿。修正输出网格后，专项场景边缘 RMSE 约降低 63%，移动目标未检测到长色彩拖影，公共平移基准逐像素一致。轨道测试充分预热后，二相与四相云的主射线积分步数约为全采样的 50% 和 26%；这衡量主射线工作量，不等同于整个渲染器的耗时或帧率倍率。GPU 精度测试还编译发布版的图形、材质和图集计算着色器入口。

连续帧稳定性使用另一组固定机位、冻结模拟时间的场景验证。每组预热 64 帧，再采集 32 帧，覆盖无云轨道、全／二相云轨道、二相／四相云地平线，以及关闭投影抖动或云积分抖动的对照组。脚本检查历史连续有效、GPU 数值有限性和画面亮度的帧间二阶差分 RMS，避免单张截图通过但连续画面抖动。相对修复前的同机位结果，无云场景高频变化从 6.020 降到 0.229（约减少 96%），默认二相云轨道从 6.266 降到 0.788（约减少 87%），四相云地平线从 0.772 降到 0.140（约减少 82%）；数值单位为 8 位显示亮度级，属于这些固定测试场景的结果。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-stability results-stability
python scripts/validate-temporal-stability.py results-stability
.\build-windows-native\dist\VoxelWorldViewer.exe --warp --capture-stability results-stability-warp
python scripts/validate-temporal-stability.py results-stability-warp
# 可选：与保留的修复前连续帧目录比较
python scripts/validate-temporal-stability.py results-stability --baseline results-stability-before
```

### 渲染设置

工具栏 **`Render settings...`** 打开包含 **CSM / Atmosphere / Clouds / TAA / HDR / Terrain** 六个 tab 页的设置窗口。切换页签保留尚未应用的输入；点击 `Apply` 验证全部页面、应用到当前场景并清空时域历史，`Defaults` 恢复各页初始参数，`Cancel` 放弃本次编辑。`J`、`H`、`V` 和 `[` / `]` 继续快速切换阴影、大气、云和曝光。

| 分组 | 可调参数 |
| --- | --- |
| CSM | 开关、每级 Shadow Map 分辨率（1024² / 2048² / 4096²）、距离上限、近级范围（默认 64 米）、对数分割权重、法线和深度偏移倍率 |
| 大气 | 开关、厚度、Rayleigh / Mie 各自的尺度高度与散射强度、Mie 各向异性 |
| 体积云 | 开关、云底、厚度、覆盖、消光、天气与云团尺度、风速、细节与自阴影强度、采样质量、时域重建开关、全／二相／四相采样、历史权重、深度拒绝、射线抖动 |
| TAA | 开关、8 / 16 / 32 帧抖动周期、历史权重、抖动范围、方差裁剪 gamma、深度拒绝、运动响应、输出锐化、相机切换的距离与角度阈值 |
| HDR | 曝光（−10 到 +10 EV）和色调映射（ACES、Reinhard、线性裁剪） |
| Terrain | 材质方式、图集算法/分辨率、细节周期、法线/对比、mip、方差补偿和着色比例 |

`Thickness (km)` 同时调整大气外边界和密度曲线的垂直尺度。Rayleigh 与 Mie 的尺度高度按 100 公里厚度填写，运行时随厚度等比缩放。例如默认 Rayleigh 尺度高度为 8 公里，厚度调到 200 公里时对应的实际尺度高度为 16 公里。轨道截图验证固定机位，只切换 100 公里与 300 公里厚度，检查外缘光晕的变化。

四张 D32 阴影贴图的显存用量分别约为 16、64、256 MiB。切换分辨率时会重建阴影资源。HDR 场景仍通过色调映射输出到 sRGB/SDR 交换链。

命令行可用 `--shadow-resolution`、`--shadow-distance-km`、`--shadow-near-distance-m`（4–4096 米，默认 64）、`--shadow-split-blend`、`--shadow-normal-bias`、`--shadow-depth-bias` 设置 CSM。设置页的 `Near cascade range (m)` 调小会提高近级的空间分辨率，调大可延长近级覆盖；最远距离仍由距离上限控制。大气对应 `--atmosphere-height-km`、`--rayleigh-height-km`、`--mie-height-km`、`--rayleigh-strength`、`--mie-strength`、`--mie-anisotropy` 和 `--no-atmosphere`。HDR 使用 `--exposure` 和 `--tone-map aces|reinhard|linear`。

TAA 使用 `--taa` / `--no-taa`、`--taa-samples 8|16|32`、`--taa-history`、`--taa-jitter`、`--taa-variance`、`--taa-depth-threshold`、`--taa-motion-response`、`--taa-sharpen`、`--taa-cut-distance-km`、`--taa-cut-angle`。云时域参数为 `--cloud-temporal` / `--no-cloud-temporal`、`--cloud-sampling full|checkerboard|quarter`、`--cloud-history`、`--cloud-depth-threshold`、`--cloud-ray-jitter`。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --shadow-resolution 2048 --shadow-distance-km 80 --atmosphere-height-km 80 --exposure -0.5 --tone-map reinhard
```

双击打包目录里的 `VoxelWorldViewer.exe`。查看器使用 Windows 原生 Direct3D 12，渲染实时生成的 Marching Cubes 网格，并用当前碰撞方案模拟刚体。摄像机实际位置始终参与数据 LOD，默认还有两条移动 Invoker 路径。暂停时仍可移动摄像机并更新驻留范围。轨道相机远离地表时仍保留整个星球的粗层数据，靠近新的地表位置后会逐层细分。

| 操作 | 快捷键 |
| --- | --- |
| 切换 Mesh BVH、VoxelField、HashDAG、OpenVDB、Brick、Quant、TileQuant | `1`、`2`、`3`、`4`、`5`、`6`、`7` |
| 切换全星球和地表视角 | `F` |
| 进入／退出自由摄像机（从当前视角接管） | `C` 或 `Free [C]` |
| 自由摄像机前后左右移动 | `W` / `S` / `A` / `D` |
| 自由摄像机下降／上升 | `Q` / `E` |
| 自由摄像机转向、加速、调速 | 左键或右键拖动、按住 `Shift`（5 倍）、滚轮 |
| 自由摄像机地表防穿入 | `F4`，或 `Render settings... → Camera`；默认开启，间距 0.3 米 |
| 绕视角中心旋转和缩放 | 左键拖动、滚轮 |
| 设置 Invoker 数量、巡航模式与移动速度 | 工具栏 `Invoker settings...` |
| 跟随指定 Invoker（继续自动巡航，WASD 接管） | 工具栏 `Camera` 选择 `Invoker N`，或按 `Tab` 切到下一个 |
| 接管时沿地表移动、加速 | `W` / `A` / `S` / `D`，`Shift`（3 倍） |
| 调整受控 Invoker 的基础移动速度 | 小键盘 `+` / `-`（乘／除 1.25） |
| 脱离当前 Invoker | `Esc` 或 `Camera` 选择 `Detached`，也可用 `C` 接入自由相机 |
| 开关 LOD 着色 | `L` |
| 开关各 Invoker 的 3D LOD 窗口线框 | `K` |
| 设置 LOD0 每边单元数并预览各级米数 | 工具栏 `LOD ranges...` |
| 切换地形和刚体的三角形线框渲染 | `F2` 或 `Wireframe [F2]` |
| 开关垂直同步 | `F3`，或 `Render settings... → HDR → Vertical sync` |
| 开关大气散射和地形空气透视（默认开启） | `H` 或 `Atmosphere [H]` |
| 开关行星体积云（默认开启） | `V` 或 `Clouds [V]` |
| 开关 CSM 阴影（默认开启） | `J` 或 `Shadows [J]` |
| 调整 CSM、大气、云、TAA、HDR、地表材质及去重复 | 工具栏 `Render settings...` 的对应 tab 页 |
| 在屏幕中心地形涂刷材质／清除当前星球的涂刷 | `P` / `Ctrl+P`；材质和半径在 `Surface` 页设置 |
| 选择星球地形和材质 | 工具栏 `Terrain` |
| 降低／提高曝光 0.5 EV | `[` / `]` |
| 向当前 Invoker 附近投放一组球、胶囊和盒子 | `B` |
| 暂停或重置模拟 | `Space`、`R` |

自由摄像机以 double 保存位置，W/S 沿视线前后移动，A/D 左右平移，Q/E 沿相机上方向升降。初始速度随进入时的高度调整，状态栏显示基础速度；滚轮向上加速、向下减速，Shift 临时加速 5 倍。松开移动键或切换到其他应用时停止移动，暂停模拟仍可飞行并更新地形 LOD。默认启用地表防穿入：用解析地形和已发布网格共同确定地表间距，移动段检测已加载的三角形，避免高速越过地表；修正只改变相机位置，保留方向和滚转。F4 或 Camera 设置页可关闭以穿地调试，间距默认 0.3 米，可设 0.05–100 米。也可使用 `--free-camera-ground` / `--no-free-camera-ground`、`--camera-clearance-m 0.3`。这是相机约束，不改变 Bullet 刚体模拟。再次按 C 返回先前的轨道／地表模式，F 切换至锚定视角，Reset 退出自由模式。工具栏会随窗口宽度自动换行。

右下角的 `Camera world (m)` 面板显示当前渲染摄像机的世界坐标 X / Y / Z、相机模式、`Alt (sphere)` 和 `AGL (terrain)`。数值单位为米，保留三位小数；sphere 高度相对半径 6,371,000 米的参考球面，AGL 则相对当地解析地形和已发布网格中较高的地表。未加载近地网格时采用解析高度，远轨道位置也使用解析高度。AGL 为负时标题标记 `BELOW TERRAIN`；参考球面高度为正仍可能在山体内部。面板随每帧摄像机位置刷新，暂停模拟时仍会更新自由摄像机信息，底栏总高度保持 128 像素。

`--capture-cloud-grazing DIRECTORY --terrain mars --lod0-range 32` 在报告的相机位置 `(4678896.846, -3874562.075, 1920078.908)` 检查四个带滚转的地平线朝向。默认种子 42 下 sphere 高度约 107.4 米，当地地表约 234.8 米；穿入后几乎所有像素都被地形背面占据，体积云仅可能出现在个别网格缝隙像素。入口生成原始开关云、提高云质量、关闭大气、TAA、防穿入以及防穿入后关云等 36 个 GPU 对照，并检查原地修正、保留朝向、F4 自由穿地及高速跨星球移动段。运行 `python scripts/validate-cloud-grazing.py DIRECTORY` 验证并生成离线 `grazing-report.html` 对比。

底部统计区分为 `Overview / LOD / Memory / Rendering / Controls` 五页：概览显示运行状态、Invoker、几何及范围；LOD 页列出各级块数、加载情况和已应用/请求范围；内存页分列进程、地形和 GPU 分配；渲染页显示材质、图集、GPU 时间、回退状态及效果开关。FPS、GPU 整帧毫秒数、VSync 状态和右侧摄像机坐标持续显示。详细文本自动换行，超出时可用滚轮或滚动条查看，不再截成省略号；点击文本后可用 Ctrl+A / Ctrl+C 选择复制，选中期间保留文本快照，取消选择后继续刷新。Esc 从统计文本返回视口。底栏仍为 128 像素高。

普通运行默认开启垂直同步，`Present(1, 0)` 会跟随显示器刷新率，60 Hz 下通常显示约 60 FPS。按 F3 或在 HDR 页取消 `Vertical sync` 后 Apply 可解除同步，也可使用 `VoxelWorldViewer.exe --no-vsync`；`--vsync` 显式开启。设备支持时，关闭同步使用允许撕裂的窗口呈现，并在缩放时保留交换链标志。材质性能对比继续自动关闭同步。关闭同步后的帧率仍取决于场景、CPU 和 GPU 工作量。[DXGI 呈现与撕裂支持](https://learn.microsoft.com/en-us/windows/win32/direct3ddxgi/variable-refresh-rate-displays)

底栏的 `GPU ... ms` 由 D3D12 时间戳测量，从 GPU 地形上传前到色调映射结束，包括上传、CSM、材质、大气、云和时域重建；不包含 CPU 采样、CPU 上传准备、Present 等待和截图复制，也不是任务管理器的 GPU 利用率百分比。Rendering 页另列 Uploads、CSM 和各渲染阶段；原有 `Pipeline` 比较范围保持不变。Memory 页的 `GPU local MiB (process)` 来自 DXGI 的当前进程用量和系统分配预算，预算并非显卡物理总容量；本地段不可用时尝试共享段，查询不支持时显示 N/A。下方材质和图集分配已包含在进程 GPU 用量中，不应相加。[DXGI 显存统计字段](https://learn.microsoft.com/en-us/windows/win32/api/dxgi1_4/ns-dxgi1_4-dxgi_query_video_memory_info)


`Invoker settings...` 打开独立设置面板，数量选项已从主工具栏移入面板。设置统一应用到所有 Invoker，默认数量 2，支持手动输入 1–10000 的整数。摄像机另外参与数据 LOD，工具栏的 `Camera` 用于跟随目标，WASD 开始手动接管。

- **Area patrol**：在指定半径内沿地表往返巡航，默认半径 1792 米；这是巡航活动范围，与体素 LOD range 无关。
- **Great-circle cruise**：沿穿过星心的固定大圆平面持续前进，贴合程序化地表高度，可以跨越经线、半球并绕行星球。
- **Cruise speed**：巡航速度，默认 1.5 米/秒。范围模式在转向处自然减速，大圆模式持续前进。
- **Return speed**：脱离控制后的归航速度，默认 3 米/秒。
- **Controlled speed**：受控移动的基础速度，默认 4.5 米/秒；小键盘 `+` 乘以 1.25，`-` 除以 1.25，状态栏即时显示，设置面板同步显示当前值。按住 Shift 临时加速 3 倍。

巡航和归航速度可设为 0 以暂停对应移动。Camera 选择目标后只跟随，不会暂停自动巡航。实际按 WASD 后才进入手动控制并暂停该 Invoker 的路线；Esc 脱离后按归航速度回到暂停的巡航点，再继续巡航；归航速度低于巡航速度时也能归队。速度修改保留路线进度；修改巡航模式或半径会从当前位置和当前前进方向建立新路线，保持位置连续，并恢复目标的自主巡航。调整数量保留现有刚体和其余 Invoker，移除当前受控目标时会安全脱离。暂停模拟仍可手动移动，自动巡航和归航等待模拟恢复。切换后端和 Reset 保留所选参数。Apply 生效，Cancel 丢弃本次编辑，Defaults 恢复上述默认值。

查看器也支持命令行设置：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --invokers 2 --invoker-cruise great-circle --invoker-cruise-speed 1.5 --invoker-return-speed 3 --invoker-control-speed 4.5
.\build-windows-native\dist\VoxelWorldViewer.exe --invoker-cruise area --invoker-patrol-radius-m 100
```

`--invokers N` 在查看器和基准程序中也接受 1–10000。巡航和归航状态按实际数量动态分配。

`--capture-invokers DIRECTORY` 检查增加到 10000、接管第 10000 个目标并安全缩减、两种模式切换、巡航限速、接管暂停路线、归航完成以及小键盘调速；可以配合上述参数测试自定义速度，包括归航慢于巡航的配置。数量测试在地形更新前恢复小规模场景，不代表 10000 个 Invoker 同时细化地形的性能压测。CPU `--self-test` 另外验证整数输入上下界、范围边界、大圆完整绕行和固定平面、跨半球贴地移动、零速度暂停及参数校验。

Invoker 初始方向使用与数量无关的低差异球面序列，并以对跖点成对分布，覆盖整个星球；不会重复使用有限的撞击坑中心。先放在参考球面，以解析地形位置引导 LOD 请求，已发布的体素网格就绪后再沿径向投射到可见三角形上方 5 厘米。巡航和手动移动会持续贴地，LOD 替换时重新校正高度。地形尚未就绪的标记暂不显示，状态栏标记 `Surface pending`。接地查询缓存所属块和支撑三角形，只在离开该三角形或块被替换后重新查找。

滚动 clipmap 按各个 Invoker（包括摄像机）独立选择待更新层级，每个源在同一批次最多滚动一个窗口，并合并所有脏区域后统一平衡、生成和发布。设置 N 个 Invoker 会同时请求 N 套完整 LOD 层级，摄像机另加一个源；所有自主巡航点每个模拟 tick 都推进逻辑位置，是否 attach、地形是否加载完成都不会减少数量或暂停巡航。逻辑位置按解析地表计算，标记根据已发布网格修正显示高度；地形落后时继续保留真实的移动和更新压力。

状态栏分别显示 `Moving 256/256`（最近一个模拟 tick 实际推进的自主巡航点）与 `Invoker LOD0 X/256`（当前逻辑位置实际有 LOD0 数据的数量）。`LOD0 data pending` 仅表示数据尚未就绪，不会阻止对象移动。全局 Pause 或巡航速度 0 会停止相应移动，实际 WASD 接管的一个点交由玩家控制。此前“初始只细化两名、跟随目标优先、其余逐个准入”的查看器策略已移除。256 个区域会施加真实的 CPU 采样、网格生成、上传和内存负载；加载慢或覆盖跟不上会如实反映在统计中。GPU 复制完成后仍释放上传堆，避免保留第二份地形顶点。

测试刚体使用接近人体的米制尺寸：球体直径 1 米，胶囊体直径 1 米、总高 2 米（圆柱段高 1 米），箱体宽深各 1 米、高 2 米。显示几何和 Bullet 碰撞使用同一套尺寸。Invoker 的可视标记宽约 1 米、高 2 米，Invoker 本身仍是采样位置。投放物体分布在约 8.5 米半径内，从数米高度落下。地表概览相机默认距离 12 米，接管 Invoker 时默认跟随距离 6 米，视线对准离地 1 米的位置；滚轮可继续拉近，低空自由相机以 1 米/秒起步。

切换后端会从同一种子重建场景和刚体。状态栏显示 LOD 块数、三角形数量、刚体数量和 LOD 更新耗时，并每 0.25 秒刷新内存统计（MiB）：`RAM` 为当前进程工作集，`Private commit` 为进程私有提交量，`Peak RAM` 为进程启动以来的峰值工作集。另列出当前驻留地形的估算总量及体素字段、CPU 网格、碰撞、调度元数据分项；该估算属于进程内存的一部分，不包含后台构建、动态刚体、渲染资源和分配器额外开销，不应与进程统计相加。命令行可用 `--seed`、`--invokers`、`--scheme` 和 `--morton`。设备创建失败时会尝试 Direct3D 12 的 WARP 软件渲染，也可用 `--warp` 强制启用。受组织应用控制管理的电脑可能需要管理员批准本地生成的可执行文件。

### 地形与材质预设

`Terrain` 下拉菜单可在三套地形之间切换。切换时按当前种子重建地形、碰撞和刚体场景。也可在查看器或基准程序使用 `--terrain classic|mars|volcanic` 和 `--seed N`。

| 预设 | 地形 | 材质 |
| --- | --- | --- |
| Classic | 原有的球面起伏和撞击坑 | 原有的灰色高度与坡度着色 |
| Mars Craters | 全星球分布的撞击坑，从几十米级小坑到千公里级盆地，带坑缘、外侧抛射堆积和中央隆起 | 氧化铁红尘、深色坑缘、岩区和岩屑 |
| Volcanic Highlands | 山脊、熔岩沟槽、宽广火山口及周围起伏 | 深色玄武岩、灰褐火山灰和氧化岩区 |

Mars Craters 的默认大气厚度为 **300 km**，云底为 **6 km**、云层厚度为 **24 km**、天气覆盖为 **0.35**；其余大气与云参数使用设置窗口中的初始值，包括开启大气和云、64 步积分、二相棋盘格和云时域重建。启动 `--terrain mars`、在界面切换到 Mars Craters 或在该星球的渲染设置中点击 `Defaults` 都会使用对应默认值。命令行显式指定的渲染参数优先于启动预设，与参数顺序无关。切换其他星球时，大气厚度、云层厚度与覆盖率恢复各自预设值。

预设使用当前工程的星球尺度和 LOD。区域起伏和坑形进入四种后端共用的 SDF。新预设的完全空区和实心区在远离零面时压缩为常量块。两套新材质使用连续的球面色区和 64、16、4 米三档程序化纹理，随屏幕像素覆盖范围渐隐。4 米层包含材质法线起伏。F 从轨道切到 Invoker 附近，滚轮可拉近看颗粒和坑壁。

火星预设使用约 4,600 个显式大型撞击坑与五级按球面位置和种子实时计算的中小型撞击坑。小坑可叠加在较老盆地内部。体素 LOD 决定能解析的最小坑形，轨道视角保留可分辨的大盆地。火星截图验证另外访问两个远离初始 Invoker 的区域，采集近地画面并检查当地的碰撞。

### 地表细节与材质图集对比

`Render settings... → Terrain` 可独立选择五种材质求值方式，以及四种着色路径：

| 材质方式 | 用途 |
| --- | --- |
| Legacy procedural | 保留原有程序化材质，作为基线 |
| Triplanar | 标准三轴投影，混合三组颜色和梯度 |
| Biplanar | 保留两个主要投影方向 |
| Stochastic | 每像素选择一个投影，依赖 TAA 累积；关闭 TAA 自动恢复三轴混合 |
| Solid 3D | 分层管线使用无 UV 的三维实体噪声；旧管线保留三维纹理采样 |

着色路径有 `Direct shading`、逐帧按需的 `Grid atlas baseline`、论文方法的 `FastAtlas (2025)` 和 `TABI (2026)`。图集路径在当前可见三角形上建立共享边连通分区、投影参数化、GPU 装箱，再重新光栅化实际几何进行材质着色和回采；无需为整颗星球预分配纹理。地形网格发布后按新的拓扑重建图集。这里的图集不跨帧保留着色，也不是六面球面虚拟纹理。算法细节与当前边界见 [MATERIALS.md](MATERIALS.md)。

可调细节周期（米）、法线强度、颜色对比、纹理 mip 偏移、梯度方差补偿、图集着色比例，以及 1024² / 2048² / 4096² 图集。默认使用 Biplanar + Direct 和下述分层表面；Legacy 或取消 Terrain 页的 `Layered surface pipeline` 可对照旧实现。切换后重置 TAA 历史。底部 `Rendering` 页显示材质类型、去重复方式、材质层数、体积涂刷数、GPU 耗时、图块数与实际缩放率，`Memory` 页显示 GPU 资源估算及进程实际用量。图集准备、重绘和回采有额外成本；投影数或纹理读取数减少不保证帧率提升。

`Render settings... → Surface` 对 Classic、Mars Craters 和 Volcanic Highlands 全部生效。内置四层程序化材质：细土/尘沙/火山灰、碎石、裸岩、暗色岩石。三个预设分别配置土壤/灰岩、铁锈尘沙/深色玄武岩、火山灰/冷却熔岩的配色与三维地质分布。纹理库以 `Texture2DArray` 保存完整 mip 链；高度图参与材质交界，默认保留主要两层，也可选择 1 或 4 层。法线细节不改变网格轮廓或物理碰撞。

去重复提供 `Periodic`、`Random tiles`、`Histogram-preserving random tiles` 三档。随机模式使用三角格、确定性的偏移和 90 度旋转，颜色、梯度、粗糙度和高度共用变换；直方图档对内置灰度细节做 CDF 高斯化、方差归一化及逐 mip 预过滤的逆 CDF，减少线性混合造成的对比度损失。该随机铺贴不依赖 TAA；Terrain 页的 Stochastic 仍表示随机投影轴。CPU double 拆分整数格点与小数相位，GPU 只计算附近位移，跨相机格点、负坐标和 LOD 网格更新不改变铺贴身份。格点哈希按 28 位包裹，最小 0.125 米周期下仍覆盖大于整颗地球的范围。

宏观变化由米级细节、默认 48 米材质斑块和八倍尺度区域组成。`Screen-footprint detail LOD` 按世界空间导数相对于纹理周期的大小淡出细节，默认从 0.08 到 0.65 个周期/像素；完整 mip、梯度平方矩与粗糙度补偿共同控制远处高频。调节起止值时结束必须大于开始。这不改变体素采样范围或几何 LOD。

`P` 沿屏幕中心射线命中当前已加载的地形，在星球局部三维空间增加球形材质覆盖。`Surface` 页选择 0–3 层和半径，`Ctrl+P` 清除当前星球的涂刷。覆盖保留在独立的 CPU 数据中，经相机相对坐标传入 GPU，重建或替换网格后继续生效；挖掘夹具的新切面也查询同一三维材质场。各星球分别保留本次运行的覆盖，切换星球不会互相污染；尚未提供涂刷文件保存/加载或交互式 SDF 挖掘工具。覆盖数量增加时查询成本随之增长，目前没有跨帧表面着色缓存。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain classic --surface-detiling histogram --surface-layer-limit 2
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --surface-detiling off --no-surface-height-blend --no-surface-macro
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain volcanic --surface-macro-scale-m 64 --surface-height-width 0.2 --surface-lod-start 0.08 --surface-lod-end 0.65
.\build-windows-native\dist\VoxelWorldViewer.exe --surface-paint-layer 3 --surface-brush-radius-m 5
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-surfaces results-surfaces --lod0-range 32 --no-vsync
python scripts/validate-surface-captures.py results-surfaces
```

另有 `--surface` / `--no-surface`、`--surface-layers` / `--no-surface-layers`、`--surface-height-blend` / `--no-surface-height-blend`、`--surface-macro` / `--no-surface-macro`、`--surface-lod` / `--no-surface-lod` 和 `--surface-macro-strength`。`--capture-surfaces` 生成三个真实星球近景和统一夹具的 96 个 GPU 对照场景，验证重复周期破除、对比度、分层/高度/宏观变化、LOD、静止帧、三维涂刷、网格重新发布、三种图集和 10¹² 米平移；输出 `surface-gpu.csv`、指标 JSON 和可离线滑块比较的 `surface-report.html`。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material solid
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material biplanar --material-atlas fastatlas --material-atlas-resolution 1024 --material-shading-rate 0.5
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material solid --material-atlas tabi --material-period-m 2 --material-normal 1 --material-contrast 1 --material-lod-bias 0 --material-variance 1
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-materials results-materials --terrain mars --lod0-range 32
python scripts/validate-material-captures.py results-materials
```

`--capture-materials` 保留旧细节源，对所有五种材质与四种路径使用相同镜头、冻结时间和 TAA 预热，输出 Mars、平面、纹理 LOD、SDF 挖坑切面与 10¹² 米平移对照，以及关闭垂直同步并预热后的逐帧 GPU 时间、静止帧、JSON 指标和可离线打开的 `material-report.html` 滑块对比。显式设置非 `off` 的 `--material-atlas` 可只测该路径。记录的 `material_ms` 包含图集烘焙和回采，或直接材质求值；`pipeline_ms` 从 GBuffer 到色调映射，不含 CSM、上传和 Present。SDF 挖坑是专用测试夹具；P 键是材质涂刷，不修改 SDF。

新增 `voxel_material_atlas` 回归验证真实 GPU 装箱的排序、确定性、边界、两像素图块间距、TABI 的凹口及混合优化路径，以及共享边分区和大坐标近裁剪。它和原有测试一起由 CTest 执行；`--hardware` 可单独测试硬件 GPU。

### 体素网格精度

工具栏 `Voxel step` 的数值直接对应 **米**，默认 `1x (1 m)`；`0.5x` 就是 0.5 米，`2x` 就是 2 米。它们不再乘旧版的 50 米基准。体素单元是相邻采样点之间的间隔，N 个单元需要 N+1 个采样点。

| 设置 | LOD0 采样间距 | 全场逻辑网格每边单元数 | 默认 range=128 的名义边长 |
| --- | --- | --- | --- |
| `0.0625` | 0.0625 米 | 2²⁸ | 8 米 |
| `0.125` | 0.125 米 | 2²⁷ | 16 米 |
| `0.25` | 0.25 米 | 2²⁶ | 32 米 |
| `0.5` | 0.5 米 | 2²⁵ | 64 米 |
| `1`（默认） | 1 米 | 2²⁴ | 128 米 |
| `2` | 2 米 | 2²³ | 256 米 |

切换后在后台重建体素场、网格和碰撞，完成后统一替换；摄像机、刚体位置及速度继续保留。range 的单元数量保持不变，实际覆盖米数随间隔同步变化，星球尺寸和全场边界不变。状态栏显示已发布的间隔、单元数和实际边长，重建期间另显示目标值。切换后端和 Reset 会保留选择。

原生查看器和命令行基准都支持 `--voxel-density`（也接受 `--density`），其值现在是 LOD0 的米制采样间隔；`--lod0-range` 是全局模式中 LOD0 的名义每边单元数。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --voxel-density 0.5 --lod0-range 256
.\build-windows-native\dist\voxel_world.exe --scheme grid --global --voxel-density 0.5 --lod0-range 64 --frames 1 --warmup 0 --bodies 0 --obj --out results-density
```

CLI 的 `settings.txt` 保存采样间隔、range 单元数、名义边长与半边长；OBJ 写入 `finest_spacing_m` 和 `lod0_cells_per_edge` 元数据。浏览器预览按实际米数显示，新打包脚本同时兼容旧版 50 米基准的 OBJ。

### SDF 采样线程

原生查看器和命令行都接受 `--sdf-threads N`。省略或填 `0` 时，使用 oneTBB 可用逻辑线程数的 75%（向下取整，范围 1–16）。显式设置正整数时，上限为 oneTBB 可用逻辑线程数。C++ 调用方可以通过 `World` 构造函数的最后一个参数传入相同设置。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain mars --clipmap off --invokers 64 --voxel-density 0.0625 --sdf-threads 8
.\build-windows-native\Release\voxel_world.exe --terrain mars --resident-dag-moves 1 --sdf-threads 8
```

Overview 的 `SDF build threads` 显示实时活跃数量、有效上限、自动或手动设置、可用逻辑线程数以及最近一次已发布构建的并发峰值。该上限包含发起构建的线程，覆盖同一块任务内的 SDF 采样、字段存储、网格与碰撞数据准备。

### 模型体素与地面寻路

#### 独立模型查看器

`VoxelModelViewer.exe` 可以检查内置树木、灌木、岩块，也可以用 **Open OBJ** 打开封闭网格。拖动鼠标环绕，滚轮改变距离。**Source mesh** 显示原网格，内置植被可以单独切换渲染 LOD 和风动。**Voxel surface** 显示 HashDAG 零等值面，**Voxel slice** 可以沿 X、Y、Z 轴移动切片，蓝色表示实心格，橙色表示表面格。

在 **Finest** 和 **Coarsest** 输入模型局部体素间隔（米），点击 **Apply** 后由后台重建。**Voxel LOD** 按二倍间隔选择档位。底栏显示实际间隔、砖块数、体素内存和预览三角形数。树、灌木的体素预览显示木质碰撞体，原网格视图可以查看完整叶片。查看器参数作用于当前预览。场景导入时可用 `--model-spacing` 和 `--model-coarsest-spacing` 设置相同参数。

```powershell
.\build-windows-native\Release\VoxelModelViewer.exe
.\build-windows-native\Release\VoxelModelViewer.exe .\examples\voxel-models\bridge.obj
.\build-windows-native\Release\VoxelModelViewer.exe --capture results-model-viewer
```

目前支持封闭的 Wavefront OBJ，单位为米，局部 +Z 朝上。三角面和凸多边形面可直接导入，凹面和非平面面先三角化。可以用 `examples/voxel-models/bridge.obj` 和 `doorway.obj` 测试上下层和门洞。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain mars --clipmap off --voxel-density 0.0625 --model-scene mars.vmodels
```

打开 Controls 页可查看按键。F5 导入，F6 在画面中心指向的地面摆放，F7 拾取实例，F8 移动选中实例，F9 旋转，F10 等比缩放，Delete 删除。按住 Ctrl 使用 F6 或 F8，可在相机前 5 m 摆放。按住 Shift 反向旋转或缩小。Ctrl+S 保存实例 ID、变换和资产路径，重新启动时用 `--model-scene` 加载。模型体素按需生成，源 OBJ 依然由场景文件引用。

模型以局部坐标下的 32³ 单元砖块存储，实例共享资产的同档 HashDAG 和提取网格。世界用相交地形块的最细间隔为整个实例选档，最细和最粗局部间隔由 `--model-spacing`（默认 0.0625 m）与 `--model-coarsest-spacing`（默认 0.25 m）设置。没有相交地形需求，或相交地形间隔大于 8 m 时，对应实例释放对体素的引用。最后一个引用释放后，下次使用该档时从源模型重建。模型和地形按同一批发布。查看器对靠近相机的模型复用 DX12 顶点页，仅在入驻、切换 LOD、变换或选中状态改变时上传。

模型体素覆盖不到已登记的实例时，穿过其包围盒的查询可以返回 `Unresolved`。`Hit::instance` 在命中时返回持久实例 ID，值为 0 表示地形。同距接触按地形优先、模型 ID 较小优先处理。薄墙和临界宽度通道需要以资产的最粗碰撞档验证。

F11 分两次拾取起终点，显示 30 m 内的区域寻路预览，F12 清除。地面导航从地形和模型的统一碰撞场提取多层可走面，用胶囊验证净空、台阶和移动段。每个 8×8 导航簇缓存边界通行信息和簇内路径，局部碰撞版次变化时复用未受影响的采样与边。未驻留或精度不足的区域会使无法确定的路线返回 `Pending`。

无窗口调用用世界坐标（米）传入起终点。`voxel_world` 会沿区域走廊请求地形和模型，并把路径写到 `navigation-path.csv`。状态保存在 `navigation.txt`，退出码 0、2、3 分别对应找到路径、等待数据、区域内无路。C++ 可以持有 `GroundNavigation` 重复查询同一区域并复用缓存。这一版的导航以明确给定的区域为范围，整颗星球的远距离路线仍需要跨区域门户图。

```powershell
.\build-windows-native\Release\voxel_world.exe --terrain mars --voxel-density 0.0625 --model-scene mars.vmodels --nav-from $startX $startY $startZ --nav-to $goalX $goalY $goalZ --out results-nav
```

### 生态星球

在 Terrain 下拉菜单中选择 `Ecology`。它与 Classic、Mars Craters 和 Volcanic Highlands 共用 6,371 km 半径，使用独立的高度、气候和实例规则。纬度和海拔影响温度，湿度随海拔降低并叠加种子决定的区域差异。地表以连续的温度、湿度和碎石比例混合色彩，形成草原、森林、雪地、荒漠和戈壁。Overview 显示当前位置的地貌、海拔、温度、相对湿度和实例数。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --clipmap off --voxel-density 0.5 --invokers 5
```

`Ctrl+1` 到 `Ctrl+5` 将当前 Invoker 和观察视角带到草原、森林、雪地、荒漠和戈壁的种子落点。生态有 22 类程序生成资产。草原里的银穗芒、羽扇豆和一枝黄花随成片群落出现，潮湿地带长有灯芯草和鸢尾。暖湿山脚可出现琥珀色槭树和垂柳，前者采用低展树冠，后者用多级下垂小枝塑造冠缘。树和灌木的近景有独立的叶片、松针和果实，叶缘、弯曲和中央叶脊由几何构成。根部到枝条使用连续变截面网格，树皮沟槽由几何与贴图共同表现。中远景用同一套分枝位置和透明叶簇控制三角形数。

开阔草原上灌木集中在少数斑块，连片草层覆盖斑块之间的空地。近地镜头额外加载以 20 m 瓦片划分的高密度草层，湿暖平缓地带近景约有 80 根草叶/平方米。草种的三档网格都由封闭的三维草叶组成，折弯叶身沿截面收尖，简化档减少叶片和截面数量。远处地表色块采用与植物布点一致的球面相位，保留大片银穗和紫花的颜色趋势。

DX12 计算着色器做视锥、距离剔除和近、中、远三档分桶，用 `ExecuteIndirect` 索引实例绘制。各物种的顶点、索引和枢轴共用 GPU 本地缓冲。高面数树木在 10–24 m 过渡到中档，蕨类和灌木在 5–13 m 过渡。高密度草层在 8–13 m、22–34 m 两个交叠带切换模型，各簇在约 30–74 m 内错开淡出。草叶法线随像素足迹逐步接近承载坡面的方向，地表保留草簇尺度的明暗。基础草簇最远约 305 m，随后由连续的地表草甸材质延伸到地平线。蕨类和灌木最远约 533 m，树木约 1,000 m，石块约 493 m。瓦片入驻与退场用约 2.1 秒的曲线，距离和 LOD 交界使用物体空间抖动过渡。

草浪由约 33 m 波长的行进阵风驱动，覆盖多簇草叶的波峰约以 7 m/s 向前推进。较短的阵风在同一风场里调制摆幅和侧摆。局部风向投影到星球切平面，草根保持原位，越靠近叶尖弯曲越明显。远处草甸材质共用世界坐标风场，并按像素覆盖范围逐步滤除过细的波纹。CPU 用双精度计算相机位置的风场相位，相机移动时阵风仍沿地面传播。每一档树木和灌木的叶片都沿树干、主枝、小枝、叶片四层枢轴继承风动。计算着色器为可见实例求球面风场，顶点着色器用枢轴表计算当前姿态、上一帧姿态和阴影姿态。可用 `--no-ecology-wind` 做静止对照。[分层风动参考](https://blog.playstation.com/?p=345372) · [枢轴动画参考](https://dev.epicgames.com/documentation/unreal-engine/pivot-painter-tool-2-0-in-unreal-engine)

Ecology 的 CSM 默认为每级 4096 × 4096。草地近处用沿阳光方向的六步屏幕空间探针解析细叶阴影，逐步交接到地表草冠覆盖率估算的遮光。交接同时考虑约 11–56 m 的距离带、像素覆盖范围和屏幕边缘，草丛离开近场时远处仍保留草冠遮光。树木、灌木和岩块使用 CSM 与远景距离代理，约 105–180 m 开始交接，到约 1,060 m 渐出。可用 `--shadow-resolution` 更改 CSM 分辨率，`--no-ecology-contact-shadows` 关闭近处细叶阴影，`--no-ecology-distance-shadows` 关闭远景树冠等代理。

树叶的 MIP 链保持透明裁切覆盖率，裁切边缘根据像素足迹平滑过滤。远处草叶的法线逐渐趋于当地上方向并提高粗糙度，减轻细叶高光闪烁。TAA 用植被自身的前后帧姿态做重投影，单独降低叶片像素的输出锐化。[草地渲染参考](https://gdcvault.com/play/1027033/)

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-ecology results-ecology-views --clipmap off --voxel-density 0.5 --lod0-range 64 --invokers 5
```

原生截图回放输出五种地貌、固定镜头的有风与静止运动向量，以及森林远影开关对照。 `ecology-views.csv` 包括气候值、GPU 间接参数中的三档实例数、远影代理数和 CSM 分辨率。压测可用 `--no-ecology-objects` 关闭生态实例，保留同一套生态地形和材质作对照。

`--capture-meadow <目录>` 输出近地截图、48 张等时间间隔的草浪帧、按物种统计的实例数量、接触阴影和 TAA 对照，以及 240 帧固定近地镜头的性能记录。`shadow-handoff`、`shadow-canopy-only` 和 `shadow-handoff-off` 使用同一固定视角，分别展示完整交接、仅保留草冠与常规场景阴影、关闭阴影的结果。

#### 雪山与峡谷

选择 `Ecology` 后，`Ctrl+6` 到峡谷谷底，`Ctrl+7` 到崖缘观景点，`Ctrl+8` 从云层上方看群峰。全球等面积候选区根据种子、板块边界及相对运动确定抬升位置，再生成不同走向、尺度和高度的山脊与切谷。观景点按落差、气候和相对位置从实生成的山系中选出。山脊、山麓和峡谷共用一套地形采样、体素 LOD 和碰撞查询。该星球的默认云层位于海拔 3.7–6.6 km，山腰地形云带接入现有体积云和投影。

植物和积雪材质共用随纬度、湿度变化的多年雪线。当前预设的雪线下限为 1,180 m，赤道附近约 5,000 m。温带案例在约 700 m 的谷地保留青绿地表，山上依次出现树林薄化、灌木与高山草、碎石坡和高处积雪。坡度与裸岩纹理调节各带边界。[地球雪线的纬度规律](https://pubs.usgs.gov/gip/70043848/lesson-4.pdf#page=3) · [树线与海拔带](https://data.usgs.gov/usnvc-explorer/unitDetails/1298955)

每片生成山地先采样抬升场并建立下坡排水图。水流沿坡降累积汇水面积，支沟沿同一图汇入主沟，沟槽的深度和宽度随汇水面积及坡度变化。截面烘焙到山体坐标系的压缩深度场，连续插值后直接写入 SDF。支脊、岩壁凸肩和较小的岩面起伏同样保留。[基于水文的地形生成](https://perso.liris.cnrs.fr/eric.galin/Articles/2013-river-networks.pdf) · [抬升与河流侵蚀](https://doi.org/10.1111/cgf.12820)

细沟沿下坡方向分段改变宽度、深度、间距和弯曲程度。粗体素会过滤低于该档采样能力的沟槽高程，体素块边界取相邻较粗档的采样。岩层色带和法线使用随高度变化的不规则地质分层，并按像素足迹过滤。岩块生成时检查足迹四周的坡面，按局部起伏埋入岩壁或碎石层。石块的根部混合坡面的土、碎石和积雪，较高处用同一地质材质的裸岩色。

生成时另存几何重建误差的最大值金字塔。自适应 HashDAG 使用块的覆盖范围查误差，自动给沟壑和陡坡增加必要的 1–512 m 档覆盖。以 Invoker 为数据源的选层也能读取同一误差，摄像机可按更远的视距取用该数据。Clipmap 查同一误差并按档调整山区视点窗口。Invoker 近场精度及 LOD0 范围继续取用户设置。发布山区替换网格时，GPU 在约 0.42 秒内用互补覆盖率切换新旧地形，主视图和 CSM 共用同一进度。重叠保留一代旧页，额外 GPU 顶点缓冲预算为 160 MiB。大批次超出预算时，整批网格直接发布。

山峰按各自种子方向生成副角峰。岩壁用四档不规则岩块接缝生成高差，裂隙和错台参与同一套 SDF、网格与碰撞采样。体素间隔变粗时逐渐滤掉较细的岩块，粗细网格接边使用同一套采样。

地表按草甸、碎石、裸岩和雪冰四层着色。纬度和湿度给出雪线，坡度、坡向和多尺度地表斑块决定雪、岩和植被在局部的分布。贴近雪线的背风陡壁有局部致密冰层，裂纹、气泡霜和掠射光改变冰面的颜色与粗糙度。远处按像素足迹过滤细纹，保留山体的岩层与裸岩色块。

谷雾以峡谷当地坐标计算，通过沿视线积分得到消光和散射。雾层贴着谷底和弯道变化，并受前方深度遮挡。可用 `--no-ecology-valley-fog` 查看关雾结果。`--capture-alpine` 生成谷底、崖缘、云上和岩壁近景，并保存地形剖面、按海拔统计的植被和碎石实例，以及雾开关对照。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-alpine results-ecology-alpine --clipmap off --invokers 1 --voxel-density 0.5 --lod0-range 64 --no-vsync
```

`--capture-alpine-cliff <目录>` 自动选择雪线附近的陡壁，保存近景截图、管线诊断、锚点处的网格间隔和相机到锚点的距离。可用 `--flight-resolution` 指定输出分辨率。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-alpine-cliff results-alpine-cliff --flight-resolution 1280x720 --clipmap off --invokers 1 --voxel-density 0.125 --lod0-range 128 --no-vsync
```

`--capture-alpine-flight <目录>` 记录连续飞行时的渲染帧时间、地形发布次数和重叠绘制的旧页数。


### LOD 范围

点击 `LOD ranges...`，填写 **LOD0 cells / edge**。默认 **128**，有效值为 32 至 4,194,304 的整数 2 的幂。这个值表示每条边的单元数，既不是米数，也不是半径。最小值对应一个 32³ 的存储块。

设 range 为 N，LOD0 间隔为 s 米，则 LOD k 的采样间隔为 `s × 2^k`，名义窗口边长为 `N × s × 2^k`，半边长是它的一半。例如：

| range=4096 | LOD0 间隔 | LOD0 名义边长 | LOD1 名义边长 |
| --- | --- | --- | --- |
| 0.125x | 0.125 米 | 512 米 | 1024 米 |
| 0.5x | 0.5 米 | 2048 米 | 4096 米 |
| 1x | 1 米 | 4096 米 | 8192 米 |
| 2x | 2 米 | 8192 米 | 16384 米 |

这是分辨率与覆盖的定义，不会预先密集分配 N³ 个体素：内层由更细的 LOD 占据，外层只保留相应的粗块，空区和实心区保持稀疏。每个 Invoker 有一组独立窗口。窗口按块滚动并保留滞回余量，实际驻留边界还会向块边界取整并进行 2:1 平衡，因此实际覆盖的单元数可能略多于 N，窗口米数也可能略大于名义边长。`K` 显示实际已发布窗口，`L` 显示实际地表 LOD；对话框显示各级名义间距和边长，以及 LOD0 的半边长。当窗口半边长足以从 Invoker 覆盖全场时，后续使用全场回退层。

全局 LOD 的砖块在每一级都保持 32³ 个单元，块宽随 LOD 放大，避免旧版远层只有每边 4 个单元导致的大量小块。`Planet::mayContainSurface` 使用保守的梯度界限判断可合并的纯空或实心区域，不仅检查角点；同一界限也用于字段采样前的常量认证。大范围依然有真实的开销：4096³ 是约 **687 亿个逻辑单元**，即使只有一张平面地表，每层也有约 **1678 万个地表单元**，再加网格、碰撞、多个 Invoker 与后台替换所需内存。默认值改为 128；大量 Invoker 的总开销仍需实测，4096 需要根据内存和加载时间评估。

连续移动时，查看器根据各 Invoker 和相机速度预测窗口位置，每批为每个源独立滚动一个窗口和一个轴，处理进出窗口的切片及 2:1 接缝。顶点着色、GPU 打包和 Bullet 碰撞体在后台准备，GPU 按帧上传完成后统一发布，旧数据保留到替换就绪。更改范围同时更新全场回退层，防止远端留在旧分辨率。状态栏 `LOD blocks 0/1/2/3/4+` 是已发布的块数；`LOD0 128 cells/edge (64 m side)` 表示 0.5 米间隔下的已发布范围，重建时显示目标单元数与米数。暂停模拟仍可更新地形。

`--capture-lod-ranges DIRECTORY` 验证当前 range → 两倍 range → 原 range，保存四张对照图和 `lod-range-validation.txt`；报告同时记录采样间隔、名义边长、含余量的窗口边长及块数。可以使用 `--lod0-range 64` 快速检查发布过程，也可配合 `--terrain mars`、`--voxel-density 0.5` 检查其他地形和间隔。CPU 集成测试覆盖六档间隔、4096 单元的换算、全场覆盖、稀疏合并、相邻 LOD 接缝、滚动预测、运行时切换以及刚体状态保留。

### 自适应 HashDAG

查看器的 **3D Clipmap** 按钮可在运行中切换。关闭后，Invoker 和摄像机直接驱动自适应八叉树细分。重叠区域采用较细的请求，远区保留粗层，相邻叶保持 2:1 过渡。切换时继续使用当前的渲染和碰撞数据，等新批次上传后一起发布，刚体和摄像机状态保留。

世界级 DAG 按内容合并相同的八叉树分支和叶字段。叶内以 2×2×2 样本为最小数据组，对样本和内部节点去重，保留浮点样本精度。RayCast、球体、胶囊和盒体 ShapeCast 从世界 DAG 遍历到叶字段，渲染仍使用同一批字段提取的网格。

按 **K** 查看已发布边界。Clipmap 模式显示窗口，HashDAG 模式显示实际驻留的叶 AABB，默认显示 LOD0，按 **Shift+K** 循环查看其他已驻留的层级。命令行可用 `--show-ranges` 启动时显示。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --clipmap off --voxel-density 0.0625 --lod0-range 64 --show-ranges
.\build-windows-native\dist\voxel_world.exe --compare-terrain --voxel-density 0.0625 --lod0-range 64 --frames 21 --queries 96 --stream-every 2 --bodies 0 --out results-hashdag
```

查看器和命令行默认开启 Clipmap。开启时 `--scheme dag` 使用 Clipmap 驱动的块内 HashDAG，关闭时启用世界级 HashDAG。命令行 `--compare-terrain` 对同一回放依次运行 Grid + 3D Clipmap、自适应 HashDAG。[模式对比和复跑参数](BENCHMARK.md#自适应-hashdag-与-grid--3d-clipmap)

更新时跨 LOD 复用世界格点，连续移动时按层保留粗块锚点。火星的自适应 HashDAG 对能证明远离表面的区域延迟求值，保留表面和接缝的精确距离。64 个 Invoker、0.0625 m 间距、LOD0 每边 128 个单元的压测中，初始加载单批 CPU 更新 P95 从 24.66 秒降到 4.36 秒。持续移动中的 LOD0 覆盖率单独记录。[实现细节、验证边界和压测命令](BENCHMARK.md#火星-64-个-invoker-的-hashdag-流式加载)

### 多 Invoker 加载与内存优化（2026-11-30）

这轮修改解决两个不同问题：增加到 64 个 Invoker 后，新增地点迟迟看不到 LOD0；持续加载时，采样、接缝、CPU 网格和 GPU 准备数据的耗时及内存过大。优化覆盖三个星球，共用的布局、接缝和网格路径对 Classic/Mars/Volcanic 都生效，地质采样缓存主要作用于 Mars/Volcanic。

#### 正确性约束与发布边界

- 所有配置的 Invoker 都持续移动，并以相同的采样间隔、range 和完整层级作为目标；选中或 attach 只控制摄像机，不决定谁能加载地形。
- 全局砖块仍是 32³ 单元、33³ 采样点；世界坐标和 CPU 网格顶点仍使用 double。没有以降低数量、缩小目标范围、修改噪声或放宽采样精度换取性能。
- 布局保留全场粗层回退，细粗邻接继续满足 2:1。逐批加载会暂缓部分区域的外层细化，但最终布局必须与相同源的全量构建一致。
- 后台任务只读已发布块，在新块中生成字段、网格和碰撞体。新一批 GPU 上传完成后，才一起发布布局、体素、碰撞、渲染页面和流式状态；旧一代保留到替换就绪。

#### 先让每个点拥有完整 LOD0，再补齐外层

原来的新增区域共用一次大批次发布屏障：即使某点已经采样完，也要等待全部新区域完成采样、接缝、碰撞和 GPU 准备，画面仍显示原来的两个点。现在 Viewer 启用 `World::setProgressiveStreaming(true)`，把逻辑请求分成多次可独立发布的构建。普通 World/CLI 默认仍使用完整同步语义。

每个演员保存独立的发布阶段；摄像机单独处理，避免 Invoker 数量增加后，原来的摄像机源索引被误认为某个新演员已经就绪。

| 阶段 | 当前批次的构建范围 | 何时推进 |
| --- | --- | --- |
| 0：排队 | 保留全局粗层覆盖，等待本点细化 | 每批按演员顺序选最多 4 个新点 |
| 1：完整 LOD0 | 启用设置的完整 LOD0 窗口、最外层回退窗口，由 2:1 平衡生成中间过渡 | 全体点都进入阶段 1 后，再安排外层细化 |
| 2：完整层级 | 启用该点全部 clipmap 窗口 | 对应批次上传并发布后完成 |

外层扩展预算根据上一批端到端 `updateMs` 调节：小于 2500 ms 时每批最多 4 点，小于 5000 ms 时最多 2 点，否则最多 1 点。已有区域同时继续滚动。阶段只在发布时推进，后台计算完成或开始上传都不能提前计为成功。数量不超过两个时保留原有的完整构建路径；增加数量保留已有演员的阶段，间隔改变重新规划，range 改变则保留已有中心并重新扩展外层。

**阶段 1 从第一次发布起就使用用户设置的完整 LOD0 range**。例如 1 米、range=128 仍是名义边长 128 米，并非先用 32 米小块冒充完成。小范围临时细块曾在持续移动测试中被演员跑出，因此未采用。预测时域使用 `clamp(0.70 + 上一批毫秒数 × 0.0015, 0.70, 30.0)` 秒，再由各级窗口限制前移量，为较慢的后台任务保留移动余量。

状态栏 `LOD0 ready` 检查演员**当前坐标实际拥有的已发布细块**；LOD 页的 `Full ranges published` 统计全部外层窗口已经发布的点数。两者分别回答“脚下是否有细网格”和“整个目标层级是否完成”，不能相互替代。实现见 [world.cpp](src/world.cpp)、[world.hpp](src/world.hpp) 和 [viewer.cpp](src/viewer.cpp)。

#### 减少每次 SDF 求值的工作

| 修改 | 原有成本 | 实现与保持结果一致的方法 |
| --- | --- | --- |
| 并行构建 | 固定 8 个线程，不能充分利用较多逻辑处理器 | TBB arena 使用 `clamp(default_concurrency() × 3 / 4, 1, 16)` 个工作线程；每块独立写入，主线程汇总 |
| 陨石坑候选索引 | 32³ 方向网格让每次采样检查较多无关坑 | 单独把候选索引细化到 128³；保守支持包围盒仍覆盖全部有效坑，候选按原顺序执行精确判断；噪声晶格仍为原来的 32³ |
| 噪声角点缓存 | 相邻采样反复计算相同晶格的八个哈希角点 | 每线程、每噪声层缓存八个 double 值；键包含晶格原点和唯一星球生成编号，切换预设、种子或重新创建同一种子时均不会误用旧值 |
| 程序化小坑参数缓存 | 同一瓦片内反复计算坑的随机参数 | 每线程缓存面种子、行列、分辨率对应的中心、半径、年龄和深度/坑沿系数；随采样方向变化的运算仍按原顺序执行 |

这些缓存保存确定的中间结果，不缓存近似高度，也不跳过噪声层。128³ 是候选索引的分辨率，不是增加体素场密度。实现见 [planet_geology.cpp](src/planet_geology.cpp)。

#### 复用块内部，只重建会受邻居影响的外壳

一个砖块的位置、采样间隔和内部 SDF 不变，仅邻居 LOD 改变时，需要重新插值的是边界采样与接缝。原流程仍对全部单元执行 Marching Cubes。现在为内部每行保存稀疏的 `InteriorMeshSpan`：行号、三角形起点和数量。重建时复用距六个面至少一层单元的内部三角形及单元分类，只重新计算一层单元厚度的外壳，再执行接缝贴合。内部无三角形的行无需保存空记录。

复用要求旧块与新块的 key、LOD、单元数及字段条件匹配，旧块还必须有有效的内部范围。旧块只读，新块复制数据；表面边界仍由新的单元分类生成。接缝清理退化三角形时，通过压缩前后的偏移表同步修正所有内部范围，防止下一轮从错误位置读取。VoxelField/HashDAG 可使用此路径；OpenVDB 的实时访问器有可变遍历状态，也被主线程碰撞查询使用，因此不跨线程读取该旧访问器。Mesh 后端没有可供这条路径复用的旧字段。Brick／Quant／TileQuant 也不走这条路径：它们 band 外只返回 `±band`，把旧采样复制进新块等于把带宽损失固化，因此 `priorStride` 只对 Grid 与 HashDAG 打开，三种窄带后端逐次按自己的采样重建。

另外做了三项不改变算法输出的接缝优化：

1. 一个不可变构建批次共用唯一 `samplingEpoch`，线程本地的 8192 项边界缓存可跨相邻砖块复用。键包含格点、请求层级和代次；每个新批次换代，独立调用 `buildChunk` 默认也分配隔离代次。调用方不得让不同布局、星球或密度共用同一代次。
2. 对齐的细粗接缝面只查询一次粗邻居；每个边界点仍按原有顺序执行投影和插值。
3. 粗单元轮廓直接用栈上八个采样值调用共用的 `triangulateCell`，取消临时 Chunk、字段和网格容器；沿用同一 Marching Cubes 表、插值、绕序和退化阈值。只有首次遇到表面单元时才为网格预留空间。

实现见 [terrain.cpp](src/terrain.cpp) 和 [terrain.hpp](src/terrain.hpp)。`BuildStats::reusedTriangles` 记录实际复用数量，不能只凭总耗时判断是否命中复用。

#### 无损索引 CPU 网格，减少长期驻留与新旧代共存成本

原 CPU 存储为每个三角形保存三个 double 顶点，同一顶点在相邻三角形中反复出现。现在在网格和接缝完成后、准备碰撞前调用 `Chunk::indexMesh()`，将其转为 double 顶点池及每三角形三个 `uint32_t` 索引。

- 只合并 **24 字节完全相同**的 Vec；按完整位模式哈希和比较，连正负零的差异也保留，不量化、不焊接近似点、不改变三角形顺序。
- 使用线程本地的开放寻址哈希表复用临时空间，避免每个顶点一个堆节点；表容量至少为三角形数的 6 倍，最多三个候选顶点对应不超过 0.5 的负载率。
- 少于 64 个三角形，或索引后不能比原容量至少节省约 10% 时，保留直接三角形存储。转换成功后紧缩最终容器并释放原三角形数组。
- `Chunk::mesh` 用于可变构建阶段。读取已发布网格应使用 `triangleCount()`、`meshEmpty()`、`triangleAt()` 或 `triangles()`，不能把 `mesh.empty()` 当作无几何。渲染打包、BVH/碰撞准备、OBJ 导出和后续内部复用均通过统一接口读取。
- `meshMemoryBytes()` 统计两种形式，字段统计包含内部范围元数据；哈希临时空间和分配器开销仍应通过进程指标观察。

这是 **CPU 存储优化**。GPU 页面目前仍打包为逐顶点数据，没有将此结果宣称为 GPU 索引绘制优化。构建转换时也会短暂同时存在原网格、索引结果和哈希表，因此驻留下降不等于瞬时峰值同比下降。

#### 按保守行星遮挡控制 GPU 页面驻留

CPU 继续保留所有已加载区域的字段、网格和碰撞。GPU 准备阶段先生成页面的保守边界与三角形数量，仅对可能可见或可能投影到附近地面的页面进行顶点着色、打包及上传，省掉星球背面的重复准备和显存驻留。

遮挡判断使用半径 `planetRadius + 最低地形高度` 的内接球，保证球体完全位于地表内部。页面包围盒转成带余量的包围球，只有它完全位于内接球的遮挡锥内，且整体位于可能的近交点之后，才可排除；大型全局页面、相机在内球附近等不确定情况保守保留。启用阴影时，还保留阴影距离加两倍地形高差以内的潜在投射体，避免把地平线外能投影过来的地形剔除。实现见 [terrain_visibility.hpp](src/terrain_visibility.hpp)。

相机跳到另一个 Invoker 后，绘制前直接从**已发布 CPU 几何**恢复需要的 GPU 页面，无需等下一轮字段重建。活跃页面驻留集合与后台准备元数据分离；`setResidentTerrainPage` 不会发布另一批待替换页面。统一 `drawTerrain` 包装正常渲染和截图路径，同时区分专用测试平面与世界分页地形，避免精度/材质测试的自定义网格被世界页面覆盖。实现见 [viewer.cpp](src/viewer.cpp)、[dx12_renderer.cpp](src/dx12_renderer.cpp) 和 [viewer_surfaces.inl](src/viewer_surfaces.inl)。恢复时仍有真实的打包、上传成本，本轮没有实现跨星球瞬移零开销。

#### 耗时分解与剩余瓶颈

`WorldStats` 在原有选择、采样、存储、网格和发布耗时外，增加旧块回收 `retireMs`、构建墙钟时间 `buildMs`、渲染准备 `prepareMs`。`load-publications.csv` 记录每次发布的中心/完整范围进度、构建/删除块数、端到端更新、选择、采样/网格/存储的 CPU 时间、碰撞发布及复用三角形数量。并行阶段的各块 CPU 时间是求和，不能直接相加作为墙钟时间，也不能把进程工作集与各地形估算相加。

这些方法减少了重复计算、重复顶点和不可见 GPU 数据，但没有消除全体区域的 CPU 字段、网格和碰撞驻留。更多 Invoker、更大的 range、更密的间隔仍会增加总数据量。64 点完整层级的长时压力验证尚未完成；本轮没有通过永久限制加载点数来规避成本。后续需分别评估新旧代峰值、GPU 顶点索引、字段窄带及表面活跃区存储，且保留插值、接缝、碰撞所需距离值。曾试验的平坦布局查询索引未取得端到端收益，未保留在最终实现中。

### 存储后端与内存成本

以下为 **2026-11-27、引入无损索引网格前的历史对照**：Mars、种子 42、2 个演员 Invoker 加 1 个摄像机源、1 米间隔、range=256、无刚体；CLI 只测初始构建的 CPU 地形驻留估算，不含 GPU 顶点、后台重建峰值和分配器额外开销。三个后端使用相同的采样值、布局和网格。这张表尚未以新版重新测量，不代表当前索引网格的内存。

| 后端 | 字段 MiB | CPU 网格 MiB | CPU 地形合计 MiB |
| --- | ---: | ---: | ---: |
| Grid | 1149.8 | 995.5 | 2169.3 |
| HashDAG | 2553.2 | 995.5 | 3572.7 |
| OpenVDB | 1846.7 | 995.5 | 2866.2 |

当前 `HashDag` 只在单个块内部按 float 的完整位模式去重，连续距离值重复较少时节点索引会增加开销；OpenVDB 也是每块单独建树并写入完整采样数组，尚未做窄带存储。整块均匀区域已经由所有后端共用的 `Constant` 表示，因此单纯切换到 DAG/VDB 不会再次省掉这些块。CPU 三角形数组、GPU 顶点和上传准备数据不受存储后端切换影响。这个对照不能作为 256 个区域完整驻留的性能结论。

2026-12-14 新增的三种窄带后端走的是另一条路线：只在 band 内留值。同一台机器上 `voxel_world --scheme all --frames 20 --warmup 2 --queries 4 --bodies 1 --invokers 1`（17³ 球面 SDF、单块地形）的 peak collision 分别为 brick 2.17、quant 3.43、tilequant 2.39 MiB，对照 grid 4.48、dag 5.95、vdb 8.69 MiB；七种后端的射线与形状查询 `mismatches` 都是 0，与 Grid 的 paired 误差一致（ray 0.001 m、sphere／capsule 0.041 m、box 0.037 m）。band 内实测最大误差 3.0e-5（Quant／TileQuant），Brick 为 0，符号翻转与零值翻转均为 0。注意这是单块小场景，不是 range=256 的大场景对照；调色板 append-only，跨帧和跨 LOD 代重建会继续追加 payload，所以长时运行的 `quant`／`tilequant` 内存高于首次构建（同一命令只跑 4 帧时为 1.46／1.22 MiB）。

历史版本先在网格和接缝生成结束后释放三角形数组扩容时保留的空余容量，同场景 CPU 网格从 1242.3 MiB 降到 995.5 MiB。当时只减少了未使用容量；2026-11-30 又增加了上述无损顶点索引，当前结果见后面的加载优化实测。

在同一历史 Grid 小场景中，range=32/128/256 的 CPU 地形合计分别约为 444.5/985.1/2169.3 MiB；默认从 256 改成 128 能减轻负载，但当时 range=32 的 256 点测试仍超过 24 GiB。当前已减少 CPU 重复顶点并按遮挡控制 GPU 驻留，仍需控制构建与旧新数据并存的峰值，再评估表面活跃单元及邻域的稀疏存储。窄带化需保留表面插值、接缝和碰撞所需的距离值，不能简单截断远层 SDF。

可用 `voxel_world --scheme grid --global --terrain mars --invokers 2 --lod0-range 256 --frames 1 --warmup 0 --bodies 0 --queries 1 --out results-backend-grid` 重放；将 `--scheme` 改为 `dag`、`vdb` 或新增的 `brick`／`quant`／`tilequant`／`tileadaptive` 并使用独立输出目录，读取 `streaming.csv` 中的 `peak_field_bytes`、`peak_mesh_bytes` 与 `peak_resident_bytes`。`--scheme all` 会依次跑完八个后端并打印逐项对照。

#### 后端内存基准（--memory-test）

`--memory-test` 只做一件事：在一个全新的星球上按指定 Invoker 数构一次地形，报出存储占了多少、内容去重省了多少。它和 `--resident-casts` 的区别是不跑帧、不查询、不建刚体。

- `--memory-kind voxel` 只构采样存储：跳过 Marching Cubes 和碰撞代理，因此大 Invoker 数量能塞进内存，量到的也正是各后端的差异所在。`mesh` 只统计网格，`both`（默认）两者都算。
- `--memory-kind mesh` 只统计 Marching Cubes 输出（顶点索引 + 三角形），与后端无关，用来核对每三角形字节数。
- `--memory-invokers N` 指定 Invoker 数，位置与查看器出生点一致（`initialInvokerDirection`），不是随机撒点。
- 去重率 = `1 - 唯一 payload / 引用次数`。HashDAG 统计唯一字段与分支（`fieldCount` / `branchCount` 对 `fieldReferences` / `branchReferences`，索引按内容哈希合并），TileQuant／Quant 统计调色板里唯一瓦片砖对构建引用次数。`--scheme tileadaptive` 额外打印叶子阶梯分布（half 的 stride4／stride2／exact／split、plate 的 stride2／stride1、node 数），`--tileadaptive-tolerance` 决定粗 leaf 允许的偏差（单位：格）。

```powershell
# 唯一能在 32 GB 机器上真跑完的 1000 个 Invoker：TileQuant、0.25 m
voxel_world --memory-test --scheme tilequant --memory-kind voxel --memory-invokers 1000 `
  --voxel-density 0.25 --lod0-range 32 --terrain mars --out out\cast-bench\memtest-0.25-tq-n1000

# 0.0625 m 的 TileQuant 1000 个要约 36 GiB，实测到 256 个再线性外推
voxel_world --memory-test --scheme tilequant --memory-kind voxel --memory-invokers 256 `
  --voxel-density 0.0625 --lod0-range 128 --terrain mars --out out\cast-bench\memtest-0.0625-tq-n256

# HashDAG 1000 个在 0.0625 m 要约 66 GiB、在 0.25 m 要约 37 GiB，同样阶梯测再外推
voxel_world --memory-test --scheme dag --memory-kind voxel --memory-invokers 320 `
  --voxel-density 0.0625 --lod0-range 128 --terrain mars --out out\cast-bench\memtest-0.0625-dag-n320
voxel_world --memory-test --scheme dag --memory-kind voxel --memory-invokers 448 `
  --voxel-density 0.25 --lod0-range 32 --terrain mars --out out\cast-bench\memtest-0.25-dag-n448

# 只看体素 + 网格的完整口径（Invoker 数要小，否则网格会先顶满）
voxel_world --memory-test --scheme dag,tilequant --memory-kind both --memory-invokers 32 `
  --voxel-density 0.25 --lod0-range 32 --terrain mars --out out\cast-bench\memtest-both-n32
```

`memory-test.csv` 每行一个后端：`chunks`／`lod0_chunks`、`voxel_chunk_bytes`（各块字段合计，HashDAG 已按唯一 payload 计）、`voxel_shared_bytes`（世界级调色板，只计一次）、`dag_index_bytes`、`row_bytes`（窄带行掩码 `chunk.rows` 容量，只在建网格时才会展开成 cells²，`--memory-kind voxel` 下几乎为 0）、`voxel_bytes`、`voxel_bytes_per_chunk`、`unique_payloads`／`payload_references`／`payload_dedup_pct`、`dag_branches`／`dag_branch_references`／`dag_branch_dedup_pct`、`mesh_bytes`／`triangles`／`vertices`／`mesh_bytes_per_triangle`、`build_ms`，以及进程 `working_set`／`peak_working_set`／`private`。批量脚本 `out\run-memtest.ps1` 会把几组阶梯串起来顺序跑，每组的退出码与耗时追加到 `out\cast-bench\memtest-progress.txt`。

Mars、种子 42、`--lod0-range` 按间距取 128（0.0625 m）或 32（0.25 m）使 LOD0 边长都是 8 m，`--memory-kind voxel`，每行独立进程。去重率指内容去重：HashDAG 为唯一字段／分支对引用次数，TileQuant 为调色板唯一砖对构建引用次数。

| 后端 | 间距 | Invoker | 采样存储 MiB | 块内 MiB | 共享 MiB | MiB/Invoker | 去重率 | 构建 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| HashDAG | 0.0625 m | 320 | 21535.4 | 21501.8 | 33.5 | 67.3 | 22.3%（分支 11.2%） | 21.9 min |
| HashDAG | 0.25 m | 448 | 16885.5 | 16865.3 | 20.2 | 37.7 | 32.0%（分支 17.3%） | 15.9 min |
| TileQuant | 0.0625 m | 256 | 9322.4 | 2276.5 | 7045.9 | 36.4 | 60.9% | 57.9 min |
| TileQuant | 0.25 m | **1000** | 16233.7 | 3355.2 | 12878.5 | 16.2 | 61.1% | 79.5 min |

| 1000 个 Invoker 的推算 | 采样存储 | 进程峰值 | 结论 |
| --- | ---: | ---: | --- |
| HashDAG，0.0625 m | ≈ 66 GiB（320 个实测 21.0 GiB 线性外推） | — | 32 GB 机器装不下 |
| HashDAG，0.25 m | ≈ 37 GiB（448 个实测 16.5 GiB 外推） | — | 装不下 |
| TileQuant，0.0625 m | ≈ 36 GiB（256 个实测 9.1 GiB 外推） | — | 装不下 |
| TileQuant，0.25 m | 15.9 GiB（**实测**） | 21.0 GiB | 唯一跑得完的组合 |

三点值得记住。第一，两个后端的每 Invoker 成本在 32→1000 之间基本不变（HashDAG 0.0625 m 是 69.1→67.3 MiB，TileQuant 0.25 m 是 17.7→16.2 MiB），说明这些窗口几乎不重叠，线性外推可信；实测峰值比稳态高 3 GiB 左右，是构建期新旧块并存。第二，去重率不随 Invoker 数上升：HashDAG 反而从 23.6% 掉到 22.3%（0.0625 m），TileQuant 稳定在 61%，即这套地形在 8 m LOD0 窗口下本来就没什么可复用的内容，省内存靠的是编码密度而不是重叠。第三，0.125 m 按 0.25 与 0.0625 之间插值约 24～26 MiB/Invoker，1000 个约 24 GiB、峰值接近 30 GiB，已贴着这台机器的上限，所以没有实跑，需要时报数按外推写。

原始数据在 `out\cast-bench\memtest-0.0625-dag-n320\`、`memtest-0.25-dag-n448\`、`memtest-0.0625-tq-n256\`、`memtest-0.25-tq-n1000\`，各自的 `memory-test.csv` 与 `run.log` 保留完整列，退出码与耗时见 `out\cast-bench\memtest-progress.txt`。

#### Sweep 测试（--sweep-test / --sweep-stress）

`--sweep-test` 把同一批 ShapeCast 同时发给 mesh 后端和指定的场后端，只比较三件事：同一批 sweep 的耗时比、两者状态不一致的条数（contact/miss/unresolved）、以及配对命中时两个接触点的间距。它不跑自检里的一致性约束，也不写 `streaming.csv`，就是一份“这两个后端在同样地形、同样形状下答得一样快吗、答案差多少”的对照。

- 两个布局分开测。`3D clipmap`（每个 Invoker 一套窗口）与 `global adaptive streaming`（全部 LOD0 窗口共用一棵树）是两套完全不同的加载与查询成本，所以默认两种布局各跑一遍；`--global` 只跑全局自适应，`--clipmap on|off` 只跑 clipmap。HashDAG 与 TileAdaptive 只存在于全局布局，clipmap 那一遍会跳过它们并在日志里标注，不会把同一次测量换个标签重复报。
- 输出文件名带布局后缀：`sweep-test-<backend>-clipmap.csv`、`sweep-test-<backend>-global.csv`，同一个后端跨布局可以直接对表。
- 统计口径与 `--memory-test` 一致：体素 = 各 chunk 字段 + 世界级调色板（或 HashDAG 载荷与索引），射线分组用的 `rows` 单独计；**渲染三角面**为各 chunk `meshMemoryBytes()` 之和（索引化顶点 + 索引），同时给出三角面数与每面字节数；**碰撞三角面**为 `world.physics.terrainBytes()`（物理侧三角形汤 + BVH，mesh 与场后端同一个口径），两者各自报 MiB 并给出 `render + collision` 合计。
- 每次测量还会打印**逐级 LOD 的 chunk 个数**（`by LOD: 0=… 1=…`，只列有内容的层级），可以直接看出两种布局在各级窗口上的块数差异。每次运行的头行都标明 `terrain <mars|volcanic|…>`、`spacing` 与布局，并且把开关写成 `layout 3D clipmap (global=0)` / `layout global adaptive streaming (global=1)`，日志不必再猜是哪种模式。
- `build phases` 行给出这次构建的时间去向（`World::update` 自己的计时器）：`sample` 程序化 SDF 采样、`storage` 编码成该后端的表示、`mesh` Marching Cubes + 索引打包、`physics` 发布阶段激活碰撞对象，最后是墙钟 `wall`。前四项是**各 worker 累加**，并行重叠时会大于墙钟。注意 mesh 的三角形拷贝与 BVH 建树发生在 `Physics::prepareTerrain` 里（worker 内），计入 `wall` 但不单列计数器，所以它体现为 mesh 与体素后端 `wall` 的差值，而不是 `physics` 那一列。
- mesh 后端**同样从 SDF 生成**，只是不保留采样：`Method::Mesh` 把 65³ 个样本放在 worker 的 scratch 缓冲里、包一层 `Dense` 喂给 Marching Cubes，出完三角形就 `chunk->field.reset()`（`terrain.cpp:1162`），并传 `indexField=false` 跳过窄带 row mask 与 interior 索引。于是它 `voxel`/`rows` 都是 0、`storage` 只是一次 vector 拷贝、MC 也不用穿过 tag→palette 解码，这是它 `build` 往往比 TileQuant 短的原因；代价全部落在碰撞侧（三角形汤 + BVH，见 `collision` 那栏）。换句话说：mesh 拿内存换时间，体素后端拿时间换内存。
- Invoker 沿大圆匀速 1.5 m/frame 前进，地形按 `--stream-every`（默认 6）帧刷新；`--shapes-per-invoker` 控制每个 Invoker 每帧的形状数，默认 2。

```powershell
# Sweep test：所有场后端 vs mesh，3D clipmap 与全局自适应各一遍
voxel_world --sweep-test --out out\sweep-volcanic-test

# 只跑 3D clipmap（或只跑全局自适应），并收窄到两个后端
voxel_world --sweep-test --clipmap on --scheme grid,quant --out out\sweep-clipmap
voxel_world --sweep-test --global --scheme dag,tilequant --out out\sweep-global

# 单后端单独测量（不建 mesh 参照、不做配对），只统计该后端自己的 sweep
voxel_world --sweep-test --sweep-backend tilequant --out out\sweep-tq-only

# Sweep stress：大尺寸倾斜胶囊，三档边界场景（tilted / grazing / cross_chunk）
voxel_world --sweep-stress --scheme grid --out out\sweep-volcanic-stress

# 复现 Viewer 里 G/S 的默认参数（火星、0.0625 m、32 个 Invoker、2 形状、1 帧、warmup 6）
voxel_world --sweep-test --terrain mars --voxel-density 0.0625 --invokers 32 `
  --shapes-per-invoker 2 --frames 1 --warmup 6 --lod0-range 64 --out out\sweep-viewer
```

未显式指定的项回落到 sweep 默认值：`--terrain volcanic`、`--voxel-density 0.5`、`--invokers 500`、`--shapes-per-invoker 2`、`--frames 1`，`--warmup` 保持 6、`--stream-every` 保持 6、`--lod0-range` 保持 128；命令行给了什么就用什么。`--sweep-backend <名字|序号>` 只测一个后端，`--scheme` 收窄候选集合，mesh 始终是参照而不是候选。

Viewer 里的两个按钮走同一套流程：`G` 是 sweep test，`S` 是 sweep stress（按钮 `Sweep [G]` / `Sweep stress [S]`）。默认**火星（Mars Craters）**、`0.0625 m` 边长、32 个 Invoker、LOD0 64；布局跟随窗口上的 `3D Clipmap` 开关——开着（默认）跑 clipmap，关掉则跑全局自适应，并把这一遍降到 `1 m` / LOD0 32：全局布局是整颗星球一棵树，块数按 `1/spacing²` 涨，0.0625 m 会到百 GiB 级（实测 0.5 m / 64 已需 2.6 GiB、单后端 86 s），所以页脚和报告里都会标出实际使用的地形与边长。对比在后台线程构建自己的两个世界，完成后自动跳到接触点间距最大的那个 cast，左/右方向键在所有 cast 间切换，`1`–`8` 换后端会立即重测；CSV 与命令行同名为 `sweep-test-<backend>-<clipmap|global>.csv`，stress 落在 `results\sweep-stress\sweep-stress-<backend>-<clipmap|global>.csv`。

### LOD 滚动实测

以下是旧版 50 米基准的历史测量，不能用作当前米制网格的性能结果。Windows Release 下使用 VoxelField、`0.125×`（旧版 6.25 米）、512 米 LOD0 半径与逐级翻倍的范围。两名 Invoker 和跟随摄像机按同一路径连续移动 22 秒。LOD 更新耗时从提交后台请求计至体素与碰撞块发布，峰值只统计实际重建了分块的批次。

| 22 秒连续移动 | 单批耗时峰值 | 单批重建块数峰值 | 任一 Invoker 缺少已发布 LOD0 的采样帧 |
| --- | ---: | ---: | ---: |
| 滚动修复前 | 4,764 ms | 11,442 | 164 / 712 |
| 单轴切片滚动与局部合并 | 156 ms | 2,291 | 0 / 710 |

同配置的 DX12 Viewer 实测包含从轨道视角切到地表，单批峰值为 224 ms，两名 Invoker 在 1,823 帧内均处于已发布的 LOD0。首次构建、密度切换和视角跃迁的覆盖变化量与连续小步滚动不同。

### 在 Windows 上重新构建

安装 Visual Studio 2022 或 2026，选择「使用 C++ 的桌面开发」、Windows SDK 和 CMake。在项目根目录的 PowerShell 中运行构建脚本。首次构建会下载并校验依赖源码，准备 Debug 和 Release 各自链接的库，并生成 Win64 Visual Studio 解决方案。脚本默认编译 Release。添加 `-Test` 会对所选配置执行本机 CTest。 [Visual Studio C++ 安装说明](https://learn.microsoft.com/en-us/cpp/build/vscpp-step-0-installation)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1
.\build-windows-native\dist\VoxelWorldViewer.exe
.\build-windows-native\dist\voxel_world.exe --scheme all --out results-windows
```

要构建 Debug 并生成 PDB，运行下面的命令。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1 -Configuration Debug -Test
```

在 Visual Studio 中打开 `build-windows-native` 下的 `VoxelWorld.sln` 或 `VoxelWorld.slnx`，选择 **Debug | x64**，确认启动项目为 **VoxelWorldViewer**，按 **F5**。调试命令行基准时，把 **voxel_world** 设为启动项目，可在项目的调试属性中填入 `--self-test`。打包后的 Debug 可执行文件和 PDB 位于 `build-windows-native\dist-debug`，Release 仍输出到 `build-windows-native\dist`。

`--self-test` 用局部地形验证异步密度切换、RayCast、ShapeCast 和刚体状态。Release 的 CTest 还会运行 `--self-test-global`，验证五档密度的全星球覆盖、远端碰撞、各级范围翻倍、各源独立滚动与全量重建的布局一致性、LOD 接缝和全局切换。如需在 Debug 中复查这些耗时场景，可以直接向 `voxel_world.exe` 传入 `--self-test-global`。Viewer 的 `--capture-dir` 还会验证 Invoker 数量变更、相机接管、移动与脱离后回归，并保存 `invoker-control.bmp`。

`voxel_clipmap_distribution.exe 256 256` 单独验证 256 个全球 Invoker、256 单元 range：运行时增加数量后的布局必须与全量重建一致，每个落点实际生成的细网格必须能接地，所有点同时离开旧窗口后也必须在同批恢复 LOD0，并与统一平衡后的全量布局一致。它逐点生成接地网格，不常驻全星球的全部字段和 GPU 顶点。Release 的 CTest 使用 `16 64` 快速执行同一组回归。

`voxel_invoker_streaming.exe 6 64` 验证真实 World 的分批构建与发布：从两点增加数量，全程不 attach，所有点每批移动，检查上传屏障之前状态不提前变化、各点实际 LOD0 网格与碰撞、LOD0 范围从第一批就满足设置、各级窗口及平衡布局与全量重建一致。Release 的 CTest 包含此项。可传入 `64 128 --centers-only` 单独测试 64 点 LOD0 区域驻留；这个选项不验证所有外层 LOD 窗口驻留。

`voxel_terrain_sampling [OUTPUT.bin]` 输出三个星球、两种种子及种子切回场景共 2122416 组 SDF、地表高度、法线和材质值，可用二进制文件检查优化前后完全一致。`voxel_terrain_mesh_reuse` 对三个星球、三档间隔的 72 个接缝块，逐点比较完整重建与内部复用的字段、三角形、单元分类和碰撞边界。两项均纳入 CTest。

网格测试同时覆盖索引存储的逐字节还原及从索引网格复用内部三角形。可在独立构建目录以 `-DVOXEL_ENABLE_ASAN=ON` 配置 AddressSanitizer（MSVC 使用 Release），检查项目代码的堆访问；预编译第三方库未插桩，MSVC 下关闭与这些库 ABI 不匹配的 STL 容器注解。

Viewer 的 `--capture-clipmaps DIRECTORY --invokers 8 --lod0-range 64` 验证增加数量后对象在数据等待期间继续巡航、实际网格接地及各层三角形数量，保存 `clipmaps.csv` 和多处统一高度的 LOD 着色/线框俯视图。它会完整生成和上传请求的全部区域；大数量检查可先使用上述 CPU 验证程序。

`--capture-clipmap-loading DIRECTORY --invokers N` 保留切换到 Mars、增加数量、依次跟随 8/9/12 的画面回放，所有 N 个源都以完整 LOD 为目标，按上述流式阶段逐批发布，不由 attach 决定加载资格。它只检查所查看的目标，不替代全体同时移动的性能测试。

`--capture-invoker-stress DIRECTORY --invokers 256` 全程不 attach：先确认新加入且没有细网格的 256 个点都持续移动，再统一预热全部区域，随后按正常帧累积模拟 600 个 tick（10 秒模拟时间），每个 tick 检查 256 个点都实际推进，每次请求检查 256 个完整 LOD 源加一个摄像机源。预热后的计时段持续滚动更新地形；`stress-frames.csv` 分别记录帧耗时、tick 耗时、移动数量、数据覆盖、构建数量和更新耗时，`stress-validation.txt` 记录预热、移动、末尾排空、内存和耗时分位数。预热只在该基准入口统一暂停全体，不是正常运行的逐点等待策略；低帧率时沿用查看器的 0.1 秒帧时间上限，报告同时给出模拟时间和实际时间。

`--capture-invoker-contract DIRECTORY --invokers 256` 快速检查同一套查看器逻辑：不 attach、在新区域细网格尚未就绪时推进全体 60 个 tick，输出 `stress-contract.txt` 和逐个源的 `stress-sources.csv`，检查实际数量、所有点移动、每个请求的最小 LOD 均为 0，随后退出。这个入口不做全量地形预热，不能当作完整性能验证；完整压力入口也会先保存这些文件，只有完成预热和持续移动后才生成 `stress-validation.txt`。压力测试要求巡航速度大于 0。

压力入口保留指定的间隔、range、速度及渲染参数，不自动降低负载。例如 `--capture-invoker-stress results-stress --invokers 256 --lod0-range 32` 使用较小覆盖范围发起 256 点完整数据压测；默认 range=128，range=256 是另一种显著更重的配置，应分开记录，不把 range=32 或仅少数区域驻留的结果作为默认范围的性能结论。全量预热超出机器资源时不算验证通过。`--capture-invokers` 的 10000 状态测试仍不属于全量地形压力测试。

压力入口使用不 attach 的近地自由相机；预热会排空全部渐进批次，直到完整范围和当前坐标的细块均就绪。`stress-progress.csv` 另有 `full_ranges` 列；首次全点中心就绪及最终快照会逐点验证实际细网格和碰撞，保存 `center-meshes.csv`，并从独立相机拍摄 8、9、12、32、64 号线框图。`--capture-invoker-moving-load DIRECTORY` 使用相同检查，但预热阶段也按正常帧的模拟时间推进全体演员，可复查边移动边首次加载的情况。两种入口都不会通过 attach 触发源的准入。

运行后用 `python scripts/validate-invoker-streaming.py DIRECTORY` 检查完整报告、逐点网格与碰撞、完整范围数量、600 tick 内全体移动及细块覆盖。缺少最终报告、只有请求或只有中心驻留均不能通过。完整驻留仍需要相应资源，流式发布没有消除总数据量。

`--lod0-only` 是单独的有界检查：要求已保存全体实际细网格/碰撞验证，并在所有点就绪后连续观测至少 60 秒，期间每次采样全体移动且全部拥有 LOD0；它不认证所有外层 LOD 驻留。2026-11-30 优化前的 Mars、64 点、1 米间隔、range=128，不 attach、从首次加载起持续移动：162.5 秒时 LOD0 达到 64/64，此后 376 秒的 406 次观测保持 64/64，逐点接地误差最大 0.00990 米。该次进程在外层窗口 35/64 处中断，没有完整压力报告，不算完整外层驻留压测通过。

#### 优化的正确性如何验证

| 检查 | 覆盖内容 | 本次结果与适用范围 |
| --- | --- | --- |
| 采样二进制对照 | 3 个预设，种子顺序 42 → 9001 → 42，8 个地点，6 种采样尺度，每处 17³ 点；同时输出 float SDF 和 double 高度、法线、材质 | 共 2,122,416 组，与保留原采样实现、使用同一测试程序的参考构建逐字节一致；覆盖缓存切换与多尺度，不代表穷举整个星球 |
| 接缝与内部复用 | 3 个预设 × 3 档间隔 × 4 个过渡砖 × 2 种字段后端，共 72 例 | 完整重建与内部复用的三角形字节、字段值、单元分类、碰撞边界一致；索引还原及下一轮从索引网格复用均通过 |
| 接缝优化前后对照 | 对上述完整重建网格输出二进制，比较面级邻居查询、栈上粗单元、共享缓存代次和索引复用前后 | 72 例参考输出一致；不是只比较三角形总数 |
| 发布集成 | 从 2 点增加数量，全程不 attach，每批移动，检查发布前后状态、完整 LOD0 边长、实际细网格/碰撞、最终布局 | `voxel_invoker_streaming 6 64` 通过；上传屏障未完成不能推进状态 |
| 完整回归 | 采样、网格复用、物理自测、分布布局、流式发布、全局地形、GPU 精度、材质图集 | VS2022 Release 的 8 项测试分别经保护脚本运行，均返回 0 |
| 内存访问检查 | 索引网格与复用、物理自测、4 点流式发布 | 独立 ASan Release 构建均返回 0，未报告内存访问错误；不等于全部程序及驱动不存在问题 |

同机同编译配置的参考与优化构建，采样输出 SHA-256 为 `FC9D780E89009C6C3DD272FB0D8FF2547E6096CCAA204C2C7B253A8DCD66B372`，72 例网格输出为 `FC145E4221AF8639DC54C7EDC51B922C8261C59F6E4693CA50715276630A5CA0`。它们用于记录这次精确对照；跨编译器、指令集或浮点编译选项比较时，应重新生成同条件参考。`voxel_terrain_sampling OUTPUT.bin` 与 `voxel_terrain_mesh_reuse OUTPUT.bin` 可以生成对应文件，再用 `Get-FileHash -Algorithm SHA256` 比较。测试不自带原版本可执行文件。

MSVC ASan 在正常依赖配置上添加 `-DVOXEL_ENABLE_ASAN=ON`，使用独立构建目录和 Release；生成配置包含 `/fsanitize=address /Zi` 与 `/INCREMENTAL:NO /DEBUG`。为匹配未插桩的 Bullet/TBB/OpenVDB，关闭 STL vector/string 容器注解，堆访问检查仍开启。第三方库内部并未因此完成插桩。此前系统蓝屏的根因尚未定位，不能据这些通过项宣称已诊断或修复蓝屏。

#### 保护性重放与报告读取

[run-guarded.ps1](scripts/run-guarded.ps1) 只管理自身启动的子进程，每 500 ms 记录 private commit、工作集、系统可用物理/提交内存，异步收集 stdout/stderr。默认进程 private commit 上限 8192 MiB，系统可用物理/提交内存各保留 8192 MiB，超时 240 秒；PowerShell 5.1 与 7 分别采用兼容的参数传递。超限、资源不足或超时只停止该子进程并返回 **42**，其余情况透传程序退出码；异常退出路径也回收自身子进程。已验证超限停止及 PowerShell 5.1 的带空格、引号参数传递。

这些是测试保护阈值，不是查看器的 Invoker 准入规则。正常查看器仍请求全部配置区域。被保护中止、缺少完整最终报告、只完成中心或仅通过请求契约，都应记录为未完成，不能记作完整驻留通过。CTest 本身不自动套用此脚本；若需要保护，应像本次验证一样逐个启动实际测试进程。

下面在项目根目录重放 CPU 发布检查与 8 点原生持续移动加载；已通过构建脚本生成 `build-windows-native` Release，输出目录应使用本次运行的新目录，以免混入旧报告：

```powershell
# CPU：实际构建/发布、网格和碰撞检查。
.\scripts\run-guarded.ps1 -Executable .\build-windows-native\Release\voxel_invoker_streaming.exe `
    -Arguments @('8', '128') -Log tmp\guard-cpu8.csv
if ($LASTEXITCODE -ne 0) { throw "CPU validation incomplete or failed: $LASTEXITCODE" }

# 原生 Viewer：全程不 attach，预热时也移动，保持明确的采样和渲染参数。
.\scripts\run-guarded.ps1 -Executable .\build-windows-native\dist\VoxelWorldViewer.exe `
    -Arguments @('--capture-invoker-moving-load', 'results-moving8', '--terrain', 'mars',
                 '--seed', '42', '--scheme', 'grid', '--invokers', '8',
                 '--voxel-density', '1', '--lod0-range', '128',
                 '--invoker-cruise', 'area', '--invoker-cruise-speed', '1.5',
                 '--no-clouds', '--no-atmosphere', '--no-shadows', '--no-vsync', '--taa') `
    -Log tmp\guard-moving8.csv
if ($LASTEXITCODE -ne 0) { throw "Native residency run incomplete or failed: $LASTEXITCODE" }
python scripts/validate-invoker-streaming.py results-moving8
if ($LASTEXITCODE -ne 0) { throw 'Residency report validation failed' }
```

16 点重放将 `--invokers` 改为 `16`，并为输出和保护日志换新名称。保护阈值可通过 `-MemoryLimitMiB`、`-MinimumFreeMiB`、`-TimeoutSeconds` 显式配置；提高阈值不改变报告通过条件，也不保证机器足够承载。回归与压测应串行进行，避免同时运行多个高负载实例干扰时间和内存结果。

| 文件 | 应读取的证据 |
| --- | --- |
| `stress-contract.txt`、`stress-sources.csv` | 实际配置数量、未 attach、全体移动、每个源逻辑上请求 LOD0；只证明请求契约 |
| `load-publications.csv`、`stress-progress.csv` | 每批真实发布、完整范围扩展、当前细块覆盖与加载阶段的移动数量 |
| `center-meshes.csv`、`fine-invoker-N.bmp` | 各点实际细网格、碰撞和接地误差，配合独立相机线框检查 |
| `stress-frames.csv` | 预热后的 600 tick 全体同时移动及实际 LOD0 覆盖 |
| `stress-validation.txt`、`streaming-validation.json` | 完整预热、外层范围完成、计时段和末尾排空均通过后，才可汇总性能 |
| 保护脚本 CSV | 进程内存与系统资源轨迹；退出码 42 需要报告中断原因 |

#### 加载优化实测与结论边界

2026-11-30，同一台 i7-13700KF、Windows、VS2022 Release。原生对照为 Mars、种子 42、Grid、8 点、1 米、range=128、区域巡航 1.5 m/s、近地自由相机且全程不 attach；从首次加载起持续移动，关闭云/大气/阴影/VSync，TAA 开启。前后都完成全部外层驻留，再持续移动 600 tick（10 秒模拟时间）：

| 指标 | 优化前 | 优化后 | 解释 |
| --- | ---: | ---: | --- |
| 原生完整预热 | 20.96 s | 13.31 s | 耗时下降约 36.5% |
| 原生最终 private commit | 4576.83 MiB | 3680.18 MiB | 下降约 19.6%，是完整进程而非只有网格 |
| 计时段最低实际 LOD0 覆盖 | 8/8 | 8/8 | 所有点继续移动，没有 attach 才加载的前提 |
| 独立 CPU 8 点同配置构建耗时 | 22.94 s | 13.16 s | 两版均构建 41,878 块；不包含原生渲染管线 |
| 独立 CPU 驻留地形估算 | 3402.34 MiB | 2425.36 MiB | 下降约 28.7%，不等于进程峰值 |
| 72 例网格测试存储 | 5,756,544 B | 1,978,848 B | 下降约 65.6%，解码后三角形字节一致 |

原生预热期间始终移动，耗时不同会让结束时演员位置和最终三角形数略有差异，所以这组计时不是同一终点截图的逐像素对照；采样和网格的精确性由上面的独立二进制测试验证。网格存储的微基准收益也不能直接套用到整个进程。private commit、工作集、CPU 地形估算和网格子集是不同口径，不能相加或交叉解释。

相同保护条件下，新版 **16 点**完整预热 **32.57 s**，随后全体持续移动 600 tick，最低 LOD0 覆盖 **16/16**，最终 private commit **6079 MiB**。8、16 点原生报告均通过 `validate-invoker-streaming.py`。

**64 点完整外层驻留压测尚未通过**。前述 64/64 细网格检查仅证明指定时间段的 LOD0、网格与碰撞，长时全层级测试曾中断，不计入完整通过结果；后续采样/索引优化后的 8、16 点结果也不能外推为 64 或 256 点的性能保证。仍需在资源足够、保留保护监测的条件下单独验证大规模完整驻留及长时滚动。

### 浏览器预览

双击生成的 `VoxelWorld.html` 可离线查看同一份覆盖全星球的多层 Marching Cubes 网格。支持全星球、地表、Invoker 位置切换、LOD 着色和窗口线框。线框使用 OBJ 导出的窗口坐标，包括当时的摄像机 Invoker。此预览展示导出时的地形快照，实时碰撞、动态块更新和 df64 大气由原生查看器执行。预览保留 double 坐标，通过高低位顶点和相机相对消减显示，避免旧的 Int16 格式在地球尺度下溢出。

```bash
./build/voxel_world --scheme mesh --global --frames 1 --warmup 0 --bodies 0 --obj --out results-windows-preview
python scripts/make-preview.py results-windows-preview/mesh.obj results-windows-preview/VoxelWorld.html
python scripts/validate-lod-mesh.py results-windows-preview/mesh.obj
```

### Linux / WSL 的无窗口基准

已验证 Windows 下的 WSL Ubuntu 20.04。默认构建从带 SHA-256 校验的 Bullet3 **3.24** 源码包编译 CPU 库。使用系统 Bullet SDK 时可加 `-DVOXEL_SYSTEM_BULLET=ON`。 [Bullet3 源码](https://github.com/bulletphysics/bullet3) · [Debian 源码包](https://packages.debian.org/source/bookworm/bullet)

在 WSL 中进入 `/mnt/d/GitHub/VoxelWorld` 后执行。

```bash
sudo apt-get install build-essential cmake ninja-build libopenvdb-dev libtbb-dev libboost-dev libboost-iostreams-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
./build/voxel_world --scheme all --out results
```

下面的命令测试 `grid` 的 Morton 排布，并导出全星球渲染网格。OBJ `o` 名称含块坐标及 LOD，可用 Blender 等工具查看。基准计时排除 OBJ 写出时间。

```bash
./build/voxel_world --scheme grid --morton --out results-morton
./build/voxel_world --scheme mesh --global --frames 1 --warmup 0 --bodies 0 --obj --out results-planet
```

## Invoker、LOD 和测量

- `--invokers N` 控制回放的演员 Invoker 数量，默认两条不同路径，CLI 另加一条摄像机路径。全局模式按各源的距离范围从粗到细递归划分；多个源共用叶节点，相邻采样间距至多相差 2 倍。全局 LOD 块固定每边 32 个单元，LOD0 的默认块边长为 32 米，块边长和间隔随 LOD 逐级翻倍，直至全场回退。原生状态栏显示 LOD 0/1/2/3/4+ 块数。局部基准模式继续使用四个有限窗口。
- `--stream-every N` 指定多少帧更新一次块覆盖，默认每六帧。局部模式用固定大小的块更新进入和离开窗口的切片；全局模式只重选穿过变化切片的八叉树分支，并局部平衡。归属变动和接缝受影响的块在构建完成后一起发布。发布前继续使用旧树、碰撞块和线框。CLI 使用同步构建来测量完整更新成本。
- `--frames`、`--queries`、`--bodies`、`--seed` 和 `--warmup` 可调。默认每帧每类 12 次查询，48 个动态刚体，90 个测量帧。无窗口基准逐个运行四个独立物理世界，按同样的顺序重放输入。查询与物理步进串行执行，地形分块并行构建。查询只包含地形。
- `summary.csv` 包含四类查询的 P50/P95/P99、命中、未判定、与网格方案的分歧及共同命中的 TOI 差值。`vs_first_field_different` 逐条比较字段后端的状态、初始重叠和 TOI。`frames.csv` 包含各层块数、移动扫描和构建阶段。`streaming.csv` 分开统计有块变更、无块变更的调度，并列出字段、碰撞体、CPU 渲染网格、调度元数据与新旧块并存时的内存估算。实际进程峰值 RSS 可用 `/usr/bin/time -f %M` 按后端单独测量。

### 胶囊 ShapeCast 压力测试

[查询性能报告](BENCHMARK.md) 包含默认回放、全星球和多种子压力组的实测结果。

```bash
./build/voxel_world --scheme all --capsule-stress --frames 90 --queries 30 --bodies 0 --out results-capsule-opt
```

`capsule-cases.csv` 按倾斜、贴地擦边、跨块长扫掠、明确未命中和起始重叠五类报告延迟、命中、未判定和相对网格的差异。体素字段含有实体内部信息，起始重叠会返回 `t=0`。网格基线采用 Bullet 的三角网格 sweep 回调，起点重叠后向外移动的返回语义可能不同。对比时可单独查看 `initial_overlap` 和 `grazing` 行。`--self-test` 另用解析平面验证倾斜长胶囊、切触、静止重叠、跨块 TOI 和批量角点读取。

## 原型边界

此项目输出渲染网格文件，并通过独立 CLI 测量地形碰撞。混合 LOD 使用边界 SDF 插值，并把细网格边界折线贴到无歧义的粗网格轮廓上。交错符号的鞍形面仍可能有缝隙。碰撞覆盖以当前驻留的块为准，超出加载范围的查询结果只能解释为当前数据的结果。ShapeCast 固定朝向，时间和空间细分有预算，返回 `Unresolved` 时应把该次计为未判定。刚体使用离散接触，速度过高或特征小于采样间距时可能穿透。CCD、编辑挖掘和原生 UE 集成超出本次基准范围。

Marching Cubes 查表数据来自 VTK 9.3.1，许可见 [VTK-Copyright.txt](third_party/VTK-Copyright.txt)。
