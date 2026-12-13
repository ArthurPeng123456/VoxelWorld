# VoxelField 查询性能

[2 m 到 0.0625 m 的 RayCast、ShapeCast 与内存对照](CAST_BENCHMARK.md)

## 生态星球的植被实例与 GPU 剔除

### 冰斗、刃脊和高处雾带

每个山峰用自身的种子方向形成弯曲的山脊。局部雪线和地形高度决定冰斗侵蚀强度。冰斗切入山脊之间的坡面，形成陡峭的上壁和较缓的下坡。同侧相邻山峰通过窄脊和鞍部连接。山谷保留成对的陡壁和较宽的谷底。新的中尺度岩体起伏与原有排水沟槽共用一个地形场。参考资料描述了冰斗、刃脊和角峰的自然形态。[美国国家公园管理局的冰蚀地貌示例](https://www.nps.gov/articles/nunataksareteshorns.htm) · [Forming Terrains by Glacial Erosion](https://doi.org/10.1145/3592422)

排水网格预计算增加每格中心采样，保留窄脊在格点之间的高程残差。误差进入同一套 LOD 最大值层级，供 HashDAG 和 Clipmap 自动选档。雪量由当地雪线、坡度、背风和遮阴决定。较陡的迎风岩面露出冷色岩石，背风沟槽和缓坡留雪。裸岩叠加两档用世界坐标固定的断面颜色和法线，默认尺度为 182 m 和 52 m，随像素足迹过滤。原有谷底雾之外，山腰增加一层随时间流动的薄雾，积分到实际场景深度。

种子 42 生成 830 个山地区域，其中 798 个有峰顶超过当地雪线。自检记录了 2,896 个在横截面两侧均下降超过 90 m 的山脊鞍部。八个球面卦限均生成连通刃脊。

用同一份相机轨迹复拍了两个 640 × 360 机位。相机坐标和朝向逐分量一致。原生 DX12 冷光样张使用 1280 × 720、−0.55 EV，Rayleigh 和 Mie 强度分别为 0.48、0.63。Win64 的 10 项测试全部通过。[机位一](docs/benchmarks/alpine-glaciation/same-camera-1.jpg) · [机位二](docs/benchmarks/alpine-glaciation/same-camera-2.jpg) · [冷光样张](docs/benchmarks/alpine-glaciation/ridge-cool-light.jpg) · [复拍轨迹](docs/benchmarks/alpine-glaciation/trajectory.csv)

### 副角峰、节理岩壁和致密冰

按每个山峰已有的刃脊朝向和冰蚀强度生成偏心副角峰。每片山地用四档弯曲的岩体裂隙和错台构造岩壁，局部基准间距为 385、89、17 和 3.4 m。每条裂隙的长度、宽度、偏移和起伏由种子决定，并在两端逐渐消失。SDF 和解析法线取自同一个高程函数。采样间隔接近节理宽度时，高程贡献平滑衰减，接缝和样本复用沿用同一套过滤。较大的岩壁起伏也参与山地排水和 LOD 误差预计算。

背风陡壁有局部致密冰，冰内裂纹和气泡区改变颜色、法线和粗糙度。雪线附近的近景陡壁逐步减弱通用土壤纹理，在岩面上用独立的矿物色带与细粒变化。裂纹和矿物细节随像素足迹过滤。山腰雾收窄，谷底雾保留，山脊之间的空间层次由遮挡和空气散射共同表达。

用上一轮轨迹复拍可保持相机坐标和朝向一致。近景用 `--capture-alpine-cliff`，命令见 [README](README.md)。

本轮用 Intel Core i7-13700KF 和 NVIDIA RTX 4070 Ti SUPER 在 DX12 硬件模式下抓图。同机位对照每行左侧为上一版，右侧为本版，每个画面为 640 × 360。冷光远景使用第二个机位，输出 1280 × 720。岩壁近景同为 1280 × 720，锚点海拔 3,973.61 m，距相机 14.02 m，网格间隔为 0.125 m。岩壁抓图的无效 GPU 数值为 0，并行抓图时记录的单帧 GPU 时间为 40.62 ms。Win64 的 10 项测试全部通过。[同机位对照](docs/benchmarks/alpine-glaciation/ridge-comparison.jpg) · [原生远景](docs/benchmarks/alpine-glaciation/ridge-native.jpg) · [原生岩壁近景](docs/benchmarks/alpine-glaciation/cliff-near.jpg)

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --export-flight results-alpine-ridges --flight-route alpine --flight-trajectory docs/benchmarks/alpine-glaciation/trajectory.csv --flight-resolution 640x360 --flight-fps 2 --flight-seconds 1 --clipmap off --voxel-density 0.5 --lod0-range 64 --invokers 1 --no-vsync
```

### 不规则细沟、接地碎石和积雨云

[崖缘沟槽前后对照](docs/benchmarks/weathering-and-storms/rill-comparison.jpg) · [岩壁碎石前后对照](docs/benchmarks/weathering-and-storms/scree-comparison.jpg)

每条细沟使用独立的中心偏移、间距、宽度和纵向衰减。沿坡向的不规则噪声决定沟线弯曲和断续，三档细沟的基准深度从 43、14、3.4 m 收浅到 16、5.4、1.3 m。粗采样按体素间隔和沟槽波长抑制解析不出的细沟。粗细边界沿用共享粗格采样，距离补算也使用所在体素块的间隔，跨档只在滤波尺度相同时复用旧 SDF 样本。材质中的周期岩层改为两档随机分层，远景法线和颜色用像素足迹逐步过滤。

岩块使用四点足迹采样确定埋入深度。实例仍为 64 字节，岩块用原有色调字段传地表气候值。像素按露出高度在坡面与本地裸岩、碎石和积雪之间过渡，根部法线朝局部坡面过渡。

原生 DX12 复拍谷底、崖缘、云上群峰和岩壁四个视角。岩壁探针距相机 27.69 m，锚点网格间隔为 0.5 m，约 7.40 km 外的主峰网格间隔为 32 m。四张截图的无效 GPU 数值均为 0。岩壁截图的总 GPU 帧时间单次采样为 6.45 ms。Win64 的 10 项测试通过。

积雨云由球面上随风移动的稀疏对流单元生成。局部有多个体积云团叠成云塔，顶端沿风向铺展。只有射线穿过云塔包围体时才进行独立积分，并按深度与背景云层合成。遮挡、云内自阴影和地面投影共用当前单元数据。[NOAA 雷暴云结构](https://www.nssl.noaa.gov/education/svrwx101/thunderstorms/)

[积雨云开关对照](docs/benchmarks/weathering-and-storms/storm-comparison.jpg) · [云塔、砧顶和进入云内](docs/benchmarks/weathering-and-storms/cumulonimbus.jpg)

种子 42 的积雨云探针基底海拔为 4.09 km，顶部约 15.01 km。原生 DX12、1324 × 527 视口的七个抓图均无无效 GPU 数值。轨道视角开关积雨云的 RGB 像素逐个相同。23 km 处云塔的同镜头开关使 47,561 个像素的 8 位亮度变化超过 5。该镜头开关积雨云的 GPU 帧时间单次采样分别为 12.70 ms 与 5.78 ms。

普通云层的原生 DX12 往返回放再次通过。关闭积雨云后，抽取轨道、约 21 km、约 3.3 km 和云内四帧，与上一版逐像素比较的最大 RGB 差值为 0。高速过渡额外波动仍为 0.621 个八位亮度级。普通云的积分与重建耗时 P95 采样为 3.54 ms，上一版为 3.51 ms。

```powershell
Start-Process .\build-windows-native\Release\VoxelWorldViewer.exe -WindowStyle Hidden -Wait -ArgumentList @('--capture-cloud-storm','results-storm-column-final','--terrain','ecology','--clipmap','off','--invokers','1','--voxel-density','0.5','--lod0-range','64','--no-vsync')
```

### 积雨云积分性能

复用云体局部坐标中的太阳光光学深度。1,480 m 和 3,600 m 两个远探针写入 48 × 32 × 32 的三维纹理，主射线三线性读取合计值。每个单元的 400 m 近探针继续逐点计算，保留云内明暗细节。只有新单元进入槽位、种子变化或当地太阳方向偏移约 0.63° 时才重算缓存。三个槽位共用 576 KiB 的 R32 纹理数据，强度和淡入淡出在读取时应用。掠过云塔边缘的短射线按长度取样，穿云的长射线沿用原有步数上限。

Intel Core i7-13700KF、RTX 4070 Ti SUPER、原生 DX12、种子 42、1324 × 527 视口。使用同一镜头和云设置，隔离测量天空与云，关闭地形阴影和垂直同步。固定视角预热 18 帧后采样 80 帧，穿云记录同一条启用 TAA 的 48 帧连续轨迹。云积分时间含当帧缓存更新，整帧 GPU 时间取直接队列时间戳。

| 视角 | 优化前云积分 P50 / P95（ms） | 优化后云积分 P50 / P95（ms） | 优化前整帧 GPU P50 / P95（ms） | 优化后整帧 GPU P50 / P95（ms） |
| --- | ---: | ---: | ---: | ---: |
| 23 km 云塔 | 0.460 / 0.472 | 0.432 / 0.454 | 0.692 / 0.704 | 0.662 / 0.684 |
| 23 km 云塔，关闭积雨云 | 0.344 / 0.353 | 0.342 / 0.351 | 0.555 / 0.566 | 0.554 / 0.564 |
| 21 km 砧顶 | 0.363 / 0.383 | 0.339 / 0.356 | 0.575 / 0.595 | 0.552 / 0.568 |
| 穿云 | 0.516 / 0.583 | 0.425 / 0.482 | 0.780 / 0.847 | 0.689 / 0.748 |
| 轨道 | 1.045 / 1.074 | 1.037 / 1.060 | 1.270 / 1.494 | 1.257 / 1.487 |

穿云的云积分 P95 降低 17%，整帧 GPU P95 降低 12%。23 km 镜头开启积雨云带来的云积分 P50 增量从 0.116 ms 降至 0.090 ms。首次为两个单元生成缓存合计花费 0.060 ms，同帧整帧 GPU 时间为 11.675 ms。此前的 12.70 ms 和本次的 11.675 ms 都是启动阶段的单帧数据，单独记录。

云塔、砧顶和穿云三张对照图的最终画面最大 RGB 通道差值为 4/255，轨道和关闭积雨云的画面逐像素一致。七张抓图的无效 GPU 数值均为 0。Win64 的 10 项测试全部通过。使用上方命令复测时，`storm-timing.csv` 会记录逐帧积分、重建、整帧时间和缓存更新。

### 云海形态与近场云缘

天气种子决定局部对流单元的形态。双塔用共用的云底和错开的上升柱形成间隔，弧形云列用连续底座和几处凸起形成迎风的波峰，浅层积云簇由高度各异的云团组成。部分主云团周围有一到两簇低层伴生云，在 55–92 km 的距离内淡出。射线最多积分两个相交的局部单元，太阳光缓存使用对应形态的局部范围。轨道与关闭局部云后的背景天气场沿用原有实现。

近处将积分步分配给更靠近相机的区间，用步长和像素足迹一起选密度纹理 mip，并只为含有少量到中等密度的近处区间补两个采样。该段的云内光照仍只计算一次。与局部云包围体相交的像素使用完整的半分辨率射线采样，随后由深度和时序重建还原到全分辨率。

关闭局部云后，五种配置的 209 帧往返回放、固定云内镜头与自阴影对照共输出 1,069 个 BMP，均与上一版的对应文件逐字节一致。现有普通云回放通过轨道、双向过渡、近景细节和自阴影检查。

种子 42 的 700 km 轨道镜头与上一版逐像素一致。原生 DX12 在 1324 × 527 视口复拍四种约 21–34 km 的轮廓。另记录一条 60 帧双塔穿云轨迹和六张关键帧，肉眼检查云缘平顺。18 张局部云验证图的无效 GPU 数值为 0。Win64 的 10 项测试全部通过。[四种中距轮廓](docs/benchmarks/cloud-forms/midrange-forms.jpg) · [主塔与低层伴生云](docs/benchmarks/cloud-forms/cloud-sea.jpg) · [穿云六帧](docs/benchmarks/cloud-forms/cloud-crossing.jpg) · [原尺寸云缘](docs/benchmarks/cloud-forms/near-edge.png)

下表记录两组抓图并行执行时的 DX12 时间。原塔和原穿云镜头沿用上一节的相机轨迹。

| 场景 | 云积分 P50 / P95（ms） | GPU 整帧 P50 / P95（ms） |
| --- | ---: | ---: |
| 23 km 原塔镜头 | 0.546 / 0.564 | 0.803 / 0.830 |
| 原穿云轨迹 | 0.580 / 0.655 | 0.844 / 0.921 |
| 新混合云海 | 0.450 / 0.474 | 0.662 / 0.685 |
| 新双塔穿云轨迹 | 0.434 / 0.550 | 0.699 / 0.826 |

```powershell
Start-Process .\build-windows-native\Release\VoxelWorldViewer.exe -WindowStyle Hidden -Wait -ArgumentList @('--capture-cloud-forms','results-cloud-forms','--terrain','ecology','--clipmap','off','--invokers','1','--voxel-density','0.5','--lod0-range','64','--no-vsync')
```

### 行星级云海与种子

四个地形预设分别选择天气场的跨度、延伸方向、云量和对流高度。后台线程从预设与 64 位种子生成 6 面 256 × 256 的 RGBA8 天气图和完整 mip 链，纹理数据共约 2 MiB。每个方向存云海覆盖、云顶发展、云层缺口与密度。上传成功后约 0.72 秒平滑显现，过期的生成结果按星球和种子丢弃。

主视线、照明采样和地面云影都用球面风移动后的天气坐标。远景保留大尺度覆盖范围。中景沿同一张天气图铺出低云层，在其上生成高度和间隔变化的三维云丘。远近两种密度在原有 45–145 km 区间内平滑交接。穿云继续使用积分足迹过滤、半透明区间补采与时域重建。各层在同一次云积分内采样。

用种子 42 生成四张图。按 1° 经纬网格抽样，对天气图覆盖通道达到 60% 的网格做球面连通统计，按纬度修正面积。等面积直径用于描述天气系统所占面积，实际云图中仍有云间缺口。

| 星球 | 达到阈值的球面面积（%） | 最大连通区的等面积直径（km） |
| --- | ---: | ---: |
| Classic | 31.17 | 8,160 |
| Mars Craters | 16.00 | 3,582 |
| Volcanic Highlands | 17.83 | 5,143 |
| Ecology | 37.89 | 7,147 |

原生 DX12 以 1280 × 720 在四个星球分别抓取轨道和中距画面，再记录 Ecology 的 60 帧穿云轨迹。五张天气图在后台单线程生成，各用 159.57–162.36 ms。Ecology 的轨道镜头切换近景细节后 RGB 逐像素一致。在同一机位改用种子 `11562461410679940101` 后，有 702,434 个像素的最大 RGB 通道差值超过 5/255。关闭大云海的原有普通云回放仍通过各项时序检查，1,069 张 BMP 与上一版逐字节一致。17 张诊断抓图均无无效 GPU 数值。Win64 的 10 项测试全部通过。[四星轨道](docs/benchmarks/planet-cloud-seas/orbit-worlds.jpg) · [四星中距](docs/benchmarks/planet-cloud-seas/midrange-worlds.jpg) · [同机位换种子](docs/benchmarks/planet-cloud-seas/seed-comparison.jpg) · [Ecology 穿云](docs/benchmarks/planet-cloud-seas/crossing.jpg)

并行抓图时，Ecology 启用大云海的轨道、中距、穿云三组整帧 GPU P95 分别为 3.99、3.05、6.00 ms。同一轨道机位关闭大云海时为 2.40 ms。穿云关键帧的云缘没有明显台阶。Mars 的厚云层在中距仍可见轻微的积分条纹。

```powershell
Start-Process .\build-windows-native\Release\VoxelWorldViewer.exe -WindowStyle Hidden -Wait -ArgumentList @('--capture-cloud-seas','results-cloud-seas-validation','--terrain','ecology','--cloud-seed','42','--clipmap','off','--invokers','1','--voxel-density','0.5','--lod0-range','64','--no-vsync')
```

### 下坡排水、自动地形加密与三段云景

![峡谷谷底视角的山体对照](docs/benchmarks/drainage-and-clouds/slope-comparison.jpg)

[岩壁近景](docs/benchmarks/drainage-and-clouds/rock-detail.jpg)

参考研究分别讨论了分支水系、坡降与汇水面积对侵蚀的影响，以及以多尺度条纹补充侵蚀细节。工程内每片隆起山地生成一张有扰动的 65 × 65 高程网格，用严格下降的邻接边形成无环排水图。按海拔从高到低累积汇水面积，再把由坡降及汇水面积确定的沟床截面烘焙成 193 × 193 的八位深度场。主沟床由双三次 B 样条重建。陡坡沿排水图中的下坡方向再生成约 267、83、24 m 三档细沟，接缝处在四个采样节点间平滑混合，地形法线由同一场求导。[水系约束地貌](https://perso.liris.cnrs.fr/eric.galin/Articles/2013-river-networks.pdf) · [流水侵蚀和抬升](https://doi.org/10.1111/cgf.12820) · [物理侵蚀的解析求解](https://doi.org/10.1111/cgf.15033) · [多尺度侵蚀地形细节](https://doi.org/10.1111/cgf.14992)

每片山地存 64 × 64 的局部误差格与各级最大值。误差取相邻高程无法由粗面描述的量与沟槽深度，随查询块大小走不同层。HashDAG 在山脊两侧优先扩展高误差块，且可在仅有 Invoker 的服务端使用。Clipmap 使用相同误差调整视点窗口，按档量化误差并对查询锚点对齐，减少高频滚动。

种子 42 的 830 片山地共使用 43.84 MiB 的沟床深度、流向和误差数组，按区域最高候选峰采样有 794 片达到当地多年雪线。关闭 Clipmap，以 0.5 m 和 1 个 Invoker 拍摄四个原生 DX12 山地视角，GPU 缓冲无效值均为 0。岩壁近景的锚点距镜头 27.70 m，网格间隔为 0.5 m。同镜头约 7.23 km 外的主峰采样点发布了 32 m 间隔的网格。

三段云景采用同一球壳和天气场。中近景叠加三维云核和云缘的细节密度，核尺度与边缘尺度分别按积分足迹选择 mip。穿云场景细分部分占据的近处积分区间，并在深度和前景发生变化时缩短历史使用范围。[Nubis Evolved](https://advances.realtimerendering.com/s2022/)

初轮原生 DX12 抓图使用 1264 × 577 视口，覆盖 18 个视角。旧版 `4a2a075` 与初轮新版的 632 × 289 轨道云不透明度图有 1 个像素相差 1 个灰度级。生态星在两版中均触发通用云截图脚本的轨道区域连通率阈值。22 km 中距和穿云连帧的无效 GPU 数值为 0。

[轨道、中距和掠入云缘](docs/benchmarks/drainage-and-clouds/cloud-range.jpg) · [21.2 km 中距细节开关对照](docs/benchmarks/drainage-and-clouds/cloud-midrange-comparison.jpg)

最终往返回放隔离球面大气和云，每种配置 209 帧，DX12 硬件视口 1084 × 477。二相采样在近距离补齐缺失射线。相机大幅位移时，过渡距离带也补齐射线，并减弱射线抖动和历史权重。最终轨道细节开关差值 RMS 为 0，固定云内镜头时序波动 RMS 为 0.118，高速过渡附加波动 RMS 从初次隔离回放的 2.895 降至 0.621，均使用 8 位亮度单位。终版通过 `validate-cloud-flight.py` 的轨道、双向过渡、近景细节和自阴影检查。开启细节时云积分与重建总耗时 P95 为 3.51 ms，关闭细节时为 1.91 ms。

```powershell
Start-Process .\build-windows-native\Release\VoxelWorldViewer.exe -WindowStyle Hidden -Wait -ArgumentList @('--capture-cloud-flight','results-cloud-volume-approach-final','--terrain','ecology','--clipmap','off','--invokers','1','--no-vsync')
py scripts/validate-cloud-flight.py results-cloud-volume-approach-final
```

### 雪山网格、地表材质与草阴影交接

![同一路线的旧版与新版飞行终点](docs/benchmarks/alpine-detail/snow-flight-comparison.jpg)

[岩壁近景](docs/benchmarks/alpine-detail/rock-detail.jpg) · [草阴影同视角三组对照](docs/benchmarks/alpine-detail/grass-shadow-comparison.jpg)

雪山的斜向支脊、岩壁凸肩和六档侵蚀起伏写入地形 SDF，尺度从 1.68 km 到 2.65 m。近景陡坡加密到 1 m 级，远处有明显地形起伏的山脊延长对应 LOD 的覆盖距离。不同网格精度采样同一个 SDF，粗网格按间隔滤除难以表示的细法线。岩壁近景 `rock-detail` 和跨谷的 `overlook` 观察网格起伏、碎石和雪岩交界。`alpine-mesh.csv` 记录镜头锚点和主峰处实际发布的网格间隔。

草甸、碎石、裸岩和雪冰使用连续的混合权重。坡度和坡向改变雪岩分界，按近景材质高度细调过渡。草地在近处用屏幕空间深度解析细叶阴影，远处由地表草冠覆盖率估算遮光。草叶法线平滑趋近于草簇的生长方向，密草簇错开淡出，由地表草甸材质延伸到地平线。`shadow-handoff`、`shadow-canopy-only` 和 `shadow-handoff-off` 是同一相机、固定太阳与风相位、开启 TAA 的对照。

测试使用 Windows x64 Release、Core i7-13700KF、RTX 4070 Ti SUPER、原生 DX12 后台窗口，种子 42，1324 × 527，关闭 VSync。使用自适应 SVDAG，关闭 Clipmap，体素间隔 0.5 m。山地固定镜头使用 1 个 Invoker、LOD0 每边 64 单元。草原固定镜头使用 5 个 Invoker、LOD0 每边 64 单元。飞行回放使用 1 个 Invoker、LOD0 每边 128 单元。

首次山地固定镜头采用了较宽的加密范围。

| 山地镜头 | 主峰直线距离（km） | 主峰网格间隔（m） | 总 GPU 帧时间采样（ms） | 无效 GPU 数值（个） |
| --- | ---: | ---: | ---: | ---: |
| 峡谷谷底 | 20.68 | 64 | 8.48 | 0 |
| 崖缘观景点 | 20.29 | 64 | 8.72 | 0 |
| 云上群峰 | 20.53 | 64 | 4.14 | 0 |
| 岩壁近景 | 6.90 | 16 | 7.00 | 0 |

岩壁近景锚点海拔 3,539 m，距相机 28.60 m，实际发布的网格间隔为 0.5 m。表中主峰间隔取自主峰采样点，各镜头内其余网格按距离和局部起伏分配。更新后的全球清单有 830 片山地和 9,119 个候选峰，按区域最高候选点采样，793 片达到当地多年雪线。观景区海拔约 698 m 的探针仍处于树木、灌木和草本的生长带，当地雪线约 3,393 m。

草原眼高镜头在草簇淡入后计时 240 帧。平均提交为 153.12 FPS，帧时间 P50 / P95 为 6.55 / 7.16 ms，总 GPU 帧时间 P95 为 5.35 ms。关闭细叶接触阴影后，同视角有 153,645 个像素的 8 位亮度差超过 5。再关掉包含草冠遮光的场景阴影，有 533,421 个像素的亮度差超过 5。三组截图的无效 GPU 数值均为 0。

14.5 秒山地飞行按同一后台窗口设置重测旧版与新版。第一轮扩大了所有山区细化档的覆盖。最终版把 1–8 m 加密优先留给起伏明显的近处地形，稍微延长远处主脊的粗一级细节，并在山体范围外提前结束侵蚀采样。帧时间统计剔除了截图读回帧及终点等待帧。

| 山地飞行版本 | 平均提交帧率（FPS） | 帧时间 P50 / P95（ms） | 总 GPU 帧时间 P95（ms） | 地形发布（次） |
| --- | ---: | ---: | ---: | ---: |
| 旧版 `7f09e98` | 59.51 | 8.50 / 55.16 | 6.73 | 7 |
| 扩大山区加密范围的试验 | 45.53 | 11.23 / 61.75 | 12.37 | 4 |
| 最终局部加密 | 51.21 | 10.57 / 52.40 | 10.66 | 5 |

最终版在终点完成地形发布，无效 GPU 数值为 0。三次后台回放的可见旧页重叠计数均为 0。逐帧记录额外保存每次发布的构建块数、端到端更新时长、布局选择时长和各采样线程累计用时。

```powershell
Start-Process .\build-windows-native\Release\VoxelWorldViewer.exe -WindowStyle Hidden -Wait -ArgumentList @('--capture-alpine-flight','results-alpine-stream-final','--clipmap','off','--invokers','1','--voxel-density','0.5','--lod0-range','128','--no-vsync')
```

### 全球山系、雪线与飞行 LOD

种子 42 生成 830 片山地，包含 9,119 个候选峰，南北半球的八个球面分区内各有 64 到 139 片。按每片的峰顶采样，794 片达到当地多年雪线，最高采样为 8,792 m。观景区剖面的 706 m 探针仍在林草带，当地雪线约 3,393 m。山脊、峡谷与裂隙来自同一个解析地形场，新增了数十米尺度的几何起伏和随像素足迹过滤的岩层材质。

Windows x64 Release、RTX 4070 Ti SUPER、原生 DX12 1920×773，1 个 Invoker，LOD0 每边 128 单元，0.5 m 地形间隔，关闭 VSync。最终山系以自适应 HashDAG 做 14.5 秒连续飞行并等待终点发布。记录到 22 次地形发布，其中 9 次记录到可见旧页参与重叠，峰值保留 13 页。剔除截图读回帧后，移动期平均提交 121.21 FPS，帧时间 P50 / P95 为 7.61 / 12.29 ms。终点截图的无效 GPU 数值为 0。另用同一 LOD 逻辑在海拔收敛前验证 Grid + Clipmap，回放也记录到 4 次网格交叠。

`--capture-alpine results-ecology-world-alpine` 生成全球分布和雪线清单。`--capture-alpine-flight results-ecology-world-flight --clipmap off --invokers 1 --voxel-density 0.5 --lod0-range 128 --no-vsync` 复现飞行与发布记录。地形重叠采用 0.42 秒的互补覆盖率，旧页预算为 160 MiB。飞行记录验证了可见旧页的重叠时段，地形拓扑由当前已发布的体素批次决定。

### 上一版雪峰、峡谷体积雾与海拔带

种子 42 的固定观景回放采到海拔 8,726 m 的雪峰和 703 m 的谷底，剖面最陡采样为 76.6°。默认体积云位于海拔 3,700–6,600 m，山腰的地形云带和谷底的体积雾分别从三个视角可见。谷底的雾开关对照固定镜头、风相位和云层，关闭 TAA 与云的时间累积，有 842,902 个像素的 8 位亮度差大于 5。

Windows x64 Release、RTX 4070 Ti SUPER、DX12 1920×773、自适应 SVDAG、关闭 Clipmap，1 个 Invoker，地形间隔 0.5 m，LOD0 每边 64 单元。下表是三张原生截图对应的总 GPU 帧时间采样。

| 视角 | 总 GPU 帧时间（ms） | 有云像素（像素） | 无效 GPU 数值（个） |
| --- | ---: | ---: | ---: |
| 峡谷谷底 | 6.37 | 75,221 | 0 |
| 崖缘观景点 | 5.10 | 113,906 | 0 |
| 云上群峰 | 3.48 | 95,423 | 0 |

沿主剖面以 420 m 间隔探测实例，另取谷底和两座峰顶。703 m 探针所在瓦片有 21 棵树、42 簇灌木、1,018 簇草本和 5 处碎石。2,375 m 探针所在瓦片有 4 簇灌木、55 簇草本和 237 处碎石。3,145 m 探针以碎石为主，共有 320 处。两座峰顶探针的实例计数均为 0。坡度和局部湿度也参与布点，因此同一海拔可同时包含裸岩和长有植物的缓坡。[地形采样](src/planet_geology.cpp) · [植被布点](src/ecology.cpp) · [谷雾积分](src/shaders/ecology_fog.hlsli)

原始截图、剖面和实例计数可用 `--capture-alpine results-ecology-alpine-final --clipmap off --invokers 1 --voxel-density 0.5 --lod0-range 64 --no-vsync` 生成。

### 群落形态、接触阴影与抗锯齿

本轮参考《对马岛之魂》技术分享中的大片同种群落、分层阵风和分距离阴影。Ecology 新增五种封闭网格草本和两种树冠形态，继续由 GPU 剔除、三档 LOD 及 `ExecuteIndirect` 绘制。银穗与花带按球面相位聚集，高密草底层保留。两种高草在近处参与 CSM，最细的草叶阴影用 4 步相机空间深度探针补足，树冠继续使用远景距离代理。贴图覆盖率、远处法线过滤和较低的叶缘锐化分别减少枝叶轮廓跳变、高光闪烁和边缘振铃。[GDC 草地分享](https://gdcvault.com/play/1027033/) · [分层阵风公开说明](https://blog.playstation.com/?p=345372)

保持上一轮的两个硬件测试配置，草原眼高镜头用 `--capture-meadow results-ecology-flora`，同步移动用 `--capture-invoker-stress results-ecology-flora-64`。固定镜头还输出接触阴影开关的截图和草叶、花序的 TAA 累积对照。关闭云并固定风相位，接触阴影对照的两帧均关闭 TAA。

| 场景 | 版本 | 平均提交帧率（FPS） | 帧时间 P50 / P95（ms） | 总 GPU 帧时间 P95（ms） |
| --- | --- | ---: | ---: | ---: |
| 草原眼高镜头，240 帧 | `f85fb53` | 159.33 | 6.25 / 6.94 | 5.73 |
| 草原眼高镜头，240 帧 | 新群落与阴影 | 148.16 | 6.80 / 7.33 | 6.27 |
| 64 个 Invoker 同步移动，0.0625 m | `f85fb53` | 104.33 | 9.39 / 10.39 | 7.80 |
| 64 个 Invoker 同步移动，0.0625 m | 新群落与阴影 | 100.09 | 9.88 / 10.73 | 8.14 |

同一眼高草原镜头的 110 m 内有 2,324 簇银穗芒、2,465 簇羽扇豆、827 簇一枝黄花和 4 株槭树。接触阴影开关使 75,459 个像素的 8 位亮度差超过 5。计时后的 TAA 对照用静止镜头与固定风相位累积 24 帧。64 个 Invoker 回放的峰值生态候选为 729,211 个，期间最低实际 LOD0 覆盖为 28/64，起点和收尾均达到 LOD0 与完整范围双 64/64。

### 连续草原与行进草浪

湿暖平缓地带约 80 根近景草叶/平方米。高密草层分为 20 m 瓦片，随视点流送。草簇的三档模型均为封闭网格，近景用带厚度的弯曲叶片，中远景减少叶片和截面。GPU 继续用 `ExecuteIndirect` 提交实例，基础草簇在约 305 m 内逐渐交接到连续的草甸地表材质。风场使用双精度世界相位驱动约 33 m 波长的行进阵风，近处草叶变形和远处地表明暗共用风场。[草叶模型](src/ecology_mesh.cpp) · [草层流送](src/ecology.cpp) · [阵风函数](src/shaders/ecology_meadow.hlsli)

Windows x64 Release，原生 DX12，Core i7-13700KF、RTX 4070 Ti SUPER，种子 42，1920×773，关闭 VSync。草原眼高镜头在实例淡入后独立计时 240 帧。该探针使用 5 个 Invoker、0.5 m 地形间隔及 64 个 LOD0 单元/边。64 Invoker 移动回放使用自适应 SVDAG 和 0.0625 m 间隔，关闭 Clipmap，128 个 LOD0 单元/边。两组均开启植被风动、三档网格、4096 × 4096 CSM 及远景阴影。

| 64 个 Invoker 同步移动 | 平均提交帧率（FPS） | 帧时间 P50 / P95（ms） | 总 GPU 帧时间 P95（ms） | 峰值生态候选（实例） |
| --- | ---: | ---: | ---: | ---: |
| 上一版草甸 | 116.29 | 8.40 / 9.38 | 6.71 | 602,123 |
| 高密度三维草原 | 104.33 | 9.39 / 10.39 | 7.80 | 728,156 |

移动回放从 LOD0 与完整范围双 64/64 开始，64 个 Invoker 以 1.5 m/s 同时移动 600 个模拟步。新版运动期间实际 LOD0 覆盖最低为 28/64，回放收尾时恢复双 64/64。`results-meadow-64` 保留逐帧记录和流送检查点。

草原眼高镜头平均提交 159.33 FPS，帧时间 P50 / P95 为 6.25 / 6.94 ms，总 GPU 帧时间 P95 为 5.73 ms。`results-meadow-final` 保留逐帧数据、近地截图以及按 12 帧每秒采样的 4 秒草浪。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList @('--capture-meadow','results-meadow-final','--clipmap','off','--invokers','5','--voxel-density','0.5','--lod0-range','64','--no-vsync')
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList @('--terrain','ecology','--clipmap','off','--dag-encoding','svdag','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--no-vsync','--capture-invoker-stress','results-meadow-64')
```

### 上一版草甸、分层风动与远景阴影

在同一颗 Ecology 上拆分树林、灌木、基础草地、石块和近场草毯的流送。按品种保留近、中、远三套网格，远景阴影在光照二维网格中索引树冠、灌木和大石的解析距离代理。光照着色时计算遮挡物到接收点投向太阳的射线的最短有符号距离，用随距离增宽的半影估算可见度。[群落与流送](src/ecology.cpp) · [模型和枢轴生成](src/ecology_mesh.cpp) · [远影分桶](src/ecology_shadow.cpp)

种子 42，固定镜头，硬件 DX12，1920×773。间隔约 180 ms 采集有风运动向量，再暂停风动采集静止对照，两种探针都关闭 TAA 抖动。树叶和分枝将自身枢轴之上的变换应用到当前和上一帧姿态。下表的位移是检测到的最大屏幕位移，表示探针所用的时间间隔。[风动分层参考](https://dev.epicgames.com/documentation/unreal-engine/pivot-painter-tool-2-0-in-unreal-engine)

| 地貌探针 | 纬度（°） | 近景提交（实例） | 中景提交（实例） | 远景提交（实例） | 有风最大运动（px） | 静止最大运动（px） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 草甸 | 36.97 | 2,711 | 13,979 | 32,833 | 6.82 | 0.0027 |
| 森林 | 18.93 | 2,598 | 16,376 | 38,862 | 9.66 | 0.0027 |

森林用同一相机和静止植被拍摄远影开启与关闭两帧，四级 CSM 均为 4096 × 4096。专门关闭云与 TAA 后，两帧有 2,639 个像素的任一 8 位 RGB 通道差值大于 5。原生截图、运动向量摘要和阴影对照保存在 `results-ecology-pivot-field-views`。

64 个 Invoker 在生态星球上以 1.5 m/s 同时移动。近地固定镜头，Core i7-13700KF、RTX 4070 Ti SUPER，Windows x64 Release，SVDAG，关闭 Clipmap，0.0625 m 间隔、LOD0 每边 128 单元，1920×773，关闭 VSync。开启风动、三档植被、4096 × 4096 CSM 和远景距离场阴影。自双 64/64 预热就绪后计时 600 个模拟步。

| 指标 | 上一版草甸 |
| --- | ---: |
| 平均提交帧率（FPS） | 116.29 |
| 帧时间 P50 / P95（ms） | 8.40 / 9.38 |
| 总 GPU 帧时间 P95（ms） | 6.71 |
| 移动中峰值生态候选（实例） | 602,123 |
| 移动中最低实际 LOD0 覆盖（Invoker） | 31/64 |

计时结束后恢复双 64/64。下面命令复现新版视图与高精度回放，原始记录位于输出目录。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList @('--capture-ecology','results-ecology-pivot-field-views','--clipmap','off','--invokers','5','--voxel-density','0.5','--lod0-range','64')
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList @('--terrain','ecology','--clipmap','off','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--no-vsync','--capture-invoker-stress','results-ecology-pivot-field-64')
```

另用 5 个 Invoker 以 32 m/s 沿大圆推进，最短位移为 319.87 m，单次移动观察到最多 76 个瓦片同时淡退。该回放采用 0.5 m 地形间隔，平均提交帧率 123.74 FPS，帧时间 P95 为 11.59 ms。瓦片完成淡出后释放的行为由 `voxel_ecology` 验证，原生回放数据位于 `results-ecology-pivot-field-fast-stream`。

### 初版参考

以下两组数据记录于提交 `2b8191c`。

独立 `ecology` 预设，种子 42。DX12 硬件输出视口为 1920×773。选五处地貌落点，各拍一张原生截图并从 GPU 间接参数缓冲读回数量。CPU 候选包括当前全部驻留瓦片以及尚在淡出的瓦片。近景和远景提交在 LOD 交叠带可以包含同一个实例。

| 地貌 | 地表海拔（m） | 纬度（°） | 温度（°C） | 相对湿度（%） | CPU 候选（实例） | GPU 近景提交（实例） | GPU 远景提交（实例） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 草原 | 241 | 36.97 | 11.62 | 44.97 | 89,102 | 191 | 1,422 |
| 森林 | −350 | 18.93 | 25.76 | 70.03 | 120,440 | 394 | 2,857 |
| 雪地 | 2,694 | 44.42 | −7.68 | 24.45 | 69,711 | 58 | 456 |
| 荒漠 | 130 | 3.53 | 25.59 | 20.13 | 68,484 | 11 | 284 |
| 戈壁 | 1,242 | −6.09 | 18.09 | 20.78 | 83,275 | 180 | 1,766 |

CPU 后台生成按种子寻址的瓦片并保留淡出数据，实例快照只在瓦片集合或过渡状态变化时上传。GPU 先做粗距离拒绝，再用分量拆分的世界坐标处理近处实例。计算着色器把实例 ID 压入近景、远景和近场阴影的命令区，通过 `ExecuteIndirect` 实例化绘制。森林截帧的两级主视图提交合计 3,251 次，占候选数的约 2.7%。[瓦片生成和流送](src/ecology.cpp) · [GPU 剔除和渐隐](src/shaders/ecology.hlsl)

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-ecology results-ecology-views --clipmap off --voxel-density 0.5 --lod0-range 64 --invokers 5
```


### 64 个 Invoker 同时移动

Intel Core i7-13700KF、RTX 4070 Ti SUPER，Windows x64 Release，DX12 视口 1920×773，关闭 VSync，记录提交帧率。两轮用同一生态星球、同一轨迹、自适应 SVDAG、0.0625 m 地形采样间隔，LOD0 每边 128 单元。云、大气、阴影和 TAA 均开启。两轮从 LOD0 与完整范围双 64/64 开始，以 1.5 m/s 同步移动 600 个模拟步，结束时恢复双 64/64。

| 指标 | 生态地表，关闭植物和碎石实例 | 生态地表，开启实例 |
| --- | ---: | ---: |
| 平均提交帧率（FPS） | 137.79 | 133.09 |
| 帧时间 P50 / P95（ms） | 7.06 / 8.51 | 7.25 / 9.05 |
| 总 GPU 帧时间 P95（ms） | 5.69 | 5.76 |
| 绘制调用 P95（ms） | 7.54 | 7.91 |
| 有变更地形批次更新时间 P95（ms） | 2,548.81 | 2,666.91 |
| 进程峰值工作集（MiB） | 14,584.6 | 14,634.9 |
| 回放移动期间峰值生态候选（实例） | 0 | 199,522 |
| 移动期间最低实际 LOD0 覆盖（Invoker） | 28/64 | 27/64 |

开启实例后提交帧率相差约 3.4%。两轮各发布 4 个有地形变更的批次，重建了 37,394 和 37,870 个地形块。15 m 的移动使生态瓦片增至 811 个，保留带在这个距离内仍保留原瓦片。离开保留带后的渐退和释放由 `voxel_ecology` 单独验证。逐帧与流送记录保存在 `results-ecology-64-terrain` 与 `results-ecology-64-plants`。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
$scene = @('--terrain','ecology','--clipmap','off','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--no-vsync')
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @('--capture-invoker-stress','results-ecology-64-plants'))
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @('--capture-invoker-stress','results-ecology-64-terrain','--no-ecology-objects'))
```


## 火星 64 个 Invoker 的 HashDAG 流式加载

Windows x64 Release，Core i7-13700KF，火星，种子 42。CPU 测试从 2 个 Invoker 增加到 64 个，无相机绑定。设置为 **0.0625 m** 采样间距和 **128 单元每边**，LOD0 名义边长 8 m。全员 LOD0 就绪前，每批将所有点沿各自切线推进 0.5 m。就绪后，每批移动 6 m。测试逐点检查实际 LOD0 网格接地、字段 RayCast 以及最终布局的 2:1 接缝。

| CPU 指标 | 优化前 | 优化后 |
| --- | ---: | ---: |
| 初始 16 批更新 P50 / P95，s | 8.65 / 24.66 | 3.58 / 4.36 |
| 由 2 点加载到 64/64 的累计更新时间，s | 185.60 | 57.49 |
| 首次 64/64 时的常驻地形，GiB | 25.20 | 16.10 |
| 首次全员移动 6 m 的更新，s | 90.04 | 10.04 |
| 连续 6 次全员移动 6 m 的更新 P50 / P95，s | — | 9.06 / 10.04 |

优化前的运行在首个 6 m 批次后结束，该行是单批对比。优化后连续六批的范围为 8.77–10.04 秒，每次均验证实际 64/64 LOD0。CPU 计时包括选块、字段、网格和碰撞发布。查看器另计入 GPU 网格准备及上传 fence。

### 火星场景的优化方法

1. **用保守区间减少火星 SDF 采样。** 自适应 HashDAG 先计算子块中心 SDF，再用覆盖半径和地形梯度上界估算整个子块的最大 SDF 变化。设子块覆盖半径为 `r`，到星心的保守最小距离为 `r_min`，星球参考半径为 `R`，变化上界取 `r × (1 + 12 × R / r_min) + 0.01 m`。中心值的绝对值超过上界时，子块可以先保存确定的正负号。无法确定符号的子块递归细分，到每边 2 个单元后逐点采样。[区间判定与采样](src/terrain.cpp)
2. **保留表面、接缝和查询所需的距离。** Marching Cubes 遇到跨零单元时，补算用于顶点插值的角点。跨 LOD 的边界值在新布局下由粗层插值，并覆盖对应的符号标记。DAG 对外的 `get` 和 `corners` 在读到标记时用原世界坐标精确求值，RayCast 和 ShapeCast 继续读取这些距离。全块同号可以共享一个节点和一份单元行掩码。压测的 `deferred_samples` 记录了每批留到查询时再求值的样本数。[采样和网格](src/terrain.cpp) · [DAG 读取](src/storage.cpp)
3. **让移动中的粗层少换块。** LOD0 的锚点步长取名义半边长的一半与 LOD0 采样块边长中的较小值。Invoker 每轴仍在旧锚点的余量内时沿用旧锚点。外层步长随 LOD 每级翻倍，细层滚动时可继续复用粗层。选块仍由世界八叉树和 2:1 平衡决定，0.0625 m 的采样间距与 8 m 的名义 LOD0 边长保持原设置。[锚点与更新](src/world.cpp) · [分层选块](src/lod.cpp)
4. **减少 Windows 堆争用和 DX12 顶点准备。** 长尾批次的线程栈显示多个地形工作线程在等待默认堆的分配或释放锁。MSVC 构建通过应用清单启用 Segment Heap，ASan 构建沿用原堆设置。DX12 地形页使用 CPU 已有的索引网格，每个唯一顶点只求一次火星材质与法线，随后按三角形索引生成上传流。网格上传就绪后，渲染数据和碰撞字段随同一批次发布。[构建设置](CMakeLists.txt) · [顶点准备](src/viewer.cpp) · [Windows 应用清单](https://learn.microsoft.com/en-us/windows/win32/sbscs/application-manifests#heaptype)

### DX12 与正确性验证

DX12 查看器也跑了同样的间距、范围及人口，关闭云、大气、阴影和 TAA 以测地形加载。首次加载到 64/64 用时 59.15 秒，16 个更新批次最慢 4.96 秒。随后 64 个点以 1.5 m/s 同时移动 10 秒模拟时间，移动阶段 3 个发布批次为 6.27–7.05 秒，包含 GPU 准备与上传。移动过程中最低为 5/64 个点位于已发布细层，排空后恢复 64/64，逐点接地和 RayCast 通过。该测试覆盖 LOD0，结束时已有 10 个点发布完整外层范围。

8 项 Windows Release 测试全部通过。火星窄带回归在同一布局下比较完整采样与延迟采样的三角形、单元分类、精确角点和形状扫掠结果。[窄带回归](tests/terrain_mesh_reuse.cpp)

```powershell
.\build-windows-native\Release\voxel_invoker_streaming.exe 64 128 --dag --voxel-density 0.0625 --centers-only --steady-batches 6
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-invoker-lod0 results-mars-dag-64-dx12 --clipmap off --terrain mars --invokers 64 --voxel-density 0.0625 --lod0-range 128 --no-clouds --no-atmosphere --no-shadows --no-taa
```

### 64 个 Invoker 同时换区与连续巡航

- 在启用渐进流式加载且至少有 16 个 Invoker 的滚动 HashDAG 路径，按等待批数和当前位置距已发布锚点的距离调度。根据近期每个 Invoker 的构建和发布成本调整批量，新增中心和外层范围使用独立预算。每批在上传 fence 后同步发布字段、网格和碰撞。`moved_sources` 记录本批推进锚点的个数，`pending_sources` 记录同一个请求快照中仍待推进的个数。[更新调度](src/world.cpp)
- 锚点前移时，根据巡航方向在主轴预取至多一个 LOD0 块宽的条带。保留中心的完整名义范围和采样间距。预测抖动或停止时继续保留条带，直至锚点再次移动，避免仅为更改预测删建块。[调度与预测](src/world.cpp) · [空间布局](src/lod.cpp)
- 布局平衡按相邻父八分区检查粗层约束，每个叶最多定位 7 个相邻父区。发布时按有序键合并旧块和新块，直接从选块八叉树自底向上生成 HashDAG。相接的块共享同批的解析格点采样，接缝重建还会复用上一批未经过粗层插值的边界值。接地网格射线从近侧开始遍历，用当前最近命中裁剪剩余节点。[布局](src/lod.cpp) · [HashDAG](src/terrain_dag.cpp) · [采样](src/terrain.cpp) · [网格射线](src/collision.cpp)
- DX12 将每帧上传配额用于有顶点数据的地形页。需要退出 GPU 常驻集的页面在批次发布时一并移除。[页面上传与发布](src/viewer.cpp)

CPU 回放中每次全员移动 6 m 后固定目标，`settled_move` 统计从目标改变到所有锚点追上并通过接地、字段 RayCast 验证的时间。DX12 回放以 1.5 m/s 连续移动 10 秒模拟时间，分别统计运行中有地形变更的单批 P50 / P95、最低 LOD0 覆盖和停下后到最新位置的追平时间。P50 / P95 按排序后的最近秩统计。首次全员覆盖和结束阶段均验证实际细层网格接地与字段碰撞。

| 火星，64 个 Invoker，0.0625 m，128 单元每边 | `3b4b9b7` | 本轮 |
| --- | ---: | ---: |
| CPU 前三次 6 m 移动的整组追平，s | 8.77–10.04 | 7.99–8.39 |
| CPU 同三次移动的单批 P50 / P95，s | 9.06 / 10.04 | 2.29 / 3.03 |
| DX12 连续巡航的单批 P50 / P95，s | 6.97 / 7.05 | 2.43 / 3.81 |
| DX12 巡航最低 LOD0 覆盖 | 5/64 | 41/64 |

DX12 对照关闭云、大气、阴影和 TAA。两版分别采集了 3 和 7 次有变更的发布，P95 取自各自的原始帧日志。本轮停下后 7.96 秒追平最新目标并恢复 64/64，期间网格与字段一起发布。CPU 压测的每次换区分成 4 批，最终布局通过 2:1 平衡检查。

默认 DX12 设置开启云、大气、阴影和 TAA。仅对照地形页上传改动时，单批 P50 / P95 从 3.63 / 5.25 秒降到 2.48 / 4.27 秒。10 秒模拟时间内，有变更的发布从 5 批增加到 8 批，最低覆盖从 33/64 升至 55/64。停下后恢复 64/64 的时间从 9.47 秒降到 6.11 秒。两轮连续巡航的墙钟时间分别为 22.43 和 24.69 秒。

```powershell
.\build-windows-native\Release\voxel_invoker_streaming.exe 64 128 --dag --voxel-density 0.0625 --centers-only --steady-batches 3
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-invoker-lod0 results-mars-dag-64-motion-upload-dx12 --clipmap off --terrain mars --invokers 64 --voxel-density 0.0625 --lod0-range 128 --no-clouds --no-atmosphere --no-shadows --no-taa
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-invoker-lod0 results-mars-dag-64-motion-upload-default-dx12 --clipmap off --terrain mars --invokers 64 --voxel-density 0.0625 --lod0-range 128
```

### 完整范围驻留的内存

完整范围压测使用火星、种子 42、64 个 Invoker、0.0625 m 采样间距和每边 128 个 LOD0 单元。回放先等到 LOD0 与完整范围均达到 64/64，再以 1.5 m/s 连续巡航 10 秒模拟时间。Win64 Release，Intel Core i7-13700KF，DX12 对照关闭云、大气、阴影和 TAA。

| 首次 LOD0 与完整范围均为 64/64 | `29fec84` | 内存优化后 |
| --- | ---: | ---: |
| 进程工作集，GiB | 30.19 | 11.76 |
| 进程私有提交，GiB | 31.20 | 12.62 |
| 全部范围加载时间，s | 98.25 | 99.49 |
| 已发布的表面三角形 | 206,304,453 | 206,304,453 |

优化后同一时刻的计量为体素数据 7.06 GiB、CPU 表面网格 2.91 GiB、碰撞 82.6 MiB、其他地形元数据 200.9 MiB。DXGI 的进程 GPU 用量为 902.0 MiB。逐次发布后的分类数据见 `stress-progress.csv`。

两轮分别用 21.40 和 10.03 秒墙钟推进 10 秒模拟时间。巡航期间的单批更新 P95 为 4.92 → 2.84 秒，采样批数分别为 7 和 4。进程峰值工作集为 36.96 → 14.23 GiB。优化后移动期间最低有 31/64 个点保持 LOD0，停下后滚动批次用 12.21 秒让全部点追平，随后用 8.45 秒发布压测要求的非滚动验证快照。两轮最终快照均通过 64/64 的细层覆盖校验，三角形总数也一致。

- 火星窄带块在网格和单元分类完成后，将可重算且远离活动单元的样本收为符号。活动单元角点与跨 LOD 插值边界保留精确值。无表面且无粗层接缝的块只用一个符号。DAG 的混合样本组用掩码和连续的精确值存储，读到省略样本时按世界格点重新求 SDF。刚体接触搜索先用已有的活动单元掩码筛出有表面的单元，再读取角点。[采样](src/terrain.cpp) · [块内 DAG](src/storage.cpp) · [刚体接触](src/collision.cpp)
- 自适应 HashDAG 的 CPU 网格保存格点上的两个坐标和剩下一个坐标的原始 double 位。接缝上的通用顶点保留原始三个 double。能放进 16 位的顶点索引使用 16 位，其他网格保留 32 位索引。接地射线先查每组 64 个三角形的包围盒，再解码候选顶点。回归逐位比较解码后的三角形坐标。[网格存储](src/terrain.cpp) · [网格射线](src/collision.cpp) · [完整性测试](tests/terrain_mesh_reuse.cpp)
- Overview 按当前后端显示 `Voxel data` 或 `Mesh AABB`，并列出 CPU 表面网格、进程内存和 GPU 用量。Memory 页给出细分。体素数据含 SDF、占用掩码及 HashDAG 世界索引，Mesh AABB 是 Mesh BVH 碰撞项中的树结构估算，GPU 数值是 DXGI 报告的进程用量。进程工作集已涵盖常驻的 CPU 地形分配。[内存显示](src/viewer.cpp) · [地形内存计量](src/world.cpp)

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-invoker-stress results-mars-dag-64-full-memory-verified --clipmap off --terrain mars --invokers 64 --voxel-density 0.0625 --lod0-range 128 --no-clouds --no-atmosphere --no-shadows --no-taa
```

### 64 个 Invoker 同时移动时的查看器帧率

2026-12-12，Windows x64 Release，Core i7-13700KF、RTX 4070 Ti SUPER。火星，种子 42，自适应 HashDAG，64 个 Invoker，采样间距 0.0625 m，LOD0 每边 128 个单元。默认云、大气、阴影、TAA 和 VSync 均开启。相机在近地固定位置，场景有 18 个动态刚体。LOD0 和完整范围均达 64/64 后，全员以 1.5 m/s 同时移动 600 个模拟步。平均 FPS 按计时段的总帧数和墙钟时间计算。

原版有 71% 的帧内时间用于固定步模拟。地形构建已在后台运行，主线程上的 Bullet 仍会在每个 60 Hz 模拟步里扫描整套静态地形，做活动 AABB 检查和碰撞岛维护。遇到慢帧时，累积的模拟步会挤到随后一帧执行，形成更长的尾部帧时间。

- 静态地形直接注册到 DBVT 碰撞宽相位，动态刚体保留在 Bullet 的模拟对象数组中。宽相位继续生成地形接触对，退役代理时移除对应的接触对和流形。流式替换仍会唤醒受影响的刚体。[物理注册](src/collision.cpp)
- 贴地射线直接沿已发布的 HashDAG 查找候选叶节点，从近侧遍历，并用最近命中裁剪后续节点。在候选叶内继续对发布的网格三角形求交。回归测试对照了网格命中位置和所属块。[世界索引](src/terrain_dag.hpp) · [回归测试](tests/invoker_streaming.cpp)

| 指标 | 原版 `f199f50` | 仅优化静态地形注册 | 两项优化后 |
| --- | ---: | ---: | ---: |
| 平均帧率（FPS） | 24.1 | 50.4 | 50.8 |
| 帧时间 P50 / P95（ms） | 35.50 / 74.65 | 16.75 / 33.19 | 16.73 / 31.09 |
| 每模拟步 P50 / P95（ms） | 11.00 / 16.06 | 8.09 / 13.18 | 7.61 / 12.28 |
| 每步导航与贴地 P50 / P95（ms） | — | 3.28 / 4.38 | 2.57 / 3.46 |
| GPU 帧时间 P95（ms） | — | 8.85 | 8.76 |
| 有变更 LOD 更新的 P95（s） | 2.87 | 2.91 | 2.90 |
| 移动中最低实际 LOD0 覆盖（个） | 30/64 | 31/64 | 31/64 |

逐帧日志记录主线程物理、导航与贴地、发布、绘制和 GPU 计时。每模拟步耗时按该帧用于模拟的 CPU 时间除以实际执行的步数。绘制时间包含提交和等待，GPU 时间取硬件时间戳。移动结束后排空流式队列，三个版本均验证了 64 个点的细层网格、碰撞和完整范围。原版、仅优化静态地形注册、两项优化的本地逐帧结果分别保存在 `results-mars-dag-64-fps-before`、`results-mars-dag-64-fps-after` 和 `results-mars-dag-64-fps-final`。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-invoker-stress results-mars-dag-64-fps-final --clipmap off --terrain mars --invokers 64 --voxel-density 0.0625 --lod0-range 128
```

### 固定树注册与 DX12 帧间重叠

沿用上节的火星配置、64 个 Invoker、0.0625 m 和每边 128 个 LOD0 单元，三个计时段开始时均为双 64/64。对照表的渲染视口为 1324×527，显示器为 60 Hz。关闭 VSync 的一轮保留相同的渲染和流式设置，统计查看器提交的帧率。

- Bullet 会把新代理先放进动态树，两步后再把未移动的代理迁入固定树。发布大批地形后，这一步会造成物理长帧。地形代理现在直接插入固定树，地形与已注册刚体的重叠对在插入时建立，固定树每步维护预算随 Bullet 的最小值限制为一次。窄相位先用形状距离和单元半对角线筛掉不可能进入接触余量的格子；投影坐标完全收敛时退出迭代。[碰撞实现](src/collision.cpp)
- DX12 允许一个已提交帧与下一帧的 CPU 模拟重叠。复用命令分配器、修改在用上传资源、发布上传过的地形页，以及读取截图前，都经过 GPU fence。逐帧日志额外记录 `Present` 和等待 fence 的耗时，GPU 时间对应最近完成的帧。[帧提交与回收](src/dx12_renderer.cpp)

| 指标 | 上轮，VSync 开 | 本轮，VSync 开 | 本轮，VSync 关 |
| --- | ---: | ---: | ---: |
| 平均帧率（FPS） | 50.8 | 59.9 | 147.9 |
| 帧时间 P50 / P95 / P99（ms） | 16.73 / 31.09 / 36.50 | 16.58 / 17.39 / 23.28 | 6.12 / 10.12 / 12.50 |
| 物理每步 P50 / P95（ms） | 4.84 / 9.68 | 2.85 / 5.37 | 2.68 / 5.83 |
| 物理每步的最大帧内均值（ms） | 90.44 | 17.02 | 45.76 |
| GPU 帧时间 P95（ms） | 8.76 | 8.71 | 4.65 |
| 等待 GPU fence P95（ms） | — | 11.83 | 4.32 |
| 有变更 LOD 更新的 P95（s） | 2.90 | 2.91 | 2.90 |
| 移动中最低实际 LOD0 覆盖（个） | 31/64 | 31/64 | 31/64 |

更新前后开 VSync 的 GPU 执行时间接近，帧时间长尾的改善主要来自主线程的碰撞和同步路径。三次回放均在同样的轨迹上推进 600 个模拟步，收尾时验证 64/64 的实际细网格接地、碰撞和完整范围。关闭 VSync 时统计提交帧率，显示器刷新率仍为 60 Hz。

同配置最大化窗口后，渲染视口为 1920×773。开启 VSync 实测平均 59.8 FPS，帧时间 P50 / P95 / P99 为 16.65 / 18.26 / 25.42 ms，GPU 帧时间 P95 为 11.75 ms。移动时最低 LOD0 覆盖为 31/64，收尾时恢复双 64/64。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
$scene = @('--clipmap','off','--terrain','mars','--invokers','64','--voxel-density','0.0625','--lod0-range','128')
& $viewer @scene --capture-invoker-stress results-mars-dag-64-fps-overlap
& $viewer @scene --capture-invoker-stress results-mars-dag-64-fps-overlap-uncapped --no-vsync
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @('--capture-invoker-stress','results-mars-dag-64-fps-overlap-maximized'))
```

### 当前 SVDAG 和自动采样线程复测

Windows x64 Release，Core i7-13700KF（24 个逻辑线程）、RTX 4070 Ti SUPER，原生 Direct3D 12，视口 1920×773，显示器 60 Hz。火星种子 42，关闭 Clipmap，采用 SVDAG 和 0.0625 m 间隔，LOD0 每边 128 单元（8 m）。开启云、大气、阴影和 TAA，使用近地固定视角。两轮都从 LOD0 和完整范围各 64/64 开始，让所有 Invoker 以 1.5 m/s 同时移动 600 个模拟步。

| VSync | 平均帧率（FPS） | 帧时间 P50（ms） | 帧时间 P95（ms） | 移动中 SDF 构建并发峰值（线程） | 移动中最低实际 LOD0 覆盖（Invoker） |
| --- | ---: | ---: | ---: | ---: | ---: |
| 开（默认） | 59.77 | 16.58 | 18.40 | 16 | 31/64 |
| 关 | 133.64 | 6.95 | 10.27 | 16 | 31/64 |

平均 FPS 按移动计时段的总帧数和墙钟时间计算。移动结束后，两轮都重新验证了 64/64 的 LOD0 网格、碰撞和完整范围。`--sdf-threads` 默认为自动，在这台机器上的构建并发上限为 16，包含发起构建的线程。`stress-validation.txt` 记录上限、并发峰值和平均 FPS，`stress-frames.csv` 记录逐帧耗时以及该帧发布批次的并发峰值。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
$scene = @('--terrain','mars','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--clipmap','off','--dag-encoding','svdag')
foreach ($mode in 'vsync','no-vsync') {
    Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @("--$mode",'--capture-invoker-stress',"results-mars64-sdf-threads-$mode"))
}
```

## 火星 64 个模型实例、流式和 Cast 对照

Windows x64 Release，Core i7-13700KF、RTX 4070 Ti SUPER，原生 Direct3D 12，视口 1920×773，60 Hz VSync，默认云、大气、阴影和 TAA。火星种子 42，关闭 Clipmap，SVDAG，0.0625 m、LOD0 每边 128 单元。模型组在每个 Invoker 起点附近放一座相同的桥，64 个实例共享资产 LOD。三轮均等到 LOD0 和完整范围双 64/64，再让 64 个 Invoker 同时以 1.5 m/s 移动 600 个模拟步。移动中实际 LOD0 覆盖最低为 31/64，收尾均恢复双 64/64。

| 指标 | 纯地形 | 64 个桥，逐帧上传 | 64 个桥，GPU 常驻页 |
| --- | ---: | ---: | ---: |
| 平均帧率（FPS） | 59.56 | 44.29 | 59.42 |
| 帧时间 P95（ms） | 18.35 | 31.33 | 18.52 |
| 绘制调用 P95（ms） | 13.83 | 26.46 | 14.05 |
| GPU 帧时间 P95（ms） | 11.82 | 14.32 | 12.73 |
| 有变更 LOD 更新 P95（ms） | 2884.1 | 2942.6 | 2934.2 |
| 模型准备 P95（ms） | 0.00 | 3.11 | 2.62 |
| 收尾时的模型 CPU LOD 数据（MiB） | 0.00 | 1.61 | 1.61 |
| 收尾时的进程工作集（MiB） | 14195.7 | 14205.5 | 14206.0 |
| 收尾时的 GPU 进程内存（MiB） | 879.6 | 879.6 | 885.2 |

首轮把模型顶点当成动态物体，每帧做世界变换、上传顶点和处理上一帧位置。最终实现将模型网格放进实例对应的 DX12 常驻顶点页。入驻、LOD、变换和选中状态变化时上传，摄像机与阴影级联分别裁剪，上传堆在 fence 完成后释放。模型 CPU LOD 内存含去重后的体素字段、砖块索引和网格。每轮各采到 4 个有变更的地形批次，纯地形与最终实现均重建 41,169 个地形块。模型准备 P95 取移动时已发布批次，包含选档和构建世界模型索引。[模型页更新](src/viewer.cpp) · [DX12 常驻页](src/dx12_renderer.cpp)

收尾后，沿各实例上方指向地面的同一组轨迹分别执行四类 Cast，每类 768 次。纯地形组命中地面，模型组命中桥面。最终实现四类各有 768 次命中返回预期实例 ID，未出现 `Unresolved`。

| 查询 | 纯地形 P50 / P95（µs） | 64 个桥，GPU 常驻页 P50 / P95（µs） |
| --- | ---: | ---: |
| RayCast | 6.6 / 10.8 | 6.8 / 9.3 |
| 球体 ShapeCast | 17.9 / 22.3 | 20.3 / 28.5 |
| 胶囊 ShapeCast | 17.8 / 21.7 | 20.7 / 29.2 |
| 盒体 ShapeCast | 18.0 / 21.6 | 21.1 / 30.7 |

本地逐帧结果在 `results-mars64-voxel-models-baseline`、`results-mars64-voxel-models-models` 与 `results-mars64-voxel-models-gpu-pages`，Cast 分位数和计数在各目录的 `model-stress-casts.csv`。下面命令复现纯地形和当前 GPU 常驻页两组。

```powershell
$viewer = '.\build-windows-native\Release\VoxelWorldViewer.exe'
$scene = @('--terrain','mars','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--clipmap','off','--dag-encoding','svdag','--vsync','--stress-model','examples/voxel-models/bridge.obj')
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @('--capture-invoker-stress','results-model-baseline','--stress-model-baseline'))
Start-Process $viewer -WindowStyle Maximized -Wait -ArgumentList ($scene + @('--capture-invoker-stress','results-model-gpu-pages'))
```


## 火星 64 个 Invoker 的 SVDAG 与 SSVDAG 对照

原 HashDAG 在块内合并内容相同的 SDF 采样节点，在世界索引中合并子引用相同的分支，采用 SVDAG 式去重。新增的 SSVDAG 在这两层比较 X、Y、Z 的 8 种镜像组合，将等价节点合并到同一个代表。遍历沿子引用累积镜像标志，用原世界坐标求值延迟采样。节点引用固定为 32 位，镜像占用其中 3 位。世界索引的叶保留具体块的字段绑定。默认编码仍为 SVDAG，可用 `--dag-encoding ssvdag` 切换。[块内编码](src/storage.cpp) · [世界索引](src/terrain_dag.cpp) · [SSVDAG 论文](https://jcgt.org/published/0006/02/01/)

Windows x64 Release，Intel Core i7-13700KF、RTX 4070 Ti SUPER，火星，种子 42，关闭 Clipmap，LOD0 间距 0.0625 m、每边 128 单元。原生查看器用两个独立进程，各自等到 64 个 Invoker 的实际 LOD0 和完整范围都就绪，在暂停状态读内存。两个快照均有 206,304,453 个地形三角形。

| 暂停时的内存指标 | SVDAG | SSVDAG |
| --- | ---: | ---: |
| 常驻 CPU 地形（MiB） | 10,489.34 | 10,489.34 |
| 体素数据含单元掩码（MiB） | 7,231.13 | 7,231.13 |
| 块内 SDF DAG（字节） | 6,748,701,564 | 6,748,701,556 |
| 世界 DAG 索引实际分配（字节） | 9,432,144 | 9,432,144 |
| 世界 DAG 分支（个） | 59,636 | 59,494 |
| 进程工作集（MiB） | 12,026.6 | 12,048.0 |
| 进程私有提交（MiB） | 12,919.8 | 12,901.0 |

世界索引减少 142 个分支，分配容量处在同一档。块内样本实际省 8 字节。进程计量还包含其他分配和页面驻留波动。火星的精确 SDF 值要逐位匹配才可镜像合并，已归并为单个符号的均匀区域也很少再贡献压缩空间。

随后在原生查看器恢复 1.5 m/s 巡航 600 个模拟步。计时从请求到发布，包含 GPU 网格上传等待。两边各采到 4 个有变更的批次，下面用实际重建量和最低 LOD0 覆盖说明两次异步流式负载。

| 原生移动更新指标 | SVDAG | SSVDAG |
| --- | ---: | ---: |
| 有变更批次耗时 P50 / P95（s） | 1.590 / 3.345 | 1.639 / 3.015 |
| 更新中重建块数（个） | 42,157 | 41,169 |
| 移动中最低实际 LOD0 覆盖（个） | 23/64 | 31/64 |

### 固定轨迹同步更新

CPU 无窗口回放从相同的 64 个出生方向和一个固定相机源开始。先发布并验证双 64/64 的暂停快照，再把所有 Invoker 一起沿区域巡航轨迹推进 4 秒，约 6 m，连续执行 8 次。每个位置都同步完成整组发布，并在计时外逐个验证实际 LOD0 网格和字段碰撞。两种编码在 9 个快照中的布局哈希、三角形数、构建和移除块数完全一致。这组全量换区的墙钟时间包含采样、网格、索引和碰撞注册。字段存储时间为工作线程累计，排序后按最近秩计 P50 和 P95，每种编码的 P95 来自 8 次移动中的最慢批次。

| 等工作量指标 | SVDAG | SSVDAG |
| --- | ---: | ---: |
| 暂停快照常驻 CPU 地形（字节） | 9,247,343,644 | 9,247,343,636 |
| 暂停快照世界 DAG 分支（个） | 46,963 | 46,838 |
| 同步更新墙钟 P50 / P95（s） | 15.218 / 15.897 | 15.539 / 16.291 |
| 字段存储线程累计 P50 / P95（CPU s） | 19.143 / 20.737 | 25.476 / 26.632 |
| 世界索引构建 P50 / P95（ms） | 233.117 / 249.388 | 242.370 / 257.094 |
| 八次移动共重建块数（个） | 395,322 | 395,322 |

等工作量下，SSVDAG 的整批更新时间 P50 增加 2.1%，字段存储 CPU 时间 P50 增加 33.1%。两种测试的暂停快照都只在块内字段省了 8 字节。原生巡航的批次耗时反映流式调度与编码的共同开销，固定轨迹用于隔离相同换区工作量下的差异。

```powershell
$scene = @('--terrain','mars','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--clipmap','off')
foreach ($mode in 'svdag','ssvdag') {
    $argsNative = $scene + @('--dag-encoding',$mode,'--capture-invoker-stress',"results-mars64-$mode-dx12")
    Start-Process '.\build-windows-native\Release\VoxelWorldViewer.exe' -Wait -ArgumentList $argsNative
    & .\build-windows-native\Release\voxel_world.exe @scene --dag-encoding $mode --resident-dag-moves 8 --out "results-mars64-$mode-fixed-moves"
}
```

## 火星 64 个 Invoker 的 SCom DAG 对照

SCom DAG 的 CPU SDF 实验模式通过 `--dag-encoding scomdag` 启用。世界索引和块内分支用 48 个立方体朝向做规范化和去重，子引用携带朝向。终端用带符号基值和 8 个单字节残差共享相似样本块，数据偏移挂在叶引用上。建网格前将砖内绝对值不超过 1 m 的有限 SDF 量化到统一的 1/2048 m 格点，保留零值及符号。砖面样本保持原值，粗细 LOD 接缝使用既有插值。超出字节残差范围的块回退为浮点终端。延迟样本仍按原世界坐标求值。去重沿用现有的块内和世界索引两层组织，默认编码是 SVDAG。[论文](https://dl.acm.org/doi/10.1145/3811365) · [朝向表](src/dag_cube.hpp) · [终端编码](src/storage.cpp)

Windows x64 Release，Intel Core i7-13700KF，火星种子 42，关闭 Clipmap，0.0625 m 间距，每边 128 个 LOD0 单元。三个独立无窗口进程使用相同的 64 个 Invoker 和一个固定相机源。暂停内存取自首次双 64/64 的已发布 CPU 地形，包含体素、CPU 网格、静态碰撞和地形元数据。随后全员沿相同路线推进 6 次，每次约 6 m，测量完整同步更新。每次发布后验证双 64/64、实际细网格和字段碰撞，再用同一批近场下探和侧扫测四类查询，每类每种编码 6,144 次。构建、生成输入和输出日志均在查询计时外。P95 以最近秩计算，六次更新的 P95 是最慢的一次。

| 指标 | SVDAG | SSVDAG | SCom DAG |
| --- | ---: | ---: | ---: |
| 暂停常驻 CPU 地形（MiB） | 8825.82 | 8825.82 | 8717.57 |
| 体素数据含单元掩码（MiB） | 6123.47 | 6123.47 | 6015.18 |
| 块内 SDF DAG（MiB） | 5463.60 | 5463.60 | 5355.31 |
| 世界 DAG 索引（MiB） | 6.62 | 6.62 | 6.62 |
| 世界 DAG 分支（个） | 46,963 | 46,838 | 46,815 |
| CPU 渲染网格（MiB） | 2473.85 | 2473.85 | 2473.89 |
| 静态碰撞（MiB） | 68.66 | 68.66 | 68.66 |
| 地形元数据（MiB） | 159.84 | 159.84 | 159.84 |
| 相对残差终端块（个） | 0 | 0 | 947,757 |
| 暂停时的三角形（个） | 171,468,909 | 171,468,909 | 171,475,023 |
| 同步更新 P50 / P95（s） | 15.317 / 16.013 | 15.593 / 16.306 | 19.875 / 20.734 |
| 字段存储 P50 / P95（累计 CPU s） | 19.133 / 19.583 | 24.873 / 26.063 | 78.675 / 81.339 |
| 世界索引构建 P50 / P95（ms） | 228.64 / 235.87 | 233.79 / 238.23 | 251.28 / 271.08 |
| 六次移动共重建（块） | 295,819 | 295,819 | 295,819 |
| RayCast P50 / P95 / P99（µs） | 12.3 / 16.7 / 20.3 | 12.8 / 16.9 / 19.3 | 12.5 / 16.7 / 19.7 |
| 球体 ShapeCast P50 / P95 / P99（µs） | 29.6 / 37.6 / 45.0 | 29.7 / 37.7 / 43.0 | 29.9 / 37.6 / 42.6 |
| 胶囊 ShapeCast P50 / P95 / P99（µs） | 29.7 / 37.0 / 45.9 | 29.7 / 36.9 / 43.0 | 30.0 / 37.0 / 42.8 |
| 盒体 ShapeCast P50 / P95 / P99（µs） | 33.3 / 54.0 / 182.0 | 33.4 / 53.7 / 184.3 | 33.4 / 53.7 / 191.9 |

七个快照的布局哈希、块数及构建和移除的块数均一致。SCom DAG 的暂停地形分配相对 SVDAG 减少 **108.25 MiB（1.23%）**，同步更新 P50 增加 **29.8%**。字段存储累计 CPU 时间 P50 从 19.13 增至 78.67 CPU 秒，包含朝向规范化与残差合并。SCom DAG 的插值位置会随样本量化变化，退化三角形过滤后的三角形总数也有变化。

### 查询结果与接触距离误差

SSVDAG 与 SVDAG 的查询状态、初始重叠和接触距离逐条一致。三种编码均无未判定查询。下表的误差按同一条路径上的首个接触距离计算，以 SVDAG 为基准。

| 查询 | 共同命中（次） | 状态差异（次） | 初始重叠差异（次） | 距离绝对误差 P50 / P95 / P99 / 最大（mm） |
| --- | ---: | ---: | ---: | ---: |
| RayCast | 4,916 | 0 | 0 | 0.048 / 0.145 / 0.188 / 0.378 |
| 球体 ShapeCast | 4,916 | 0 | 0 | 0.047 / 0.148 / 0.189 / 0.397 |
| 胶囊 ShapeCast | 4,916 | 0 | 0 | 0.047 / 0.148 / 0.189 / 0.397 |
| 盒体 ShapeCast | 4,923 | 0 | 0 | 0.049 / 0.151 / 0.227 / 24.734 |

盒体 ShapeCast 在 4,923 个共同命中里有 23 个距离偏差超过 1 mm，其中最大的一笔为第 1 次换区的第 250 号查询，两个接触距离分别为 0.803665928466 m 和 0.778932308627 m。SDF 样本误差上限约 0.488 mm，扫掠接触距离另由实际结果衡量。

```powershell
$scene = @('--terrain','mars','--seed','42','--invokers','64','--voxel-density','0.0625','--lod0-range','128','--clipmap','off')
foreach ($mode in 'svdag','ssvdag','scomdag') {
    & .\build-windows-native\Release\voxel_world.exe @scene --dag-encoding $mode --resident-dag-moves 6 --resident-dag-casts --warmup 6 --queries 1024 --out "results-mars64-scom-dag-$mode"
}
```

`resident-dag-moves.csv` 保存暂停快照和逐次换区数据。`resident-dag-casts.csv` 保存逐条查询耗时、状态、初始重叠与接触距离。

## 自适应 HashDAG 更新优化

2026-12-11 在同一台 Windows x64 Release 工作站上顺序运行初版 `86c099c` 和优化版，使用下节相同的 Classic 回放参数。每档统计 15 次有块变更的同步更新。测量时原有查看器在后台运行，两个版本使用同一回放轨迹和查询输入。

| LOD0 间距 | HashDAG 更新 P50，ms | HashDAG 更新 P95，ms | P50 / P95 降幅 | 同轮 Grid + 3D Clipmap P50 / P95，ms |
| --- | ---: | ---: | ---: | ---: |
| 0.125 m | 798.22 → 435.72 | 943.03 → 522.17 | 45.4% / 44.6% | 518.44 / 655.36 |
| 0.0625 m | 998.47 → 563.82 | 1130.65 → 652.91 | 43.5% / 42.3% | 644.82 / 774.83 |

0.0625 m 档的 LOD 选择 P95 从 235.06 ms 降到 91.57 ms。字段存储和网格构建的工作线程累计 P95 分别从 3469.43 ms 降到 465.64 ms，以及从 3784.36 ms 降到 1590.68 ms。两个间距分别复用了约 3249 万和 3308 万个跨 LOD 内部样本，`frames.csv` 的 `reused_lod_samples` 列记录逐批数量。

### 通用更新路径的优化方法

- **快速定位邻块和找出变更。** 规划时用紧凑八叉树按坐标位定位叶节点，从细到粗传播 2:1 约束。规划结果与已发布块按有序键合并，重建新增块和接缝依赖发生变化的旧块。[布局与变更检测](src/lod.cpp) · [更新计划](src/world.cpp)
- **跨 LOD 复用世界格点。** 新块在上一版世界 DAG 中查找相交的旧叶，复用两边采样格点重合且落在两个块内部的样本。同一格点的解析 SDF 可直接复用，边界按新 LOD 邻接关系重算。已有块的内部网格和单元分类也能在仅修改接缝时继续使用。[采样与内部网格复用](src/terrain.cpp)
- **减少字段构建分配和网格遍历。** 块内 DAG 的 2×2×2 样本组和分支使用线程本地的开放寻址表去重。散列指纹相同时比较完整内容，保持样本精度。Marching Cubes 顺序读取本批的采样缓冲，发布以后由 DAG 提供查询数据。[块内 DAG](src/storage.cpp) · [网格构建](src/terrain.cpp)

布局、驻留块数、字段和地形内存计量在本次 Classic 回放中逐帧一致。RayCast 与三种 ShapeCast 对 Grid 基线的逐条结果差异仍为零。查询延迟在回放间有波动，0.0625 m 档盒体 ShapeCast P95 为 146.8 → 159.8 µs。

## 自适应 HashDAG 与 Grid + 3D Clipmap

Windows 10 x64 Release，Core i7-13700KF，Classic 地形，种子 42。两种模式分别重放同一条轨迹。全星球覆盖，2 名移动 Invoker 加 1 个摄像机 Invoker，LOD0 每边 64 个单元。每种间距各跑 31 帧，每两帧更新一次地形，共 15 次有块变更的更新。每类查询 2,976 次，约四分之三位于已加载 Invoker 附近，其余使用较长的扫掠路径。本轮回放中 Invoker 单次更新可移动逾百米，覆盖连续换块负载。

### 地形内存与更新

| LOD0 间距 | 方案 | 字段峰值 MiB | 常驻地形峰值 MiB | 新旧并存估算 MiB | 初始加载 ms | 更新 P50 / P95 ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 0.125 m | Grid + 3D Clipmap | 406.94 | 511.18 | 728.67 | 1091.08 | 511.78 / 631.04 |
| 0.125 m | 自适应 HashDAG | 516.39 | 620.08 | 888.01 | 1463.68 | 792.28 / 938.17 |
| 0.0625 m | Grid + 3D Clipmap | 454.87 | 562.31 | 831.05 | 1330.39 | 641.61 / 745.88 |
| 0.0625 m | 自适应 HashDAG | 577.50 | 684.36 | 1015.51 | 1785.80 | 1052.33 / 1203.98 |

字段峰值按发布数据的计量容量统计，涵盖 SDF 样本、单元行掩码和网格复用索引，共享字段只计一次。常驻地形还计入静态物理对象、CPU 网格和元数据。新旧并存估算为发布前常驻地形加待发布数据。三个内存指标均为 CPU 侧地形计量。更新使用同步回放的墙钟时间，涵盖 LOD 选择、采样、存储、网格、碰撞准备及发布。

| LOD0 间距 | 方案 | 采样与字段构建 P95，工作线程累计 ms | 世界 DAG 索引构建 P95，墙钟 ms |
| --- | --- | ---: | ---: |
| 0.125 m | Grid + 3D Clipmap | 6925.79 | — |
| 0.125 m | 自适应 HashDAG | 8746.80 | 14.26 |
| 0.0625 m | Grid + 3D Clipmap | 8285.45 | — |
| 0.0625 m | 自适应 HashDAG | 11431.02 | 11.75 |

### RayCast 与 ShapeCast

单次查询延迟为 P95 / P99，单位 µs。

| LOD0 间距 | 方案 | RayCast | 球体 ShapeCast | 胶囊 ShapeCast | 盒体 ShapeCast |
| --- | --- | ---: | ---: | ---: | ---: |
| 0.125 m | Grid + 3D Clipmap | 9.3 / 14.3 | 22.2 / 27.0 | 22.2 / 30.5 | 28.7 / 65.6 |
| 0.125 m | 自适应 HashDAG | 8.0 / 11.8 | 19.5 / 24.5 | 19.7 / 27.7 | 27.8 / 88.9 |
| 0.0625 m | Grid + 3D Clipmap | 9.0 / 14.3 | 21.6 / 26.2 | 26.5 / 71.0 | 99.1 / 197.1 |
| 0.0625 m | 自适应 HashDAG | 9.0 / 13.3 | 23.3 / 28.5 | 28.7 / 96.0 | 147.0 / 314.8 |

两种模式在本次回放的命中状态、初始重叠标记和命中距离逐条一致，距离容差为 10⁻⁸ m，未出现未判定查询。HashDAG 的字段峰值增加约 27%，常驻地形峰值增加约 21%–22%。在 0.0625 m 下，更新 P95 增加约 61%，盒体 ShapeCast P95 增加约 48%。

```powershell
foreach ($step in '0.125', '0.0625') {
    .\build-windows-native\Release\voxel_world.exe --compare-terrain --voxel-density $step --lod0-range 64 --frames 31 --queries 96 --stream-every 2 --warmup 6 --bodies 0 --invokers 2 --seed 42 --out "results-adaptive-dag-$step"
}
```

`frames.csv` 提供逐帧内存和构建耗时，`streaming.csv` 汇总更新和内存，`summary.csv` 给出每类查询的延迟和结果差异。

## 多 Invoker 3D Clipmap

本节数据收录于 2026-11-22 的提交 `d41856c`。当时的报告将 CPU 记为 Ryzen 7 5800X，现有日志无法独立核对该型号。火星 64 个 Invoker 和自适应 HashDAG 对照的本机复测使用 Intel Core i7-13700KF。

全星球回放使用种子 42、48 个动态刚体、2 个移动演员 Invoker 和 1 个跟随演员移动的摄像机 Invoker。四个后端各跑 360 帧，每类查询 5,760 次，每两帧调度一次地形更新。四个后端使用相同的轨迹、查询输入和数据 LOD。原生查看器另在 Direct3D 12 硬件模式下生成了四种后端的 LOD 线框截图，Win64 和 WSL 的无窗口自检均通过。

### Win64 Release 查询

单次查询延迟以微秒计，格式为 P95 / P99。

| 方案 | RayCast | 球 ShapeCast | 胶囊 ShapeCast | 盒子 ShapeCast |
| --- | ---: | ---: | ---: | ---: |
| 网格 BVH | 2.60 / 4.30 | 25.90 / 31.10 | 37.20 / 46.20 | 48.40 / 58.20 |
| 均匀网格 | 1.30 / 2.00 | 3.60 / 5.90 | 3.20 / 4.90 | 3.70 / 9.10 |
| HashDAG | 2.00 / 2.90 | 4.30 / 6.20 | 3.80 / 5.20 | 4.40 / 9.10 |
| OpenVDB | 3.10 / 5.00 | 6.00 / 9.50 | 4.70 / 6.60 | 5.70 / 10.40 |

三种体素后端的命中状态、初始重叠标记和 TOI 距离逐条一致，TOI 比较容差为 10⁻⁸ 米。默认回放没有未判定查询。相对三角网格，RayCast 和胶囊各有 1 次命中分类差异，球和盒子完全一致。共同命中的 TOI 距离差 P95 为 0.38–0.49 米。Windows 上 OpenVDB 的 RayCast P95 和 P99 略高于网格 BVH，三类 ShapeCast 均更快。

### Win64 Release 移动成本与内存

179 次调度中有 29 次更新了块。各后端一共访问 10,496 个窗口进出位置，1,676 个块的有效 LOD 发生变化，连同受接缝影响的邻块共重建并替换 3,562 个块。初始加载单独统计。

| 方案 | 初始加载 ms | 完整更新 P95 ms | 调度 P95 ms | 碰撞发布 P95 ms | 无块变更 P95 ms | 地形峰值 MiB | 新旧并存估算 MiB | 进程峰值 MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 网格 BVH | 791.06 | 322.90 | 0.634 | 41.511 | 0.0021 | 57.10 | 62.38 | 87.31 |
| 均匀网格 | 699.47 | 303.31 | 0.629 | 1.371 | 0.0024 | 46.75 | 61.80 | 75.96 |
| HashDAG | 1176.38 | 548.85 | 0.632 | 2.381 | 0.0023 | 69.30 | 93.47 | 113.59 |
| OpenVDB | 1171.62 | 426.54 | 0.677 | 8.400 | 0.0029 | 120.96 | 142.13 | 247.25 |

完整更新、调度和碰撞发布的 P95 按发生块变更的 29 次更新计算。完整更新包括调度、重采样、字段构建、Marching Cubes 和碰撞发布。原生查看器把字段和网格构建放在后台，发布前继续使用上一批地形。碰撞发布仍在主线程执行，查看器还会打包并上传 CPU 网格，这部分和 GPU 内存均未计入此表。

地形峰值包含字段、静态碰撞、CPU 渲染网格和调度元数据。新旧并存估算取当前地形加待发布的字段及网格的峰值。单后端独立进程的峰值取 Windows 的 `PeakWorkingSet64`，包含应用分配器和依赖库的开销。48 个刚体的固定步耗时 P95 依次为 1.18、0.99、1.11、1.41 ms，回放末尾各方案均无刚体中心低于解析地面 1 米以上。

### Win64 胶囊压力测试

全星球回放 120 帧，五类各 720 次。按网格 BVH、均匀网格、HashDAG 和 OpenVDB 的顺序，整体 P95 分别为 237.60、18.00、20.60、25.70 µs。擦边组的 P99 分别为 164.50、197.10、201.50、216.60 µs。三个体素后端结果一致，各有 2 次未判定，分别出现在擦边和跨块长扫掠。每个体素后端与 BVH 有 247 次命中分类差异，其中 244 次来自起始重叠组。

### WSL Release 交叉验证

同一条全星球轨迹在 WSL Ubuntu 20.04、GCC 9.4、Bullet3 3.24 和 OpenVDB 6.2 下的结果。进程 RSS 按单后端独立回放，用 `/usr/bin/time -f %M` 测量。

| 方案 | RayCast P95 µs | 球 P95 µs | 胶囊 P95 µs | 盒子 P95 µs | 完整更新 P95 ms | 地形峰值 MiB | 进程峰值 RSS MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 网格 BVH | 3.42 | 22.94 | 31.54 | 46.65 | 367.96 | 60.80 | 92.14 |
| 均匀网格 | 1.62 | 3.26 | 2.76 | 3.27 | 336.83 | 50.56 | 81.63 |
| HashDAG | 2.76 | 4.19 | 3.38 | 4.13 | 737.91 | 73.11 | 117.25 |
| OpenVDB | 2.95 | 4.20 | 3.11 | 3.76 | 431.99 | 125.11 | 318.80 |

关闭全星球回退、只保留 Invoker 窗口的地表时，180 帧回放中，网格 BVH、均匀网格、HashDAG 和 OpenVDB 的地形峰值分别为 26.52、25.99、39.84 和 37.62 MiB。

WSL 的 3,600 次胶囊压力查询中，四个后端的 P95 依次为 189.96、15.55、17.38、17.78 µs。命中和未判定数与 Windows 一致。擦边组的均匀网格 P99 为 130.84 µs，BVH 为 126.72 µs。

### 复跑

```powershell
.\build-windows-native\dist\voxel_world.exe --self-test
.\build-windows-native\dist\voxel_world.exe --scheme all --global --frames 360 --queries 16 --stream-every 2 --out results-clipmap-win
.\build-windows-native\dist\voxel_world.exe --scheme all --global --capsule-stress --frames 120 --queries 30 --stream-every 2 --bodies 0 --out results-clipmap-win-capsule
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-dir results-clipmap-native
```

```bash
./build/voxel_world --scheme all --global --frames 360 --queries 16 --stream-every 2 --out results-clipmap
./build/voxel_world --scheme all --global --capsule-stress --frames 120 --queries 30 --stream-every 2 --bodies 0 --out results-clipmap-capsule
./build/voxel_world --scheme all --frames 180 --queries 12 --stream-every 2 --out results-clipmap-local
for scheme in mesh grid dag vdb; do
  /usr/bin/time -f %M -o "results-clipmap/peak-$scheme.kib" ./build/voxel_world --scheme "$scheme" --global --frames 360 --queries 16 --stream-every 2 --out "results-clipmap/rss-$scheme"
done
```

`summary.csv` 给出查询延迟与准确性，`streaming.csv` 汇总移动和内存，`frames.csv` 记录逐帧的调度、网格构建、碰撞发布及各 LOD 块数。

## 旧版距离 LOD 基线

2026-11-20 的提交 `2902014` 收录了这组单线程 Release 结果。原报告记录的环境为 Ryzen 7 5800X、WSL Ubuntu 20.04、GCC 9.4、Bullet3 3.24 和 OpenVDB 6.2。每组方案重放同一种子、相同的移动 Invoker 轨迹与查询。网格基线使用 Bullet 的静态三角网格 BVH，扫掠形状在栈上构造。计时包含宽相、字段访问、求交和未判定查询的全部开销。

### 默认回放

种子 42，2 个移动 Invoker、48 个刚体、90 帧，每种查询 1,080 次。表中单位为微秒，格式为 P95 / P99。

| 方案 | RayCast | 球 ShapeCast | 胶囊 ShapeCast | 盒子 ShapeCast |
| --- | ---: | ---: | ---: | ---: |
| 网格 BVH | 3.81 / 6.72 | 25.11 / 36.38 | 32.99 / 51.38 | 50.44 / 71.44 |
| 均匀网格 | 1.44 / 2.39 | 3.68 / 7.63 | 2.92 / 15.77 | 3.59 / 21.90 |
| HashDAG | 2.43 / 3.45 | 4.05 / 6.67 | 3.16 / 9.09 | 3.73 / 23.48 |
| OpenVDB | 1.82 / 3.01 | 3.97 / 6.87 | 3.13 / 5.60 | 3.67 / 13.67 |

种子 137 和 271828 的默认回放，以及种子 42 的全星球加载回放，同样在四种查询的 P95、P99 上低于网格 BVH。四组共测 25,440 次查询/方案，字段方案的命中分类与网格一致，未判定数为 0。种子 42 默认回放的共同命中 TOI 距离差 P95 在 0.37–0.42 米之间。

### 胶囊压力测试

随机变化胶囊半径、圆柱段长度和朝向，各类 540 次/种子。以下为种子 42 的 P95，单位为微秒。

| 场景 | 网格 BVH | 均匀网格 | HashDAG | OpenVDB |
| --- | ---: | ---: | ---: | ---: |
| 倾斜 | 76.67 | 6.02 | 8.00 | 8.37 |
| 擦边 | 112.95 | 42.83 | 45.50 | 45.05 |
| 跨块长扫掠 | 278.34 | 32.05 | 37.60 | 25.42 |
| 明确未命中 | 1.94 | 1.32 | 1.35 | 1.39 |
| 起始重叠 | 32.54 | 5.33 | 6.33 | 6.29 |

三个种子下，三种字段方案在五类场景各自的 P95、P99 均低于 BVH。擦边的差距最小，例如种子 42 的擦边 P99 为 102.81–114.78 µs，BVH 为 138.16 µs。三个种子合计 8,100 次压力查询/方案，各字段方案出现 4 次未判定。

与网格的 615 次命中分类差异/字段方案中，605 次出在专门的起始重叠组。字段能判断体积重叠并返回 `t=0`，向外扫掠时 Bullet 三角网格回调可能返回未命中。其余 10 次发生在压力组的其他场景，结果会受三线性零面和三角化表面的差异影响。

### 优化与代价

- RayCast 用块内行位掩码跳过同号单元，DDA 增量步进。连续段直接生成三次多项式，在单调区间里用有边界的 Newton 迭代和二分找首根。长斜向查询按扫掠体的时间区间枚举块，避免遍历整个三维包围盒。
- 均匀网格批量读取相邻行，HashDAG 的八角采样复用共同父路径，OpenVDB 的八角采样在同一叶节点内直接读取。查询仍访问各自的原始字段存储，公共索引只保留单元标记。
- ShapeCast 用字段支撑点的射线求出命中上界，用单元边上的零点截取零面的包围盒。根据形状的分离轴，以及三线性切平面的余项和单元边界限制，排除无法在上界之前接触的时间区间。对剩余区域继续细分，保留 0.75 米的搜索步长容差和显式 `Unresolved` 返回。
- 种子 42 的默认回放中，行位掩码使每个字段方案的峰值已发布碰撞内存增加约 0.23 MiB。总量为均匀网格 3.17、网格 BVH 4.22、HashDAG 6.94、OpenVDB 6.34 MiB。全星球加载时，当前每块独立 OpenVDB 树约为 80.65 MiB，均匀网格约为 11.18 MiB。查询优势与内存占用需要一起评估。

### 旧版命令

```bash
./build/voxel_world --scheme all --out results-query-opt
./build/voxel_world --scheme all --seed 137 --frames 120 --queries 20 --out results-query-opt-137
./build/voxel_world --scheme all --seed 271828 --frames 120 --queries 20 --out results-query-opt-271828
./build/voxel_world --scheme all --global --frames 24 --queries 20 --out results-query-opt-global
./build/voxel_world --scheme all --capsule-stress --frames 90 --queries 30 --bodies 0 --out results-capsule-opt
```

这些命令复现旧版参数。当前版本会使用 3D Clipmap。胶囊压力组可用 `--seed 137` 或 `--seed 271828` 切换种子。`summary.csv` 给出总延迟和同一输入的命中对照，`capsule-cases.csv` 按场景给出对照。
