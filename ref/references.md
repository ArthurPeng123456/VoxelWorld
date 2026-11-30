# 参考资料索引

本目录汇总 `VoxelWorld` 代码与文档中引用的外部资料。原始链接来自 `README.md`、`PLAN.md`、`MATERIALS.md`、`BENCHMARK.md`；此处按主题重新归类，便于追溯技术依据。

## 1. 大世界坐标与 GPU 精度

- UE5 Large World Coordinates: DoubleFloat 与 translated world space
  https://dev.epicgames.com/documentation/en-us/unreal-engine/large-world-coordinates-rendering-in-unreal-engine-5
- Andrew Thall, *Extended-Precision Floating-Point Numbers for GPU Computation*（Two-Sum / Fast-Two-Sum / 4097 Split / Two-Product，双 float df64 实现依据）
  项目实现见 `src/shaders/df64.hlsli`。

## 2. 大气散射

- Eric Bruneton, *Precomputed Atmospheric Scattering*（相函数、单次散射与积分关系参考）
  https://ebruneton.github.io/precomputed_atmospheric_scattering/atmosphere/functions.glsl
  项目实现见 `src/shaders/atmosphere.hlsl`，当前为单次散射实时近似，未做预计算散射查找表。

## 3. 阴影（CSM）

- Cascaded Shadow Maps（Microsoft Learn）
  https://learn.microsoft.com/en-us/windows/win32/dxtecharts/cascaded-shadow-maps

## 4. HDR 与色调映射

- DirectXTK12, *Using HDR rendering*
  https://github.com/microsoft/DirectXTK12/wiki/Using-HDR-rendering
- Krzysztof Narkowicz, *ACES filmic tone mapping curve*
  https://knarkowicz.wordpress.com/2016/01/06/aces-filmic-tone-mapping-curve/

## 5. 体积云

- CIG / Star Citizen Monthly Report（轨道体积云工程参考）
  https://robertsspaceindustries.com/en/comm-link/transmission/18251-Star-Citizen-Monthly-Report-July-2021
- Guerrilla Games, *Nubis: Authoring Real-Time Volumetric Cloudscapes with the Decima Engine*（天气与噪声分层建模）
  https://www.guerrilla-games.com/read/nubis-authoring-real-time-volumetric-cloudscapes-with-the-decima-engine

## 6. 时域抗锯齿 / 时域重建

- Brian Karis, *High Quality Temporal Supersampling*（Advances in Realtime Rendering, 2014）
  https://www.advances.realtimerendering.com/s2014/index.html
- Marco Salvi, *Temporal Supersampling and Variance Clipping*（NVIDIA GDC 2016）
  https://developer.download.nvidia.com/gameworks/events/GDC2016/msalvi_temporal_supersampling.pdf

## 7. 地表材质与纹理

- Deliot / Heitz, *Random Texture Tiling*（随机铺贴、投影轴随机化思路）
  https://eheitzresearch.wordpress.com/738-2/
- *Surface Gradient Based Bump Mapping Framework*（JCGT 0009/03/04）
  https://jcgt.org/published/0009/03/04/
- *LEAN Mapping*（粗糙度方差补偿的完整方法，项目仅做实时近似）
  https://userpages.cs.umbc.edu/olano/papers/lean/
- FastAtlas 作者项目页（2025）
  https://www.cs.ubc.ca/labs/imager/tr/2025/fastatlas/
  论文：https://arxiv.org/html/2502.17712v1
- TABI 作者项目页（2026）
  https://www.cs.ubc.ca/labs/imager/tr/2026/tabi/
  论文：https://arxiv.org/html/2602.07782v1

## 8. 物理引擎与碰撞

- Bullet3 源码
  https://github.com/bulletphysics/bullet3
- Bullet 碰撞算法接口 `btCollisionAlgorithm`
  https://github.com/bulletphysics/bullet3/blob/master/src/BulletCollision/BroadphaseCollision/btCollisionAlgorithm.h
- Matthias Müller et al., *SDF contact point optimization*
  https://mmacklin.com/sdfcontact.pdf
- Bullet SDF 形状 `btSdfCollisionShape` / `btMiniSDF`
  https://github.com/bulletphysics/bullet3/blob/master/src/BulletCollision/CollisionShapes/btSdfCollisionShape.cpp
- Bullet 场景查询源码
  https://github.com/bulletphysics/bullet3/blob/master/src/BulletCollision/CollisionDispatch/btCollisionWorld.cpp
- 凸体-凹体碰撞算法
  https://github.com/bulletphysics/bullet3/blob/master/src/BulletCollision/CollisionDispatch/btConvexConcaveCollisionAlgorithm.cpp
- Debian Bullet 3.24 源码包
  https://packages.debian.org/source/bookworm/bullet

## 9. 其他工具链

- Visual Studio C++ 安装说明
  https://learn.microsoft.com/en-us/cpp/build/vscpp-step-0-installation
- DXGI 显存统计字段 `DXGI_QUERY_VIDEO_MEMORY_INFO`
  https://learn.microsoft.com/en-us/windows/win32/api/dxgi1_4/ns-dxgi1_4-dxgi_query_video_memory_info
- DXGI 可变刷新率 / 撕裂呈现
  https://learn.microsoft.com/en-us/windows/win32/direct3ddxgi/variable-refresh-rate-displays
- Unreal Insights 计时工具（规划文档中的对照思路，当前项目未接入）
  https://dev.epicgames.com/documentation/unreal-engine/timing-insights-in-unreal-engine

## 10. 第三方数据与许可

- Marching Cubes 查表数据来自 VTK 9.3.1，许可见 `third_party/VTK-Copyright.txt`。
- Windows 依赖源码（脚本按 SHA-256 校验下载）：
  - Imath 3.2.1
  - oneTBB 2022.3.0
  - OpenVDB 13.0.0
  - Bullet3 3.24（FetchContent，Debian 源码包）
- WSL/Linux 可使用系统 `libopenvdb-dev libtbb-dev libboost-dev libboost-iostreams-dev`。

> 备注：部分论文链接为作者主页或预印本；项目实现是移植其算法流程，并非逐位复刻，平台、着色模型与优化路径可能不同，详见 `MATERIALS.md` 的“边界”说明。
