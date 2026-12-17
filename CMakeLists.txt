cmake_minimum_required(VERSION 3.16)
project(VoxelWorld LANGUAGES CXX)

# OPENVDB_ROOT / TBB_ROOT 这类大写 <PKG>_ROOT 变量由下面显式指定，
# 新版 CMake 需要打开 CMP0144 才会把它们当搜索根使用。
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()

# Bullet's ABI and every translation unit must agree on btScalar precision.
add_compile_definitions(BT_USE_DOUBLE_PRECISION)

option(VOXEL_SYSTEM_BULLET "Use an installed Bullet SDK instead of the pinned Bullet3 source" OFF)
option(VOXEL_ENABLE_ASAN "Enable AddressSanitizer for correctness checks" OFF)
set(VOXEL_BULLET_ARCHIVE "" CACHE FILEPATH "Optional local copy of the pinned Bullet3 archive")
if(VOXEL_SYSTEM_BULLET)
    find_package(Bullet REQUIRED)
else()
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    set(bullet_archive https://deb.debian.org/debian/pool/main/b/bullet/bullet_3.24+dfsg.orig.tar.xz)
    if(VOXEL_BULLET_ARCHIVE)
        set(bullet_archive "${VOXEL_BULLET_ARCHIVE}")
    endif()
    FetchContent_Declare(bullet
        URL "${bullet_archive}"
        URL_HASH SHA256=43c1edae2024ba18bb5d7bfd3bb2394b066a79151a29789504a2d8efcdc333d7
        SOURCE_SUBDIR unused TIMEOUT 120)
    if(CMAKE_VERSION VERSION_LESS 3.18)
        FetchContent_GetProperties(bullet)
        if(NOT bullet_POPULATED)
            FetchContent_Populate(bullet)
        endif()
    else()
        FetchContent_MakeAvailable(bullet)
    endif()
    set(BULLET_PHYSICS_SOURCE_DIR "${bullet_SOURCE_DIR}")
    set(BULLET_VERSION 3.24)
    add_subdirectory("${bullet_SOURCE_DIR}/src/LinearMath" "${bullet_BINARY_DIR}/LinearMath")
    add_subdirectory("${bullet_SOURCE_DIR}/src/BulletCollision" "${bullet_BINARY_DIR}/BulletCollision")
    add_subdirectory("${bullet_SOURCE_DIR}/src/BulletDynamics" "${bullet_BINARY_DIR}/BulletDynamics")
    set(BULLET_INCLUDE_DIRS "${bullet_SOURCE_DIR}/src")
    set(BULLET_LIBRARIES BulletDynamics BulletCollision LinearMath)
endif()
# ========== oneTBB：自动定位本机 oneAPI 安装 ==========
# 本机实际位于 C:/Program Files (x86)/Intel/oneAPI/tbb/2023.2。
# 只有当前 TBB_ROOT 里找不到 TBBConfig.cmake 时，才去候选目录里挑一个可用的。
set(CMAKE_FIND_PACKAGE_PREFER_CONFIG ON)
set(TBB_ROOT "C:/Program Files (x86)/Intel/oneAPI/tbb/2023.2" CACHE PATH "oneTBB 安装根目录")
if(NOT EXISTS "${TBB_ROOT}/lib/cmake/tbb/TBBConfig.cmake")
    foreach(_tbb_candidate
            "C:/Program Files (x86)/Intel/oneAPI/tbb/2023.2"
            "C:/Program Files (x86)/Intel/oneAPI/tbb/latest"
            "D:/software/tbb/tbb/2023.2"
            "$ENV{TBB_ROOT}")
        if(_tbb_candidate AND EXISTS "${_tbb_candidate}/lib/cmake/tbb/TBBConfig.cmake")
            set(TBB_ROOT "${_tbb_candidate}" CACHE PATH "oneTBB 安装根目录" FORCE)
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${TBB_ROOT}/lib/cmake/tbb/TBBConfig.cmake")
    message(FATAL_ERROR
        "找不到 oneTBB 的 CMake 包：${TBB_ROOT}/lib/cmake/tbb/TBBConfig.cmake\n"
        "请用 -DTBB_ROOT=<oneTBB 安装根目录> 指定（目录下应有 lib/cmake/tbb 与 bin/tbb12.dll）。")
endif()
if(NOT TBB_DIR OR NOT EXISTS "${TBB_DIR}/TBBConfig.cmake")
    set(TBB_DIR "${TBB_ROOT}/lib/cmake/tbb" CACHE PATH "TBB CMake package directory" FORCE)
endif()
message(STATUS "oneTBB root: ${TBB_ROOT}")
find_package(TBB REQUIRED)
find_package(Threads REQUIRED)

# ========== OpenVDB：按配置选择 x64-Debug / x64-Release 两套安装 ==========
# 安装根下是两套独立安装，各自带 lib/cmake/OpenVDB：Debug 安装导出 DEBUG 配置，
# Release 安装导出 RELWITHDEBINFO 配置，正好和 Ninja 单配置生成器的 CMAKE_BUILD_TYPE 对应。
set(VCPKG_HOOK_OPENPACKAGE_OpenVDB OFF CACHE INTERNAL "禁止 vcpkg 接管 OpenVDB 的依赖查找")
set(VOXEL_OPENVDB_INSTALL_ROOT "D:/UE/openvdb-14.0.0/out/install" CACHE PATH "OpenVDB installation root containing x64-Debug and x64-Release")
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(_voxel_openvdb_config "x64-Debug")
else()
    set(_voxel_openvdb_config "x64-Release")
endif()
if(NOT CMAKE_BUILD_TYPE AND CMAKE_CONFIGURATION_TYPES)
    message(STATUS
        "多配置生成器：OpenVDB 统一使用 ${_voxel_openvdb_config} 安装，"
        "需要区分 Debug/Release 请改用 Ninja 单配置生成器或 -DVOXEL_OPENVDB_INSTALL_ROOT=<只含一套安装的根>。")
endif()
set(_voxel_openvdb_default_root "${VOXEL_OPENVDB_INSTALL_ROOT}/${_voxel_openvdb_config}")
if(NOT EXISTS "${_voxel_openvdb_default_root}/lib/cmake/OpenVDB/OpenVDBConfig.cmake")
    # 只装了另一套配置时回退，避免因为选错目录直接 FATAL_ERROR
    if(_voxel_openvdb_config STREQUAL "x64-Debug")
        set(_voxel_openvdb_alt "${VOXEL_OPENVDB_INSTALL_ROOT}/x64-Release")
    else()
        set(_voxel_openvdb_alt "${VOXEL_OPENVDB_INSTALL_ROOT}/x64-Debug")
    endif()
    if(EXISTS "${_voxel_openvdb_alt}/lib/cmake/OpenVDB/OpenVDBConfig.cmake")
        message(STATUS "OpenVDB ${_voxel_openvdb_config} 未安装，回退使用 ${_voxel_openvdb_alt}")
        set(_voxel_openvdb_default_root "${_voxel_openvdb_alt}")
    endif()
endif()
set(VOXEL_OPENVDB_ROOT "${_voxel_openvdb_default_root}" CACHE PATH "OpenVDB installation prefix")
if(NOT EXISTS "${VOXEL_OPENVDB_ROOT}/lib/cmake/OpenVDB/OpenVDBConfig.cmake")
    set(VOXEL_OPENVDB_ROOT "${_voxel_openvdb_default_root}" CACHE PATH "OpenVDB installation prefix" FORCE)
endif()
set(OPENVDB_ROOT "${VOXEL_OPENVDB_ROOT}")

if(NOT EXISTS "${OPENVDB_ROOT}/lib/cmake/OpenVDB/OpenVDBConfig.cmake")
    message(FATAL_ERROR
        "OpenVDB CMake package not found: ${OPENVDB_ROOT}/lib/cmake/OpenVDB/OpenVDBConfig.cmake\n"
        "Build and install OpenVDB, or set -DOPENVDB_ROOT=<install-prefix> / -DVOXEL_OPENVDB_INSTALL_ROOT=<root>.")
endif()

message(STATUS "OpenVDB root: ${OPENVDB_ROOT}")
list(PREPEND CMAKE_PREFIX_PATH "${OPENVDB_ROOT}")
find_package(OpenVDB CONFIG REQUIRED)

# 注意：OpenVDB::openvdb 是 INTERFACE 目标（内部转发到 openvdb_shared/openvdb_static），
# 安装包已按配置分别导出 Debug / RelWithDebInfo 的 IMPORTED_LOCATION，
# 因此不要在这里用 set_target_properties 覆盖 IMPORTED_LOCATION（对 INTERFACE 目标是非法操作）。

function(voxel_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(VOXEL_ENABLE_ASAN)
        if(MSVC)
            target_compile_options(${target} PRIVATE /fsanitize=address /Zi)
            # Bundled Bullet/TBB/OpenVDB libraries are not built with STL
            # container annotations. Keep their ABI; heap-access ASan remains.
            target_compile_definitions(${target} PRIVATE _DISABLE_VECTOR_ANNOTATION _DISABLE_STRING_ANNOTATION)
            target_link_options(${target} PRIVATE /INCREMENTAL:NO /DEBUG)
        else()
            target_compile_options(${target} PRIVATE -fsanitize=address -fno-omit-frame-pointer)
            target_link_options(${target} PRIVATE -fsanitize=address)
        endif()
    endif()
endfunction()

add_library(voxel_core STATIC src/terrain.cpp src/planet_geology.cpp src/alpine_drainage.cpp src/lod.cpp src/storage.cpp src/terrain_dag.cpp src/collision.cpp src/world.cpp src/voxel_models.cpp src/voxel_navigation.cpp src/ecology.cpp src/ecology_mesh.cpp src/ecology_shadow.cpp src/sweep_test.cpp)
target_compile_features(voxel_core PUBLIC cxx_std_17)
if(MSVC)
    target_include_directories(voxel_core PRIVATE ${BULLET_INCLUDE_DIRS})
else()
    target_include_directories(voxel_core SYSTEM PRIVATE ${BULLET_INCLUDE_DIRS})
endif()
target_link_libraries(voxel_core PRIVATE ${BULLET_LIBRARIES} OpenVDB::openvdb TBB::tbb Threads::Threads)
voxel_warnings(voxel_core)

add_executable(voxel_world src/main.cpp)
target_link_libraries(voxel_world PRIVATE voxel_core)
voxel_warnings(voxel_world)
install(TARGETS voxel_world RUNTIME DESTINATION .)

if(WIN32)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/df64.hlsli" VOXEL_PRECISION_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atmosphere.hlsl" VOXEL_ATMOSPHERE_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/terrain_material.hlsli" VOXEL_TERRAIN_MATERIAL_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/terrain_detail.hlsli" VOXEL_TERRAIN_DETAIL_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/surface_tiling.hlsli" VOXEL_SURFACE_TILING_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/surface_layers.hlsli" VOXEL_SURFACE_LAYERS_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/surface_tiling.hlsli src/shaders/surface_layers.hlsli)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_common.hlsli" VOXEL_ATLAS_COMMON_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_graph.hlsl" VOXEL_ATLAS_GRAPH_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_fast.hlsl" VOXEL_ATLAS_FAST_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_proxy.hlsl" VOXEL_ATLAS_PROXY_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_tabi.hlsl" VOXEL_ATLAS_TABI_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_tabi_hybrid.hlsli" VOXEL_ATLAS_TABI_HYBRID_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_tabi_pack.hlsl" VOXEL_ATLAS_TABI_PACK_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/atlas_tabi_hybrid.hlsli src/shaders/atlas_tabi_pack.hlsl)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/atlas_shading.hlsli" VOXEL_ATLAS_SHADING_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/atlas_shading.hlsli)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/atlas_fast.hlsl src/shaders/atlas_proxy.hlsl src/shaders/atlas_tabi.hlsl)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/atlas_common.hlsli src/shaders/atlas_graph.hlsl)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/terrain_detail.hlsli)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/deferred.hlsl" VOXEL_DEFERRED_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/ecology.hlsl" VOXEL_ECOLOGY_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/ecology_meadow.hlsli" VOXEL_MEADOW_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/ecology_contact.hlsli" VOXEL_ECOLOGY_CONTACT_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/ecology_fog.hlsli" VOXEL_ECOLOGY_FOG_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/ecology_surface.hlsli" VOXEL_ECOLOGY_SURFACE_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/ecology.hlsl src/shaders/ecology_meadow.hlsli src/shaders/ecology_contact.hlsli src/shaders/ecology_fog.hlsli src/shaders/ecology_surface.hlsli)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/clouds.hlsl" VOXEL_CLOUD_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/cloud_density.hlsli" VOXEL_CLOUD_DENSITY_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/cloud_storm.hlsli" VOXEL_CLOUD_STORM_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/cloud_density.hlsli src/shaders/cloud_storm.hlsli)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/clouds_composite.hlsl" VOXEL_CLOUD_COMPOSITE_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/temporal_common.hlsli" VOXEL_TEMPORAL_COMMON_SHADER)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/temporal_resolve.hlsl" VOXEL_TEMPORAL_RESOLVE_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/temporal_common.hlsli src/shaders/temporal_resolve.hlsl)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/clouds.hlsl)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/clouds_composite.hlsl)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/deferred.hlsl src/shaders/terrain_material.hlsli)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/shaders/df64.hlsli src/shaders/atmosphere.hlsl)
    configure_file(src/shaders.hpp.in generated/shaders.hpp @ONLY)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/tests/gpu_precision.hlsl" VOXEL_TEST_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS tests/gpu_precision.hlsl)
    configure_file(tests/precision_test_shader.hpp.in generated/precision_test_shader.hpp @ONLY)
    add_executable(voxel_gpu_precision tests/gpu_precision.cpp src/cloud_noise.cpp)
    target_compile_features(voxel_gpu_precision PRIVATE cxx_std_17)
    target_compile_definitions(voxel_gpu_precision PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_include_directories(voxel_gpu_precision PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}/generated")
    target_link_libraries(voxel_gpu_precision PRIVATE d3d11 d3dcompiler)
    voxel_warnings(voxel_gpu_precision)
    add_executable(voxel_material_atlas tests/material_atlas.cpp src/terrain_material_data.cpp)
    target_compile_features(voxel_material_atlas PRIVATE cxx_std_17)
    target_compile_definitions(voxel_material_atlas PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_include_directories(voxel_material_atlas PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}/generated")
    target_link_libraries(voxel_material_atlas PRIVATE d3d11 d3dcompiler)
    voxel_warnings(voxel_material_atlas)
    target_compile_definitions(voxel_core PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    add_library(voxel_dx12 STATIC src/dx12_renderer.cpp src/cloud_noise.cpp src/terrain_material_data.cpp)
    target_include_directories(voxel_dx12 PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
    target_compile_definitions(voxel_dx12 PRIVATE UNICODE _UNICODE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_link_libraries(voxel_dx12 PUBLIC voxel_core PRIVATE TBB::tbb d3d12 dxgi d3dcompiler windowscodecs ole32)
    voxel_warnings(voxel_dx12)
    add_executable(VoxelWorldViewer WIN32 src/viewer.cpp src/lod_range_dialog.cpp src/render_settings_dialog.cpp src/invoker_settings_dialog.cpp)
    target_compile_definitions(VoxelWorldViewer PRIVATE UNICODE _UNICODE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_link_libraries(VoxelWorldViewer PRIVATE voxel_dx12 TBB::tbb gdi32 user32 shell32 psapi comctl32 comdlg32 imm32)
    add_executable(VoxelModelViewer WIN32 src/model_viewer.cpp)
    target_compile_definitions(VoxelModelViewer PRIVATE UNICODE _UNICODE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_link_libraries(VoxelModelViewer PRIVATE voxel_dx12 gdi32 user32 shell32 comctl32 comdlg32)
    if(MINGW)
        target_link_options(VoxelWorldViewer PRIVATE -municode)
        target_link_options(VoxelModelViewer PRIVATE -municode)
    endif()
    voxel_warnings(VoxelWorldViewer)
    voxel_warnings(VoxelModelViewer)
    set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT VoxelWorldViewer)
    install(TARGETS VoxelWorldViewer VoxelModelViewer RUNTIME DESTINATION .)
    if(MSVC)
        install(FILES "$<TARGET_PDB_FILE:voxel_world>" "$<TARGET_PDB_FILE:VoxelWorldViewer>" "$<TARGET_PDB_FILE:VoxelModelViewer>"
            DESTINATION . CONFIGURATIONS Debug)
    endif()
    install(FILES third_party/VTK-Copyright.txt DESTINATION licenses)
    if(NOT VOXEL_SYSTEM_BULLET)
        install(FILES "${bullet_SOURCE_DIR}/LICENSE.txt" DESTINATION licenses RENAME Bullet-LICENSE.txt)
    endif()
endif()

enable_testing()
add_executable(voxel_clipmap_distribution tests/clipmap_distribution.cpp)
target_include_directories(voxel_clipmap_distribution PRIVATE src)
target_link_libraries(voxel_clipmap_distribution PRIVATE voxel_core)
voxel_warnings(voxel_clipmap_distribution)
add_executable(voxel_invoker_streaming tests/invoker_streaming.cpp)
target_include_directories(voxel_invoker_streaming PRIVATE src)
target_link_libraries(voxel_invoker_streaming PRIVATE voxel_core)
voxel_warnings(voxel_invoker_streaming)
add_executable(voxel_terrain_sampling tests/terrain_sampling.cpp)
target_include_directories(voxel_terrain_sampling PRIVATE src)
target_link_libraries(voxel_terrain_sampling PRIVATE voxel_core)
voxel_warnings(voxel_terrain_sampling)
add_test(NAME voxel_terrain_sampling COMMAND voxel_terrain_sampling)
add_executable(voxel_terrain_mesh_reuse tests/terrain_mesh_reuse.cpp)
target_include_directories(voxel_terrain_mesh_reuse PRIVATE src)
target_link_libraries(voxel_terrain_mesh_reuse PRIVATE voxel_core)
voxel_warnings(voxel_terrain_mesh_reuse)
add_test(NAME voxel_terrain_mesh_reuse COMMAND voxel_terrain_mesh_reuse)
add_executable(voxel_tile_adaptive tests/tile_adaptive.cpp)
target_include_directories(voxel_tile_adaptive PRIVATE src)
target_link_libraries(voxel_tile_adaptive PRIVATE voxel_core)
voxel_warnings(voxel_tile_adaptive)
add_test(NAME voxel_tile_adaptive COMMAND voxel_tile_adaptive)
add_executable(voxel_ecology tests/ecology.cpp)
target_include_directories(voxel_ecology PRIVATE src)
target_link_libraries(voxel_ecology PRIVATE voxel_core)
voxel_warnings(voxel_ecology)
add_test(NAME voxel_ecology COMMAND voxel_ecology)
add_executable(voxel_model_navigation tests/model_navigation.cpp)
target_include_directories(voxel_model_navigation PRIVATE src)
target_link_libraries(voxel_model_navigation PRIVATE voxel_core)
voxel_warnings(voxel_model_navigation)
add_test(NAME voxel_model_navigation COMMAND voxel_model_navigation
    "${CMAKE_CURRENT_SOURCE_DIR}/examples/voxel-models/bridge.obj"
    "${CMAKE_CURRENT_SOURCE_DIR}/examples/voxel-models/doorway.obj")
add_test(NAME voxel_world_correctness COMMAND voxel_world --self-test)
if(CMAKE_CONFIGURATION_TYPES)
    add_test(NAME voxel_clipmap_distribution COMMAND voxel_clipmap_distribution 16 64
        CONFIGURATIONS Release RelWithDebInfo MinSizeRel)
    add_test(NAME voxel_invoker_streaming COMMAND voxel_invoker_streaming 6 64
        CONFIGURATIONS Release RelWithDebInfo MinSizeRel)
    add_test(NAME voxel_world_global_terrain COMMAND voxel_world --self-test-global
        CONFIGURATIONS Release RelWithDebInfo MinSizeRel)
elseif(CMAKE_BUILD_TYPE MATCHES "^(Release|RelWithDebInfo|MinSizeRel)$")
    add_test(NAME voxel_clipmap_distribution COMMAND voxel_clipmap_distribution 16 64)
    add_test(NAME voxel_invoker_streaming COMMAND voxel_invoker_streaming 6 64)
    add_test(NAME voxel_world_global_terrain COMMAND voxel_world --self-test-global)
endif()
if(WIN32)
    add_test(NAME voxel_gpu_precision COMMAND voxel_gpu_precision)
    add_test(NAME voxel_material_atlas COMMAND voxel_material_atlas)
endif()

if(MSVC AND NOT VOXEL_ENABLE_ASAN)
    # Terrain workers allocate field and mesh buffers concurrently. The
    # segment heap avoids long waits in the legacy heap at high residency.
    # 说明：把 .manifest 作为目标源文件交给 CMake，由它的 mt 步骤合并嵌入；
    # 直接写 /MANIFEST:EMBED + /MANIFESTINPUT 会和 vs_link_exe 的 mt 调用冲突
    # （mt.exe c10100a7: No manifest inputs were specified）。
    foreach(target voxel_world voxel_invoker_streaming VoxelWorldViewer)
        target_sources(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src/windows_heap.manifest")
    endforeach()
endif()

# ========== 复制当前配置对应的 OpenVDB dll ==========
set(OPENVDB_BIN "${OPENVDB_ROOT}/bin")
file(GLOB OPENVDB_DLLS "${OPENVDB_BIN}/*.dll")

add_custom_command(TARGET voxel_world POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${OPENVDB_DLLS}
    $<TARGET_FILE_DIR:voxel_world>
)
if(WIN32)
    add_custom_command(TARGET VoxelWorldViewer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${OPENVDB_DLLS}
        $<TARGET_FILE_DIR:VoxelWorldViewer>
    )
    add_custom_command(TARGET VoxelModelViewer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${OPENVDB_DLLS}
        $<TARGET_FILE_DIR:VoxelModelViewer>
    )
endif()

# ========== oneTBB DLL 自动拷贝 ==========
# TBB_ROOT 已在上面校验过（必须含 lib/cmake/tbb），默认就从它拷 dll；
# 仅在需要改用另一份 runtime 时才传 -DTBB_OFFLINE_ROOT=<oneTBB 根目录>。
set(TBB_OFFLINE_ROOT "" CACHE PATH "oneTBB DLL 来源根目录（留空则用 TBB_ROOT）")

set(_tbb_dll_root "")
if(TBB_OFFLINE_ROOT AND IS_DIRECTORY "${TBB_OFFLINE_ROOT}")
    set(_tbb_dll_root "${TBB_OFFLINE_ROOT}")
elseif(IS_DIRECTORY "${TBB_ROOT}")
    set(_tbb_dll_root "${TBB_ROOT}")
endif()

set(TBB_DLL_DEBUG "")
set(TBB_DLL_RELEASE "")
if(_tbb_dll_root)
    # oneAPI 布局是 bin/，旧离线包可能放在 redist/intel64/vc14/
    foreach(_sub "bin" "redist/intel64/vc14" "bin/intel64/vc14")
        if(NOT TBB_DLL_DEBUG AND EXISTS "${_tbb_dll_root}/${_sub}/tbb12_debug.dll")
            set(TBB_DLL_DEBUG "${_tbb_dll_root}/${_sub}/tbb12_debug.dll")
        endif()
        if(NOT TBB_DLL_RELEASE AND EXISTS "${_tbb_dll_root}/${_sub}/tbb12.dll")
            set(TBB_DLL_RELEASE "${_tbb_dll_root}/${_sub}/tbb12.dll")
        endif()
    endforeach()
endif()

if(NOT TBB_DLL_DEBUG AND NOT TBB_DLL_RELEASE)
    message(WARNING
        "未找到 oneTBB 的 tbb12.dll / tbb12_debug.dll（查找根目录：${_tbb_dll_root}），跳过 DLL 拷贝。"
        "若运行时报缺少 tbb12*.dll，请用 -DTBB_ROOT=<oneTBB 安装根目录> 指定。")
else()
    if(NOT TBB_DLL_DEBUG)
        set(TBB_DLL_DEBUG "${TBB_DLL_RELEASE}")
    endif()
    if(NOT TBB_DLL_RELEASE)
        set(TBB_DLL_RELEASE "${TBB_DLL_DEBUG}")
    endif()
    message(STATUS "oneTBB DLL: ${TBB_DLL_DEBUG} / ${TBB_DLL_RELEASE}")
    set(TBB_DLL "$<IF:$<CONFIG:Debug>,${TBB_DLL_DEBUG},${TBB_DLL_RELEASE}>")

    add_custom_command(TARGET voxel_world POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${TBB_DLL}" "$<TARGET_FILE_DIR:voxel_world>/"
        COMMENT "Copy oneTBB dll..."
    )
    if(WIN32)
        add_custom_command(TARGET VoxelWorldViewer POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${TBB_DLL}" "$<TARGET_FILE_DIR:VoxelWorldViewer>/"
            COMMENT "Copy oneTBB dll for viewer..."
        )
        add_custom_command(TARGET VoxelModelViewer POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${TBB_DLL}" "$<TARGET_FILE_DIR:VoxelModelViewer>/"
            COMMENT "Copy oneTBB dll for model viewer..."
        )
    endif()
endif()
