cmake_minimum_required(VERSION 3.16)

if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()

project(VoxelWorld LANGUAGES CXX)

add_compile_definitions(BT_USE_DOUBLE_PRECISION)

option(VOXEL_SYSTEM_BULLET "Use an installed Bullet SDK instead of the pinned Bullet3 source" OFF)
set(VOXEL_BULLET_SOURCE_DIR "C:/VoxelWorld/bullet3-3.24" CACHE PATH "Local editable Bullet 3.24 source tree")
set(VOXEL_BULLET_ARCHIVE "" CACHE FILEPATH "Optional local copy of the pinned Bullet3 archive")
option(VOXEL_ENABLE_ITT "Enable Intel VTune ITT task markers" OFF)
set(VOXEL_ITT_ROOT "$ENV{VTUNE_PROFILER_DIR}" CACHE PATH "Intel VTune installation root")

if(VOXEL_SYSTEM_BULLET)
    find_package(Bullet REQUIRED)
else()
    if(VOXEL_BULLET_ARCHIVE)
        include(FetchContent)
        if(POLICY CMP0135)
            cmake_policy(SET CMP0135 NEW)
        endif()
        FetchContent_Declare(bullet
            URL "${VOXEL_BULLET_ARCHIVE}"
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
        set(_voxel_bullet_binary_dir "${bullet_BINARY_DIR}")
    else()
        if(NOT EXISTS "${VOXEL_BULLET_SOURCE_DIR}/src/LinearMath/CMakeLists.txt")
            message(FATAL_ERROR
                "Editable Bullet source not found: ${VOXEL_BULLET_SOURCE_DIR}\n"
                "Set VOXEL_BULLET_SOURCE_DIR to a Bullet 3.24 source tree, or explicitly set VOXEL_BULLET_ARCHIVE.")
        endif()
        set(BULLET_PHYSICS_SOURCE_DIR "${VOXEL_BULLET_SOURCE_DIR}")
        set(_voxel_bullet_binary_dir "${CMAKE_CURRENT_BINARY_DIR}/bullet-build")
    endif()
    set(BULLET_VERSION 3.24)
    add_subdirectory("${BULLET_PHYSICS_SOURCE_DIR}/src/LinearMath" "${_voxel_bullet_binary_dir}/LinearMath")
    add_subdirectory("${BULLET_PHYSICS_SOURCE_DIR}/src/BulletCollision" "${_voxel_bullet_binary_dir}/BulletCollision")
    add_subdirectory("${BULLET_PHYSICS_SOURCE_DIR}/src/BulletDynamics" "${_voxel_bullet_binary_dir}/BulletDynamics")
    set(BULLET_INCLUDE_DIRS "${BULLET_PHYSICS_SOURCE_DIR}/src")
    set(BULLET_LIBRARIES BulletDynamics BulletCollision LinearMath)
endif()
# 禁止vcpkg对OpenVDB自动查找依赖
set(VCPKG_HOOK_OPENPACKAGE_OpenVDB OFF CACHE INTERNAL "")
set(CMAKE_FIND_PACKAGE_PREFER_CONFIG ON)

# ========== 自动选择 Debug / Release OpenVDB 路径 ==========
set(VOXEL_OPENVDB_INSTALL_ROOT "C:/VoxelWorld/openvdb-14.0.0/out/install" CACHE PATH "OpenVDB installation root containing x64-Debug and x64-Release")
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(_voxel_openvdb_default_root "${VOXEL_OPENVDB_INSTALL_ROOT}/x64-Debug")
else()
    set(_voxel_openvdb_default_root "${VOXEL_OPENVDB_INSTALL_ROOT}/x64-Release")
endif()
set(VOXEL_OPENVDB_ROOT "${_voxel_openvdb_default_root}" CACHE PATH "OpenVDB installation prefix")
set(OPENVDB_ROOT "${VOXEL_OPENVDB_ROOT}")

if(NOT EXISTS "${OPENVDB_ROOT}/lib/cmake/OpenVDB/OpenVDBConfig.cmake")
    message(FATAL_ERROR
        "OpenVDB CMake package not found: ${OPENVDB_ROOT}/lib/cmake/OpenVDB/OpenVDBConfig.cmake\n"
        "Build and install OpenVDB, or set -DOPENVDB_ROOT=<install-prefix> / -DVOXEL_OPENVDB_INSTALL_ROOT=<root>.")
endif()

list(PREPEND CMAKE_PREFIX_PATH "${OPENVDB_ROOT}")
find_package(TBB CONFIG REQUIRED)
find_package(OpenVDB CONFIG REQUIRED)
# ==========================================================

if(MSVC AND VOXEL_OPENVDB_DEBUG_LIBRARY)
    # OpenVDB's Find module exposes only one library location on Windows.
    get_target_property(openvdb_release OpenVDB::openvdb IMPORTED_LOCATION)
    set_target_properties(OpenVDB::openvdb PROPERTIES
        IMPORTED_CONFIGURATIONS "DEBUG;RELEASE"
        IMPORTED_LOCATION_DEBUG "${VOXEL_OPENVDB_DEBUG_LIBRARY}"
        IMPORTED_LOCATION_RELEASE "${openvdb_release}")
endif()

function(voxel_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

add_library(voxel_core STATIC
    src/terrain.cpp src/planet_geology.cpp src/lod.cpp
    src/storage.cpp src/sweep_test.cpp src/collision.cpp src/world.cpp)
target_compile_features(voxel_core PUBLIC cxx_std_17)
if(MSVC)
    target_include_directories(voxel_core PRIVATE ${BULLET_INCLUDE_DIRS})
else()
    target_include_directories(voxel_core SYSTEM PRIVATE ${BULLET_INCLUDE_DIRS})
endif()
# 移除 TBB::tbb
target_link_libraries(voxel_core PRIVATE ${BULLET_LIBRARIES} OpenVDB::openvdb)

if(VOXEL_ENABLE_ITT)
    if(WIN32 AND EXISTS "${VOXEL_ITT_ROOT}/sdk/include/ittnotify.h")
        target_include_directories(voxel_core PRIVATE "${VOXEL_ITT_ROOT}/sdk/include")
        target_compile_definitions(voxel_core PRIVATE VOXEL_ENABLE_ITT=1)
        target_link_libraries(voxel_core PRIVATE "${VOXEL_ITT_ROOT}/sdk/lib64/libittnotify.lib")
    else()
        message(FATAL_ERROR "VOXEL_ENABLE_ITT requires Intel VTune; set VOXEL_ITT_ROOT to the VTune installation root")
    endif()
endif()

voxel_warnings(voxel_core)

add_executable(voxel_world "src/main.cpp")
target_link_libraries(voxel_world PRIVATE voxel_core)
if(VOXEL_ENABLE_ITT)
    target_include_directories(voxel_world PRIVATE "${VOXEL_ITT_ROOT}/sdk/include")
    target_compile_definitions(voxel_world PRIVATE VOXEL_ENABLE_ITT=1)
endif()
voxel_warnings(voxel_world)

install(TARGETS voxel_world RUNTIME DESTINATION .)

if(WIN32)
    set(VOXEL_SHADER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/shaders")
    file(READ "${VOXEL_SHADER_DIR}/df64.hlsli" VOXEL_PRECISION_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/atmosphere.hlsl" VOXEL_ATMOSPHERE_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/temporal_common.hlsli" VOXEL_TEMPORAL_COMMON_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/terrain_material.hlsli" VOXEL_TERRAIN_MATERIAL_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/clouds.hlsl" VOXEL_CLOUD_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/deferred.hlsl" VOXEL_DEFERRED_SHADER)
    file(READ "${VOXEL_SHADER_DIR}/temporal_resolve.hlsl" VOXEL_TEMPORAL_RESOLVE_SHADER)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${VOXEL_SHADER_DIR}/df64.hlsli"
        "${VOXEL_SHADER_DIR}/atmosphere.hlsl"
        "${VOXEL_SHADER_DIR}/temporal_common.hlsli"
        "${VOXEL_SHADER_DIR}/terrain_material.hlsli"
        "${VOXEL_SHADER_DIR}/clouds.hlsl"
        "${VOXEL_SHADER_DIR}/deferred.hlsl"
        "${VOXEL_SHADER_DIR}/temporal_resolve.hlsl")
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/src/shaders.hpp.in"
        "${CMAKE_CURRENT_BINARY_DIR}/generated/shaders.hpp" @ONLY)
    set(VOXEL_SHADER_SOURCE "${CMAKE_CURRENT_BINARY_DIR}/generated/viewer_shaders.hlsl")
    file(GENERATE OUTPUT "${VOXEL_SHADER_SOURCE}" CONTENT
        "\n${VOXEL_PRECISION_SHADER}\n${VOXEL_ATMOSPHERE_SHADER}\n${VOXEL_TEMPORAL_COMMON_SHADER}\n${VOXEL_TERRAIN_MATERIAL_SHADER}\n${VOXEL_CLOUD_SHADER}\n${VOXEL_DEFERRED_SHADER}\n${VOXEL_TEMPORAL_RESOLVE_SHADER}\n")
    find_program(VOXEL_FXC_EXECUTABLE NAMES fxc.exe
        HINTS
            "$ENV{WindowsSdkVerBinPath}/x64"
            "$ENV{WindowsSdkVerBinPath}/x86"
            "$ENV{WindowsSdkDir}/bin/$ENV{WindowsSDKVersion}/x64"
            "$ENV{WindowsSdkDir}/bin/$ENV{WindowsSDKVersion}/x86"
            "$ENV{ProgramFiles\(x86\)}/Windows Kits/10/bin/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/x64"
            "$ENV{ProgramFiles\(x86\)}/Windows Kits/10/bin/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/x86")
    if(NOT VOXEL_FXC_EXECUTABLE)
        message(FATAL_ERROR "Windows SDK shader compiler fxc.exe not found. Install the Windows SDK or set VOXEL_FXC_EXECUTABLE.")
    endif()
    set(VOXEL_SHADER_HEADERS)
    foreach(_voxel_entry surfaceVS surfacePS shadowVS linePS skyVS deferredPS cloudPS cloudResolvePS temporalPS toneMapPS)
        if(_voxel_entry MATCHES "VS$")
            set(_voxel_profile vs_5_0)
        else()
            set(_voxel_profile ps_5_0)
        endif()
        set(_voxel_header "${CMAKE_CURRENT_BINARY_DIR}/generated/shader_${_voxel_entry}.hpp")
        add_custom_command(OUTPUT "${_voxel_header}"
            COMMAND "${VOXEL_FXC_EXECUTABLE}" /nologo /Ges /Gis /O3
                /T "${_voxel_profile}" /E "${_voxel_entry}" /Vn "voxel_${_voxel_entry}"
                /Fh "${_voxel_header}" "${VOXEL_SHADER_SOURCE}"
            DEPENDS "${VOXEL_SHADER_SOURCE}" "${VOXEL_FXC_EXECUTABLE}"
            VERBATIM)
        list(APPEND VOXEL_SHADER_HEADERS "${_voxel_header}")
    endforeach()
    target_compile_definitions(voxel_core PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    add_executable(VoxelWorldViewer WIN32
        src/viewer.cpp src/dx12_renderer.cpp src/cloud_noise.cpp
        src/lod_range_dialog.cpp src/render_settings_dialog.cpp src/invoker_settings_dialog.cpp
        ${VOXEL_SHADER_HEADERS})
    target_include_directories(VoxelWorldViewer PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
    target_compile_definitions(VoxelWorldViewer PRIVATE UNICODE _UNICODE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_link_libraries(VoxelWorldViewer PRIVATE voxel_core TBB::tbb d3d12 dxgi d3dcompiler gdi32 user32 shell32 psapi comctl32)
    if(MINGW)
        target_link_options(VoxelWorldViewer PRIVATE -municode)
    endif()
    voxel_warnings(VoxelWorldViewer)
    set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT VoxelWorldViewer)
    install(TARGETS VoxelWorldViewer RUNTIME DESTINATION .)
    if(MSVC)
        install(FILES "$<TARGET_PDB_FILE:voxel_world>" "$<TARGET_PDB_FILE:VoxelWorldViewer>"
            DESTINATION . CONFIGURATIONS Debug)
    endif()
    install(FILES third_party/VTK-Copyright.txt DESTINATION licenses)
    if(NOT VOXEL_SYSTEM_BULLET)
        install(FILES "${BULLET_PHYSICS_SOURCE_DIR}/LICENSE.txt" DESTINATION licenses RENAME Bullet-LICENSE.txt)
    endif()
endif()

enable_testing()
add_test(NAME voxel_world_correctness COMMAND voxel_world --self-test)

# 复制当前配置对应的 OpenVDB dll（已经删掉 TBB_DLLS）
set(OPENVDB_BIN "${OPENVDB_ROOT}/bin")
file(GLOB OPENVDB_DLLS "${OPENVDB_BIN}/*.dll")

add_custom_command(TARGET voxel_world POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${OPENVDB_DLLS}
    $<TARGET_FILE_DIR:voxel_world>
)

add_custom_command(TARGET VoxelWorldViewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${OPENVDB_DLLS}
    $<TARGET_FILE_DIR:VoxelWorldViewer>
)

# ========== Intel oneAPI 离线安装版 oneTBB 自动拷贝DLL ==========
set(TBB_OFFLINE_ROOT "C:/Program Files (x86)/Intel/oneAPI/tbb/latest" CACHE PATH "oneTBB离线安装根目录")

# 离线版dll固定在 redist/intel64/vc14/
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(TBB_DLL "${TBB_OFFLINE_ROOT}/bin/tbb12_debug.dll")
else()
    set(TBB_DLL "${TBB_OFFLINE_ROOT}/bin/tbb12.dll")
endif()

# 拷贝TBB dll
add_custom_command(TARGET voxel_world POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${TBB_DLL}" $<TARGET_FILE_DIR:voxel_world>/
    COMMENT "【离线oneTBB】Copy tbb dll..."
)
add_custom_command(TARGET VoxelWorldViewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${TBB_DLL}" $<TARGET_FILE_DIR:VoxelWorldViewer>/
    COMMENT "【离线oneTBB】Copy tbb dll for viewer..."
)

# 顺带拷贝OpenVDB dll（Debug名字是openvdb_d.dll）
set(OPENVDB_DLL "${OPENVDB_ROOT}/bin/$<IF:$<CONFIG:Debug>,openvdb.dll,openvdb.dll>")
add_custom_command(TARGET voxel_world POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OPENVDB_DLL}" $<TARGET_FILE_DIR:voxel_world>/
    COMMENT "Copy OpenVDB dll..."
)
