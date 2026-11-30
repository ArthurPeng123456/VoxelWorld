#pragma once

#if defined(VOXEL_ENABLE_ITT)
#include <ittnotify.h>

namespace voxel {

inline __itt_domain* ittDomain() {
    static __itt_domain* const domain = __itt_domain_create("VoxelWorld");
    return domain;
}

class IttTaskScope {
public:
    explicit IttTaskScope(__itt_string_handle* task) : task_(task) {
        __itt_task_begin(ittDomain(), __itt_null, __itt_null, task_);
    }

    ~IttTaskScope() { __itt_task_end(ittDomain()); }

    IttTaskScope(const IttTaskScope&) = delete;
    IttTaskScope& operator=(const IttTaskScope&) = delete;

private:
    __itt_string_handle* task_;
};

}  // namespace voxel

#define VOXEL_ITT_TASK_IMPL(name, line) \
    static __itt_string_handle* const voxelIttTaskHandle##line = __itt_string_handle_create(name); \
    const ::voxel::IttTaskScope voxelIttTask##line(voxelIttTaskHandle##line)
#define VOXEL_ITT_TASK_EXPAND(name, line) VOXEL_ITT_TASK_IMPL(name, line)
#define VOXEL_ITT_TASK(name) VOXEL_ITT_TASK_EXPAND(name, __LINE__)
#define VOXEL_ITT_TASK_DYNAMIC(name) \
    const ::voxel::IttTaskScope VOXEL_ITT_TASK_DYNAMIC_SCOPE(__itt_string_handle_create(name))
#else
#define VOXEL_ITT_TASK(name) do { (void)sizeof(name); } while (false)
#define VOXEL_ITT_TASK_DYNAMIC(name) do { (void)sizeof(name); } while (false)
#endif
