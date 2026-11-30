#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace voxel {
// Byte offsets shared with atlas_common.hlsli. Header [0,256) is diagnostics.
struct AtlasLayout {
    std::array<std::array<std::uint32_t,4>,8> ranges{};
    std::uint32_t bytes{};
};
inline AtlasLayout atlasLayout(std::uint32_t triangles,std::uint32_t width,std::uint32_t height,
                               std::uint32_t resolution,std::uint32_t method,float shadingRate) {
    AtlasLayout result;
    const auto capacity=std::max(1u,std::uint32_t(std::min<std::uint64_t>(triangles,std::uint64_t(width)*height)));
    std::uint32_t table=1;while(table<capacity*6)table*=2;
    const auto charts=std::min(capacity,16384u);
    result.ranges[0]={triangles,capacity,table-1,charts};
    std::uint64_t bytes=256;
    const auto allocate=[&](std::uint64_t count,std::uint64_t stride) {
        const auto offset=bytes;bytes=(bytes+count*stride+255)&~std::uint64_t(255);
        if(bytes>std::numeric_limits<std::uint32_t>::max())throw std::runtime_error("Atlas scratch exceeds 4 GiB");
        return std::uint32_t(offset);
    };
    result.ranges[1]={allocate(std::max(1u,triangles),4),allocate(capacity,4),allocate(capacity,4),allocate(capacity*3,16)};
    result.ranges[2]={allocate(table,4),allocate(capacity,16),allocate(capacity,4),allocate(charts,4)};
    result.ranges[3]={allocate(charts,32),allocate(charts,512),allocate(charts,4),allocate(8194,4)};
    result.ranges[4]={allocate(8194,4),allocate(charts*4,4),allocate(std::uint64_t(64)*charts,32),
                      allocate(std::uint64_t(64)*10*resolution,4)};
    result.ranges[5]={allocate(charts,16),allocate(charts,32),allocate(64,32),0};
    result.ranges[6]={width,height,resolution,method};
    std::uint32_t rate;static_assert(sizeof(rate)==sizeof(shadingRate));
    // Avoid aliasing a float pointer when filling constant-buffer words.
    unsigned char* out=reinterpret_cast<unsigned char*>(&rate);
    const auto* in=reinterpret_cast<const unsigned char*>(&shadingRate);
    for(unsigned i=0;i<sizeof(rate);++i)out[i]=in[i];
    result.ranges[7]={rate,16,allocate(charts,8),0};result.bytes=std::uint32_t(bytes);result.ranges[5][3]=result.bytes;
    return result;
}
}
