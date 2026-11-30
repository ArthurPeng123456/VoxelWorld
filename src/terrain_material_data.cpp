#include "terrain_material_data.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace voxel {
namespace {
float hash(int x, int y, int z, unsigned period) {
    const auto mask = period - 1;
    auto h = (unsigned(x) & mask) * 1597334677u ^ (unsigned(y) & mask) * 3812015801u ^
             (unsigned(z) & mask) * 2798796415u ^ 0x9e3779b9u;
    h = (h ^ (h >> 16)) * 2246822519u;
    h = (h ^ (h >> 13)) * 3266489917u;
    return float((h ^ (h >> 16)) & 0xffffffu) / 16777215;
}
float noise(float x, float y, float z, unsigned period) {
    const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
    auto smooth = [](float f) { return f*f*(3-2*f); };
    const std::array<float,3> t{smooth(x-ix),smooth(y-iy),smooth(z-iz)};
    float value = 0;
    for (int c=0;c<8;++c) value += hash(ix+(c&1),iy+((c>>1)&1),iz+(c>>2),period) *
        (c&1?t[0]:1-t[0]) * (c&2?t[1]:1-t[1]) * (c&4?t[2]:1-t[2]);
    return value;
}
std::uint8_t byte(float value) { return std::uint8_t(std::lround(std::clamp(value,0.0f,1.0f)*255)); }
}

std::vector<TerrainMaterialMip> makeTerrainMaterial(bool volume, unsigned edge) {
    if (edge < 16 || edge > 256 || (edge & (edge-1))) throw std::invalid_argument("Material edge must be a power of two, 16..256");
    const unsigned depth = volume ? edge : 1;
    const auto index = [=](int x,int y,int z) { return (std::size_t(unsigned(z)&(depth-1))*edge+
        (unsigned(y)&(edge-1)))*edge+(unsigned(x)&(edge-1)); };
    std::vector<float> height(std::size_t(edge)*edge*depth), stone(height.size());
    for (unsigned z=0;z<depth;++z) for(unsigned y=0;y<edge;++y) for(unsigned x=0;x<edge;++x) {
        const float px=float(x)/edge,py=float(y)/edge,pz=volume?float(z)/edge:0.375f;
        const float coarse=noise(px*8,py*8,pz*8,8), fine=noise(px*32,py*32,pz*32,32);
        const float grain=noise(px*64,py*64,pz*64,64);
        const auto i=index(x,y,z);
        // Pebbles, mineral grains and thin cracks share one deterministic solid.
        const float ridge=std::abs(2*coarse-1);
        stone[i]=std::clamp((coarse-0.43f)*5.0f,0.0f,1.0f);
        height[i]=stone[i]*0.52f+fine*0.30f+grain*0.18f-0.22f*std::exp(-ridge*ridge*220);
    }
    TerrainMaterialMip base{edge,depth,std::vector<std::uint8_t>(height.size()*4),std::vector<std::uint8_t>(height.size()*4)};
    for (unsigned z=0;z<depth;++z) for(unsigned y=0;y<edge;++y) for(unsigned x=0;x<edge;++x) {
        const auto i=index(x,y,z);
        std::array<float,3> g{(height[index(x+1,y,z)]-height[index(x-1,y,z)])*1.8f,
            (height[index(x,y+1,z)]-height[index(x,y-1,z)])*1.8f,
            volume?(height[index(x,y,z+1)]-height[index(x,y,z-1)])*1.8f:0};
        float moment=0; for(int c=0;c<3;++c) {g[c]=std::clamp(g[c],-1.0f,1.0f);moment+=g[c]*g[c];}
        const float color=0.32f+height[i]*0.48f;
        base.color[i*4]=byte(color);base.color[i*4+1]=byte(color*(0.94f+stone[i]*0.04f));
        base.color[i*4+2]=byte(color*(0.86f+stone[i]*0.10f));base.color[i*4+3]=byte(0.94f-stone[i]*0.25f);
        for(int c=0;c<3;++c)base.gradient[i*4+c]=byte(g[c]*0.5f+0.5f);
        base.gradient[i*4+3]=byte(moment/3);
    }
    std::vector<TerrainMaterialMip> result;result.push_back(std::move(base));
    while(result.back().edge>1) {
        const auto& prev=result.back();const unsigned n=prev.edge/2,d=volume?n:1;
        TerrainMaterialMip mip{n,d,std::vector<std::uint8_t>(std::size_t(n)*n*d*4),std::vector<std::uint8_t>(std::size_t(n)*n*d*4)};
        for(unsigned z=0;z<d;++z)for(unsigned y=0;y<n;++y)for(unsigned x=0;x<n;++x)for(int c=0;c<4;++c) {
            unsigned color=0,gradient=0;const int samples=volume?8:4;
            for(int k=0;k<samples;++k) {
                const auto i=((std::size_t(z*2+(volume?(k>>2):0))*prev.edge+y*2+((k>>1)&1))*prev.edge+x*2+(k&1))*4+c;
                color+=prev.color[i];gradient+=prev.gradient[i];
            }
            const auto i=((std::size_t(z)*n+y)*n+x)*4+c;
            mip.color[i]=std::uint8_t((color+samples/2)/samples);mip.gradient[i]=std::uint8_t((gradient+samples/2)/samples);
        }
        result.push_back(std::move(mip));
    }
    return result;
}
}
