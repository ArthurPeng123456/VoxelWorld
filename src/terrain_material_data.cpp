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

namespace voxel {
namespace {
float normalCdf(float x) { return 0.5f * (1 + std::erf(x * 0.70710678118f)); }
float normalQuantile(float p) {
    float lo=-5,hi=5;
    for(int i=0;i<24;++i){const float mid=(lo+hi)*0.5f;if(normalCdf(mid)<p)lo=mid;else hi=mid;}
    return (lo+hi)*0.5f;
}
}
std::array<SurfaceLayerData,surfaceLayerCount> makeSurfaceLibrary(unsigned edge) {
    if(edge<16 || edge>256 || (edge&(edge-1)))throw std::invalid_argument("Surface library edge must be a power of two, 16..256");
    std::array<SurfaceLayerData,surfaceLayerCount> library;
    for(unsigned layer=0;layer<surfaceLayerCount;++layer) {
        auto& output=library[layer];const unsigned count=edge*edge;
        std::vector<float> heights(count),intensities(count);
        auto at=[=](int x,int y){return (unsigned(y)&(edge-1))*edge+(unsigned(x)&(edge-1));};
        for(unsigned y=0;y<edge;++y)for(unsigned x=0;x<edge;++x) {
            const float u=float(x)/edge,v=float(y)/edge,z=0.17f+layer*0.21f;
            const float coarse=noise(u*8,v*8,z*8,8),fine=noise(u*32,v*32,z*32,32),grain=noise(u*64,v*64,z*64,64);
            float h;
            if(layer==0) h=0.45f+0.12f*(fine-0.5f)+0.05f*(grain-0.5f)+0.035f*std::sin(6.2831853f*(v*7+coarse*0.8f));
            else if(layer==1) {
                const int cx=int(std::floor(u*8)),cy=int(std::floor(v*8));float nearest=10;
                for(int j=-1;j<=1;++j)for(int i=-1;i<=1;++i) {
                    const float px=cx+i+0.2f+0.6f*hash(cx+i,cy+j,3,8),py=cy+j+0.2f+0.6f*hash(cx+i,cy+j,7,8);
                    const float dx=u*8-px,dy=v*8-py;nearest=std::min(nearest,dx*dx+dy*dy);
                }
                h=0.24f+0.56f*std::exp(-nearest*9)+0.12f*fine;
            } else if(layer==2) {const float crack=(coarse-0.5f)*23;h=0.27f+0.48f*coarse+0.18f*fine-0.2f*std::exp(-crack*crack);}
            else h=0.36f+0.28f*coarse+0.13f*fine+0.1f*std::sin(6.2831853f*(u*4+coarse*0.8f))*grain*grain;
            heights[at(x,y)]=std::clamp(h,0.0f,1.0f);
            intensities[at(x,y)]=std::clamp(0.26f+h*0.48f+(grain-0.5f)*(layer?0.16f:0.08f),0.05f,0.95f);
        }
        TerrainMaterialMip base{edge,1,std::vector<std::uint8_t>(count*4),std::vector<std::uint8_t>(count*4)};
        std::array<unsigned,256> histogram{};
        for(unsigned y=0;y<edge;++y)for(unsigned x=0;x<edge;++x) {
            const auto i=at(x,y);const float gx=std::clamp((heights[at(x+1,y)]-heights[at(x-1,y)])*3,-1.0f,1.0f);
            const float gy=std::clamp((heights[at(x,y+1)]-heights[at(x,y-1)])*3,-1.0f,1.0f);
            const auto value=byte(intensities[i]);++histogram[value];
            for(int c=0;c<3;++c)base.color[i*4+c]=value;
            base.color[i*4+3]=byte((layer==0?0.95f:layer==1?0.88f:layer==2?0.78f:0.66f)+(intensities[i]-0.5f)*0.12f);
            base.gradient[i*4]=byte(gx*0.5f+0.5f);base.gradient[i*4+1]=byte(gy*0.5f+0.5f);
            base.gradient[i*4+2]=byte(heights[i]);base.gradient[i*4+3]=byte((gx*gx+gy*gy)/3);
        }
        std::array<float,256> forward{};unsigned cumulative=0;
        for(unsigned v=0;v<256;++v){forward[v]=0.5f+normalQuantile(std::clamp((cumulative+histogram[v]*0.5f)/count,0.001f,0.999f))/6;cumulative+=histogram[v];}
        auto inverse=[&](float g) {
            const float p=normalCdf((g-0.5f)*6);float sum=0;
            for(unsigned v=0;v<256;++v){sum+=float(histogram[v])/count;if(sum>=p)return float(v)/255;}
            return 1.0f;
        };
        std::vector<std::uint8_t> gaussian(count*4);
        for(unsigned i=0;i<count;++i){for(int c=0;c<3;++c)gaussian[i*4+c]=byte(forward[base.color[i*4]]);gaussian[i*4+3]=base.color[i*4+3];}
        output.mips.push_back(std::move(base));output.gaussian.push_back(std::move(gaussian));
        while(output.mips.back().edge>1) {
            const auto& prev=output.mips.back();const auto& pg=output.gaussian.back();const unsigned n=prev.edge/2;
            TerrainMaterialMip mip{n,1,std::vector<std::uint8_t>(n*n*4),std::vector<std::uint8_t>(n*n*4)};
            std::vector<std::uint8_t> gm(n*n*4);
            for(unsigned y=0;y<n;++y)for(unsigned x=0;x<n;++x)for(unsigned c=0;c<4;++c) {
                unsigned a=0,b=0,g=0;for(unsigned k=0;k<4;++k){const auto i=((y*2+(k>>1))*prev.edge+x*2+(k&1))*4+c;a+=prev.color[i];b+=prev.gradient[i];g+=pg[i];}
                const auto i=(y*n+x)*4+c;mip.color[i]=std::uint8_t((a+2)/4);mip.gradient[i]=std::uint8_t((b+2)/4);gm[i]=std::uint8_t((g+2)/4);
            }
            output.mips.push_back(std::move(mip));output.gaussian.push_back(std::move(gm));
        }
        output.inverse.resize(256*output.mips.size()*4);
        double baseVariance=0;for(unsigned i=0;i<count;++i){const double d=output.gaussian[0][i*4]/255.0-0.5;baseVariance+=d*d/count;}
        for(std::size_t level=0;level<output.mips.size();++level) {
            const auto& gm=output.gaussian[level];double variance=0;for(std::size_t i=0;i<gm.size();i+=4){const double d=gm[i]/255.0-0.5;variance+=d*d/(gm.size()/4);}
            const float sigma=float(std::sqrt(std::max(0.0,baseVariance-variance)));
            for(unsigned x=0;x<256;++x) {
                float value=0;constexpr int samples=32;
                if(level==0)value=inverse(float(x)/255);
                else for(int sample=0;sample<samples;++sample)value+=inverse(float(x)/255+sigma*normalQuantile((sample+0.5f)/samples))/samples;
                for(int c=0;c<4;++c)output.inverse[(level*256+x)*4+c]=byte(value);
            }
        }
    }
    return library;
}
} // namespace voxel
