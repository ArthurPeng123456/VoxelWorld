#pragma once
#include "terrain.hpp"
#include <cmath>

namespace voxel {
struct SurfaceCoordinates {
    float tilePhase[3][4]{};int tileCell[3][4]{};
    float macroPhase[4]{};int macroCell[4]{};
    float detailOrigin[4]{};int detailCell[4]{};
};
inline SurfaceCoordinates surfaceCoordinates(Vec planetEye,double period,double macroScale) {
    if(!std::isfinite(period) || period<=0 || !std::isfinite(macroScale) || macroScale<=0)
        throw std::invalid_argument("Invalid surface coordinate scale");
    SurfaceCoordinates result;
    const auto cell=[](double value) {double c=std::fmod(std::floor(value),268435456.0);if(c<0)c+=268435456.0;return int(c);};
    for(int axis=0;axis<3;++axis) {
        const double d=planetEye[axis]/period;
        result.detailCell[axis]=cell(d);result.detailOrigin[axis]=float((d-std::floor(d))*period);
        const double macro=planetEye[axis]/macroScale;
        result.macroCell[axis]=cell(macro);result.macroPhase[axis]=float(macro-std::floor(macro));
        const int a=(axis+1)%3,b=(axis+2)%3;
        const double u=planetEye[a]/period,v=planetEye[b]/period;
        const double sx=u-v*0.5773502691896258,sy=v*1.1547005383792515;
        result.tileCell[axis][0]=cell(sx);result.tileCell[axis][1]=cell(sy);
        result.tilePhase[axis][0]=float(sx-std::floor(sx));result.tilePhase[axis][1]=float(sy-std::floor(sy));
        result.tilePhase[axis][2]=float(u-std::floor(u));result.tilePhase[axis][3]=float(v-std::floor(v));
    }
    return result;
}
}
