#include "terrain.hpp"

#include <numeric>

namespace voxel {
namespace {
constexpr int cells = AlpineRegion::drainageCells;
constexpr int row = cells + 1;
constexpr double pitch = 2 * AlpineRegion::reach / cells;
constexpr int field = AlpineRegion::incisionCells;
constexpr double fieldPitch = 2 * AlpineRegion::reach / field;
constexpr double depthUnit = 1.25;

double smooth(double a, double b, double value) {
    const double t = std::clamp((value - a) / (b - a), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

double jitter(std::uint32_t seed) {
    seed = (seed ^ (seed >> 16)) * 0x7feb352dU;
    seed = (seed ^ (seed >> 15)) * 0x846ca68bU;
    return ((seed ^ (seed >> 16)) & 65535u) / 65535.0 - .5;
}

struct Wave { double value, derivative; };
Wave channelNoise(double phase,std::uint32_t seed) {
    const double cell=std::floor(phase), t=phase-cell;
    const auto index=std::uint32_t(int(cell))*0x85ebca77U;
    const double a=jitter(seed^index), b=jitter(seed^(index+0x85ebca77U));
    return {a+(b-a)*t*t*(3-2*t),(b-a)*6*t*(1-t)};
}

// Cubic B-spline reconstruction stays within the range of adjacent samples.
std::array<double, 4> weights(double t) {
    const double a = 1 - t;
    return {a*a*a/6, 2.0/3-t*t*(1-.5*t), 2.0/3-a*a*(1-.5*a), t*t*t/6};
}

std::array<double, 4> derivatives(double t) {
    const double a = 1 - t;
    return {-.5*a*a, t*(1.5*t-2), a*(2-1.5*a), .5*t*t};
}
}

Vec AlpineRegion::drainagePoint(int x, int y) const {
    const auto seed = unsigned(phase * 1048576) ^ (unsigned(x + row*y)*0x9e3779b9U);
    const double ox = x > 0 && x < cells ? .53*jitter(seed) : 0;
    const double oy = y > 0 && y < cells ? .53*jitter(seed ^ 0x68e31da4U) : 0;
    return {(x+ox)*pitch-reach, (y+oy)*pitch-reach, 0};
}

void AlpineRegion::routeDrainage(const std::array<double, row*row>& heights) {
    struct Node { Vec position; int receiver{-1}; double slope{}, area{1}; };
    std::vector<Node> graph(heights.size());
    std::vector<int> order(heights.size());
    std::iota(order.begin(), order.end(), 0);
    for (int i : order) graph[i].position = drainagePoint(i % row, i / row);
    for (int y = 1; y < cells; ++y) for (int x = 1; x < cells; ++x) {
        const int i = y*row+x;
        auto& node = graph[i];
        for (int j = -1; j <= 1; ++j) for (int k = -1; k <= 1; ++k) {
            const int next = i+j*row+k;
            const double drop = heights[i]-heights[next];
            if (drop <= 0) continue;
            const double slope = drop/length(node.position-graph[next].position);
            if (slope > node.slope) { node.slope = slope; node.receiver = next; }
        }
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return heights[a] > heights[b]; });
    for (int i : order) if (graph[i].receiver >= 0) graph[graph[i].receiver].area += graph[i].area;

    // Drainage area grows downstream. Slope controls where the filled channel
    // incises the source rock. The continuous cross section is baked once.
    const auto strength = [](const Node& node) {
        return std::min(312.0, (37 + 51*std::log2(node.area)) * smooth(.042,.32,node.slope));
    };
    incision.assign((field+1)*(field+1), 0);
    drainageFlow.assign(graph.size(),{});
    for (std::size_t i=0;i<graph.size();++i) {
        const auto& node=graph[i];
        if (node.receiver < 0) continue;
        const auto& next = graph[node.receiver];
        const Vec segment = next.position-node.position;
        const Vec flow=unit(segment);
        drainageFlow[i]={static_cast<std::int8_t>(std::round(127*flow.x)),
                         static_cast<std::int8_t>(std::round(127*flow.y)),
                         static_cast<std::int8_t>(std::round(127*smooth(.14,.83,node.slope)))};
        const double depth = strength(node);
        if (depth < 1) continue;
        const double endDepth = std::min(depth*1.42, strength(next));
        const double width = std::min(980.0, 345 + 55*std::sqrt(node.area));
        const double inverseLength2 = 1/dot(segment,segment);
        const auto index = [](double p) { return std::clamp(int((p+reach)/fieldPitch),0,field); };
        const int x0=index(std::min(node.position.x,next.position.x)-width);
        const int y0=index(std::min(node.position.y,next.position.y)-width);
        const int x1=index(std::max(node.position.x,next.position.x)+width);
        const int y1=index(std::max(node.position.y,next.position.y)+width);
        for (int y=y0;y<=y1;++y) for (int x=x0;x<=x1;++x) {
            const Vec offset=Vec{x*fieldPitch-reach,y*fieldPitch-reach,0}-node.position;
            const double t=std::clamp(dot(offset,segment)*inverseLength2,0.0,1.0);
            const Vec normal=offset-segment*t;
            const double crossSection=1-smooth(.012,1,dot(normal,normal)/(width*width));
            const Vec point=offset+node.position;
            const double province=1-smooth(.85*reach,.97*reach,length(point));
            const double cut=(depth+(endDepth-depth)*t)*crossSection*crossSection*province;
            auto& cell=incision[y*(field+1)+x];
            cell=std::max(cell,static_cast<std::uint8_t>(std::round(cut/depthUnit)));
        }
    }

    // A maximum pyramid of local reconstruction residuals and channel relief
    // lets either planner assess a footprint with a few immutable reads.
    reliefErrors.assign((4*cells*cells-1)/3,0);
    for (int y=0;y<cells;++y) for (int x=0;x<cells;++x) {
        const int i=y*row+x;
        double residual = std::abs(heights[i]+heights[i+row+1]-heights[i+1]-heights[i+row])*.5;
        for (int corner : {i,i+1,i+row,i+row+1}) {
            if (corner%row>0 && corner%row<cells)
                residual=std::max(residual,std::abs(heights[corner]-.5*(heights[corner-1]+heights[corner+1])));
            if (corner/row>0 && corner/row<cells)
                residual=std::max(residual,std::abs(heights[corner]-.5*(heights[corner-row]+heights[corner+row])));
            residual=std::max(residual,strength(graph[corner]));
        }
        reliefErrors[y*cells+x]=static_cast<std::uint8_t>(std::min(255.0,std::ceil(residual*.5)));
    }
    int previous=0, current=cells*cells;
    for (int width=cells/2;width; width/=2) {
        for (int y=0;y<width;++y) for (int x=0;x<width;++x) {
            const int i=previous+(y*2)*(width*2)+x*2;
            reliefErrors[current+y*width+x]=std::max({reliefErrors[i],reliefErrors[i+1],
                                                      reliefErrors[i+width*2],reliefErrors[i+width*2+1]});
        }
        previous=current;
        current+=width*width;
    }
}

AlpineRegion::Incision AlpineRegion::sampleIncision(double x,double y,double spacing,bool gradient) const {
    const double u=(x+reach)/fieldPitch, v=(y+reach)/fieldPitch;
    if (incision.empty() || u<1 || v<1 || u>=field-1 || v>=field-1) return {};
    const int a=int(u), b=int(v);
    const auto wx=weights(u-a), wy=weights(v-b);
    const auto dx=gradient?derivatives(u-a):std::array<double,4>{};
    const auto dy=gradient?derivatives(v-b):std::array<double,4>{};
    Incision result;
    for (int k=0;k<4;++k) {
        const auto* r=&incision[(b+k-1)*(field+1)+a-1];
        double depth=0, slope=0;
        for (int j=0;j<4;++j) {
            depth+=wx[j]*r[j];
            if (gradient) slope+=dx[j]*r[j];
        }
        result.depth+=depth*wy[k];
        if (gradient) { result.dx+=slope*wy[k]; result.dy+=depth*dy[k]; }
    }
    result.depth*=depthUnit;
    if (gradient) {
        const double filter=depthUnit/fieldPitch*(1-smooth(.55*fieldPitch,2*fieldPitch,spacing/span));
        result.dx*=filter;
        result.dy*=filter;
    }
    return result;
}

AlpineRegion::Incision AlpineRegion::sampleRills(double x,double y,double spacing,bool gradient,double fieldSpacing) const {
    const double u=(x+reach)/pitch, v=(y+reach)/pitch;
    if (drainageFlow.empty() || u<0 || u>=cells || v<0 || v>=cells) return {};
    const int a=int(u), b=int(v);
    const double s=u-a, t=v-b;
    const double wx=s*s*(3-2*s), wy=t*t*(3-2*t);
    const double dx=6*s*(1-s)/pitch, dy=6*t*(1-t)/pitch;
    Incision result;
    for (int j=0;j<2;++j) for (int i=0;i<2;++i) {
        const unsigned index=unsigned((b+j)*row+a+i);
        const auto flow=drainageFlow[index];
        if (!flow[2]) continue;
        const Vec direction{flow[0]/127.0,flow[1]/127.0,0};
        const Vec transverse{-direction.y,direction.x,0};
        const Vec relative{(s-i)*pitch,(t-j)*pitch,0};
        const double longitudinal=dot(relative,direction), lateral=dot(relative,transverse);
        const double ix=i?wx:1-wx, iy=j?wy:1-wy;
        const auto seed=index*0x9e3779b9U ^ unsigned(phase*1048576);
        struct Band { double period, depth, width; };
        constexpr Band bands[]{{267,16,.293},{83,5.4,.268},{24,1.3,.246}};
        for (const auto& band:bands) {
            const auto bandSeed=seed ^ (unsigned(band.period)*0x27d4eb2dU);
            const double frequency=(1+.37*jitter(bandSeed))/band.period;
            const double wavelength=span/frequency;
            const double meshWeight=1-smooth(.145*wavelength,.39*wavelength,fieldSpacing);
            if (meshWeight<=0) continue;
            const double driftFrequency=frequency*.32;
            const auto meander=channelNoise(longitudinal*driftFrequency,bandSeed^0xa16565c1U);
            const double phaseAcross=lateral*frequency+.66*meander.value+jitter(bandSeed^0x68e31da4U);
            const double lane=std::floor(phaseAcross+.5);
            const auto laneSeed=bandSeed ^ (std::uint32_t(int(lane))*0x9e3779b9U);
            const double offset=.64*jitter(laneSeed);
            const double signedDistance=phaseAcross-lane-offset;
            // Each channel owns a compact support. It reaches zero before
            // the next lane, even when the center is shifted toward an edge.
            const double width=std::min(.493-std::abs(offset),band.width*(1+.72*jitter(laneSeed^0xbdbe1ae3U)));
            const double edge=std::abs(signedDistance)/width;
            if (edge>=1) continue;
            const double crossSection=1-edge*edge*(3-2*edge);
            const double interruptionFrequency=frequency*.26;
            const auto variation=channelNoise(longitudinal*interruptionFrequency,laneSeed^0x1b56c4e9U);
            const double opening=std::clamp((variation.value+.24)/.59,0.0,1.0);
            const double openingDerivative=6*opening*(1-opening)/.59*variation.derivative*interruptionFrequency;
            const double maxStrength=band.depth*(flow[2]/127.0)*(.81+.34*jitter(laneSeed^0x713f6dafU))*meshWeight;
            const double strength=maxStrength*opening*opening*(3-2*opening);
            const double cut=crossSection*crossSection*strength;
            result.depth+=cut*ix*iy;
            if (gradient) {
                const double resolved=1-smooth(.145*wavelength,.39*wavelength,spacing);
                const double dCut=-12*crossSection*edge*(1-edge)*strength*std::copysign(1.0,signedDistance)/width;
                const Vec phaseGradient=transverse*frequency+direction*(.66*driftFrequency*meander.derivative);
                const Vec cutGradient=phaseGradient*dCut+direction*(crossSection*crossSection*maxStrength*openingDerivative);
                result.dx+=(cutGradient.x*ix+cut*(i?dx:-dx))*iy*resolved;
                result.dy+=(cutGradient.y*iy+cut*(j?dy:-dy))*ix*resolved;
            }
        }
    }
    return result;
}

double AlpineRegion::reliefError(double x,double y,double radius) const {
    const double radiusCells=radius/pitch;
    const double u=(x+reach)/pitch, v=(y+reach)/pitch;
    if (reliefErrors.empty() || u+radiusCells<0 || v+radiusCells<0 || u-radiusCells>=cells || v-radiusCells>=cells)
        return 0;
    int width=cells, offset=0;
    double scale=1;
    while (width>1 && scale<2*radiusCells) {
        offset+=width*width;
        width/=2;
        scale*=2;
    }
    const auto index=[&](double p) { return std::clamp(int(p/scale),0,width-1); };
    unsigned error=0;
    for (int j=index(v-radiusCells);j<=index(v+radiusCells);++j)
        for (int i=index(u-radiusCells);i<=index(u+radiusCells);++i)
            error=std::max(error,unsigned(reliefErrors[offset+j*width+i]));
    return 2*error;
}
} // namespace voxel
