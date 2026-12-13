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

struct JointBand { double pitch, relief, axisX, axisY, aspect; };
constexpr std::array jointBands{
    JointBand{385,49,.8,.6,.76}, JointBand{89,14,-.28,.96,.68},
    JointBand{17,3.4,.96,.28,.82}, JointBand{3.4,.67,.6,-.8,.72}
};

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

void AlpineRegion::routeDrainage(const std::array<double, row*row>& heights,const ReliefSamples* subcellRelief) {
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
        if (subcellRelief) residual=std::max(residual,double((*subcellRelief)[y*cells+x]));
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

AlpineRegion::RockRelief AlpineRegion::sampleJointedRock(double x,double y,double spacing,bool gradient,double fieldSpacing) const {
    struct Fault { double u,v,along,across,length,width,throwHeight,bend; };
    struct Neighborhood {
        std::array<Fault,9> faults;
        int x{},y{};
        std::uint32_t seed{};
        bool valid{};
    };
    thread_local std::array<Neighborhood,jointBands.size()> neighborhoods{};
    RockRelief result;
    const auto regionSeed=std::uint32_t(phase*100000);
    for (unsigned i=0;i<jointBands.size();++i) {
        const auto& band=jointBands[i];
        const double width=band.pitch*band.aspect*span;
        const double resolved=1-smooth(.17*width,.50*width,fieldSpacing);
        if (resolved<=0) continue;
        const double u=(x*band.axisX+y*band.axisY)/band.pitch;
        const double v=(y*band.axisX-x*band.axisY)/(band.pitch*band.aspect);
        const int column=int(std::floor(u)),rowIndex=int(std::floor(v));
        const auto seed=regionSeed^(0x85ebca77U*(i+1));
        auto& neighborhood=neighborhoods[i];
        if (!neighborhood.valid || neighborhood.x!=column || neighborhood.y!=rowIndex || neighborhood.seed!=seed) {
            neighborhood.valid=true;
            neighborhood.x=column;
            neighborhood.y=rowIndex;
            neighborhood.seed=seed;
            unsigned slot=0;
            // Faults have finite support, shorter than the gap to any cell outside this neighborhood.
            for (int sy=-1;sy<=1;++sy) for (int sx=-1;sx<=1;++sx) {
                const auto key=seed^(std::uint32_t(column+sx)*0x9e3779b9U)^(std::uint32_t(rowIndex+sy)*0xc2b2ae3dU);
                const double turn=1.5*jitter(key^0x94d049bbU);
                const double axisU=1/std::sqrt(1+turn*turn);
                const double strength=.52+jitter(key^0x165667b1U);
                neighborhood.faults[slot++]={sx+.5+.62*jitter(key),sy+.5+.62*jitter(key^0x27d4eb2fU),
                    axisU,axisU*turn,.65+.30*jitter(key^0xd3a2646cU),.27+.17*jitter(key^0xfd7046c5U),
                    strength*strength,1.10*jitter(key^0xb55a4f09U)};
            }
        }
        const double normalWeight=gradient?1-smooth(.12*width,.45*width,spacing):0;
        const double localU=u-column,localV=v-rowIndex;
        for (const auto& fault:neighborhood.faults) {
            const double uDelta=localU-fault.u,vDelta=localV-fault.v;
            const double a=(uDelta*fault.along+vDelta*fault.across)/fault.length;
            if (std::abs(a)>=1) continue;
            const double b=(vDelta*fault.along-uDelta*fault.across)/fault.width+fault.bend*(a*a-.32);
            if (std::abs(b)>=1) continue;
            // A curved, finite offset has a chipped lip on one side and a
            // narrow cut in the middle. Both ends dissolve into intact rock.
            const double tip=1-a*a,edge=1-b*b;
            const double cut=std::max(0.0,1-4*b*b);
            const double lip=1.28*b-.16;
            const double profile=lip*edge*edge-.65*cut*cut;
            const double amplitude=band.relief*resolved*fault.throwHeight;
            result.height+=amplitude*tip*tip*profile;
            if (normalWeight<=0) continue;
            const double crossSlope=1.28*edge*edge-4*b*edge*lip+10.4*b*cut;
            const double weight=amplitude*normalWeight/band.pitch;
            const double da=(-4*a*tip*profile+tip*tip*crossSlope*2*fault.bend*a)/fault.length;
            const double db=tip*tip*crossSlope/fault.width;
            const double du=da*fault.along-db*fault.across;
            const double dv=(da*fault.across+db*fault.along)/band.aspect;
            result.dx+=weight*(du*band.axisX-dv*band.axisY);
            result.dy+=weight*(du*band.axisY+dv*band.axisX);
        }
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
