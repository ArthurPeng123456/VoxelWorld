#include "terrain.hpp"
#include <atomic>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

namespace voxel {
namespace {

constexpr int cells = 32;
constexpr int cellCount = cells * cells * cells;
// Impact candidate bins are independent of the periodic noise lattice. A
// 32-cell direction grid made every sample test many unrelated small craters.
constexpr int impactCells = 128;
constexpr int impactCellCount = impactCells * impactCells * impactCells;
constexpr double ejectaReach = 1.55;
constexpr double shieldReach = 3.25;
constexpr double alpineRadius = AlpineRegion::reach;
constexpr int alpineBins = 48;
constexpr unsigned alpineBinCount = alpineBins*alpineBins*alpineBins;
constexpr double alpineSearchReach = 128000;
struct RockBand { double period, relief; Vec offset; };
constexpr RockBand alpineRockBands[]{
    {1680,154,{23,91,61}}, {632,53,{72,31,94}}, {191,23,{96,54,28}},
    {54,7.6,{56,13,82}}, {13.5,2.25,{15,68,47}}, {2.65,.42,{36,21,87}}
};

int alpineBinCoordinate(double value) { return std::clamp(int((value+1)*alpineBins*.5),0,alpineBins-1); }
unsigned alpineBin(int x,int y,int z) { return unsigned((z*alpineBins+y)*alpineBins+x); }

int gridIndex(int x, int y, int z) { return (z * cells + y) * cells + x; }
int directionCell(double coordinate) {
    return std::clamp(int((coordinate + 1) * (impactCells / 2)), 0, impactCells - 1);
}
int impactIndex(int x, int y, int z) { return (z * impactCells + y) * impactCells + x; }

template<bool withGradient>
double ramp(double lower, double upper, double value, double& slope) {
    const double t = std::clamp((value - lower) / (upper - lower), 0.0, 1.0);
    if constexpr (withGradient) slope = 6 * t * (1 - t) / (upper - lower);
    return t * t * (3 - 2 * t);
}

double smooth(double lower, double upper, double value) {
    double unused;
    return ramp<false>(lower,upper,value,unused);
}
double mixHeight(double from,double to,double blend) { return from+(to-from)*blend; }

struct AlpineSample { double height{}, blend{}, detailWeight{}; };
AlpineSample alpineProfile(const AlpineRegion& region, double x, double y, double detail) {
    const double radius=std::hypot(x,y);
    const double blend=1-smooth(19300,alpineRadius,radius);
    if (blend<=0) return {};
    double peaks=0;
    for (unsigned i=0;i<region.summitCount;++i) {
        const auto& s=region.summits[i];
        const double dy=(y-s.y)/s.along, dx=(x-s.x)/s.across+s.shear*dy;
        if (std::abs(dx)>1.38 || std::abs(dy)>1.38) continue;
        const double shoulder=dx+(s.shear+.44)*dy;
        const double r=std::sqrt(dx*dx+dy*dy+.018*dx*dy+0.000006);
        const double u=dx*s.crestCos+dy*s.crestSin,v=dy*s.crestCos-dx*s.crestSin;
        const double qx=u/r,qy=v/r;
        // A small bend in each sector keeps arêtes from radiating as straight,
        // evenly spaced spokes. Cirques cut the wall between two neighbouring crests.
        const double axis=std::clamp(qx+.21*r*qy*qy-.17*r*r*qy,-1.0,1.0);
        const double sector=axis*(4*axis*axis-3)+.22*qy+.11*qy*qx;
        const double crest=smooth(.24,.91,sector);
        const double bowl=1-smooth(-.68,.30,sector);
        const double glac=s.glacial*smooth(.012,.11,r);
        const double distance=r*(1+glac*(.15*bowl-.30*crest))+
                              .081*std::abs(shoulder)+.055*std::abs(dy-.64*dx);
        if (distance>=1) continue;
        const double t=1-distance;
        const double buttress=smooth(.14,.33,t)*(1-smooth(.54,.84,t))*
                               (1-smooth(.07,.39,std::abs(shoulder)));
        // Steep upper headwall, then a longer concave apron into the valley.
        const double cirque=smooth(.17,.37,r)*(1-smooth(.52,.84,r))*bowl;
        double height=t*(.31+.69*t)+.063*buttress-glac*.179*cirque;
        if (r<.83 && s.glacial>.10) {
            // Subsidiary horns share the underlying divide but are displaced
            // from its axis. Their sharp crowns sit above a broader rock apron.
            const double a=u-(.29+.08*s.shear),b=v-(.13+.058*s.crestCos);
            const double c=u+(.32-.075*s.shear),d=v+(.12-.078*s.crestSin);
            const double first=1-std::sqrt(4.9*a*a+11.8*b*b+4.1*a*b+.00018);
            const double second=1-std::sqrt(6.3*c*c+9.9*d*d-4.5*c*d+.00020);
            const double spur=std::max(first*(.74+.095*s.crestSin),second*(.67+.13*s.crestCos*s.crestCos));
            const double crestWeight=s.glacial*(1-smooth(.61,.83,r));
            height+=crestWeight*std::max(0.0,spur-height);
        }
        const double peak=s.relief*std::max(0.0,height);
        if (peaks>0) {
            const double saddle=std::max(0.0,118-std::abs(peaks-peak))/118;
            peaks=std::max(peaks,peak)+saddle*saddle*29.5;
        } else peaks=std::max(peaks,peak);
    }
    for (unsigned i=0;i<region.divideCount;++i) {
        const auto& d=region.divides[i];
        if (x<d.minX || x>d.maxX || y<d.minY || y>d.maxY) continue;
        const double px=x-d.x,py=y-d.y;
        const double t=(px*d.dx+py*d.dy)*d.invLengthSquared;
        if (t<=0 || t>=1) continue;
        const double transverse=(px*d.dy-py*d.dx)*std::sqrt(d.invLengthSquared);
        const double arch=4*t*(1-t);
        const double crestOffset=std::abs(transverse-d.bend*arch*(.62+.60*t))*d.invWidth;
        if (crestOffset>=1.2) continue;
        const double edge=std::sqrt(crestOffset*crestOffset+.00024)-std::sqrt(.00024);
        const double crest=1-smooth(.015,1.18,edge);
        const double saddle=mixHeight(d.reliefA,d.reliefB,t)*(.76-.34*arch);
        const double ridge=saddle*crest*smooth(0,.12,t)*smooth(0,.12,1-t);
        const double overlap=std::max(0.0,78-std::abs(peaks-ridge))/78;
        if (ridge>0) peaks=std::max(peaks,ridge)+19.5*overlap*overlap;
    }
    const double center=region.canyonCenter(y);
    const double side=x-center;
    const double shoulders=(1-smooth(6200,14700,std::abs(x))) * (1-smooth(11500,22500,std::abs(y)));
    const double walls=(980+194*std::sin(y/1050+region.phase)) * shoulders;
    const double rib=84*std::sin(y/690+.00082*side+1.11*std::sin(y/1300+region.phase)) +
                     63*std::sin(y/219-.00112*side+.48*std::sin(y/370));
    const double width=270+105*(.5+.5*std::cos(y/1700-region.phase));
    const double talus=smooth(width*.76,width+620,std::abs(side))*(1-smooth(width+1450,width+3200,std::abs(side)));
    const double erosion=std::max(.20+.80*smooth(400,4150,peaks+walls*.36),.85*talus);
    const double floor=region.canyonFloor(y);
    const double upland=floor+290+walls+peaks+rib*shoulders+detail*erosion;
    const double bank=std::abs(side)-width;
    const double wall=.76*smooth(0,1080,bank)+.24*smooth(340,1640,bank);
    const double incision=1-(1-wall)*(1-smooth(15400,21200,std::abs(y)));
    const double bed=floor+detail*.095+33*smooth(70,width,std::abs(side));
    return {mixHeight(bed,upland,incision),blend,mixHeight(.095,erosion,incision)};
}

std::uint32_t craterHash(std::uint32_t x) {
    x = (x ^ (x >> 16)) * 0x7feb352dU;
    x = (x ^ (x >> 15)) * 0x846ca68bU;
    return x ^ (x >> 16);
}

Vec rotateCraterGrid(Vec p) {
    const double x = 0.8 * p.x - 0.6 * p.y;
    return {0.8 * x + 0.6 * p.z, 0.6 * p.x + 0.8 * p.y, -0.6 * x + 0.8 * p.z};
}

Vec unrotateCraterGradient(Vec p) {
    const double x = 0.8 * p.x - 0.6 * p.z;
    return {0.8 * x + 0.6 * p.y, -0.6 * x + 0.8 * p.y, 0.6 * p.x + 0.8 * p.z};
}

template<bool withGradient, std::size_t n>
double craterTiles(Vec direction, const std::array<int, n>& resolutions, std::uint32_t seed,
                   Vec& gradient, double* material, double spacing) {
    struct Tile {
        int column{}, row{}, resolution{};
        std::uint32_t seed{};
        double radius{}, supportSquared{}, centerX{}, centerY{}, age{}, radiusScale{}, depthScale{}, rimScale{};
        bool valid{}, present{};
    };
    static thread_local std::array<Tile, n> tiles{};
    const Vec magnitude = abs(direction);
    int faceAxis = magnitude.x >= magnitude.y ? 0 : 1;
    if (magnitude.z > magnitude[faceAxis]) faceAxis = 2;
    const int u = (faceAxis + 1) % 3, v = (faceAxis + 2) % 3;
    const double inv = 1 / magnitude[faceAxis];
    const double faceU = direction[u] * inv, faceV = direction[v] * inv;
    const double faceSign = direction[faceAxis] < 0 ? -1.0 : 1.0;
    const auto faceSeed = seed ^ (std::uint32_t(faceAxis * 2 + (faceSign < 0)) * 0x94d049bbU);
    double height = 0;
    for (std::size_t layer = 0; layer < n; ++layer) {
        const int resolution = resolutions[layer];
        const double scale = 0.5 * resolution;
        const double x = std::clamp((faceU + 1) * scale, 0.0, double(resolution));
        const double y = std::clamp((faceV + 1) * scale, 0.0, double(resolution));
        const int column = std::min(int(x), resolution - 1), row = std::min(int(y), resolution - 1);
        auto& tile = tiles[layer];
        if (!tile.valid || tile.seed != faceSeed || tile.column != column || tile.row != row || tile.resolution != resolution) {
            const auto key = std::uint32_t(column) * 0x9e3779b9U ^ std::uint32_t(row) * 0x85ebca77U;
            const auto h = craterHash(key ^ faceSeed ^ (std::uint32_t(resolution) * 0xc2b2ae3dU));
            const double size = double(h & 255) / 255;
            const double radius = 0.145 + 0.225 * size * size;
            const double support = 1.28 * radius, freeWidth = 1 - 2 * support;
            const double age = double(h >> 24) / 255;
            tile = {column, row, resolution, faceSeed, radius, support * support,
                support + freeWidth * (double((h >> 8) & 255) / 255),
                support + freeWidth * (double((h >> 16) & 255) / 255), age,
                radius * planetRadius / scale, 0.065 + 0.085 * age, 0.018 + 0.024 * age, true, h % 13 >= 2};
        }
        if (!tile.present) continue;
        const double radius = tile.radius;
        const double dx = x - column - tile.centerX, dy = y - row - tile.centerY;
        const double d2 = dx * dx + dy * dy;
        if (d2 >= tile.supportSquared) continue;

        // Each crater's rim fits entirely inside its tile. This also gives the
        // faces of the cube a continuous, zero-height boundary for this layer.
        const double r = std::sqrt(d2) / radius;
        const double radiusMeters = tile.radiusScale * (0.55 + 0.45 * magnitude[faceAxis]);
        const double age = tile.age;
        const double depth = std::min(128.0, radiusMeters * tile.depthScale);
        const double rim = std::min(53.0, radiusMeters * tile.rimScale);
        double bowlSlope{}, wallSlope{};
        const double bowl = 1 - ramp<withGradient>(0.18, 1.0, r, bowlSlope);
        const double wall = 1 - ramp<withGradient>(0.02, 0.28, std::abs(r - 1), wallSlope);
        height += rim * wall - depth * bowl;
        double unused;
        const double visibility = spacing > 0 ? ramp<false>(1.2 * spacing, 3.6 * spacing, radiusMeters, unused) : 1;
        if (material) {
            const double contribution = visibility * (0.52 * bowl + 0.72 * wall) * (0.55 + 0.45 * age);
            *material += (1 - *material) * contribution;
        }
        if constexpr (withGradient) {
            // Differentiate the normalized face coordinates and the local scale.
            double strength{};
            if (r > 1e-12)
                strength = (depth * bowlSlope + (r < 1 ? 1 : -1) * rim * wallSlope) * scale * inv /
                           (r * radius * radius);
            gradient[u] += visibility * dx * strength;
            gradient[v] += visibility * dy * strength;
            const double depthSlope = depth < 128 ? 0.45 * tile.radiusScale * tile.depthScale : 0;
            const double rimSlope = rim < 53 ? 0.45 * tile.radiusScale * tile.rimScale : 0;
            gradient[faceAxis] += visibility * faceSign *
                                  (rimSlope * wall - depthSlope * bowl - (dx * faceU + dy * faceV) * strength);
        }
    }
    return height;
}

}  // namespace

void Planet::buildGeology(std::uint64_t seed) {
    static std::atomic<std::uint64_t> generation{0};
    geologyGeneration_ = generation.fetch_add(1, std::memory_order_relaxed) + 1;
    auto random = [&seed] {
        seed += 0x9e3779b97f4a7c15ULL;
        auto value = seed;
        value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
        value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
        return ((value ^ (value >> 31)) >> 11) * 0x1p-53;
    };
    const auto direction = [&] {
        const double z = random() * 2 - 1;
        const double angle = random() * 6.283185307179586;
        const double radial = std::sqrt(1 - z * z);
        return Vec{radial * std::cos(angle), radial * std::sin(angle), z};
    };
    const bool mars = preset_ == TerrainPreset::Mars;
    if (preset_ == TerrainPreset::Ecology) {
        noise_.resize(cellCount);
        for (auto& value : noise_) value = float(random() * 2 - 1);
        const auto siteSeed=seed;
        seed^=0x4d4f554e5441494eULL;
        struct Plate { Vec center, velocity; };
        std::array<Plate,20> plates;
        for (auto& p : plates) p={direction(),direction()};
        const double rotation=random()*6.283185307179586;
        constexpr int candidates=4608;
        for (int i=0;i<candidates;++i) {
            const double z=1-2*(i+.5)/candidates;
            const double phi=rotation+i*2.399963229728653;
            const double ring=std::sqrt(1-z*z);
            const Vec anchor=unit(Vec{ring*std::cos(phi),ring*std::sin(phi),z}+direction()*.013);
            std::array<double,2> scores{-2,-2};
            std::array<unsigned,2> nearest{};
            for (unsigned j=0;j<plates.size();++j) {
                const double score=dot(anchor,plates[j].center);
                if (score>scores[0]) { scores[1]=scores[0]; nearest[1]=nearest[0]; scores[0]=score; nearest[0]=j; }
                else if (score>scores[1]) { scores[1]=score; nearest[1]=j; }
            }
            const auto& a=plates[nearest[0]];
            const auto& b=plates[nearest[1]];
            const Vec boundary=a.center-b.center;
            const Vec normal=unit(boundary-anchor*dot(boundary,anchor),unit(cross(anchor,{0,1,0}),{1,0,0}));
            const double compression=smooth(-.56,.66,dot(b.velocity-a.velocity,normal));
            const double fault=1-smooth(.012,.072,scores[0]-scores[1]);
            if (random()>.032+fault*(.13+.69*compression)) continue;
            const double span=.84+.79*random();
            const Vec tangent=cross(anchor,normal);
            const Vec across=unit(normal+tangent*((random()-.5)*.82));
            const double phase=random()*6.283185307179586;
            const double uplift=.25+.44*compression*(.56+.44*fault)+.49*std::pow(random(),1.52);
            AlpineRegion region;
            region.up=anchor; region.across=across; region.along=cross(anchor,across);
            region.phase=phase; region.span=span; region.floor=430+645*random(); region.bend=1030+580*random();
            if (std::any_of(alpineRegions_.begin(),alpineRegions_.end(),[&](const auto& other) {
                const double gap=(span+other.span)*alpineRadius+1800;
                return dot(anchor,other.up)>1-.5*(gap/planetRadius)*(gap/planetRadius);
            })) continue;
            for (int sign : {-1,1}) {
                const unsigned start=region.summitCount;
                const unsigned peaks=4+unsigned(random()*4);
                const double flank=3250+2150*random();
                const double spine=2700+6800*random();
                for (unsigned j=0;j<peaks;++j) {
                    const double fraction=double(j)/(peaks-1);
                    const double y=-4300+20200*fraction+2300*(random()-.5);
                    const double strength=.44+.56*(1-smooth(1500,12500,std::abs(y-spine)));
                    const double x=region.canyonCenter(y)+sign*(flank+4400*random());
                    region.summits[region.summitCount++]={x,y,5300+3600*random(),
                        5800+5350*random(),std::min(6890.0,(4860+2110*random())*strength*uplift),(random()-.5)*.94};
                    auto& s=region.summits[region.summitCount-1];
                    const double orientation=phase+.88*s.shear+.73*j;
                    s.crestCos=std::cos(orientation);
                    s.crestSin=std::sin(orientation);
                    const double latitude=std::asin(std::abs(anchor.z))*0.6366197723675814;
                    const double snowline=std::max(1180.0,5050-4780*std::pow(latitude,1.22));
                    s.glacial=smooth(snowline-580,snowline+1280,region.floor+1100+s.relief);
                }
                for (unsigned j=start+1;j<region.summitCount;++j) {
                    const auto& from=region.summits[j-1];
                    const auto& to=region.summits[j];
                    const double dx=to.x-from.x,dy=to.y-from.y;
                    const double lengthSquared=dx*dx+dy*dy;
                    const double glacier=std::min(from.glacial,to.glacial);
                    if (lengthSquared<2600*2600 || glacier<.10 || std::min(from.relief,to.relief)<1100) continue;
                    const double width=1420+860*glacier+580*std::abs(from.shear-to.shear);
                    const double bend=(to.shear-from.shear)*1410;
                    const double pad=width*1.22+std::abs(bend)*1.25;
                    region.divides[region.divideCount++]={from.x,from.y,dx,dy,1/lengthSquared,1/width,
                        from.relief*glacier,to.relief*glacier,bend,
                        std::min(from.x,to.x)-pad,std::max(from.x,to.x)+pad,
                        std::min(from.y,to.y)-pad,std::max(from.y,to.y)+pad};
                }
            }
            alpineRegions_.push_back(std::move(region));
        }
        // Province placement is serial and deterministic. The relief and
        // drainage for each accepted province depend only on that province.
        tbb::task_arena reliefWorkers(4);
        reliefWorkers.execute([&] {
          tbb::parallel_for(std::size_t(0),alpineRegions_.size(),[&](std::size_t index) {
            auto& region=alpineRegions_[index];
            constexpr int row=AlpineRegion::drainageCells+1;
            std::array<double,row*row> elevations{};
            std::array<Vec,row*row> points{};
            const auto heightAt=[&](Vec point) {
                const auto d=region.direction(point.x,point.y);
                double relief=0;
                for (unsigned band=0;band<2;++band) {
                    const auto& rock=alpineRockBands[band];
                    Vec unused;
                    relief+=rock.relief*geologyNoise<false>(d*(planetRadius/rock.period)+rock.offset,unused,9+band);
                }
                relief+=region.sampleJointedRock(point.x,point.y,0,false,90).height;
                const auto profile=alpineProfile(region,point.x,point.y,relief);
                return mixHeight(region.floor,profile.height,profile.blend);
            };
            for (int y=0;y<row;++y) for (int x=0;x<row;++x) {
                const int slot=y*row+x;
                points[slot]=region.drainagePoint(x,y);
                elevations[slot]=heightAt(points[slot]);
            }
            AlpineRegion::ReliefSamples residual{};
            for (int y=0;y<row-1;++y) for (int x=0;x<row-1;++x) {
                const int i=y*row+x;
                const auto point=(points[i]+points[i+1]+points[i+row]+points[i+row+1])*.25;
                const double average=.25*(elevations[i]+elevations[i+1]+elevations[i+row]+elevations[i+row+1]);
                residual[y*(row-1)+x]=float(std::abs(heightAt(point)-average));
            }
            region.routeDrainage(elevations,&residual);
          });
        });
        std::vector<std::pair<unsigned,unsigned>> bins;
        const double range=alpineSearchReach/planetRadius;
        for (unsigned index=0;index<alpineRegions_.size();++index) {
            const Vec p=alpineRegions_[index].up;
            for (int z=alpineBinCoordinate(p.z-range);z<=alpineBinCoordinate(p.z+range);++z)
                for (int y=alpineBinCoordinate(p.y-range);y<=alpineBinCoordinate(p.y+range);++y)
                    for (int x=alpineBinCoordinate(p.x-range);x<=alpineBinCoordinate(p.x+range);++x)
                        bins.emplace_back(alpineBin(x,y,z),index);
        }
        std::sort(bins.begin(),bins.end());
        alpineOffsets_.resize(alpineBinCount+1);
        for (const auto& [bin,index] : bins) { ++alpineOffsets_[bin+1]; alpineIndices_.push_back(index); }
        for (unsigned i=0;i<alpineBinCount;++i) alpineOffsets_[i+1]+=alpineOffsets_[i];
        seed=siteSeed;
        std::array<double, biomes.size()> scores{};
        scores.fill(-1e9);
        for (int i = 0; i < 8192; ++i) {
            const Vec axis = direction();
            const auto surface = sampleSurface(axis);
            const auto weather = climate(axis, surface.elevation);
            const auto biome = weather.biome();
            const auto j = std::size_t(biome);
            const double target = biome == Biome::Forest ? 0.70 : biome == Biome::Grassland ? 0.45 : 0.20;
            const double dryness = biome == Biome::Snow ? std::abs(weather.temperature + 8) / 35
                                                        : std::abs(weather.moisture - target);
            const double alpine = biome == Biome::Snow ? 0.46 * std::clamp(surface.elevation / 2400, 0.0, 1.0) : 0;
            const double desertWarmth = biome == Biome::Desert ? 0.22 * std::clamp(weather.temperature / 21, 0.0, 1.0) : 0;
            const double score = dot(surface.normal, axis) * 2 - dryness + alpine + desertWarmth -
                (biome == Biome::Gobi ? std::abs(weather.rock - 0.8) : 0);
            if (score > scores[j]) {
                scores[j] = score;
                ecologySites_[j] = axis;
            }
        }
        double scenicScore=-1e9;
        for (std::size_t i=0;i<alpineRegions_.size();++i) {
            const auto& r=alpineRegions_[i];
            const double floor=r.canyonFloor(-5900);
            const auto air=climate(r.direction(r.canyonCenter(-5900),-5900),floor);
            for (unsigned peak=0;peak<r.summitCount;++peak) {
                const auto& p=r.summits[peak];
                if (p.y<2700) continue;
                const auto dir=r.direction(p.x,p.y);
                const double height=elevation(dir);
                const double score=height-floor - 2700*std::abs(std::abs(r.up.z)-.57) -
                                   2600*std::abs(air.moisture-.65) + (air.temperature>7?780:0);
                if (score>scenicScore) { scenicScore=score; alpineLookout_=i; }
            }
        }
        return;
    }
    craterSeed_ = craterHash(std::uint32_t(seed) ^ craterHash(std::uint32_t(seed >> 32)));
    const auto add = [&](Vec axis, double radius, double depth, double rim, double peak) {
        // Store the angular chord in unit-sphere coordinates. The transverse
        // direction gives the impact footprint a slight ellipticity.
        const double scale = radius / planetRadius;
        impacts_.push_back({axis, unit(cross(axis, direction())), 0.5 * scale * scale, depth, rim, peak});
    };

    // Seed landing sites in view of crater walls or calderas, then populate the
    // rest of the sphere with independent features at several distinct scales.
    constexpr int landingSites = 16;
    for (int i = 0; i < landingSites; ++i) {
        const auto axis = direction();
        const double radius = (mars ? 440 : 530) + 220 * random();
        add(axis, radius, mars ? 125 : 170, mars ? 36 : 72, mars ? 22 : 0);
    }
    if (mars) {
        struct ImpactBand { int count; double minRadius, maxRadius, depth, rim, peak; };
        constexpr ImpactBand bands[] = {
            {18, 390000, 660000, 1650, 430, 140},
            {96, 140000, 390000, 1220, 290, 160},
            {680, 43000, 145000, 590, 128, 110},
            {3850, 9000, 46000, 210, 65, 44}
        };
        for (const auto band : bands) for (int i = 0; i < band.count; ++i) {
            const auto axis = direction();
            const double draw = random();
            const double radius = band.minRadius * std::pow(band.maxRadius / band.minRadius, draw * draw);
            const double age = 0.62 + 0.38 * random();
            const double depth = band.depth * age * (0.83 + 0.37 * random());
            const double rim = band.rim * age * (0.78 + 0.40 * random());
            add(axis, radius, depth, rim, band.peak * age);
        }
    } else {
        for (int i = 0; i < 14; ++i) {
            const auto axis = direction();
            const double radius = 140000 + random() * 260000;
            const double depth = 880 + random() * 680;
            const double rim = 510 + random() * 220;
            add(axis, radius, depth, rim, 0);
        }
        for (int i = 0; i < 76; ++i) {
            const auto axis = direction();
            const double radius = 15000 + random() * 71000;
            const double depth = 440 + random() * 550;
            const double rim = 142 + random() * 155;
            add(axis, radius, depth, rim, 0);
        }
        for (int i = 0; i < 340; ++i) {
            const auto axis = direction();
            const double radius = 900 + std::pow(random(), 2) * 12500;
            add(axis, radius, std::min(radius * 0.088, 320.0), std::min(radius * 0.022, 101.0), 0);
        }
        for (int i = 0; i < landingSites; ++i) {
            const Vec center = impacts_[i].axis;
            const Vec across = unit(cross(center, {0, 0, 1}), {1, 0, 0});
            const Vec along = cross(center, across);
            for (int j = 0; j < 14; ++j) {
                const double angle = random() * 6.283185307179586;
                const double distance = (480 + 2900 * random()) / planetRadius;
                const double radius = 85 + 290 * std::pow(random(), 2);
                const Vec offset = (across * std::cos(angle) + along * std::sin(angle)) * distance;
                add(unit(center + offset), radius, radius * 0.28, radius * 0.075, 0);
            }
        }
    }

    std::vector<std::vector<unsigned>> buckets(impactCellCount);
    for (unsigned i = 0; i < impacts_.size(); ++i) {
        const auto& impact = impacts_[i];
        const double support = !mars && impact.rim >= 45 ? shieldReach : ejectaReach;
        const double reach = support * std::sqrt(2 * impact.width) + 1e-12;
        const Vec lo = impact.axis - splat(reach), hi = impact.axis + splat(reach);
        for (int z = directionCell(lo.z); z <= directionCell(hi.z); ++z)
            for (int y = directionCell(lo.y); y <= directionCell(hi.y); ++y)
                for (int x = directionCell(lo.x); x <= directionCell(hi.x); ++x)
                    buckets[impactIndex(x, y, z)].push_back(i);
    }
    impactOffsets_.reserve(impactCellCount + 1);
    for (const auto& bucket : buckets) {
        impactOffsets_.push_back(unsigned(impactIndices_.size()));
        impactIndices_.insert(impactIndices_.end(), bucket.begin(), bucket.end());
    }
    impactOffsets_.push_back(unsigned(impactIndices_.size()));
    noise_.resize(cellCount);
    for (auto& value : noise_) value = float(random() * 2 - 1);
}

template<bool withGradient>
double Planet::geologyNoise(Vec p, Vec& gradient, unsigned layer) const {
    const Vec origin{std::floor(p.x), std::floor(p.y), std::floor(p.z)};
    const Vec fraction = p - origin;
    const Vec t{fraction.x * fraction.x * (3 - 2 * fraction.x),
                fraction.y * fraction.y * (3 - 2 * fraction.y),
                fraction.z * fraction.z * (3 - 2 * fraction.z)};
    const auto at = [&](int dx, int dy, int dz) {
        return double(noise_[gridIndex((int(origin.x) + dx) & (cells - 1),
                                       (int(origin.y) + dy) & (cells - 1),
                                       (int(origin.z) + dz) & (cells - 1))]);
    };
    struct Lattice { std::uint64_t generation{}; Vec origin; std::array<double, 8> values; };
    static thread_local std::array<Lattice, 15> lattices{};
    auto& lattice = lattices[layer];
    if (lattice.generation != geologyGeneration_ || lattice.origin.x != origin.x ||
        lattice.origin.y != origin.y || lattice.origin.z != origin.z) {
        lattice = {geologyGeneration_, origin, {at(0,0,0), at(1,0,0), at(0,1,0), at(1,1,0),
                                             at(0,0,1), at(1,0,1), at(0,1,1), at(1,1,1)}};
    }
    const auto& values = lattice.values;
    const double a=values[0], b=values[1], c=values[2], d=values[3], e=values[4], f=values[5], g=values[6], h=values[7];
    const auto mix = [](double a, double b, double t) { return a + (b - a) * t; };
    const double x00 = mix(a, b, t.x), x10 = mix(c, d, t.x);
    const double x01 = mix(e, f, t.x), x11 = mix(g, h, t.x);
    const double y0 = mix(x00, x10, t.y), y1 = mix(x01, x11, t.y);
    if constexpr (withGradient) {
        gradient = {
            mix(mix(b - a, d - c, t.y), mix(f - e, h - g, t.y), t.z) * 6 * fraction.x * (1 - fraction.x),
            mix(x10 - x00, x11 - x01, t.z) * 6 * fraction.y * (1 - fraction.y),
            (y1 - y0) * 6 * fraction.z * (1 - fraction.z)
        };
    }
    return mix(y0, y1, t.z);
}

template<bool withGradient>
double Planet::sampleGeology(Vec d,Vec& gradient,double* craterMaterial,double spacing,double fieldSpacing) const {
    const auto layer = [&](unsigned index, double frequency, Vec offset, double amplitude) {
        Vec slope;
        const double value = geologyNoise<withGradient>(d * frequency + offset, slope, index);
        if constexpr (withGradient) gradient = gradient + slope * (frequency * amplitude);
        return value * amplitude;
    };
    const auto ridge = [&](unsigned index, double frequency, Vec offset, double amplitude) {
        Vec slope;
        const double value = geologyNoise<withGradient>(d * frequency + offset, slope, index);
        const double crest = 1 - std::abs(value);
        if constexpr (withGradient) {
            const double sign = value > 0 ? -1 : value < 0 ? 1 : 0;
            gradient = gradient + slope * (sign * 3 * crest * crest * frequency * amplitude);
        }
        return (crest * crest * crest - 0.35) * amplitude;
    };
    if (preset_ == TerrainPreset::Ecology) {
        const double base=520 + layer(0, 10, {13, 27, 31}, 1120) + ridge(1, 37, {51, 27, 4}, 2250)
             + layer(2, planetRadius / 14700, {16, 31, 27}, 390)
             + layer(3, planetRadius / 2550, {42, 13, 93}, 152)
             + layer(4, planetRadius / 330, {91, 19, 57}, 26)
             + layer(5, planetRadius / 82, {23, 12, 78}, 2.8);
        const auto* region=alpineRegionNear(d,alpineRadius*1.64,true);
        if (!region) return base;
        const double inverseSpan=planetRadius/region->span;
        const double x=dot(d,region->across)*inverseSpan, y=dot(d,region->along)*inverseSpan;
        if (x*x+y*y>=alpineRadius*alpineRadius) return base;
        double detail=0;
        Vec rockGradient;
        for (unsigned i=0;i<std::size(alpineRockBands);++i) {
            const auto& b=alpineRockBands[i];
            const double frequency=planetRadius/b.period;
            const double resolved=withGradient?1-smooth(.125*b.period,.48*b.period,spacing):0;
            Vec slope;
            const Vec point=d*frequency+b.offset;
            const double noise=resolved>0?geologyNoise<true>(point,slope,9+i):geologyNoise<false>(point,slope,9+i);
            double bandHeight=noise, shapeSlope=1;
            if (b.period<3) {
                double bevelSlope;
                const double ledge=ramp<withGradient>(.24,.72,.5+.5*noise,bevelSlope);
                bandHeight=.53*noise+.91*(ledge-.5);
                if constexpr (withGradient) shapeSlope=.53+.455*bevelSlope;
            }
            detail+=b.relief*bandHeight;
            if constexpr (withGradient) rockGradient=rockGradient+slope*(b.relief*shapeSlope*frequency*resolved);
        }
        const auto rock=region->sampleJointedRock(x,y,spacing,withGradient,fieldSpacing);
        detail+=rock.height;
        if constexpr (withGradient) rockGradient=rockGradient+(region->across*rock.dx+region->along*rock.dy)*inverseSpan;
        const auto m=alpineProfile(*region,x,y,detail);
        auto cut=region->sampleIncision(x,y,spacing,withGradient);
        const auto rills=region->sampleRills(x,y,spacing,withGradient,fieldSpacing);
        cut.depth+=rills.depth; cut.dx+=rills.dx; cut.dy+=rills.dy;
        if constexpr (withGradient) {
            constexpr double delta=.25;
            const auto raised=[&](const AlpineSample& sample) { return mixHeight(base,sample.height-cut.depth,sample.blend); };
            const double dx=(raised(alpineProfile(*region,x+delta,y,detail))-raised(alpineProfile(*region,x-delta,y,detail)))/(2*delta);
            const double dy=(raised(alpineProfile(*region,x,y+delta,detail))-raised(alpineProfile(*region,x,y-delta,detail)))/(2*delta);
            gradient=gradient*(1-m.blend)+(region->across*(dx-cut.dx*m.blend)+region->along*(dy-cut.dy*m.blend))*inverseSpan+
                     rockGradient*(m.blend*m.detailWeight);
        }
        const double height=mixHeight(base,m.height-cut.depth,m.blend);
        // High ridges approach an Earth-sized summit altitude gradually.
        // The derivative is continuous at the start of the compression.
        if (height>8250) {
            const double slope=std::exp(-(height-8250)/610);
            if constexpr (withGradient) gradient=gradient*slope;
            return 8250+610*(1-slope);
        }
        return height;
    }
    const bool mars = preset_ == TerrainPreset::Mars;
    double relief;
    if (mars) {
        relief = layer(0, 11.5, {13, 56, 3}, 1250) + layer(1, 47, {61, 15, 27}, 610)
               + layer(2, planetRadius / 9500, {7, 9, 20}, 200) + layer(3, planetRadius / 1500, {49, 19, 72}, 95)
               + layer(4, planetRadius / 310, {86, 19, 52}, 32);
        constexpr std::array first{337, 5381, 55291};
        constexpr std::array second{1627, 17123};
        Vec rotatedSlope;
        relief += craterTiles<withGradient>(d, first, craterSeed_, gradient, craterMaterial, spacing);
        relief += craterTiles<withGradient>(rotateCraterGrid(d), second, craterSeed_, rotatedSlope, craterMaterial, spacing);
        if constexpr (withGradient) gradient = gradient + unrotateCraterGradient(rotatedSlope);
    } else {
        relief = layer(0, 12, {17, 20, 31}, 860) + ridge(1, 38, {59, 10, 4}, 2250)
               + ridge(2, planetRadius / 12800, {16, 40, 57}, 610) + ridge(3, planetRadius / 2950, {42, 13, 93}, -310)
               + ridge(4, planetRadius / 1320, {93, 19, 57}, -235) + layer(5, planetRadius / 330, {24, 28, 75}, 55);
    }

    double deepest = 0, highest = 0, basinMaterial = 0;
    Vec bowlSlope, rimSlope;
    const int bucket = impactIndex(directionCell(d.x), directionCell(d.y), directionCell(d.z));
    for (unsigned i = impactOffsets_[bucket]; i < impactOffsets_[bucket + 1]; ++i) {
        const auto& impact = impacts_[impactIndices_[i]];
        const double transverse = dot(d, impact.along);
        const double ellipticity = mars ? 0.18 : 0.56;
        const bool shielded = !mars && impact.rim >= 45;
        const double support = shielded ? shieldReach : ejectaReach;
        // Subtract the unit directions before squaring to retain precision for
        // craters tens of meters across on a multi-million-meter sphere.
        const Vec offset = d - impact.axis;
        const double distanceSquared = (0.5 * dot(offset, offset) + ellipticity * transverse * transverse) / impact.width;
        if (distanceSquared >= support * support) continue;
        const double r = std::sqrt(std::max(0.0, distanceSquared));
        double bowlDerivative{}, wallDerivative{}, ejectaDerivative{}, peakDerivative{};
        const double bowl = impact.depth * (1 - ramp<withGradient>(mars ? 0.27 : 0.47, 1.0, r, bowlDerivative));
        const double wall = impact.rim * (1 - ramp<withGradient>(0.02, 0.32, std::abs(r - 1), wallDerivative));
        const double ejecta = 0.18 * impact.rim * (1 - ramp<withGradient>(1.04, ejectaReach, r, ejectaDerivative));
        const double peak = impact.peak * (1 - ramp<withGradient>(0.06, 0.31, r, peakDerivative));
        double shieldDerivative{};
        const double shieldHeight = shielded ? 1.5 * impact.rim : 0;
        const double shield = shieldHeight * (1 - ramp<withGradient>(0.45, shieldReach, r, shieldDerivative));
        const double raised = wall + ejecta + peak + shield;
        if (mars && craterMaterial) {
            double unused;
            const double radiusMeters = std::sqrt(2 * impact.width) * planetRadius;
            const double visible = spacing > 0 ? ramp<false>(0.45 * spacing, 2.1 * spacing, radiusMeters, unused) : 1;
            const double material = 0.37 * bowl / impact.depth + 0.70 * wall / impact.rim;
            basinMaterial = std::max(basinMaterial, visible * material);
        }
        Vec radial;
        if constexpr (withGradient) if (r > 1e-12)
            radial = (offset + impact.along * (2 * ellipticity * transverse)) / (2 * impact.width * r);
        if (bowl > deepest) {
            deepest = bowl;
            if constexpr (withGradient) bowlSlope = radial * (-impact.depth * bowlDerivative);
        }
        if (raised > highest) {
            highest = raised;
            if constexpr (withGradient) {
                const double wallSign = r < 1 ? 1 : -1;
                rimSlope = radial * (wallSign * impact.rim * wallDerivative -
                                     0.18 * impact.rim * ejectaDerivative - impact.peak * peakDerivative -
                                     shieldHeight * shieldDerivative);
            }
        }
    }
    if (craterMaterial) *craterMaterial += (1 - *craterMaterial) * basinMaterial;
    if constexpr (withGradient) gradient = gradient + rimSlope - bowlSlope;
    return relief + highest - deepest;
}

template double Planet::sampleGeology<false>(Vec, Vec&, double*, double,double) const;
template double Planet::sampleGeology<true>(Vec, Vec&, double*, double,double) const;

const char* name(Biome biome) {
    switch (biome) {
        case Biome::Forest: return "forest";
        case Biome::Snow: return "snow";
        case Biome::Desert: return "desert";
        case Biome::Gobi: return "gobi";
        default: return "grassland";
    }
}

Biome EcologyClimate::biome() const {
    if (elevation >= snowline && temperature < 5) return Biome::Snow;
    if (moisture >= 0.56 && temperature > 3) return Biome::Forest;
    if (moisture >= 0.33) return Biome::Grassland;
    return rock > 0.54 ? Biome::Gobi : Biome::Desert;
}

Vec AlpineRegion::direction(double x,double y) const { return unit(up+(across*x+along*y)*(span/planetRadius)); }
double AlpineRegion::canyonCenter(double y) const { return bend*std::sin(y/4760+phase)+390*std::sin(y/1490-phase); }
double AlpineRegion::canyonFloor(double y) const { return floor+.012*y+96*std::sin(y/4100+phase); }

const AlpineRegion* Planet::alpineRegionNear(Vec direction,double range,bool withinProvince) const {
    if (alpineOffsets_.empty()) return nullptr;
    double best=1-.5*(range/planetRadius)*(range/planetRadius);
    const AlpineRegion* closest=nullptr;
    const auto bin=alpineBin(alpineBinCoordinate(direction.x),alpineBinCoordinate(direction.y),alpineBinCoordinate(direction.z));
    const auto visit=[&](const AlpineRegion& region) {
        const double score=dot(direction,region.up);
        const double reach=alpineRadius*region.span/planetRadius;
        if (withinProvince && score<=1-.5*reach*reach) return;
        if (score>best) { best=score; closest=&region; }
    };
    if (range<=alpineSearchReach) {
        for (unsigned j=alpineOffsets_[bin];j<alpineOffsets_[bin+1];++j) visit(alpineRegions_[alpineIndices_[j]]);
    } else for (const auto& r:alpineRegions_) visit(r);
    return closest;
}

double Planet::alpineDetail(Vec center,double radius) const {
    if (preset_!=TerrainPreset::Ecology) return 0;
    const double radial=length(center);
    if (radial<=0) return 0;
    const auto* r=alpineRegionNear(center/radial,alpineRadius*1.64+radius);
    if (!r) return 0;
    const double x=dot(center,r->across)/r->span,y=dot(center,r->along)/r->span;
    const double extent=radius/r->span;
    const double envelope=1-smooth(21900,alpineRadius,std::max(0.0,std::hypot(x,y)-extent));
    return envelope*smooth(43,222,r->reliefError(x,y,extent));
}

VegetationElevationBands vegetationElevationBands(EcologyClimate climate,double height) {
    const double seaLevelHeat = climate.temperature+.0064*height;
    const double snowline=climate.snowline;
    const double timberline=std::clamp(std::min(snowline-460,(seaLevelHeat-1.5)/.0064),300.0,4200.0);
    return {1-smooth(timberline-300,timberline+140,height),
            1-smooth(timberline+180,snowline+180,height),
            1-smooth(timberline+250,snowline+260,height),
            smooth(timberline-130,timberline+650,height)*(1-smooth(snowline+620,snowline+1550,height)),
            1-smooth(snowline+460,snowline+1410,height)};
}

EcologyClimate Planet::climate(Vec direction, double height) const {
    if (preset_ != TerrainPreset::Ecology) return {};
    Vec unused;
    const auto lat = std::asin(std::clamp(std::abs(direction.z), 0.0, 1.0)) / (3.141592653589793 / 2);
    const auto broad = geologyNoise<false>(direction * 8.7 + Vec{13,47,5}, unused, 6);
    const auto local = geologyNoise<false>(direction * (planetRadius / 56000) + Vec{43,10,23}, unused, 7);
    const double heat = 29 - 51 * std::pow(lat, 1.31) - 0.0064 * height + 3 * broad;
    const auto* region=alpineRegionNear(direction,alpineRadius*1.64,true);
    const double orographic=region ? .27*(1-smooth(12500,alpineRadius,length(direction-region->up)*planetRadius/region->span)) *
                                       (1-smooth(1100,3450,height)) : 0;
    const double wet = 0.52 + 0.48 * broad + 0.20 * local - 0.00015 * (height - 300) + orographic
                      - 0.12 * std::exp(-std::pow((lat - 0.31) / 0.13, 2));
    const double stone = 0.51 + 0.31 * local + 0.26 * geologyNoise<false>(
        direction * (planetRadius / 6700) + Vec{7,23,29}, unused, 8);
    const double moisture=std::clamp(wet,0.0,1.0);
    const double snowline=std::max(1180.0,5050-4780*std::pow(lat,1.22)-300*(moisture-.5));
    return {heat,moisture,std::clamp(stone,0.0,1.0),height,snowline};
}

double Planet::vegetationClustering(Vec direction) const {
    if (preset_ != TerrainPreset::Ecology) return 0;
    Vec unused;
    const auto broad = geologyNoise<false>(direction * (planetRadius / 62) + Vec{3,53,11}, unused, 7);
    const auto pockets = geologyNoise<false>(direction * (planetRadius / 19) + Vec{41,8,21}, unused, 8);
    return std::clamp(0.52 + broad * 0.73 + pockets * 0.29, 0.0, 1.0);
}

}  // namespace voxel
