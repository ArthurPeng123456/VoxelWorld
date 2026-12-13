#include "cloud_noise.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace voxel {
namespace {

std::uint32_t hash(int x, int y, int z, int period, std::uint32_t seed = 42) {
    const auto wrap = [period](int v) { return std::uint32_t((v % period + period) % period); };
    auto h = wrap(x) * 1597334677u ^ wrap(y) * 3812015801u ^ wrap(z) * 2798796415u ^ seed;
    h = (h ^ (h >> 16)) * 2246822519u;
    h = (h ^ (h >> 13)) * 3266489917u;
    return h ^ (h >> 16);
}

float random(std::uint32_t h) { return float(h & 0x00ffffffu) / 16777215.0f; }
float mix(float a, float b, float t) { return a + (b - a) * t; }

float value(float x, float y, float z, int period, std::uint32_t seed = 42) {
    const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
    const auto fade = [](float f) { return f * f * f * (f * (f * 6 - 15) + 10); };
    const float tx = fade(x - ix), ty = fade(y - iy), tz = fade(z - iz);
    float planes[2]{};
    for (int dz = 0; dz < 2; ++dz) {
        const float a = mix(random(hash(ix, iy, iz + dz, period, seed)), random(hash(ix + 1, iy, iz + dz, period, seed)), tx);
        const float b = mix(random(hash(ix, iy + 1, iz + dz, period, seed)), random(hash(ix + 1, iy + 1, iz + dz, period, seed)), tx);
        planes[dz] = mix(a, b, ty);
    }
    return mix(planes[0], planes[1], tz);
}

float worley(float x, float y, float z, int period) {
    const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
    float nearest = 3;
    for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        const auto h = hash(ix + dx, iy + dy, iz + dz, period);
        const float a = ix + dx + random(h) - x;
        const float b = iy + dy + random(h * 747796405u + 2891336453u) - y;
        const float c = iz + dz + random(h * 277803737u + 1013904223u) - z;
        nearest = std::min(nearest, a * a + b * b + c * c);
    }
    return 1 - std::clamp(std::sqrt(nearest), 0.0f, 1.0f);
}

} // namespace

std::vector<CloudNoiseMip> makeCloudNoise() {
    constexpr unsigned edge = 64;
    std::vector<CloudNoiseMip> result{{edge, std::vector<std::uint8_t>(edge * edge * edge * 4)}};
    for (unsigned z = 0; z < edge; ++z) for (unsigned y = 0; y < edge; ++y) for (unsigned x = 0; x < edge; ++x) {
        const float u = (x + 0.5f) / edge, v = (y + 0.5f) / edge, w = (z + 0.5f) / edge;
        const float p4 = value(u * 4, v * 4, w * 4, 4), p8 = value(u * 8, v * 8, w * 8, 8);
        const float p16 = value(u * 16, v * 16, w * 16, 16);
        const float channels[]{0.75f * p4 + 0.25f * p8,
            0.65f * (0.7f * p8 + 0.3f * p16) + 0.35f * worley(u * 8, v * 8, w * 8, 8),
            worley(u * 16, v * 16, w * 16, 16), value(u * 4, v * 4, w * 4, 4, 731)};
        const auto index = ((z * edge + y) * edge + x) * 4;
        for (unsigned c = 0; c < 4; ++c) result[0].rgba[index + c] = std::uint8_t(std::lround(channels[c] * 255));
    }
    while (result.back().edge > 1) {
        const auto& previous = result.back();
        const unsigned n = previous.edge / 2;
        CloudNoiseMip next{n, std::vector<std::uint8_t>(n * n * n * 4)};
        for (unsigned z = 0; z < n; ++z) for (unsigned y = 0; y < n; ++y) for (unsigned x = 0; x < n; ++x)
            for (unsigned c = 0; c < 4; ++c) {
                unsigned sum = 0;
                for (unsigned dz = 0; dz < 2; ++dz) for (unsigned dy = 0; dy < 2; ++dy) for (unsigned dx = 0; dx < 2; ++dx)
                    sum += previous.rgba[(((2 * z + dz) * previous.edge + 2 * y + dy) * previous.edge + 2 * x + dx) * 4 + c];
                next.rgba[((z * n + y) * n + x) * 4 + c] = std::uint8_t((sum + 4) / 8);
            }
        result.push_back(std::move(next));
    }
    return result;
}

CloudWeatherMap makeCloudWeather(CloudWeatherKey key) {
    const auto start=std::chrono::steady_clock::now();
    constexpr unsigned edge=256, faces=6;
    constexpr double tau=6.283185307179586;
    const auto low=std::uint32_t(key.seed),high=std::uint32_t(key.seed>>32);
    const std::uint32_t seed=hash(43,71,27,257,low)^hash(61,7,89,257,high)^
                             (std::uint32_t(key.terrain)*0x9e3779b9u);
    const Vec phase{92*random(hash(13,47,51,257,seed)),92*random(hash(8,19,37,257,seed)),
                    92*random(hash(7,71,21,257,seed))};
    const double angle=tau*random(hash(73,44,13,257,seed));
    const Vec east{std::cos(angle),std::sin(angle),0};
    const Vec north{-east.y,east.x,0};
    struct Climate { double spacing, stretch, wetness, fronts, depth; };
    constexpr Climate climates[]{
        {3.7,1.55,.01,.48,.52}, // Broken temperate storm belts
        {5.5,2.55,-.085,.62,.31}, // Planetary streaks and thin banks
        {3.1,1.26,-.036,.27,.57}, // Wide broken convective systems
        {2.6,1.24,.057,.42,.69} // Broad maritime decks
    };
    const auto climate=climates[unsigned(key.terrain)];
    const auto noise=[&](Vec p,double scale,std::uint32_t salt) {
        p=p*scale+phase;
        return double(value(float(p.x),float(p.y),float(p.z),257,seed^salt));
    };
    const auto smooth=[](double a,double b,double v) {
        const double t=std::clamp((v-a)/(b-a),0.0,1.0);
        return t*t*(3-2*t);
    };
    const auto direction=[](unsigned face,double u,double v) {
        const Vec axes[]{{1,-v,-u},{-1,-v,u},{u,1,v},{u,-1,-v},{u,-v,1},{-u,-v,-1}};
        return unit(axes[face]);
    };
    CloudWeatherMap result{{{edge,std::vector<std::uint8_t>(faces*edge*edge*4)}},{0,0,1}};
    double best=-1;
    for (unsigned face=0;face<faces;++face) for (unsigned y=0;y<edge;++y) for (unsigned x=0;x<edge;++x) {
        const Vec up=direction(face,2*(x+.5)/edge-1,2*(y+.5)/edge-1);
        const Vec p{dot(up,east),dot(up,north),up.z};
        const Vec warp{noise(p,4.1,713)-.5,noise(p,3.4,947)-.5,noise(p,4.7,229)-.5};
        const Vec q=Vec{p.x/climate.stretch,p.y,p.z}+warp*.29;
        const double body=noise(q,climate.spacing,2251);
        const double cells=noise(q+warp*.08,climate.spacing*2.95,4157);
        const double cuts=noise(p+warp*.09,24.4,1999);
        const double front=1-smooth(.13,.85,std::abs(std::sin((p.z+warp.z*.79+.13*p.x)*11.2+
                                                              .9*warp.y+angle)));
        const double deck=smooth(.39,.74,.68*body+.23*cells+.09*cuts+
                                 climate.fronts*.22*(front-.35)+climate.wetness);
        const double top=std::clamp(climate.depth+.51*(cells-.5)+.21*(cuts-.5),0.0,1.0);
        const double broken=smooth(.25,.78,.61*cuts+.39*noise(q,climate.spacing*6.4,221));
        const double density=.64*body+.36*noise(p,8.7,3307);
        const double channels[]{deck,top,broken,density};
        const auto index=((face*edge+y)*edge+x)*4;
        for (unsigned c=0;c<4;++c) result.mips.front().rgba[index+c]=std::uint8_t(std::lround(channels[c]*255));
        const double score=deck*(.55+.29*broken+.16*top)*smooth(-.10,.64,dot(up,unit(Vec{.45,.25,.86})));
        if (score>best) { best=score; result.denseRegion=up; }
    }
    while (result.mips.back().edge>1) {
        const auto& previous=result.mips.back();
        const unsigned n=previous.edge/2;
        CloudNoiseMip next{n,std::vector<std::uint8_t>(faces*n*n*4)};
        for (unsigned f=0;f<faces;++f) for (unsigned y=0;y<n;++y) for (unsigned x=0;x<n;++x)
            for (unsigned c=0;c<4;++c) {
                const auto pixel=((f*previous.edge+2*y)*previous.edge+2*x)*4+c;
                const auto stride=previous.edge*4;
                const unsigned sum=previous.rgba[pixel]+previous.rgba[pixel+4]+
                    previous.rgba[pixel+stride]+previous.rgba[pixel+stride+4];
                next.rgba[((f*n+y)*n+x)*4+c]=std::uint8_t((sum+2)/4);
            }
        result.mips.push_back(std::move(next));
    }
    result.generationMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    return result;
}

double CloudStormSite::height() const {
    constexpr double scales[]{1,1,.78,.42};
    return rise*scales[unsigned(form)];
}

std::vector<CloudStormSite> makeCloudStormSites(std::uint32_t seed) {
    constexpr int candidates=28672;
    constexpr double goldenAngle=2.399963229728653;
    std::vector<CloudStormSite> sites;
    std::vector<CloudStormSite> companions;
    const double rotation=random(hash(1,0,0,257,seed))*6.283185307179586;
    for (int i=0;i<candidates;++i) {
        const double z=1-2*(i+.5)/candidates;
        const double radius=std::sqrt(1-z*z);
        const double phi=rotation+i*goldenAngle;
        const auto draw=[&](std::uint32_t salt) { return random(hash(i,i/257,i/66049,257,seed^salt)); };
        const double latitude=std::abs(z);
        const double convection=.12+.24*(1-latitude*latitude)-.15*std::exp(-std::pow((latitude-.49)/.13,2));
        if (draw(4283)>convection) continue;
        const double rise=6900+4200*draw(197);
        const double type=draw(9677);
        const auto form=rise>=10200 || type<.23?CloudStormForm::Anvil:
                        type<.50?CloudStormForm::TwinTower:
                        type<.74?CloudStormForm::SquallLine:CloudStormForm::Cumulus;
        const Vec up{radius*std::cos(phi),radius*std::sin(phi),z};
        sites.push_back({up,3800+2700*draw(719),rise,draw(793),.66+.34*draw(1277),form});
        if (form!=CloudStormForm::Cumulus && draw(2887)<.58) {
            const Vec across=unit(cross(Vec{0,0,1},up));
            const Vec along=cross(up,across);
            const unsigned count=draw(3287)<.61?2:1;
            const double side=draw(4231)<.5?-1:1;
            for (unsigned j=0;j<count;++j) {
                const unsigned salt=j*7919;
                const double distance=11700+12600*draw(4213+salt);
                const Vec offset=across*(j==0?side:-side)+along*(1.4*draw(5333+salt)-.7);
                const auto companionForm=j==0?CloudStormForm::Cumulus:CloudStormForm::TwinTower;
                const double companionRise=j==0?6300+2600*draw(4723):2600+2300*draw(4723+salt);
                companions.push_back({unit(up+offset*(distance/planetRadius)),2600+2200*draw(821+salt),
                                      companionRise,draw(5927+salt),.57+.24*draw(1471+salt),companionForm,true});
            }
        }
    }
    sites.insert(sites.end(),companions.begin(),companions.end());
    return sites;
}

} // namespace voxel
