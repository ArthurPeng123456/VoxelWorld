#include "ecology.hpp"
#include "ecology_mesh.hpp"
#include "ecology_shadow.hpp"
#include "world.hpp"

#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace voxel;

namespace {
void check(bool condition, const char* error) {
    if (!condition) throw std::runtime_error(error);
}
Vec position(const EcologyGpuInstance& p) {
    return {double(p.hi[0]) + p.lo[0], double(p.hi[1]) + p.lo[1], double(p.hi[2]) + p.lo[2]};
}

void checkSolidGrass(const EcologyMeshes& meshes, EcologyMeshRange range) {
    using Point = std::array<float,3>;
    std::map<std::pair<Point,Point>, int> edges;
    double volume = 0;
    for (unsigned index=range.first; index<range.first+range.count; index+=3) {
        std::array<Point,3> points;
        for (unsigned corner=0; corner<3; ++corner) {
            const auto& vertex = meshes.vertices.at(index+corner);
            check(vertex.surfaceAndPivot >> 16 == unsigned(EcologySurface::Flat), "grass uses solid geometry at every LOD");
            std::copy_n(vertex.position,3,points[corner].begin());
        }
        const auto vec = [](Point p) { return Vec{p[0],p[1],p[2]}; };
        const auto [a,b,c] = points;
        check(length(cross(vec(b)-vec(a),vec(c)-vec(a))) > 1e-8, "grass has no collapsed faces");
        volume += dot(vec(a),cross(vec(b),vec(c))) / 6;
        for (unsigned corner=0; corner<3; ++corner) {
            const auto [lo,hi] = std::minmax(points[corner],points[(corner+1)%3]);
            ++edges[{lo,hi}];
        }
    }
    for (const auto& [edge,count] : edges) if (count != 2) {
        const auto [a,b] = edge;
        std::cerr << "range " << range.first << " edge " << a[0] << ',' << a[1] << ',' << a[2] << " to "
                  << b[0] << ',' << b[1] << ',' << b[2] << " count " << count << " volume " << volume << '\n';
        break;
    }
    check(volume > 0 && std::all_of(edges.begin(),edges.end(),[](const auto& edge) { return edge.second == 2; }),
          "grass meshes are watertight and enclose volume");
}
}

int main() {
    try {
        const Planet first(42, TerrainPreset::Ecology), repeat(42, TerrainPreset::Ecology);
        const Planet classic(42), mars(42, TerrainPreset::Mars), volcanic(42, TerrainPreset::Volcanic);
        check(parseTerrainPreset("ecology") == TerrainPreset::Ecology, "ecology is independently selectable");
        for (const auto biome : biomes) {
            const auto site = first.ecologySite(biome);
            check(length(site) > .99999 && length(site - repeat.ecologySite(biome)) < 1e-12, "seeded biome site");
            const auto height = first.elevation(site);
            check(std::abs(length(first.surface(site)) - planetRadius - height) < 1e-7, "shared planet radius");
            check(first.climate(site, height).biome() == biome, "all five biomes reachable");
            const auto low = first.climate(site, 0), high = first.climate(site, 2400);
            check(low.temperature - high.temperature > 15 && high.moisture <= low.moisture, "altitude cools and dries");
            const auto tile = ecologyTileAt(site);
            const auto points = generateEcologyTile(first, 42, tile);
            const auto again = generateEcologyTile(repeat, 42, tile);
            check(points.size() == again.size() && (points.empty() ||
                std::memcmp(points.data(), again.data(), points.size() * sizeof(EcologyGpuInstance)) == 0),
                "tile placements repeat byte for byte");
            for (const auto& p : points) {
                check(ecologyTileAt(unit(position(p))) == tile && std::abs(first.sdf(position(p))) < .5,
                      "unique tile ownership and radial ground placement");
            }
        }
        check(first.climate({1,0,0}, 0).temperature - first.climate({0,0,1}, 0).temperature > 44,
              "pole is substantially colder than equator");
        const auto verifyAlpine=[](const Planet& planet) {
            const auto& region=planet.alpineRegion();
            Vec summit;
            double height=-1, y=0;
            for (unsigned j=0;j<region.summitCount;++j) {
                const auto& peak=region.summits[j];
                const auto dir=region.direction(peak.x,peak.y);
                const double altitude=planet.elevation(dir);
                if (altitude>height) { height=altitude; summit=dir; y=peak.y; }
            }
            const double center=region.canyonCenter(y);
            const double floor=planet.elevation(region.direction(center,y));
            check(height>6300 && height<planet.elevationRange().upper, "generated summit reaches the default cloud layer inside the voxel shell");
            check(height-floor>4900 && floor<1250, "incised low valley opens below the summits");
            const Vec wall=region.direction(center+(dot(summit,region.across)>0?1010:-1010),y);
            const auto face=planet.sampleSurface(wall);
            const Vec tangent=unit(region.across-wall*dot(region.across,wall));
            const double step=.06/planetRadius;
            const double derivative=(planet.elevation(unit(wall+tangent*step))-planet.elevation(unit(wall-tangent*step)))/.12;
            const auto fromNormal=-dot(face.normal,tangent)/dot(face.normal,wall)*(planetRadius+face.elevation)/planetRadius;
            check(std::abs(derivative-fromNormal)<.055 && std::abs(derivative)>.65,
                  "gorge normals match a steep, differentiable height field");
            const auto simplified=planet.sampleSurface(wall,64);
            check(simplified.elevation==face.elevation && length(simplified.normal-face.normal)>.003,
                  "coarse LOD filters rock micro-normals while keeping the same SDF surface");
            const auto alpine=vegetationElevationBands(planet.climate(summit,height),height);
            check(alpine.tree==0 && alpine.shrub==0 && alpine.grass==0 && alpine.stone==0,
                  "persistent summit snow excludes soil plants and loose scree instances");
        };
        verifyAlpine(first);
        check(length(first.alpineRegion().up-repeat.alpineRegion().up)<1e-12,"alpine province placement is seeded");
        check(first.alpineRegion().incision==repeat.alpineRegion().incision &&
              first.alpineRegion().drainageFlow==repeat.alpineRegion().drainageFlow &&
              first.alpineRegion().reliefErrors==repeat.alpineRegion().reliefErrors,
              "drainage depths and terrain error hierarchy repeat byte for byte");
        {
            AlpineRegion slope;
            constexpr int row=AlpineRegion::drainageCells+1;
            std::array<double,row*row> elevations{};
            for (int y=0;y<row;++y) for (int x=0;x<row;++x) {
                const auto p=slope.drainagePoint(x,y);
                elevations[y*row+x]=5000-.18*p.y+.00004*p.x*p.x;
            }
            slope.routeDrainage(elevations);
            const auto channel=slope.sampleIncision(0,10500,0,true);
            const auto flank=slope.sampleIncision(870,10500,0,false);
            const auto a=slope.sampleIncision(-1,10500,0,false);
            const auto b=slope.sampleIncision(1,10500,0,false);
            check(channel.depth>35 && channel.depth>flank.depth+10,
                  "downhill flow in a sloped valley concentrates incision in its channel");
            check(std::abs(channel.dx-(b.depth-a.depth)*.5)<.0001,
                  "spline incision normals match the geometry derivative");
            check(slope.reliefError(0,10500,2000)>slope.reliefError(0,10500,1)*.9 &&
                  slope.reliefError(0,10500,2000)>60,"coarser footprints use the generated terrain error bound");
            double deepest=0, position=0;
            for (int x=-7000;x<=7000;x+=7) {
                const double depth=slope.sampleRills(x,10500,0,false).depth;
                if (depth>deepest) { deepest=depth; position=x; }
            }
            const auto filtered=slope.sampleRills(position,10500,0,true,256);
            const auto fine=slope.sampleRills(position,10500,0,true,.5);
            check(deepest>.01 && fine.depth==deepest && filtered.depth==0 && filtered.dx==0 && filtered.dy==0,
                  "coarse geometry removes unresolved rills while preserving the near field");
            double fineRelief=0,fineGradient=0;
            for (int i=-72;i<=72;++i) {
                const double x=i*1.37,y=-192.08+i*.29;
                const auto joint=slope.sampleJointedRock(x,y,0,true,.125);
                const auto broad=slope.sampleJointedRock(x,y,0,true,12);
                const auto unresolved=slope.sampleJointedRock(x,y,0,true,256);
                const auto left=slope.sampleJointedRock(x-.001,y,0,false,.125);
                const auto right=slope.sampleJointedRock(x+.001,y,0,false,.125);
                const auto down=slope.sampleJointedRock(x,y-.001,0,false,.125);
                const auto up=slope.sampleJointedRock(x,y+.001,0,false,.125);
                check(std::abs(joint.dx-(right.height-left.height)*500)<.015 &&
                      std::abs(joint.dy-(up.height-down.height)*500)<.015,
                      "jointed bedrock mesh normals track the generated height on both axes");
                check(unresolved.height==0 && unresolved.dx==0 && unresolved.dy==0,
                      "fully unresolved bedrock bands contribute no height or normal");
                fineRelief=std::max(fineRelief,std::abs(joint.height-broad.height));
                fineGradient=std::max(fineGradient,std::hypot(joint.dx-broad.dx,joint.dy-broad.dy));
            }
            check(fineRelief>1.5 && fineGradient>.35,
                  "resolved rock fractures add relief at close range in addition to shading");
            AlpineRegion::ReliefSamples narrowRidges{};
            constexpr int pitchCells=AlpineRegion::drainageCells;
            constexpr double pitch=2*AlpineRegion::reach/pitchCells;
            narrowRidges[20*pitchCells+14]=312;
            slope.routeDrainage(elevations,&narrowRidges);
            check(slope.reliefError(14.5*pitch-AlpineRegion::reach,20.5*pitch-AlpineRegion::reach,.5)>=312,
                  "LOD error preserves narrow relief between drainage vertices");
        }
        check(first.alpineRegions().size()>125,"mountain ranges populate the globe");
        std::array<unsigned,8> regionsPerOctant{};
        std::array<unsigned,8> dividesPerOctant{};
        unsigned summitsAboveSnowline=0, sharpDivides=0;
        for (const auto& r:first.alpineRegions()) {
            const auto octant=(r.up.x>=0)+2*(r.up.y>=0)+4*(r.up.z>=0);
            ++regionsPerOctant[octant];
            dividesPerOctant[octant]+=r.divideCount;
            for (unsigned j=0;j<r.divideCount;++j) {
                const auto& d=r.divides[j];
                const Vec across=unit(Vec{d.dy,-d.dx,0});
                const Vec center{d.x+.5*d.dx+across.x*.92*d.bend,d.y+.5*d.dy+across.y*.92*d.bend,0};
                const auto side=across*(.7/d.invWidth);
                const auto high=first.elevation(r.direction(center.x,center.y));
                const auto left=first.elevation(r.direction(center.x-side.x,center.y-side.y));
                const auto right=first.elevation(r.direction(center.x+side.x,center.y+side.y));
                if (high-std::max(left,right)>90) ++sharpDivides;
            }
            for (unsigned j=0;j<r.summitCount;++j) {
                const auto dir=r.direction(r.summits[j].x,r.summits[j].y);
                const auto height=first.elevation(dir);
                if (height>first.climate(dir,height).snowline) { ++summitsAboveSnowline; break; }
            }
        }
        check(*std::min_element(regionsPerOctant.begin(),regionsPerOctant.end())>8 && summitsAboveSnowline>80,
              "snow mountains occur across planetary octants");
        check(*std::min_element(dividesPerOctant.begin(),dividesPerOctant.end())>12 && sharpDivides>80,
              "connected glacial ridges occur worldwide with measurable drop on both sides");
        std::cout << "Alpine provinces " << first.alpineRegions().size() << ", sharp saddle cross-sections "
                  << sharpDivides << ", provinces with snowline summits " << summitsAboveSnowline << ".\n";
        const auto low=first.climate(unit(Vec{1,0,1}),700);
        check(low.snowline>2000 && low.biome()!=Biome::Snow && first.climate({1,0,0},700).snowline>4500,
              "700 meter temperate terrain lies below permanent snow and tropical snow starts higher");
        for (std::uint64_t seed : {0ULL, 1ULL, 742359ULL, 18446744073709551615ULL}) {
            const Planet variation(seed, TerrainPreset::Ecology);
            for (const auto biome : biomes) {
                const auto site = variation.ecologySite(biome);
                check(length(site) > .99999 && variation.climate(site, variation.elevation(site)).biome() == biome,
                      "all five biomes reachable with alternate seeds");
            }
        }
        for (const auto* planet : {&classic, &mars, &volcanic})
            check(generateEcologyTile(*planet, 42, ecologyTileAt({1,0,0})).empty(), "existing planets contain no ecology instances");
        const Vec right = unit(Vec{1.000001,1,0}), left = unit(Vec{1,1.000001,0});
        check(ecologyTileAt(right).face != ecologyTileAt(left).face, "cube face ownership is canonical");

        EcologyStream stream(first, 42);
        const auto firstSite = first.surface(first.ecologySite(Biome::Forest));
        const auto nextSite = first.surface(first.ecologySite(Biome::Gobi));
        const auto wait = [&](Vec p, auto accepted) {
            const auto deadline = Clock::now() + std::chrono::seconds(10);
            do {
                if (const auto snapshot = stream.update({p}); snapshot && accepted(*snapshot)) return snapshot;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            } while (Clock::now() < deadline);
            throw std::runtime_error("Ecology stream did not reach the expected state");
        };
        const auto initial = wait(firstSite, [](const auto& s) { return !s.instances.empty(); });
        const auto& appearing = initial->instances.front();
        check(ecologyVisibility(appearing, appearing.transition) == 0 &&
              std::abs(ecologyVisibility(appearing, appearing.transition + ecologyFadeSeconds / 2) - .5f) < .001f &&
              ecologyVisibility(appearing, appearing.transition + ecologyFadeSeconds + .1f) == 1, "continuous smooth entry");
        // Let the arrival complete so the retiring set begins from full coverage.
        std::this_thread::sleep_for(std::chrono::duration<float>(ecologyFadeSeconds + .30f));
        const auto transitional = wait(nextSite, [](const auto& s) { return s.fadingTiles && s.activeTiles; });
        const auto fading = std::find_if(transitional->instances.begin(), transitional->instances.end(),
                                        [](const auto& p) { return p.to == 0; });
        check(fading != transitional->instances.end() && ecologyVisibility(*fading, fading->transition) > .99 &&
              ecologyVisibility(*fading, fading->transition + ecologyFadeSeconds + .1f) == 0, "smooth retirement preserves coverage");
        const auto final = wait(nextSite, [](const auto& s) { return s.activeTiles && !s.fadingTiles; });
        for (const auto& p : final->instances)
            check(length(position(p) - nextSite) < 450, "departed region no longer occupies the instance snapshot");
        const auto closestObject = [](const EcologySnapshot& snapshot, Vec site, auto accept) {
            EcologyObject found{};
            double distance = std::numeric_limits<double>::infinity();
            std::set<std::uint64_t> ids;
            for (const auto object : snapshot.objects) {
                const auto& item = snapshot.instances[object.index];
                check(object.id && ids.insert(object.id).second, "streamed ecology identities are unique");
                const auto d = length(position(item) - site);
                if (accept(PlantKind(item.kind)) && d < distance) {
                    distance = d;
                    found = object;
                }
            }
            check(found.id != 0, "ecology stream published the requested collider species");
            return found;
        };
        const auto treeObject = closestObject(*initial, firstSite, ecologyTree);
        const auto stoneObject = closestObject(*final, nextSite, [](PlantKind kind) { return kind == PlantKind::Boulder; });
        World collision(first, Method::Dag, false, .0625);
        collision.setClipmapEnabled(false);
        const auto treePose = ecologyModelTransform(initial->instances[treeObject.index]);
        const auto stonePose = ecologyModelTransform(final->instances[stoneObject.index]);
        const auto checkCasts = [&](std::uint64_t id, const ModelTransform& pose, Vec a, Vec b) {
            const auto from = pose.point(a), to = pose.point(b);
            const auto correct = [&](Hit h) { return h.state == Hit::State::Contact && h.ecology && h.instance == id; };
            check(correct(collision.physics.ray(from, to)), "global RayCast returns the exact ecology instance");
            for (const auto type : {ShapeKind::Sphere, ShapeKind::Capsule, ShapeKind::Box}) {
                const Shape shape{type, {.07,.07,.08}, pose.axes};
                check(correct(collision.physics.sweep(shape, from, to)),
                      "global ShapeCast returns the exact ecology instance");
            }
        };
        const auto published = [&](std::uint64_t id) -> const PublishedModel* {
            if (const auto* snapshot = collision.models()) for (const auto& model : snapshot->instances())
                if (model.instance.ecology && model.instance.id == id) return &model;
            return nullptr;
        };
        const auto treeLoad = collision.update({treePose.position}, false);
        check(published(treeObject.id) && published(treeObject.id)->voxels, "headless Invoker streams tree voxels");
        const auto fineTree = published(treeObject.id)->voxels->spacing;
        checkCasts(treeObject.id, treePose, {-1.3,0,1.8}, {1.3,0,1.8});
        collision.setVoxelDensity(.5);
        const auto treeLod = collision.update({treePose.position}, false);
        check(published(treeObject.id) && published(treeObject.id)->voxels->spacing > fineTree,
              "tree takes a coarser collision LOD and retains its ID");
        checkCasts(treeObject.id, treePose, {-1.3,0,1.8}, {1.3,0,1.8});
        collision.setVoxelDensity(.0625);
        const auto stoneLoad = collision.update({stonePose.position}, false);
        check(!published(treeObject.id) && published(stoneObject.id), "Invoker movement retires trees and streams stones");
        checkCasts(stoneObject.id, stonePose, {0,0,2}, {0,0,.22});
        std::cout << "Ecology collider preparation (ms): forest " << treeLoad.modelPrepareMs
                  << ", forest LOD change " << treeLod.modelPrepareMs << ", Gobi " << stoneLoad.modelPrepareMs
                  << "; " << collision.models()->residentEcology() << " Gobi colliders share "
                  << collision.models()->ecologyVoxelBytes() << " bytes.\n";
        for (const auto kind : {PlantKind::Broadleaf, PlantKind::Boulder, PlantKind::Pebbles}) {
            const auto asset = makeEcologyCollisionAsset(kind);
            const auto coarse = asset->voxelLod(asset->coarsestSpacing());
            const auto mid = asset->voxelLod(asset->finestSpacing() * 2);
            const auto high = asset->voxelLod(asset->finestSpacing());
            check(coarse->hasSurface && mid->hasSurface && high->hasSurface &&
                  coarse->spacing > mid->spacing && mid->spacing > high->spacing,
                  "trees and rocks have three distinct resident HashDAG resolutions");
        }
        const auto meshes = makeEcologyMeshes();
        for (unsigned kind=0; kind<plantKinds; ++kind) {
            if (!ecologyHerb(PlantKind(kind))) continue;
            check(meshes.ranges[kind].count > meshes.ranges[plantKinds+kind].count &&
                  meshes.ranges[plantKinds+kind].count > meshes.ranges[2*plantKinds+kind].count,
                  "grass mesh complexity reduces at both LOD transitions");
            for (unsigned tier=0; tier<ecologyTiers; ++tier) checkSolidGrass(meshes,meshes.ranges[tier*plantKinds+kind]);
        }
        const auto tree = unsigned(PlantKind::Broadleaf);
        for (unsigned kind=0; kind<plantKinds; ++kind) if (ecologyTree(PlantKind(kind)) ||
            (kind>=unsigned(PlantKind::Fern) && kind<=unsigned(PlantKind::BerryShrub))) {
            check(meshes.ranges[kind].count > meshes.ranges[plantKinds+kind].count &&
                  meshes.ranges[plantKinds+kind].count > meshes.ranges[2*plantKinds+kind].count,
                  "each woody species has three distinct geometric LODs");
            for (unsigned tier=0;tier<ecologyTiers;++tier) {
                const auto range=meshes.ranges[tier*plantKinds+kind];
                unsigned leaves=0;
                for (unsigned i=range.first;i<range.first+range.count;++i) {
                    const auto& vertex=meshes.vertices[i];
                    const auto material=EcologySurface(vertex.surfaceAndPivot>>16);
                    if (material==EcologySurface::Bark || material==EcologySurface::BirchBark) continue;
                    ++leaves;
                    check(meshes.pivots[vertex.surfaceAndPivot&65535].level==4,
                          "all woody foliage inherits a four-level pivot chain");
                }
                check(leaves>0, "every woody LOD retains a canopy");
            }
        }
        unsigned maxDepth = 0;
        for (unsigned i=1;i<meshes.pivots.size();++i) {
            check(meshes.pivots[i].parent < i, "pivot hierarchy is acyclic");
            unsigned depth = 0;
            for (unsigned node=i;node;node=meshes.pivots[node].parent) ++depth;
            check(depth==meshes.pivots[i].level,"GPU hierarchy level agrees with the parent chain");
            maxDepth = std::max(maxDepth,depth);
        }
        check(maxDepth >= 3 && maxDepth <= 4, "tree vertices inherit trunk, branch and leaf motion");
        for (const auto& v : meshes.vertices)
            check((v.surfaceAndPivot & 65535) < meshes.pivots.size() &&
                  (v.surfaceAndPivot >> 16) < unsigned(EcologySurface::Count), "vertex references valid foliage data");
        const auto textures = makeEcologyTextures();
        const auto& leaves = textures[unsigned(EcologySurface::Foliage)-1].front().pixels;
        unsigned transparent=0, opaque=0;
        for (std::size_t i=3;i<leaves.size();i+=4) { transparent += leaves[i]<12; opaque += leaves[i]>240; }
        check(transparent > 128 && opaque > 128, "leaf texture has actual holes and solid foliage");
        const auto coverage = [](const EcologyTextureLevel& mip) {
            unsigned covered=0;
            for (std::size_t i=3;i<mip.pixels.size();i+=4) covered+=mip.pixels[i]>=100;
            return double(covered)/(mip.edge*mip.edge);
        };
        for (const auto material : {EcologySurface::Foliage,EcologySurface::BirchFoliage,EcologySurface::Needles}) {
            const auto& mips=textures[unsigned(material)-1];
            const auto target=coverage(mips.front());
            for (const auto& mip : mips) if (mip.edge>=16)
                check(std::abs(coverage(mip)-target)<.055, "leaf texture maintains coverage through mip levels");
        }
        EcologyGpuInstance oak{};
        oak.kind=tree; oak.hi[2]=float(planetRadius); oak.up[2]=oak.scale=oak.from=oak.to=1;
        const Vec receiver{0,0,planetRadius};
        const auto field=makeEcologyShadowField({oak}, receiver, {0,0,1});
        constexpr unsigned center=ecologyShadowBinsPerAxis/2;
        const auto cell=field.bins[center*ecologyShadowBinsPerAxis+center];
        check(field.proxies.size()==2 && cell.count==2 && field.indices[cell.offset] < field.proxies.size(),
              "distant-tree distance proxies overlap the receiver's sun ray");
        check(field.bins.front().count==0 && makeEcologyShadowField({oak},receiver+Vec{2000,0,0},{0,0,1}).proxies.empty(),
              "shadow field excludes unrelated cells and out-of-range casters");
        for (auto kind : {PlantKind::Maple,PlantKind::Willow}) {
            oak.kind=unsigned(kind);
            check(makeEcologyShadowField({oak},receiver,{0,0,1}).proxies.size()==2,
                  "new canopy silhouettes have distance shadow proxies");
        }
        std::cout << "Ecology: deterministic biomes, streaming and fades, model LODs, and global ray/shape casts passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
