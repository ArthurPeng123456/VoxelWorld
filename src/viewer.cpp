#include "dx12_renderer.hpp"
#include "cloud_noise.hpp"
#include "ecology_mesh.hpp"
#include "terrain_material_data.hpp"
#include "lod_range_dialog.hpp"
#include "render_settings_dialog.hpp"
#include "world.hpp"
#include "free_camera.hpp"
#include "invoker_navigation.hpp"
#include "invoker_settings_dialog.hpp"
#include "terrain_visibility.hpp"
#include "voxel_navigation.hpp"
#include "sweep_test.hpp"

#include <commdlg.h>
#include <shellapi.h>
#include <psapi.h>
#include <windowsx.h>
#include <imm.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <fstream>
#include <cstring>
#include <iomanip>
#include <mutex>
#include <optional>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace voxel {
namespace {

}  // namespace

namespace {

constexpr wchar_t windowClass[] = L"VoxelWorldWindow";
constexpr wchar_t viewportClass[] = L"VoxelWorldViewport";
constexpr int footerHeight = 152;
constexpr int cameraPanelWidth = 340;
constexpr int cameraPanelHeight = 108;
enum FooterPage { FooterOverview, FooterLod, FooterMemory, FooterRendering, FooterControls, FooterSweep, FooterPageCount };
constexpr int footerCommandFirst = 400;
constexpr std::array<const wchar_t*, FooterPageCount> footerPageLabels{
    L"Overview", L"LOD", L"Memory", L"Rendering", L"Controls", L"Sweep"};
constexpr std::array<int, FooterPageCount> footerPageWidths{88, 52, 82, 100, 88, 70};
constexpr double pi = 3.14159265358979323846;
constexpr double dt = 1.0 / 60.0;
constexpr double defaultSurfaceDistance = 12.0;
constexpr double defaultFollowDistance = 6.0;
constexpr std::array<Method, 8> methods{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb,
                                        Method::Brick, Method::Quant, Method::TileQuant, Method::TileAdaptive};
constexpr std::array<const wchar_t*, 8> methodLabels{L"Mesh BVH", L"VoxelField", L"HashDAG", L"OpenVDB",
                                                     L"Brick Field", L"Quant Field", L"Tile Quant",
                                                     L"Tile Adaptive"};
constexpr std::array terrainLabels{L"Classic", L"Mars Craters", L"Volcanic Highlands", L"Ecology"};
static_assert(terrainLabels.size() == terrainPresets.size());

Key terrainPage(Key chunk) {
    // Group adjacent chunks of the same scale to limit both uploads and draw calls.
    const int level = chunk.level + (chunk.level == 0 && chunk.densityShift <= -2 ? 2 : 3);
    const int span = 1 << level;
    const auto align = [span](int coordinate) { return coordinate - (coordinate % span + span) % span; };
    return {align(chunk.x), align(chunk.y), align(chunk.z), level, chunk.densityShift};
}

enum Command { Mesh = 1, Grid, Dag, Vdb, Brick, Quant, TileQuant, TileAdaptive, View, Tint, Pause, Drop, Reset, Ranges, Wireframe, Atmosphere, FreeView, Shadows, Clouds,
               RangeSettings, GraphicsSettings, InvokerOptions, SweepTest, SweepStress, UseClipmap, Density = 100, CameraTarget, TerrainStyle };

struct ToolbarButton { const wchar_t* label; int width; };
constexpr std::array<ToolbarButton, UseClipmap> toolbarButtons{{
    {L"1  Mesh BVH", 100}, {L"2  VoxelField", 100}, {L"3  HashDAG", 100}, {L"4  OpenVDB", 100}, {L"5  Brick Field", 108},
    {L"6  Quant Field", 108}, {L"7  Tile Quant", 104}, {L"8  Tile Adaptive", 128},
    {L"Surface [F]", 104}, {L"LOD [L]", 72}, {L"Pause", 68}, {L"Drop [B]", 76}, {L"Reset", 56},
    {L"Ranges [K]", 84}, {L"Wireframe [F2]", 116}, {L"Atmosphere [H]", 128}, {L"Free [C]", 92}, {L"Shadows [J]", 108},
    {L"Clouds [V]", 100},
    {L"LOD ranges...", 112}, {L"Render settings...", 136}, {L"Invoker settings...", 144}, {L"Sweep [G]", 92},
    {L"Sweep stress [S]", 132}, {L"3D Clipmap", 108}
}};

enum class FlightRoute { Forest, Alpine, Cloud };
constexpr std::array<const char*,3> flightRouteNames{"forest","alpine","cloud"};
struct FlightExport {
    bool enabled{};
    FlightRoute route{FlightRoute::Forest};
    unsigned width{1920},height{1080};
    double fps{30},seconds{8};
    std::filesystem::path trajectory;
};

struct Options {
    int method{1};
    std::uint64_t seed{42};
    InvokerSettings invoker;
    bool clipmap{true}, showRanges{};
    bool warp{}, morton{}, cloudCaptures{}, stormCaptures{}, stormFormCaptures{}, temporalCaptures{}, stabilityCaptures{}, lodRangeCaptures{}, shadowCaptures{}, materialCaptures{},surfaceCaptures{},cloudGrazingCaptures{};
    bool cloudFlight{}, cloudFlightCaptures{}, invokerCaptures{}, clipmapCaptures{}, clipmapLoadingCaptures{}, invokerStressCaptures{}, invokerContractCaptures{}, invokerMovingLoadCaptures{};
    bool cloudSeaCaptures{};
    bool invokerLod0Captures{};
    bool ecologyCaptures{}, meadowCaptures{}, alpineCaptures{}, alpineFlightCaptures{}, alpineCliffCapture{}, ecologyObjects{true};
    bool ecologyPickCaptures{};
    int clipmapCaptureCount{};
    double voxelDensity{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    TerrainPreset terrain{TerrainPreset::Classic};
    DagEncoding dagEncoding{DagEncoding::Svdag};
    int sdfThreads{};
    std::optional<std::uint64_t> cloudWeatherSeed;
    RenderSettings render;
    std::filesystem::path captures;
    FlightExport flightExport;
    std::filesystem::path streamProfile;
    std::filesystem::path modelScene;
    std::filesystem::path stressModel;
    bool stressModelBaseline{};
    double modelSpacing{0.0625}, modelCoarsestSpacing{0.25};
};

constexpr std::array terrainRenderFields{&RenderSettings::atmosphereHeightKm,
    &RenderSettings::cloudBaseKm, &RenderSettings::cloudThicknessKm, &RenderSettings::cloudCoverage,
    &RenderSettings::cloudStormStrength, &RenderSettings::cloudSeaStrength};

constexpr RenderSettings defaultRenderSettings(TerrainPreset preset) {
    RenderSettings settings;
    settings.cloudSeaStrength=.82;
    if (preset == TerrainPreset::Mars) {
        settings.atmosphereHeightKm = 300;
        settings.cloudThicknessKm = 24;
        settings.cloudCoverage = 0.35;
        settings.cloudSeaStrength=.64;
    }
    if (preset==TerrainPreset::Volcanic) settings.cloudSeaStrength=.76;
    if (preset == TerrainPreset::Ecology) {
        settings.cloudBaseKm = 3.7;
        settings.cloudThicknessKm = 2.9;
        settings.cloudCoverage = 0.44;
        settings.cloudStormStrength = 1;
        settings.cloudSeaStrength=1;
        settings.shadowResolution = 4096;
    }
    return settings;
}

Options readOptions() {
    int count = 0;
    const std::unique_ptr<wchar_t*, decltype(&LocalFree)> args(CommandLineToArgvW(GetCommandLineW(), &count), LocalFree);
    if (!args) throw std::runtime_error("Could not read the command line");
    Options result;
    std::array<bool, terrainRenderFields.size()> renderOverrides{};
    bool shadowResolutionOverride = false, terrainOverride = false;
    for (int i = 1; i < count; ++i) {
        const std::wstring option = args.get()[i];
        auto next = [&] {
            if (++i >= count) throw std::invalid_argument("Missing option value");
            return std::wstring(args.get()[i]);
        };
        auto integer = [&] {
            const std::wstring text = next();
            if (text.empty() || text.find_first_not_of(L"0123456789") != std::wstring::npos) {
                throw std::invalid_argument("Expected a nonnegative integer");
            }
            return std::stoull(text);
        };
        const auto flightNumber=[&](double low,double high) {
            const auto value=next();
            std::size_t parsed{};
            const auto number=std::stod(value,&parsed);
            if (parsed!=value.size() || !(number>=low && number<=high))
                throw std::invalid_argument("Invalid flight FPS or duration");
            return number;
        };
        const auto renderOption = [&](const auto& parameters) {
            for (const auto& parameter : parameters) if (option == parameter.option) {
                const auto value = readRenderParameter(next(), parameter);
                if (!value) {
                    std::string flag(option.size(), ' ');
                    std::transform(option.begin(), option.end(), flag.begin(), [](wchar_t c) { return static_cast<char>(c); });
                    throw std::invalid_argument(flag + " requires a finite value within the supported range");
                }
                result.render.*parameter.value = *value;
                for (std::size_t field = 0; field < terrainRenderFields.size(); ++field)
                    if (parameter.value == terrainRenderFields[field]) renderOverrides[field] = true;
                return true;
            }
            return false;
        };
        if (option == L"--warp") result.warp = true;
        else if (option == L"--vsync") result.render.vsyncEnabled = true;
        else if (option == L"--no-vsync") result.render.vsyncEnabled = false;
        else if (option == L"--free-camera-ground") result.render.freeCameraGroundGuard=true;
        else if (option == L"--no-free-camera-ground") result.render.freeCameraGroundGuard=false;
        else if (option == L"--surface") result.render.surfaceEnabled=true;
        else if (option == L"--no-surface") result.render.surfaceEnabled=false;
        else if (option == L"--surface-layers") result.render.surfaceLayers=true;
        else if (option == L"--no-surface-layers") result.render.surfaceLayers=false;
        else if (option == L"--surface-height-blend") result.render.surfaceHeightBlend=true;
        else if (option == L"--no-surface-height-blend") result.render.surfaceHeightBlend=false;
        else if (option == L"--surface-macro") result.render.surfaceMacro=true;
        else if (option == L"--no-surface-macro") result.render.surfaceMacro=false;
        else if (option == L"--surface-lod") result.render.surfaceDistanceLod=true;
        else if (option == L"--no-surface-lod") result.render.surfaceDistanceLod=false;
        else if (option == L"--surface-detiling") {
            const auto value=next();bool found=false;
            for(int mode=0;mode<3;++mode){const std::string name=detilingNames[mode];if(value==std::wstring(name.begin(),name.end())){result.render.surfaceDetiling=mode;found=true;}}
            if(!found)throw std::invalid_argument("--surface-detiling requires off, random or histogram");
        } else if (option == L"--surface-layer-limit") {
            const auto value=integer();if(value!=1 && value!=2 && value!=4)throw std::invalid_argument("--surface-layer-limit requires 1, 2 or 4");
            result.render.surfaceLayerLimit=int(value);
        } else if (option == L"--surface-paint-layer") {
            const auto value=integer();if(value>3)throw std::invalid_argument("--surface-paint-layer requires 0..3");result.render.surfacePaintLayer=int(value);
        }
        else if (option == L"--no-shadows") result.render.shadowsEnabled = false;
        else if (option == L"--no-atmosphere") result.render.atmosphereEnabled = false;
        else if (option == L"--clouds") result.render.cloudsEnabled = true;
        else if (option == L"--no-clouds") result.render.cloudsEnabled = false;
        else if (option == L"--taa") result.render.taaEnabled = true;
        else if (option == L"--no-taa") result.render.taaEnabled = false;
        else if (option == L"--cloud-temporal") result.render.cloudTemporalEnabled = true;
        else if (option == L"--no-cloud-temporal") result.render.cloudTemporalEnabled = false;
        else if (option == L"--taa-samples") {
            const auto samples = integer();
            if (std::find(taaSampleCounts.begin(), taaSampleCounts.end(), samples) == taaSampleCounts.end())
                throw std::invalid_argument("--taa-samples requires 8, 16 or 32");
            result.render.taaSamples = int(samples);
        } else if (option == L"--cloud-sampling") {
            const auto value = next();
            if (value == L"full") result.render.cloudSampling = 0;
            else if (value == L"checkerboard") result.render.cloudSampling = 1;
            else if (value == L"quarter") result.render.cloudSampling = 2;
            else throw std::invalid_argument("--cloud-sampling requires full, checkerboard or quarter");
        }
        else if (option == L"--cloud-steps") {
            const auto steps = integer();
            if (std::find(cloudStepCounts.begin(), cloudStepCounts.end(), steps) == cloudStepCounts.end())
                throw std::invalid_argument("--cloud-steps requires 32, 64 or 96");
            result.render.cloudSteps = int(steps);
        }
        else if (option == L"--shadow-resolution") {
            const auto resolution = integer();
            if (resolution > shadowResolutions.back() || !validShadowResolution(int(resolution)))
                throw std::invalid_argument("--shadow-resolution requires 1024, 2048 or 4096");
            result.render.shadowResolution = int(resolution);
            shadowResolutionOverride = true;
        } else if (option == L"--tone-map") {
            const auto value = next();
            if (value == L"aces") result.render.toneMapping = ToneMapping::Aces;
            else if (value == L"reinhard") result.render.toneMapping = ToneMapping::Reinhard;
            else if (value == L"linear") result.render.toneMapping = ToneMapping::Linear;
            else throw std::invalid_argument("--tone-map requires aces, reinhard or linear");
        } else if (option == L"--morton") result.morton = true;
        else if (option == L"--capture-dir") result.captures = next();
        else if (option == L"--capture-clouds") { result.captures = next(); result.cloudCaptures = true; }
        else if (option == L"--capture-cloud-storm") { result.captures = next(); result.stormCaptures = true; }
        else if (option == L"--capture-cloud-forms") { result.captures = next(); result.stormFormCaptures = true; }
        else if (option == L"--capture-cloud-seas") { result.captures = next(); result.cloudSeaCaptures=true; }
        else if (option == L"--cloud-seed") {
            const auto value=next();
            if (value==L"random") {
                std::random_device random;
                const std::uint64_t high=random();
                result.cloudWeatherSeed=(high<<32)|std::uint64_t(random());
            } else {
                if (value.empty() || value.find_first_not_of(L"0123456789")!=std::wstring::npos)
                    throw std::invalid_argument("--cloud-seed requires an unsigned integer or random");
                result.cloudWeatherSeed=std::stoull(value);
            }
        }
        else if (option == L"--capture-cloud-grazing") {result.captures=next();result.cloudGrazingCaptures=true;}
        else if (option == L"--capture-temporal") { result.captures = next(); result.temporalCaptures = true; }
        else if (option == L"--capture-stability") { result.captures = next(); result.stabilityCaptures = true; }
        else if (option == L"--capture-shadows") { result.captures = next(); result.shadowCaptures = true; }
        else if (option == L"--capture-surfaces") {result.captures=next();result.surfaceCaptures=true;}
        else if (option == L"--capture-materials") {result.captures=next();result.materialCaptures=true;}
        else if (option == L"--replay-cloud-flight") result.cloudFlight = true;
        else if (option == L"--export-flight") { result.captures=next(); result.flightExport.enabled=true; }
        else if (option == L"--flight-trajectory") result.flightExport.trajectory=next();
        else if (option == L"--flight-route") {
            const auto route=next();
            if (route==L"forest") result.flightExport.route=FlightRoute::Forest;
            else if (route==L"alpine") result.flightExport.route=FlightRoute::Alpine;
            else if (route==L"cloud") result.flightExport.route=FlightRoute::Cloud;
            else throw std::invalid_argument("--flight-route requires forest, alpine or cloud");
        } else if (option == L"--flight-resolution") {
            const auto size=next();
            const auto x=size.find_first_of(L"xX");
            if (x==std::wstring::npos || size.find_first_not_of(L"0123456789",0)!=x ||
                x==0 || x+1==size.size() || size.find_first_not_of(L"0123456789",x+1)!=std::wstring::npos)
                throw std::invalid_argument("--flight-resolution requires WIDTHxHEIGHT");
            const auto width=std::stoull(size.substr(0,x)),height=std::stoull(size.substr(x+1));
            if (width<16 || width>8192 || height<16 || height>8192)
                throw std::invalid_argument("Flight dimensions require 16 to 8192 pixels per axis");
            result.flightExport.width=unsigned(width);
            result.flightExport.height=unsigned(height);
        } else if (option == L"--flight-fps") result.flightExport.fps=flightNumber(1,240);
        else if (option == L"--flight-seconds") result.flightExport.seconds=flightNumber(.01,3600);
        else if (option == L"--capture-cloud-flight") { result.captures = next(); result.cloudFlightCaptures = true; }
        else if (option == L"--capture-lod-ranges") { result.captures = next(); result.lodRangeCaptures = true; }
        else if (option == L"--capture-invokers") { result.captures = next(); result.invokerCaptures = true; }
        else if (option == L"--capture-ecology") {
            result.captures = next();
            result.ecologyCaptures = true;
        }
        else if (option == L"--capture-ecology-pick") { result.captures = next(); result.ecologyPickCaptures = true; }
        else if (option == L"--capture-meadow") {
            result.captures = next();
            result.meadowCaptures = true;
        }
        else if (option == L"--capture-alpine") { result.captures=next(); result.alpineCaptures=true; }
        else if (option == L"--capture-alpine-flight") { result.captures=next(); result.alpineFlightCaptures=true; }
        else if (option == L"--capture-alpine-cliff") { result.captures=next(); result.alpineCliffCapture=true; }
        else if (option == L"--no-ecology-objects") result.ecologyObjects = false;
        else if (option == L"--no-ecology-wind") result.render.ecologyWind = false;
        else if (option == L"--no-ecology-distance-shadows") result.render.ecologyDistanceShadows = false;
        else if (option == L"--no-ecology-contact-shadows") result.render.ecologyContactShadows = false;
        else if (option == L"--no-ecology-valley-fog") result.render.ecologyValleyFog = false;
        else if (option == L"--capture-invoker-stress") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = true;
        }
        else if (option == L"--capture-invoker-lod0") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerLod0Captures = true;
        }
        else if (option == L"--capture-invoker-moving-load") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerMovingLoadCaptures = true;
        }
        else if (option == L"--capture-invoker-contract") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerContractCaptures = true;
        }
        else if (option == L"--capture-clipmaps") { result.captures = next(); result.clipmapCaptures = true; }
        else if (option == L"--capture-clipmap-loading") {
            result.captures = next(); result.clipmapCaptures = result.clipmapLoadingCaptures = true;
        }
        else if (option == L"--clipmap") {
            const auto mode = next();
            if (mode != L"on" && mode != L"off") throw std::invalid_argument("--clipmap requires on or off");
            result.clipmap = mode == L"on";
        }
        else if (option == L"--sdf-threads") {
            const auto threads = integer();
            if (threads > std::numeric_limits<int>::max()) throw std::invalid_argument("--sdf-threads is out of range");
            result.sdfThreads = static_cast<int>(threads);
        }
        else if (option == L"--dag-encoding") {
            const auto mode = next();
            if (mode == L"ssvdag") result.dagEncoding = DagEncoding::Ssvdag;
            else if (mode == L"scomdag") result.dagEncoding = DagEncoding::Scomdag;
            else if (mode != L"svdag") throw std::invalid_argument("--dag-encoding requires svdag, ssvdag or scomdag");
        }
        else if (option == L"--show-ranges") result.showRanges = true;
        else if (option == L"--profile-stream") result.streamProfile = next();
        else if (option == L"--model-scene") result.modelScene = next();
        else if (option == L"--model-spacing") result.modelSpacing = parseVoxelDensity(next());
        else if (option == L"--model-coarsest-spacing") result.modelCoarsestSpacing = parseVoxelDensity(next());
        else if (option == L"--stress-model") result.stressModel = next();
        else if (option == L"--stress-model-baseline") result.stressModelBaseline = true;
        else if (option == L"--voxel-density" || option == L"--density") result.voxelDensity = parseVoxelDensity(next());
        else if (option == L"--lod0-range") result.lod0Cells = parseLod0Cells(next());
        else if (option == L"--seed") result.seed = integer();
        else if (option == L"--terrain") {
            terrainOverride=true;
            const auto value = next();
            std::string ascii(value.size(), ' ');
            std::transform(value.begin(), value.end(), ascii.begin(), [](wchar_t c) {
                return c >= L'a' && c <= L'z' ? static_cast<char>(c) : ' ';
            });
            result.terrain = parseTerrainPreset(ascii);
        }
        else if (option == L"--invokers") {
            result.invoker.count = parseInvokerCount(next());
        } else if (option == L"--invoker-cruise") {
            const auto mode = next();
            if (mode == L"area") result.invoker.mode = InvokerCruiseMode::Area;
            else if (mode == L"great-circle") result.invoker.mode = InvokerCruiseMode::GreatCircle;
            else throw std::invalid_argument("--invoker-cruise requires area or great-circle");
        } else if (option == L"--invoker-patrol-radius-m") result.invoker.patrolRadius = parseInvokerNumber(next());
        else if (option == L"--invoker-cruise-speed") result.invoker.cruiseSpeed = parseInvokerNumber(next());
        else if (option == L"--invoker-return-speed") result.invoker.returnSpeed = parseInvokerNumber(next());
        else if (option == L"--invoker-control-speed") result.invoker.controlSpeed = parseInvokerNumber(next());
        else if (option == L"--scheme") {
            const auto value = next();
            if (value == L"mesh" || value == L"1") result.method = 0;
            else if (value == L"grid" || value == L"2") result.method = 1;
            else if (value == L"dag" || value == L"3") result.method = 2;
            else if (value == L"vdb" || value == L"4") result.method = 3;
            else if (value == L"brick" || value == L"5") result.method = 4;
            else if (value == L"quant" || value == L"6") result.method = 5;
            else if (value == L"tilequant" || value == L"7") result.method = 6;
            else if (value == L"tileadaptive" || value == L"8") result.method = 7;
            else throw std::invalid_argument("Choose mesh, grid, dag, vdb, brick, quant, tilequant or tileadaptive");
        } else if (option == L"--terrain-material") {
            const auto text=next(); bool found=false;
            for(std::size_t mode=0;mode<terrainMaterialNames.size();++mode) {
                const std::string name=terrainMaterialNames[mode];
                if(text==std::wstring(name.begin(),name.end())) {result.render.terrainMaterial=TerrainMaterial(mode);found=true;break;}
            }
            if(!found)throw std::invalid_argument("Choose legacy, triplanar, biplanar, stochastic or solid");
        } else if (option == L"--material-atlas") {
            const auto text=next();bool found=false;
            for(std::size_t mode=0;mode<materialAtlasNames.size();++mode) {
                const std::string name=materialAtlasNames[mode];
                if(text==std::wstring(name.begin(),name.end())) {result.render.materialAtlas=MaterialAtlas(mode);found=true;break;}
            }
            if(!found)throw std::invalid_argument("Choose off, grid, fastatlas or tabi");
        } else if (option == L"--material-atlas-resolution") {
            const auto value=integer();
            if(value!=1024 && value!=2048 && value!=4096)throw std::invalid_argument("Atlas resolution must be 1024, 2048 or 4096");
            result.render.materialAtlasResolution=int(value);
        } else if (!renderOption(cameraParameters) && !renderOption(surfaceParameters) && !renderOption(terrainMaterialParameters) && !renderOption(shadowParameters) && !renderOption(atmosphereParameters) &&
                   !renderOption(cloudParameters) && !renderOption(taaParameters) &&
                   !renderOption(cloudTemporalParameters) && !renderOption(hdrParameters))
            throw std::invalid_argument("Unknown viewer option");
    }
    // Resolve terrain defaults after parsing so explicit flags win regardless
    // of whether they appear before or after --terrain.
    if (result.ecologyCaptures || result.meadowCaptures) {
        result.terrain = TerrainPreset::Ecology;
        result.invoker.count = std::max(int(biomes.size()), result.invoker.count);
    }
    if (result.alpineCaptures || result.alpineFlightCaptures || result.alpineCliffCapture) result.terrain=TerrainPreset::Ecology;
    if (result.flightExport.enabled && result.flightExport.route!=FlightRoute::Cloud) {
        if (terrainOverride && result.terrain!=TerrainPreset::Ecology)
            throw std::invalid_argument("Forest and alpine flights require the ecology planet");
        result.terrain=TerrainPreset::Ecology;
    }
    const auto defaults = defaultRenderSettings(result.terrain);
    if (!shadowResolutionOverride) result.render.shadowResolution = defaults.shadowResolution;
    for (std::size_t field = 0; field < terrainRenderFields.size(); ++field)
        if (!renderOverrides[field]) result.render.*terrainRenderFields[field] = defaults.*terrainRenderFields[field];
    if (!renderOverrides.back() && (result.cloudFlightCaptures || result.cloudCaptures || result.stormCaptures ||
         result.stormFormCaptures || result.temporalCaptures || result.cloudGrazingCaptures))
        result.render.cloudSeaStrength=0;
    if (!validInvokerSettings(result.invoker)) throw std::invalid_argument("Invalid Invoker settings");
    if(result.render.surfaceLodEnd<=result.render.surfaceLodStart)throw std::invalid_argument("Surface LOD fade end must be greater than start");
    if ((!result.stressModel.empty() || result.stressModelBaseline) &&
        (!result.invokerStressCaptures || result.invokerContractCaptures || result.stressModel.empty() || !result.modelScene.empty()))
        throw std::invalid_argument("Model stress requires --capture-invoker-stress and --stress-model OBJ");
    if (result.clipmapCaptures) {
        if (!result.clipmap && !result.invokerStressCaptures)
            throw std::invalid_argument("Clipmap-specific captures require --clipmap on");
        result.clipmapCaptureCount = result.invoker.count;
        result.invoker.count = std::min(2, result.invoker.count);
    }
    return result;
}

std::uint32_t color(Vec rgb, int code) {
    auto byte = [](double value) { return std::uint32_t(std::lround(std::clamp(value, 0.0, 1.0) * 255)); };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | (std::uint32_t(code) << 24);
}

Vertex vertex(Vec p, Vec normal, std::uint32_t material) {
    return {p, normal, material};
}

void flatTriangle(std::vector<Vertex>& batch, Vec a, Vec b, Vec c, Vec outward, std::uint32_t material) {
    Vec n = unit(cross(b - a, c - a), outward);
    if (dot(n, outward) < 0) {
        n = n * -1;
        std::swap(b, c);
    }
    for (const Vec p : {a, b, c}) batch.push_back(vertex(p, n, material));
}

void appendBox(std::vector<Vertex>& batch, const Shape& shape, Vec p, std::uint32_t material) {
    const auto transform = [&](Vec v) { return p + shape.direction(v); };
    for (int axis = 0; axis < 3; ++axis) for (int side : {-1, 1}) {
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        Vec a = shape.size * -1, b = a, c = a, d = a;
        a[axis] = b[axis] = c[axis] = d[axis] = side * shape.size[axis];
        b[u] = c[u] = shape.size[u];
        c[v] = d[v] = shape.size[v];
        const Vec normal = shape.axes[axis] * side;
        flatTriangle(batch, transform(a), transform(b), transform(c), normal, material);
        flatTriangle(batch, transform(a), transform(c), transform(d), normal, material);
    }
}

void appendRound(std::vector<Vertex>& batch, const Shape& shape, Vec p, std::uint32_t material) {
    constexpr int rings = 5;
    constexpr int slices = 12;
    const double segment = shape.kind == ShapeKind::Capsule ? shape.size.z : 0;
    // Two hemispheres with an optional cylindrical band between their equators.
    const int rows = 2 * (rings + 1);
    auto at = [&](int row, int column) {
        const bool bottom = row <= rings;
        const double latitude = (bottom ? row - rings : row - rings - 1) * (pi * 0.5 / rings);
        const double angle = column * (2 * pi / slices);
        const Vec n{std::cos(latitude) * std::cos(angle), std::cos(latitude) * std::sin(angle), std::sin(latitude)};
        const Vec offset = n * shape.size.x + Vec{0, 0, bottom ? -segment : segment};
        return vertex(p + shape.direction(offset), shape.direction(n), material);
    };
    for (int row = 0; row + 1 < rows; ++row) {
        if (row == rings && segment == 0) continue;
        for (int i = 0; i < slices; ++i) {
            const auto a = at(row, i), b = at(row, i + 1), c = at(row + 1, i + 1), d = at(row + 1, i);
            if (row > 0) batch.insert(batch.end(), {a, b, c});
            if (row < rows - 2) batch.insert(batch.end(), {a, c, d});
        }
    }
}

void appendBeacon(std::vector<Vertex>& batch, Vec surface, double size, bool selected) {
    const Vec up = unit(surface);
    const auto axes = frameAt(up);
    const auto shell = color(selected ? Vec{0.07, 0.56, 0.77} : Vec{0.8, 0.32, 0.10}, 253);
    const auto belt = color(selected ? Vec{0.39, 0.88, 1.0} : Vec{1.0, 0.72, 0.34}, 253);
    constexpr int sides = 8;
    std::array<Vec, sides> directions;
    for (int i = 0; i < sides; ++i) {
        const double angle = 2 * pi * i / sides;
        directions[i] = axes[0] * std::cos(angle) + axes[1] * std::sin(angle);
    }
    const Vec bottom = surface + up * (size * 0.89), top = surface + up * (size * 1.11);
    const Vec tip = surface + up * (size * 2);
    for (int i = 0; i < sides; ++i) {
        const Vec x = directions[i] * (size * 0.5), y = directions[(i + 1) % sides] * (size * 0.5);
        const Vec normal = unit(x + y);
        flatTriangle(batch, surface, bottom + x, bottom + y, normal, shell);
        flatTriangle(batch, bottom + x, top + x, top + y, normal, belt);
        flatTriangle(batch, bottom + x, top + y, bottom + y, normal, belt);
        flatTriangle(batch, tip, top + x, top + y, normal, shell);
    }
}

Vec moveOnPlanet(const Planet& planet, Vec position, Vec tangent, double meters) {
    const double angle = meters / length(position);
    return planet.surface(unit(unit(position) * std::cos(angle) + tangent * std::sin(angle)));
}

// Overlay primitives shared by the sweep inspection: a bare line, a minimal stroke
// font (7-segment digits plus '-' and '.'), and the support radius of a shape along
// a unit direction.
void appendLine(std::vector<Vertex>& batch, Vec a, Vec b, std::uint32_t material) {
    batch.push_back(vertex(a, {0, 0, 1}, material));
    batch.push_back(vertex(b, {0, 0, 1}, material));
}

// Glyphs are laid out in the camera plane at the anchor, so coordinate labels stay
// readable from any viewing angle.
void appendStrokeText(std::vector<Vertex>& lines, Vec anchor, const std::wstring& text, double height, Vec right,
                      Vec up, std::uint32_t material) {
    const double width = height * 0.55;
    const double advance = width + height * 0.26;
    const double h2 = height * 0.5;
    const auto cell = [&](double x, double y) { return anchor + right * x + up * y; };
    double x = 0;
    for (const wchar_t c : text) {
        if (c == L' ') { x += advance * 0.7; continue; }
        if (c == L'.') {
            appendLine(lines, cell(x, 0), cell(x + width * 0.3, height * 0.06), material);
            x += advance * 0.45;
            continue;
        }
        int mask = 0;  // 1:A top, 2:B upper-right, 4:C lower-right, 8:D bottom,
                       // 16:E lower-left, 32:F upper-left, 64:G middle
        switch (c) {
            case L'0': mask = 63; break;
            case L'1': mask = 6; break;
            case L'2': mask = 91; break;
            case L'3': mask = 79; break;
            case L'4': mask = 102; break;
            case L'5': mask = 109; break;
            case L'6': mask = 125; break;
            case L'7': mask = 7; break;
            case L'8': mask = 127; break;
            case L'9': mask = 111; break;
            case L'-': mask = 64; break;
            default: x += advance * 0.4; continue;
        }
        if (mask & 1) appendLine(lines, cell(x, height), cell(x + width, height), material);
        if (mask & 2) appendLine(lines, cell(x + width, height), cell(x + width, h2), material);
        if (mask & 4) appendLine(lines, cell(x + width, h2), cell(x + width, 0), material);
        if (mask & 8) appendLine(lines, cell(x, 0), cell(x + width, 0), material);
        if (mask & 16) appendLine(lines, cell(x, h2), cell(x, 0), material);
        if (mask & 32) appendLine(lines, cell(x, height), cell(x, h2), material);
        if (mask & 64) appendLine(lines, cell(x, h2), cell(x + width, h2), material);
        x += advance;
    }
}

void appendNumberLabel(std::vector<Vertex>& lines, Vec point, const std::wstring& text, double height, Vec right,
                       Vec up, std::uint32_t material) {
    const double width = double(text.size()) * height * 0.81;
    appendStrokeText(lines, point - right * (width * 0.5) + up * height * 0.35, text, height, right, up, material);
}

double shapeSupport(const Shape& shape, Vec direction) {
    const double scale = length(direction);
    if (scale < 1e-9) return 0;
    const Vec d = direction / scale;
    if (shape.kind == ShapeKind::Sphere) return shape.size.x;
    if (shape.kind == ShapeKind::Capsule) return shape.size.x + std::abs(dot(d, shape.axes[2])) * shape.size.z;
    return std::abs(dot(d, shape.axes[0])) * shape.size.x + std::abs(dot(d, shape.axes[1])) * shape.size.y +
           std::abs(dot(d, shape.axes[2])) * shape.size.z;
}

// A sweep comparison running off the render thread: the App starts it, the frame
// loop joins it once it is finished, and the result is then installed as the overlay.
struct SweepJob {
    std::thread thread;
    std::mutex mutex;
    std::optional<SweepComparison> result;
    std::string error;
    bool finished{};
};

class App {
public:
    explicit App(Options options) : opts_(std::move(options)), planet_(opts_.seed, opts_.terrain), method_(opts_.method),
                                    lod0Cells_(opts_.lod0Cells) {
        if (opts_.terrain == TerrainPreset::Ecology) surface_ = true;
        else standardShadowResolution_ = opts_.render.shadowResolution;
        if (opts_.modelSpacing > opts_.modelCoarsestSpacing) throw std::invalid_argument("Invalid model voxel LOD range");
        if (!opts_.modelScene.empty() && std::filesystem::exists(opts_.modelScene)) {
            modelInstances_ = loadModelScene(opts_.modelScene);
            for (const auto& instance : modelInstances_) nextModelId_ = std::max(nextModelId_, instance.id + 1);
        }
    }
    ~App() {
        ecology_.reset();
        world_.reset();
        renderer_.reset();
        if (IsWindow(window_)) DestroyWindow(window_);
        if (font_) DeleteObject(font_);
        if (background_) DeleteObject(background_);
    }

    void create(HINSTANCE instance, int show) {
        background_ = CreateSolidBrush(RGB(17, 23, 33));
        font_ = CreateFontW(-16, 0, 0, 0, FW_MEDIUM, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                            CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
        WNDCLASSEXW parent{};
        parent.cbSize = sizeof(parent);
        parent.hInstance = instance;
        parent.lpfnWndProc = windowProcedure;
        parent.lpszClassName = windowClass;
        parent.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        parent.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
        parent.hbrBackground = background_;
        if (!RegisterClassExW(&parent)) throw std::runtime_error("Register the viewer window failed");
        WNDCLASSEXW viewport = parent;
        viewport.lpfnWndProc = viewportProcedure;
        viewport.lpszClassName = viewportClass;
        viewport.hbrBackground = nullptr;
        viewport.hCursor = LoadCursorW(nullptr, IDC_SIZEALL);
        if (!RegisterClassExW(&viewport)) throw std::runtime_error("Register the Direct3D viewport failed");

        RECT screen{};
        SystemParametersInfoW(SPI_GETWORKAREA, 0, &screen, 0);
        const int width = std::min(1340L, screen.right - screen.left);
        const int height = std::min(850L, screen.bottom - screen.top);
        window_ = CreateWindowExW(0, windowClass, L"VoxelWorld  |  Planet collision viewer", WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
                                   screen.left + (screen.right - screen.left - width) / 2,
                                   screen.top + (screen.bottom - screen.top - height) / 2,
                                   width, height, nullptr, nullptr, instance, this);
        if (!window_) throw std::runtime_error("Create the viewer window failed");
        viewport_ = CreateWindowExW(0, viewportClass, nullptr, WS_CHILD | WS_VISIBLE, 0, 0, 1, 1, window_, nullptr, instance, this);
        // Game hotkeys must receive VK_P/WASD rather than IME composition.
        // Settings controls keep their own default input contexts.
        ImmAssociateContext(window_, nullptr);
        ImmAssociateContext(viewport_, nullptr);
        if (!viewport_) throw std::runtime_error("Create the Direct3D viewport failed");
        for (int i = 0; i < int(toolbarButtons.size()); ++i) {
            buttons_[i] = CreateWindowExW(0, L"BUTTON", toolbarButtons[i].label, WS_VISIBLE | WS_CHILD | WS_TABSTOP | BS_OWNERDRAW,
                                           0, 0, 1, 1, window_, reinterpret_cast<HMENU>(INT_PTR(i + 1)), instance, nullptr);
            if (!buttons_[i]) throw std::runtime_error("Create viewer toolbar failed");
            SendMessageW(buttons_[i], WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        }
        createCombo(instance, Density, L"Voxel step", 80, 156);
        createCombo(instance, CameraTarget, L"Camera", 66, 125);
        createCombo(instance, TerrainStyle, L"Terrain", 65, 177);
        for (const auto* label : terrainLabels) addComboItem(TerrainStyle, label);
        SendMessageW(combo(TerrainStyle), CB_SETCURSEL, WPARAM(opts_.terrain), 0);
        for (int i = 0; i < int(voxelDensities.size()); ++i) {
            std::wostringstream label;
            label << voxelDensities[i] << L"x (" << voxelDensities[i] << L" m)";
            addComboItem(Density, label.str());
            if (voxelDensities[i] == opts_.voxelDensity) SendMessageW(combo(Density), CB_SETCURSEL, WPARAM(i), 0);
        }
        createFooter(instance);
        arrange();
        ShowWindow(window_, show);
        UpdateWindow(window_);
        renderer_ = std::make_unique<Dx12Renderer>(viewport_, opts_.warp, !opts_.captures.empty());
        if (opts_.render.cloudsEnabled && opts_.render.cloudSeaStrength>0)
            renderer_->prepareCloudWeather(opts_.terrain,opts_.cloudWeatherSeed.value_or(opts_.seed));
        renderer_->setShadowResolution(opts_.render.shadowResolution);
        showRanges_ = opts_.showRanges;
        rebuild();
    }

    int run() {
        if (opts_.flightExport.enabled) return exportFlight();
        if (opts_.alpineFlightCaptures) return captureAlpineFlight();
        if (opts_.alpineCliffCapture) return captureAlpineCliff();
        if (opts_.alpineCaptures) return captureAlpine();
        if (opts_.meadowCaptures) return captureMeadow();
        if (opts_.ecologyPickCaptures) return captureEcologyPick();
        if (opts_.ecologyCaptures) return captureEcology();
        if(opts_.cloudGrazingCaptures)return captureCloudGrazing();
        if(opts_.surfaceCaptures)return captureSurfaces();
        if(opts_.materialCaptures)return captureMaterials();
        if (opts_.shadowCaptures) return captureShadows();
        if (opts_.invokerStressCaptures) return captureInvokerStress();
        if (opts_.clipmapLoadingCaptures) return captureInvokerLoading();
        if (opts_.clipmapCaptures) return captureClipmaps();
        if (opts_.invokerCaptures) {
            const auto original = opts_.invoker;
            captureInvokerControls();
            std::ofstream report(opts_.captures / "invoker-validation.txt");
            report << "mode=" << (original.mode == InvokerCruiseMode::Area ? "area" : "great-circle")
                   << "\ncount=" << original.count << "\npatrol_radius_m=" << original.patrolRadius
                   << "\ncruise_speed_mps=" << original.cruiseSpeed << "\nreturn_speed_mps=" << original.returnSpeed
                   << "\ncontrol_speed_mps=" << original.controlSpeed
                   << "\nspeed_limits=passed\ncontrol_pauses_route=passed\nnumpad_speed_keys=passed"
                   << "\nreturn_to_frozen_route=passed\nmode_change_preserves_positions=passed"
                   << "\ncount_change_preserves_bodies=passed\ncount_10000_navigation_and_last_target=passed"
                   << "\ncount_10000_terrain_stress=not_run\nglobal_surface_placement=passed"
                   << "\ncamera_follow_keeps_cruising=passed\ncruise_while_terrain_pending=passed\nscenarios=passed\n";
            return 0;
        }
        if (opts_.cloudFlightCaptures) return captureCloudFlight();
        if (opts_.cloudSeaCaptures) return captureCloudSeas();
        if (opts_.cloudFlight) return replayCloudFlight();
        if (opts_.lodRangeCaptures) return captureLodRanges();
        if (opts_.stabilityCaptures) return captureStability();
        if (opts_.temporalCaptures) return captureTemporal();
        if (opts_.cloudCaptures) return captureClouds();
        if (opts_.stormCaptures || opts_.stormFormCaptures) return captureCloudStorm();
        if (!opts_.captures.empty()) return captureAll();
        renderer_->setFramePipelining(true);
        std::ofstream profile;
        int profileFrame = 0;
        double profileSeconds = 0;
        if (!opts_.streamProfile.empty()) {
            profile.open(opts_.streamProfile);
            profile.exceptions(std::ios::badbit | std::ios::failbit);
            profile << "frame,frame_ms,physics_ms,publication_ms,terrain_ms,status_ms,draw_ms,built_chunks,"
                       "lod0_covered,lod_update_ms,plan_ms,sample_cpu_ms,lod0_headroom_m,rolled_invoker,rolled_lod\n";
            selectCameraTarget(1);
        }
        std::vector<ClipmapWindow> profiledWindows;
        MSG message{};
        auto previous = Clock::now();
        auto lastFooterRefresh = previous;
        double accumulator = 0, streamElapsed = 0;
        while (!closed_) {
            const auto frameStart = Clock::now();
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) return int(message.wParam);
                if ((message.message == WM_KEYDOWN || (message.message == WM_SYSKEYDOWN && message.wParam == VK_F10)) &&
                    !comboOwnsKeyboard(message.hwnd) &&
                    key(message.wParam, (message.lParam & (1L << 30)) == 0)) continue;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (closed_) break;
            if (pending_) {
                const int value = std::exchange(pending_, 0);
                action(value);
            }
            if (sweepJob_) pollSweepTest();
            if (IsIconic(window_)) {
                WaitMessage();
                previous = Clock::now();
                continue;
            }
            const auto now = Clock::now();
            const double elapsed = std::clamp(std::chrono::duration<double>(now - previous).count(), 0.0, 0.1);
            previous = now;
            const auto physicsStart = Clock::now();
            if (profile.is_open()) moveInvoker(1, 0.25, elapsed, true);
            else moveControlled(elapsed);
            if (!paused_) {
                accumulator += elapsed;
                while (accumulator >= dt) {
                    tick();
                    accumulator -= dt;
                }
            }
            // The camera keeps moving while simulation is paused.
            const double physicsMs = milliseconds(physicsStart);
            const auto publishStart = Clock::now();
            double uploadMs = 0;
            const auto published = world_->pollUpdate([&] {
                const auto start = Clock::now();
                const bool ready = stagePreparedTerrain(false);
                uploadMs = milliseconds(start);
                return ready;
            });
            const double publicationMs = milliseconds(publishStart) - uploadMs;
            const auto terrainStart = Clock::now();
            if (published) applyTerrain(*published, false);
            const Camera frameCamera = camera();
            trackClipmapMotion(frameCamera.eye, elapsed);
            streamElapsed += elapsed;
            if ((streamElapsed >= dt || profile.is_open()) &&
                requestTerrainUpdate(frameCamera.eye)) {
                streamElapsed = 0;
            }
            const double terrainMs = milliseconds(terrainStart) + uploadMs;
            const auto statusStart = Clock::now();
            fps_ = fps_ * 0.94 + 0.06 / std::max(0.001, elapsed);
            if (statusStart - lastFooterRefresh >= std::chrono::milliseconds(250)) {
                updateFooter();
                lastFooterRefresh = statusStart;
            }
            const double statusMs = milliseconds(statusStart);
            updateCameraInfo(frameCamera);
            buildObjects();
            const auto drawStart = Clock::now();
            drawTerrain(frameCamera, objects_);
            if (profile.is_open()) {
                const auto& windows = world_->clipmapWindows();
                const auto point = invokers_[selected_];
                int rolledInvoker = -1, rolledLod = -1;
                double headroom = 0;
                for (std::size_t i = 0; i < windows.size(); ++i) {
                    const auto& w = windows[i];
                    if (w.invoker == selected_ && w.lod == 0) {
                        const auto gap = min(point - w.box.lo, w.box.hi - point);
                        headroom = std::min({gap.x, gap.y, gap.z});
                    }
                    if (published && windows.size() == profiledWindows.size() &&
                        length(w.box.center() - profiledWindows[i].box.center()) > 0) {
                        rolledInvoker = int(w.invoker);
                        rolledLod = w.lod;
                    }
                }
                if (published || profiledWindows.empty()) profiledWindows = windows;
                profile << profileFrame++ << ',' << milliseconds(frameStart) << ',' << physicsMs << ',' << publicationMs << ','
                        << terrainMs << ',' << statusMs << ',' << milliseconds(drawStart) << ','
                        << (published ? published->build.built : 0) << ',' << world_->hasFinestLod(invokers_[selected_]) << ','
                        << (published ? published->updateMs : 0) << ',' << (published ? published->selectMs : 0) << ','
                        << (published ? published->build.sampleMs : 0) << ',' << headroom << ',' << rolledInvoker << ',' << rolledLod << '\n';
                profileSeconds += elapsed;
                if (profileSeconds >= 8) return 0;
            }
        }
        return 0;
    }

private:
    struct VisibleBody { std::size_t index; Shape shape; std::uint32_t material; };
    struct TerrainPage { std::set<Key> chunks; std::size_t triangles{}; Box bounds{}; };
    struct PreparedTerrainPage {
        Key key;
        TerrainPage page;
        Box bounds;
        std::vector<GpuVertex> vertices;
        bool resident{};
    };
    struct ToolbarCombo { HWND label{}, field{}; int labelWidth{}, fieldWidth{}; };
    struct ModelRenderPage {
        std::weak_ptr<const ModelVoxelLod> voxels;
        ModelTransform transform;
        bool selected{};
    };

    HWND combo(int command) const { return combos_[command - Density].field; }

    void createCombo(HINSTANCE instance, int command, const wchar_t* label, int labelWidth, int fieldWidth) {
        auto& control = combos_[command - Density];
        control.labelWidth = labelWidth;
        control.fieldWidth = fieldWidth;
        control.label = CreateWindowExW(0, L"STATIC", label, WS_VISIBLE | WS_CHILD,
                                       0, 0, 1, 1, window_, nullptr, instance, nullptr);
        control.field = CreateWindowExW(0, L"COMBOBOX", nullptr,
            WS_VISIBLE | WS_CHILD | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
            0, 0, 1, 220, window_, reinterpret_cast<HMENU>(INT_PTR(command)), instance, nullptr);
        if (!control.label || !control.field) throw std::runtime_error("Create viewer dropdown failed");
        SendMessageW(control.label, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        SendMessageW(control.field, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
    }

    void addComboItem(int command, const std::wstring& text) {
        SendMessageW(combo(command), CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(text.c_str()));
    }

    bool comboOwnsKeyboard(HWND window) const {
        if (window == footerText_) return true;
        for (const auto& control : combos_)
            if (window == control.field || SendMessageW(control.field, CB_GETDROPPEDSTATE, 0, 0)) return true;
        return false;
    }

    void refreshCameraTargets() {
        SendMessageW(combo(CameraTarget), WM_SETREDRAW, FALSE, 0);
        SendMessageW(combo(CameraTarget), CB_RESETCONTENT, 0, 0);
        SendMessageW(combo(CameraTarget), CB_INITSTORAGE, opts_.invoker.count + 1,
                     LPARAM((opts_.invoker.count + 1) * 16 * sizeof(wchar_t)));
        addComboItem(CameraTarget, L"Detached");
        for (int i = 1; i <= opts_.invoker.count; ++i) addComboItem(CameraTarget, L"Invoker " + std::to_wstring(i));
        syncCameraTarget();
        SendMessageW(combo(CameraTarget), WM_SETREDRAW, TRUE, 0);
        InvalidateRect(combo(CameraTarget), nullptr, TRUE);
    }

    void syncCameraTarget() {
        SendMessageW(combo(CameraTarget), CB_SETCURSEL, controlling_ ? WPARAM(selected_ + 1) : 0, 0);
    }

    bool groundOnTerrain(Vec& position, InvokerGround& ground) const {
        return groundInvoker(position, world_->chunks, planet_.elevationRange(), ground, world_->terrainDag());
    }

    void detachInvoker() {
        if (controlling_ && manualControl_) returning_[selected_] = true;
        controlling_ = false;
        manualControl_ = false;
    }

    void selectCameraTarget(std::size_t item) {
        if (item == 0) {
            if (controlling_) {
                detachInvoker();
                surface_ = false;
            }
        } else if (item <= invokers_.size()) {
            detachInvoker();
            selected_ = item - 1;
            manualControl_ = false;
            controlling_ = true;
            freeView_ = false;
            surface_ = true;
        }
        syncCameraTarget();
    }

    void setInvokerCount(int count) {
        if (count < 1 || count > maxInvokerCount) throw std::invalid_argument("Invoker count must be from 1 to 10000");
        const auto previous = invokers_.size();
        if (count == int(previous)) return;
        if (selected_ >= std::size_t(count)) {
            if (controlling_) selectCameraTarget(0);
            selected_ = std::size_t(count - 1);
        }
        opts_.invoker.count = count;
        invokers_.resize(std::size_t(count));
        returning_.resize(std::size_t(count), 0);
        invokerRoutes_.resize(std::size_t(count));
        invokerLodSources_.resize(std::size_t(count));
        invokerGround_.resize(std::size_t(count));
        for (std::size_t i = previous; i < invokers_.size(); ++i) {
            const Vec direction = spawnDirection(i);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerGround_[i] = {};
            invokerRoutes_[i].reset(invokers_[i], int(i));
            returning_[i] = false;
            if (world_) groundOnTerrain(invokers_[i], invokerGround_[i]);
        }
        refreshCameraTargets();
    }

    void applyInvokerSettings(const InvokerSettings& settings) {
        if (!validInvokerSettings(settings)) throw std::invalid_argument("Invalid Invoker settings");
        const auto previous = opts_.invoker;
        setInvokerCount(settings.count);
        if (settings.mode != previous.mode || settings.patrolRadius != previous.patrolRadius) {
            manualControl_ = false; // Applying a new autonomous route resumes camera-follow cruise.
            for (std::size_t i = 0; i < invokers_.size(); ++i) {
                const Vec heading = invokerRoutes_[i].heading(previous);
                invokerRoutes_[i].reset(invokers_[i], int(i), heading);
                returning_[i] = false;
            }
        }
        opts_.invoker = settings;
        updateFooter();
    }

    Vec spawnDirection(std::size_t index) const {
        return opts_.terrain == TerrainPreset::Ecology ? planet_.invokerDirection(int(index), 0)
                                                      : initialInvokerDirection(index, opts_.seed);
    }

    void rebuild() {
        cameraTerrain_={};++cameraTerrainRevision_;
        if (selectedEcology_) modelStatus_.clear();
        selectedEcology_ = 0;
        ecology_.reset();
        renderer_->setEcology(nullptr);
        if (opts_.terrain == TerrainPreset::Ecology && opts_.ecologyObjects)
            ecology_ = std::make_unique<EcologyStream>(planet_, opts_.seed);
        world_.reset();
        clipmapPositions_.clear();
        clipmapForecast_ = {};
        preparedTerrain_.clear();
        terrainPages_.clear();
        residentTerrainPages_.clear();
        nextTerrainUpload_ = 0;
        simulationTime_ = 0;
        shapes_.clear();
        controlling_ = manualControl_ = false;
        cameraGround_ = {};
        returning_.assign(std::size_t(opts_.invoker.count), 0);
        invokerRoutes_.assign(std::size_t(opts_.invoker.count), InvokerRoute{});
        invokers_.resize(std::size_t(opts_.invoker.count));
        invokerLodSources_.resize(invokers_.size());
        invokerGround_.assign(invokers_.size(), InvokerGround{});
        movingInvokerCount_ = 0;
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec direction = spawnDirection(i);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerRoutes_[i].reset(invokers_[i], int(i));
        }
        refreshCameraTargets();
        world_ = std::make_unique<World>(planet_, methods[method_], opts_.morton, opts_.voxelDensity,
            [this](const Chunks& live, const Chunks& staged, const std::vector<Key>& removed) {
                prepareTerrainPages(live, staged, removed);
            }, opts_.dagEncoding, opts_.sdfThreads, opts_.ecologyObjects);
        world_->setClipmapEnabled(opts_.clipmap);
        world_->setLod0Cells(lod0Cells_);
        world_->setProgressiveStreaming(true);
        if (!modelInstances_.empty()) world_->setModelInstances(modelInstances_);
        updateTerrain(true);
        for (int i = 0; i < opts_.invoker.count; ++i) spawn(i);
        updateFooter();
        repaintButtons();
    }

    void spawn(int index) {
        if (shapes_.size() > 347) return;
        const Vec point = invokers_.at(std::size_t(index));
        const auto basis = frameAt(unit(point));
        constexpr Vec palette[] = {{0.98, 0.61, 0.27}, {0.33, 0.84, 0.95}, {0.77, 0.68, 0.99}};
        for (int i = 0; i < 9; ++i) {
            const double angle = i * 2.3999632;
            const double distance = 3 * std::sqrt(double(i));
            const Vec up = unit(point + (basis[0] * std::cos(angle) + basis[1] * std::sin(angle)) * distance);
            Shape shape = sampleShape(i % 3 + 1, up);
            const auto id = world_->physics.addBody(shape, planet_.surface(up) + up * (2.5 + 0.35 * i), up * -1.5);
            shapes_.push_back({id, shape, color(palette[i % 3], 254)});
        }
    }

    void tick(double* physicsMs = nullptr) {
        const auto physicsStart = physicsMs ? Clock::now() : Clock::time_point{};
        world_->physics.step(dt, true);
        if (physicsMs) *physicsMs += milliseconds(physicsStart);
        simulationTime_ += dt;
        movingInvokerCount_ = 0;
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            if (controlling_ && manualControl_ && i == selected_) continue;
            auto nextRoute = invokerRoutes_[i];
            if (!returning_[i]) nextRoute.advance(dt, opts_.invoker);
            const Vec route = planet_.surface(nextRoute.direction(opts_.invoker));
            const double speed = returning_[i] ? opts_.invoker.returnSpeed : opts_.invoker.cruiseSpeed;
            if (speed <= 0) continue;
            // Navigation uses the analytical surface, independently of render
            // residency. Missing LOD0 must not silently reduce the stress load.
            const auto step = advanceInvokerOnSurface(planet_, invokerLodSources_[i], route, speed * dt);
            movingInvokerCount_ += length(step.position - invokerLodSources_[i]) > 1e-9;
            invokerRoutes_[i] = nextRoute;
            invokers_[i] = step.position;
            invokerLodSources_[i] = step.position;
            groundOnTerrain(invokers_[i], invokerGround_[i]);
            if (step.arrived) returning_[i] = false;
        }
    }

    void moveControlled(double elapsed) {
        // Poll current state so held keys move smoothly and focus changes cannot
        // leave a movement key stuck.
        if ((!freeView_ && !controlling_) || GetForegroundWindow() != window_ || GetFocus() != viewport_) return;
        auto down = [](int keyCode) { return (GetAsyncKeyState(keyCode) & 0x8000) != 0; };
        const double ahead = double(down('W')) - double(down('S'));
        const double sideways = double(down('D')) - double(down('A'));
        if (controlling_) {
            moveInvoker(ahead, sideways, elapsed, down(VK_SHIFT));
        } else {
            const double vertical = double(down('E')) - double(down('Q'));
            const Vec before=flight_.position();
            flight_.move(ahead, sideways, vertical, elapsed, flightSpeed_ * (down(VK_SHIFT) ? 5 : 1));
            resolveFreeCameraMovement(before);
        }
    }

    void moveInvoker(double ahead, double sideways, double elapsed, bool faster) {
        if ((!ahead && !sideways) || elapsed <= 0) return;
        manualControl_ = true;
        returning_[selected_] = false;
        Vec& position = invokers_[selected_];
        const Vec up = unit(position), view = camera().forward;
        const Vec forward = unit(view - up * dot(view, up), frameAt(up)[0]);
        const Vec right = cross(forward, up);
        const Vec direction = unit(forward * ahead + right * sideways);
        position = moveOnPlanet(planet_, position, direction, opts_.invoker.controlSpeed * elapsed * (faster ? 3 : 1));
        invokerLodSources_[selected_] = position;
        groundOnTerrain(position, invokerGround_[selected_]);
    }

    void trackClipmapMotion(Vec cameraEye, double elapsed) {
        const std::size_t count = invokers_.size() + 1;
        clipmapForecast_.primary = controlling_ ? selected_ : count - 1;
        const auto positionAt = [&](std::size_t i) { return i < invokers_.size() ? invokerLodSources_[i] : cameraEye; };
        if (clipmapPositions_.size() != count || elapsed <= 0) {
            clipmapPositions_.resize(count);
            for (std::size_t i = 0; i < count; ++i) clipmapPositions_[i] = positionAt(i);
            clipmapForecast_.displacement.assign(count, {});
            return;
        }
        const double blend = std::min(1.0, elapsed / 0.10);
        const double lookAhead = std::clamp(0.70 + streamMs_ * 0.0015, 0.70, 30.0);
        const double jump = lodSideLength(world_->lod0Cells(), voxelDensityShift(world_->voxelDensity()));
        for (std::size_t i = 0; i < count; ++i) {
            const Vec current = positionAt(i), delta = current - clipmapPositions_[i];
            clipmapPositions_[i] = current;
            auto& forecast = clipmapForecast_.displacement[i];
            forecast = length(delta) > jump ? Vec{} : forecast * (1 - blend) + delta * (lookAhead * blend / elapsed);
        }
    }

    ClipmapForecast terrainForecast() const {
        auto forecast = clipmapForecast_;
        // All configured Invokers always request the full LOD hierarchy.
        // Attaching a camera changes the view, never source admission/quality.
        forecast.minimumLod.assign(invokers_.size() + 1, 0);
        return forecast;
    }

    bool requestTerrainUpdate(Vec eye) {
        if (world_->updatePending()) return false;
        terrainBakeCamera_ = camera();
        return world_->requestUpdate(invokerLodSources_, true, eye, true, terrainForecast());
    }

    void updateTerrain(bool force) {
        fullTerrainBuild_ = force;
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            invokerLodSources_[i] = planet_.surface(unit(invokers_[i]));
        terrainBakeCamera_ = camera();
        const auto stats = world_->update(invokerLodSources_, true, camera().eye, terrainForecast());
        fullTerrainBuild_ = false;
        finishTerrainUpdate(stats, force);
    }

    void finishTerrainUpdate(const WorldStats& stats, bool force) {
        if (force) {
            renderer_->clearTerrain();
            modelRenderPages_.clear();
        }
        stagePreparedTerrain(true);
        applyTerrain(stats, force);
    }

    void prepareTerrainPages(const Chunks& live, const Chunks& staged, const std::vector<Key>& removed) {
        std::map<Key, TerrainPage> dirty;
        const auto edit = [&](Key key) -> TerrainPage& {
            const auto page = terrainPage(key);
            const auto found = terrainPages_.find(page);
            if (found != terrainPages_.end()) return dirty.try_emplace(page, found->second).first->second;
            return dirty[page];
        };
        if (fullTerrainBuild_) dirty = terrainPages_;
        for (const auto key : removed) if (!live.at(key)->meshEmpty()) edit(key).chunks.erase(key);
        for (const auto& [key, chunk] : staged) if (!chunk->meshEmpty()) edit(key).chunks.insert(key);
        preparedTerrain_.clear();
        preparedTerrain_.reserve(dirty.size());
        for (auto& [key, page] : dirty) preparedTerrain_.push_back({key, std::move(page), {}, {}});
        if (preparedTerrain_.empty()) return;
        tbb::task_arena arena(6);
        arena.execute([&] {
            tbb::parallel_for(std::size_t{0}, preparedTerrain_.size(), [&](std::size_t index) {
                auto& prepared = preparedTerrain_[index];
                describeTerrainPage(prepared, live, staged);
                prepared.resident = needsTerrainPage(prepared.page, terrainBakeCamera_);
                if (prepared.resident) bakeTerrainPage(prepared, live, staged);
            });
        });
    }

    bool needsTerrainPage(const TerrainPage& page, const Camera& view) const {
        if (!page.triangles) return false;
        const double innerRadius = planetRadius + planet_.elevationRange().lower;
        if (!occludedByPlanet(page.bounds, view.eye, innerRadius)) return true;
        // Keep all nearby potential shadow casters, including those just over
        // the horizon. Neither frustum direction nor attach controls CPU LOD.
        const double radius = length((page.bounds.hi - page.bounds.lo) * 0.5);
        return view.settings.shadowsEnabled && length(page.bounds.center() - view.eye) - radius <
            view.settings.shadowDistanceKm * 1000 + 2 * (planet_.elevationRange().upper - planet_.elevationRange().lower);
    }

    void describeTerrainPage(PreparedTerrainPage& prepared, const Chunks& live, const Chunks& staged) const {
        const double infinity = std::numeric_limits<double>::infinity();
        prepared.bounds = {splat(infinity), splat(-infinity)};
        prepared.page.triangles = 0;
        for (Key key : prepared.page.chunks) {
            const auto candidate = staged.find(key);
            const auto& chunk = *(candidate != staged.end() ? candidate->second : live.at(key));
            prepared.page.triangles += chunk.triangleCount();
            if (chunk.meshEmpty()) continue;
            const auto box = chunk.box.expanded(splat(2 * chunk.spacing));
            prepared.bounds.lo = min(prepared.bounds.lo, box.lo);
            prepared.bounds.hi = max(prepared.bounds.hi, box.hi);
        }
        prepared.page.bounds = prepared.bounds;
    }

    void drawTerrain(const Camera& view, const std::vector<Vertex>& objects,
                     const std::filesystem::path& capture = {}, bool inspectPipeline = false) {
        Camera scene=view;
        if (view.terrain==TerrainPreset::Ecology &&
            std::abs(length(view.eye)-planetRadius)<24000) {
            if (const auto* region=planet_.alpineRegionNear(unit(view.eye),119000))
                scene.alpineRegion=AlpineAtmosphereRegion{region->up,region->across,region->along,region->phase,
                                                         region->span,region->floor,region->bend};
        }
        if (ecology_) {
            std::optional<Vec> cameraSurface;
            const auto bounds=planet_.elevationRange();
            const double height=length(view.eye)-planetRadius;
            if (height>bounds.lower-30 && height<bounds.upper+480 && planet_.sdf(view.eye)<480)
                cameraSurface = view.eye;
            if (const auto next = ecology_->update(invokerLodSources_, cameraSurface))
                renderer_->setEcology(next.get());
            if (selectedEcology_) if (const auto* snapshot = ecology_->snapshot()) {
                const auto object = std::find_if(snapshot->objects.begin(), snapshot->objects.end(),
                    [&](EcologyObject o) { return o.id == selectedEcology_; });
                if (object != snapshot->objects.end()) scene.selectedEcologyIndex = object->index;
                else {
                    selectedEcology_ = 0;
                    modelStatus_.clear();
                }
            }
        }
        // World workers only read terrainPages_/chunks. Residency changes the
        // renderer and this separate set, so camera teleport works even while
        // the next CPU generation is still building.
        if (renderer_->usingTerrainPages()) for (const auto& [key, page] : terrainPages_) {
            const bool needed = needsTerrainPage(page, view);
            const bool resident = residentTerrainPages_.count(key) != 0;
            if (needed == resident) continue;
            if (needed) {
                PreparedTerrainPage prepared{key, page, page.bounds, {}, true};
                bakeTerrainPage(prepared, world_->chunks, {});
                renderer_->setResidentTerrainPage(key, prepared.bounds, prepared.vertices);
                residentTerrainPages_.insert(key);
            } else {
                renderer_->setResidentTerrainPage(key, {}, {});
                residentTerrainPages_.erase(key);
            }
        }
        if (!modelInstances_.empty() || !modelRenderPages_.empty()) refreshModelRenderPages(view);
        if (navPreview_.empty()) {
            renderer_->draw(scene, objects, capture, inspectPipeline);
            return;
        }
        modelDrawObjects_ = objects;
        for (const auto point : navPreview_) {
            const auto up = unit(point);
            appendBox(modelDrawObjects_, {ShapeKind::Box, {0.1, 0.1, 0.08}, frameAt(up)},
                      point + up * 0.16, color({0.1, 0.95, 0.65}, 254));
        }
        renderer_->draw(scene, modelDrawObjects_, capture, inspectPipeline);
    }

    void refreshModelRenderPages(const Camera& view) {
        const auto samePose = [](const ModelTransform& a, const ModelTransform& b) {
            if (a.scale != b.scale || length(a.position - b.position) != 0) return false;
            for (int i = 0; i < 3; ++i) if (length(a.axes[i] - b.axes[i]) != 0) return false;
            return true;
        };
        std::set<InstanceId> resident;
        if (const auto* models = world_->models()) for (const auto& model : models->instances()) {
            if (model.instance.ecology) break; // Imported models precede the procedural entries.
            if (!model.voxels) continue;
            const auto delta = model.bounds.center() - view.eye;
            const double radius = length(model.bounds.hi - model.bounds.lo) / 2;
            if (length(delta) > 2000 + radius) continue;
            const auto id = model.instance.id;
            const auto& pose = model.instance.transform;
            const bool selected = id == selectedModel_;
            resident.insert(id);
            auto& page = modelRenderPages_[id];
            if (page.voxels.lock() == model.voxels && page.selected == selected && samePose(page.transform, pose)) continue;
            std::vector<GpuVertex> vertices;
            std::size_t triangles = 0;
            for (const auto& brick : model.voxels->bricks) triangles += brick.triangleCount();
            vertices.reserve(triangles * 3);
            const auto material = color(selected ? Vec{1, 0.63, 0.18} : Vec{0.56, 0.69, 0.75}, 254);
            for (const auto& brick : model.voxels->bricks) for (const auto triangle : brick.triangles()) {
                const auto [a,b,c] = triangle.vertices;
                const auto normal = pose.direction(unit(cross(b - a, c - a)));
                for (const auto local : triangle.vertices) vertices.push_back(packVertex(vertex(pose.point(local), normal, material)));
            }
            renderer_->setResidentModel(id, model.bounds, vertices);
            page = {model.voxels, pose, selected};
        }
        for (auto page = modelRenderPages_.begin(); page != modelRenderPages_.end();) {
            if (!resident.count(page->first)) {
                renderer_->setResidentModel(page->first, {}, {});
                page = modelRenderPages_.erase(page);
            } else ++page;
        }
    }

    void bakeTerrainPage(PreparedTerrainPage& prepared, const Chunks& live, const Chunks& staged) const {
        const auto chunkAt = [&](Key key) -> const Chunk& {
            const auto candidate = staged.find(key);
            return *(candidate != staged.end() ? candidate->second : live.at(key));
        };
        auto& page = prepared.page;
        page.triangles = 0;
        for (const auto key : page.chunks) page.triangles += chunkAt(key).triangleCount();
        if (!page.triangles) return;
        const double infinity = std::numeric_limits<double>::infinity();
        prepared.bounds = {splat(infinity), splat(-infinity)};
        prepared.vertices.reserve(page.triangles * 3);
        const bool classic = planet_.preset() == TerrainPreset::Classic;
        const bool ecology = planet_.preset() == TerrainPreset::Ecology;
        const double geologyHalfRange = planet_.preset() == TerrainPreset::Mars ? 4700 : 4500;
        struct CachedVertex { const Chunk* chunk{}; Vec position; GpuVertex vertex; };
        std::array<CachedVertex, 256> cache{};
        std::vector<GpuVertex> indexedVertices;
        for (const auto key : page.chunks) {
            const Chunk& chunk = chunkAt(key);
            const double t = std::clamp((chunk.spacing - 400.0) / 1200.0, 0.0, 1.0);
            const double reliefDetail = 1 - t * t * (3 - 2 * t);
            const auto bakeVertex = [&](Vec point) {
                prepared.bounds.lo = min(prepared.bounds.lo, point);
                prepared.bounds.hi = max(prepared.bounds.hi, point);
                const Vec up = unit(point);
                Vec normal = up;
                double elevation = 0, craterMaterial = 0;
                if (reliefDetail > 0 || !classic) {
                    const auto sample = planet_.sampleSurface(up, chunk.spacing, reliefDetail > 0);
                    if (reliefDetail > 0) normal = unit(up + (sample.normal - up) * reliefDetail, up);
                    elevation = classic ? sample.elevation * reliefDetail : sample.elevation;
                    craterMaterial = sample.craterMaterial;
                }
                if (ecology) {
                    const auto weather = planet_.climate(up, elevation);
                    return packVertex(vertex(point, normal,
                        color({(weather.temperature + 25) / 55, weather.moisture, weather.rock}, chunk.lod)));
                }
                const double height = std::clamp(classic ? (elevation + 660) / 850 :
                    (elevation + geologyHalfRange) / (2 * geologyHalfRange), 0.0, 1.0);
                const double rock = std::clamp(2.4 * (1 - dot(normal, up)), 0.0, 1.0);
                return packVertex(vertex(point, normal, color({height, rock, craterMaterial}, chunk.lod)));
            };
            if (const auto& mesh = chunk.indexedMesh) {
                // CPU meshes have already deduplicated exact vertices. Bake
                // geology and normals once before expanding the upload stream.
                indexedVertices.clear();
                indexedVertices.reserve(mesh->vertexCount());
                for (std::size_t i = 0; i < mesh->vertexCount(); ++i)
                    indexedVertices.push_back(bakeVertex(mesh->vertexAt(i, chunk.box.lo, chunk.spacing)));
                for (std::size_t i = 0; i < mesh->triangleCount(); ++i) for (auto index : mesh->triangleIndices(i))
                    prepared.vertices.push_back(indexedVertices[index]);
                continue;
            }
            for (const auto& triangle : chunk.triangles()) for (const Vec point : triangle.vertices) {
                std::uint64_t bits[3];
                static_assert(sizeof(point) == sizeof(bits));
                std::memcpy(bits, &point, sizeof(bits));
                const auto hash = bits[0] * 0x9e3779b97f4a7c15ULL ^ bits[1] * 0xbf58476d1ce4e5b9ULL ^
                                  bits[2] * 0x94d049bb133111ebULL;
                auto& cached = cache[(hash ^ (hash >> 32)) & (cache.size() - 1)];
                if (cached.chunk == &chunk && cached.position.x == point.x && cached.position.y == point.y &&
                    cached.position.z == point.z) {
                    prepared.vertices.push_back(cached.vertex);
                    continue;
                }
                cached = {&chunk, point, bakeVertex(point)};
                prepared.vertices.push_back(cached.vertex);
            }
        }
    }

    bool stagePreparedTerrain(bool immediate) {
        constexpr std::size_t uploadBytesPerFrame = 8 * 1024 * 1024;
        const auto start = Clock::now();
        std::size_t bytes = 0, pages = 0;
        while (nextTerrainUpload_ < preparedTerrain_.size()) {
            auto& prepared = preparedTerrain_[nextTerrainUpload_];
            // Pages behind the horizon have no vertex copy. Removals are
            // handled at publication instead of consuming the copy budget.
            if (prepared.vertices.empty()) {
                ++nextTerrainUpload_;
                continue;
            }
            const auto size = prepared.vertices.size() * sizeof(GpuVertex);
            if (!immediate && pages && (bytes + size > uploadBytesPerFrame || pages >= 64 || milliseconds(start) >= 1.5))
                return false;
            renderer_->stageTerrainPage(prepared.key, prepared.bounds, prepared.vertices);
            std::vector<GpuVertex>().swap(prepared.vertices);
            bytes += size;
            ++pages;
            ++nextTerrainUpload_;
        }
        return immediate || (renderer_->terrainUploadsReady() && !renderer_->terrainTransitionActive());
    }

    void applyTerrain(const WorldStats& stats, bool force) {
        ++cameraTerrainRevision_;
        std::vector<Key> removals;
        for (const auto& prepared : preparedTerrain_) if (!prepared.resident && residentTerrainPages_.count(prepared.key))
            removals.push_back(prepared.key);
        const auto view=camera();
        const bool smooth=!force && planet_.preset()==TerrainPreset::Ecology &&
                          length(view.eye)<planetRadius+26000 && planet_.alpineRegionNear(unit(view.eye),95000);
        renderer_->publishTerrainPages(removals,smooth);
        if (force) {
            terrainPages_.clear();
            residentTerrainPages_.clear();
            triangles_ = 0;
        }
        for (auto& prepared : preparedTerrain_) {
            if (prepared.resident) residentTerrainPages_.insert(prepared.key);
            else residentTerrainPages_.erase(prepared.key);
            const auto prior = terrainPages_.find(prepared.key);
            if (prior != terrainPages_.end()) {
                triangles_ -= prior->second.triangles;
                terrainPages_.erase(prior);
            }
            triangles_ += prepared.page.triangles;
            if (!prepared.page.chunks.empty()) terrainPages_.emplace(prepared.key, std::move(prepared.page));
        }
        preparedTerrain_.clear();
        nextTerrainUpload_ = 0;
        if (force || stats.windowVisits != 0 || stats.build.built != 0 || stats.build.removed != 0) {
            streamMs_ = stats.updateMs;
            streamBuilt_ = stats.build.built;
        }
        if (stats.sdfWorkerPeak) lastSdfWorkerPeak_ = stats.sdfWorkerPeak;
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            groundOnTerrain(invokers_[i], invokerGround_[i]);
        }
        constrainFreeCamera();
        if (showRanges_ && (force || stats.windowsChanged)) refreshRanges();
    }

    void refreshRanges() {
        std::vector<Vertex> lines;
        if (showRanges_) {
            const double intensity = world_->clipmapEnabled() ? 1.0 : 0.22;
            const auto appendBox = [&](Box box, int lod) {
                const auto tint = color(lodColor(lod) * intensity, 255);
                for (int i = 0; i < 8; ++i) for (int axis = 0; axis < 3; ++axis) {
                    if (i & (1 << axis)) continue;
                    const Vec a{(i & 1) ? box.hi.x : box.lo.x, (i & 2) ? box.hi.y : box.lo.y,
                                (i & 4) ? box.hi.z : box.lo.z};
                    Vec b = a;
                    b[axis] = box.hi[axis];
                    lines.push_back(vertex(a, {0, 0, 1}, tint));
                    lines.push_back(vertex(b, {0, 0, 1}, tint));
                }
            };
            if (world_->clipmapEnabled()) {
                for (const auto& w : world_->clipmapWindows()) appendBox(w.box, w.lod);
            } else {
                const auto counts = world_->lodCounts();
                if (counts[rangeDebugLod_] == 0) {
                    const auto first = std::find_if(counts.begin(), counts.end(), [](int count) { return count > 0; });
                    rangeDebugLod_ = first == counts.end() ? 0 : int(first - counts.begin());
                }
                for (const auto& [key, chunk] : world_->chunks)
                    if (chunk->lod == rangeDebugLod_) appendBox(chunk->box, chunk->lod);
            }
        }
        if (sweepComparison_) appendSweepOverlay(lines, *sweepComparison_, camera());
        renderer_->setClipmapLines(lines);
    }

    // ---- sweep test / sweep stress ----------------------------------------
    // The same cast list is issued on the mesh backend and on one field backend.
    // The comparison runs off the render thread; once it reports back the overlay
    // shows exactly one cast (worst contact gap first) and the Sweep footer page
    // carries the tallies and the per-cast readout.

    // Start pose is a muted steel path with end markers, the mesh answer is orange
    // and the active backend's answer is cyan, each as a marker plus a floating
    // world-coordinate label.
    void appendSweepOverlay(std::vector<Vertex>& lines, const SweepComparison& comparison,
                            const Camera& view) const {
        if (sweepRanked_.empty()) return;
        const SweepCastSample& cast = comparison.casts[focusedSweepCast()];
        const double marker = std::max(1.0, 1.4 * comparison.density);
        const auto startTint = color({0.42, 0.50, 0.66}, 255);
        const auto meshTint = color({1.0, 0.55, 0.12}, 255);
        const auto fieldTint = color({0.15, 0.85, 1.0}, 255);
        const Vec right = unit(view.right), up = unit(view.up);
        appendLine(lines, cast.from, cast.to, color({0.88, 0.90, 0.95}, 255));
        appendContactMarker(lines, cast.from, marker, startTint, {});
        const double labelHeight = std::max(0.6, 0.030 * length(cast.to - cast.from));
        std::wostringstream text;
        text << std::fixed << std::setprecision(0);
        if (cast.mesh.state == Hit::State::Contact) {
            appendContactMarker(lines, cast.mesh.position, marker, meshTint, cast.mesh.normal);
            text.str(L"");
            text << cast.mesh.position.x << L" " << cast.mesh.position.y << L" " << cast.mesh.position.z;
            appendNumberLabel(lines, cast.mesh.position, text.str(), labelHeight, right, up, meshTint);
        }
        if (cast.field.state == Hit::State::Contact) {
            appendContactMarker(lines, cast.field.position, marker, fieldTint, cast.field.normal);
            text.str(L"");
            text << cast.field.position.x << L" " << cast.field.position.y << L" " << cast.field.position.z;
            appendNumberLabel(lines, cast.field.position + up * (labelHeight * 2.4), text.str(), labelHeight, right,
                              up, fieldTint);
        }
        if (cast.mesh.state == Hit::State::Contact && cast.field.state == Hit::State::Contact)
            appendLine(lines, cast.mesh.position, cast.field.position, color({1.0, 0.90, 0.20}, 255));
    }

    static void appendContactMarker(std::vector<Vertex>& lines, Vec point, double size, std::uint32_t material,
                                    Vec normal) {
        for (Vec axis : frameAt(unit(point))) appendLine(lines, point - axis * size, point + axis * size, material);
        if (length(normal) > 1e-9) appendLine(lines, point, point + normal * (size * 2.5), material);
    }

    // One comparison runs at a time, off the render thread; the frame loop joins it
    // and installs the overlay as soon as it reports back.
    void startSweepTest(bool stress = false) {
        if (sweepJob_) return;
        sweepStressMode_ = stress;
        const int method = method_;
        // Mesh has no field reference, so the button always compares against one:
        // with Mesh selected the reference pair becomes Grid vs Mesh.
        const Method other = method == 0 ? Method::Grid : static_cast<Method>(method);
        // Both buttons run the reference benchmark instead of mirroring the viewer's
        // live settings, so the frontend and the command line measure the same thing:
        //   voxel_world.exe --sweep-test --terrain mars --voxel-density 0.0625
        //                   --invokers 32 --shapes-per-invoker 2 --frames 1 --lod0-range 64
        // (with the 3D Clipmap switch off the pair becomes --global --voxel-density 1
        // --lod0-range 32, see below.)
        // --sweep-stress only swaps in the capsule boundary scenarios; the numbers are
        // the same. The streaming layout follows the viewer's own 3D Clipmap switch, so
        // pressing G/S compares the layout that is currently on screen; everything else
        // (seed, Morton order, LOD0 range) follows the viewer too.
        // The LOD0 range is capped so the adaptive backends stay inside a sane memory
        // and time budget while the live world is still resident; both sides of the
        // comparison share the cap, so the ratio is unaffected.
        SweepRunSettings settings;
        settings.seed = opts_.seed;
        settings.terrain = TerrainPreset::Mars;
        // 6.25 cm voxels are affordable in the clipmap layout (each invoker owns a
        // short window stack) but not in the global adaptive layout, where the whole
        // planet is one tree: chunk count grows with 1/spacing^2, so 16x finer voxels
        // cost ~256x the 1 m run's few hundred MiB (measured: 0.5 m / 64 cells already
        // takes 2.6 GiB and 86 s for one backend). The global pass therefore runs at
        // 1 m with 32-cell LOD0 windows, and both the footer and the report say so.
        settings.global = true;
        settings.density = 0.0625;
        settings.lod0Cells = lod0Cells_;
        settings.morton = false;
        settings.invokers = 16;
        settings.shapesPerInvoker = 2;
        settings.frames = 1;
        settings.warmup = 6;  // CLI default; the listed options cover the rest
        // Six frames at 1.5 m/frame is 9 m, negligible against the LOD0 window, so the
        // job streams on the same cadence as the CLI instead of every frame.
        settings.streamEvery = 6;
        const auto placement = stress ? SweepPlacement::CapsuleStress : SweepPlacement::Standard;
        sweepComparison_.reset();
        sweepRanked_.clear();
        sweepFocus_ = 0;
        sweepReport_.clear();
        refreshRanges();
        auto job = std::make_shared<SweepJob>();
        job->thread = std::thread([job, other, settings, placement] {
            try {
                auto comparison = compareSweepToMesh(settings, other, true, placement);
                std::lock_guard<std::mutex> lock(job->mutex);
                job->result = std::move(comparison);
            } catch (const std::exception& error) {
                std::lock_guard<std::mutex> lock(job->mutex);
                job->error = error.what();
            }
            std::lock_guard<std::mutex> lock(job->mutex);
            job->finished = true;
        });
        sweepJob_ = std::move(job);
        updateFooter();
    }

    void pollSweepTest() {
        if (!sweepJob_) return;
        {
            std::lock_guard<std::mutex> lock(sweepJob_->mutex);
            if (!sweepJob_->finished) return;
        }
        if (sweepJob_->thread.joinable()) sweepJob_->thread.join();
        std::optional<SweepComparison> comparison;
        std::string error;
        {
            std::lock_guard<std::mutex> lock(sweepJob_->mutex);
            comparison = std::move(sweepJob_->result);
            error = sweepJob_->error;
        }
        sweepJob_.reset();
        if (!comparison) {
            MessageBoxA(window_, error.empty() ? "Sweep comparison failed" : error.c_str(), "Sweep test",
                        MB_OK | MB_ICONERROR);
            updateFooter();
            return;
        }
        sweepReport_ = writeSweepReport(*comparison);
        sweepComparison_ = std::move(comparison);
        rankSweepCasts();
        focusSweepCast();       // jump straight to the largest contact-point gap
        reportSweepSummary(*sweepComparison_);
        updateFooter();
        selectFooterPage(FooterSweep);
        SetFocus(viewport_);
    }

    static const wchar_t* sweepStateText(Hit::State state) {
        return state == Hit::State::Contact ? L"hit"
               : state == Hit::State::Unresolved ? L"unresolved" : L"miss";
    }

    // Where the backend's contact sits against the mesh surface: EA stopped short
    // and floats above, PT pushed through, OK agrees within the slack.
    static const wchar_t* sweepVerdict(const SweepCastSample& cast, double tolerance) {
        if (cast.mesh.state != Hit::State::Contact || cast.field.state != Hit::State::Contact) return L"--";
        const double normal = length(cast.mesh.normal);
        if (normal < 1e-9) return L"OK";
        const double gap = dot(cast.field.position - cast.mesh.position, cast.mesh.normal / normal);
        if (std::abs(gap) <= tolerance) return L"OK";
        return gap > 0 ? L"EA" : L"PT";
    }

    // Pairs of casts are ranked by the distance between the two contact points,
    // largest first; the arrow keys walk down that list. Unpaired casts (mismatch /
    // unresolved) land at the tail so browsing covers every result.
    void rankSweepCasts() {
        sweepRanked_.clear();
        sweepFocus_ = 0;
        if (!sweepComparison_) return;
        const auto& casts = sweepComparison_->casts;
        const auto gap = [](const SweepCastSample& cast) { return length(cast.field.position - cast.mesh.position); };
        std::vector<std::size_t> paired, rest;
        for (std::size_t i = 0; i < casts.size(); ++i) {
            const auto& cast = casts[i];
            (cast.mesh.state == Hit::State::Contact && cast.field.state == Hit::State::Contact ? paired : rest)
                .push_back(i);
        }
        std::sort(paired.begin(), paired.end(), [&](std::size_t a, std::size_t b) {
            return gap(casts[a]) > gap(casts[b]);
        });
        sweepRanked_ = paired;
        sweepRanked_.insert(sweepRanked_.end(), rest.begin(), rest.end());
    }

    std::size_t focusedSweepCast() const {
        if (sweepRanked_.empty()) return 0;
        return sweepRanked_[std::min(sweepFocus_, sweepRanked_.size() - 1)];
    }

    // Frame the focused cast from a few metres away, looking at the midpoint of the
    // two contact points, and switch to the free camera so the overlay is readable.
    void focusSweepCast() {
        if (!sweepComparison_ || sweepRanked_.empty()) return;
        const SweepCastSample& cast = sweepComparison_->casts[focusedSweepCast()];
        const bool paired = cast.mesh.state == Hit::State::Contact && cast.field.state == Hit::State::Contact;
        const Vec point = paired ? (cast.mesh.position + cast.field.position) * 0.5
                                 : cast.from + (cast.to - cast.from) * 0.5;
        const Vec up = unit(point);
        const Vec axis = unit(cross(up, cast.shape.axes[0]));
        const double span = std::max(6.0, length(cast.to - cast.from));
        const double distance = std::clamp(span * 0.35, 3.0, 40.0);
        const Vec eye = point + up * (distance * 0.5) + axis * (distance * 0.8);
        detachInvoker();
        freeView_ = true;
        flight_.reset(eye, unit(point - eye), up);
        flightSpeed_ = std::clamp(distance * 2, 20.0, 400.0);
        constrainFreeCamera();
        refreshRanges();
        updateFooter();
    }

    void stepSweepFocus(int delta) {
        if (!sweepComparison_ || sweepRanked_.empty()) return;
        const long count = long(sweepRanked_.size());
        sweepFocus_ = std::size_t(((long(sweepFocus_) + delta) % count + count) % count);
        focusSweepCast();
    }

    // Every cast of the comparison goes to CSV, so the per-cast contact distance can
    // be inspected offline next to the drawn overlay.
    std::filesystem::path writeSweepReport(const SweepComparison& comparison) const {
        const bool stress = comparison.placement == SweepPlacement::CapsuleStress;
        const std::string prefix = stress ? "sweep-stress-" : "sweep-test-";
        // The stress report gets its own directory so it does not mix with the
        // per-run test CSVs; the name stays terrain-neutral because the sweep
        // defaults moved from volcanic to Mars.
        std::filesystem::path directory;
        if (stress) {
            directory = std::filesystem::path("results") / "sweep-stress";
            std::error_code ignored;
            std::filesystem::create_directories(directory, ignored);
        }
        // The layout belongs in the name: the same backend measured with the 3D
        // Clipmap switch on and off is two different runs, and the CLI benchmark
        // already writes -clipmap/-global, so the viewer matches it.
        const std::filesystem::path path =
            directory / (prefix + std::string(name(comparison.other)) + (comparison.global ? "-global" : "-clipmap") +
                         ".csv");
        std::ofstream file(path, std::ios::trunc);
        if (!file) return {};
        writeSweepCsv(comparison, file);
        return path;
    }

    // Memory is reported in the memory benchmark's terms: voxel storage is payloads
    // plus the shared palette (or the HashDAG index), then the per-LOD chunk
    // histogram, the render triangles the backend drew and the collision triangles its
    // physics holds, and both triangle budgets summed.
    static std::wstring storageLine(const wchar_t* label, const SweepStorage& storage) {
        std::wostringstream line;
        line << std::fixed << std::setprecision(2) << L"storage " << label << L": voxel "
             << double(storage.voxelBytes()) / 1048576.0 << L" MiB (chunk " << double(storage.chunkFieldBytes) / 1048576.0
             << L" + shared " << double(storage.sharedFieldBytes) / 1048576.0 << L" + dag "
             << double(storage.dagIndexBytes) / 1048576.0 << L"), rows " << double(storage.rowBytes) / 1048576.0
             << L" MiB\r\n  chunks " << storage.chunks << L" by LOD:";
        // Only levels that hold chunks, so the per-LOD line stays readable.
        int lastLod = 0;
        for (int lod = 0; lod < lodCount; ++lod)
            if (storage.lodChunks[std::size_t(lod)] > 0) lastLod = lod;
        for (int lod = 0; lod <= lastLod; ++lod)
            line << L' ' << lod << L'=' << storage.lodChunks[std::size_t(lod)];
        line << L"\r\n  render triangles " << double(storage.renderTriangleBytes()) / 1048576.0 << L" MiB / "
             << storage.triangles << L" tris, collision " << double(storage.collisionTriangleBytes()) / 1048576.0
             << L" MiB, render + collision " << double(storage.geometryBytes()) / 1048576.0 << L" MiB\r\n"
             << L"  all " << double(storage.allBytes()) / 1048576.0
             << L" MiB (voxel + rows + render + collision)\r\n";
        return line.str();
    }

    void reportSweepSummary(const SweepComparison& comparison) const {
        std::ostringstream text;
        text << std::fixed << std::setprecision(3) << name(comparison.other) << " vs mesh [sweep"
             << (comparison.placement == SweepPlacement::CapsuleStress ? ", capsule stress]" : "]") << "\n"
             << comparison.invokers << " invokers x " << comparison.castsPerFrame / std::max(1, comparison.invokers)
             << " casts x " << comparison.frames << " frames, terrain refreshed every " << comparison.streamEvery
             << " frames (" << comparison.terrainUpdates << " updates) = " << comparison.casts.size()
             << " casts, terrain " << name(comparison.terrain) << ", spacing " << comparison.density << " m, layout "
             << sweepLayoutName(comparison.global) << "\n"
             << "build: mesh " << comparison.meshBuildMs << " ms, " << name(comparison.other) << ' '
             << comparison.otherBuildMs << " ms\n"
             << "build phases mesh: sample " << comparison.meshStats.build.sampleMs << " ms, storage "
             << comparison.meshStats.build.storageMs << " ms, mesh " << comparison.meshStats.build.meshMs
             << " ms, physics " << comparison.meshStats.physicsLoadMs << " ms (worker sums)\n"
             << "build phases " << name(comparison.other) << ": sample "
             << comparison.otherStats.build.sampleMs << " ms, storage " << comparison.otherStats.build.storageMs
             << " ms, mesh " << comparison.otherStats.build.meshMs << " ms, physics "
             << comparison.otherStats.physicsLoadMs << " ms (worker sums)\n"
             << "streaming build+prepare: mesh " << comparison.meshBuildPrepareCalls << " calls, total "
             << comparison.meshBuildPrepareMs << " ms, mean "
             << (comparison.meshBuildPrepareCalls > 0 ? comparison.meshBuildPrepareMs / comparison.meshBuildPrepareCalls : 0.0)
             << " ms/call; " << name(comparison.other) << ' ' << comparison.otherBuildPrepareCalls
             << " calls, total " << comparison.otherBuildPrepareMs << " ms, mean "
             << (comparison.otherBuildPrepareCalls > 0 ? comparison.otherBuildPrepareMs / comparison.otherBuildPrepareCalls : 0.0)
             << " ms/call\n"
             << "voxel storage mesh " << double(comparison.meshStorage.voxelBytes()) / 1048576.0 << " MiB (chunk "
             << double(comparison.meshStorage.chunkFieldBytes) / 1048576.0 << " + shared "
             << double(comparison.meshStorage.sharedFieldBytes) / 1048576.0 << " + dag "
             << double(comparison.meshStorage.dagIndexBytes) / 1048576.0 << ") / " << name(comparison.other) << ' '
             << double(comparison.otherStorage.voxelBytes()) / 1048576.0 << " MiB (chunk "
             << double(comparison.otherStorage.chunkFieldBytes) / 1048576.0 << " + shared "
             << double(comparison.otherStorage.sharedFieldBytes) / 1048576.0 << " + dag "
             << double(comparison.otherStorage.dagIndexBytes) / 1048576.0 << "), rows "
             << double(comparison.meshStorage.rowBytes) / 1048576.0 << " / "
             << double(comparison.otherStorage.rowBytes) / 1048576.0 << " MiB\n"
             << "render triangles mesh " << double(comparison.meshStorage.renderTriangleBytes()) / 1048576.0
             << " MiB / " << name(comparison.other) << ' '
             << double(comparison.otherStorage.renderTriangleBytes()) / 1048576.0 << " MiB, collision "
             << double(comparison.meshStorage.collisionTriangleBytes()) / 1048576.0 << " / "
             << double(comparison.otherStorage.collisionTriangleBytes()) / 1048576.0 << " MiB, render+collision "
             << double(comparison.meshStorage.geometryBytes()) / 1048576.0 << " / "
             << double(comparison.otherStorage.geometryBytes()) / 1048576.0 << " MiB\n"
             << "all mesh " << double(comparison.meshStorage.allBytes()) / 1048576.0 << " MiB / "
             << name(comparison.other) << ' ' << double(comparison.otherStorage.allBytes()) / 1048576.0
             << " MiB (voxel + rows + render + collision)\n"
             << "chunks by LOD mesh:";
        const auto histogram = [&](const SweepStorage& storage) {
            int lastLod = 0;
            for (int lod = 0; lod < lodCount; ++lod)
                if (storage.lodChunks[std::size_t(lod)] > 0) lastLod = lod;
            std::ostringstream line;
            for (int lod = 0; lod <= lastLod; ++lod) line << ' ' << lod << '=' << storage.lodChunks[std::size_t(lod)];
            return line.str();
        };
        text << histogram(comparison.meshStorage);
        text << "\nchunks by LOD " << name(comparison.other) << ':';
        text << histogram(comparison.otherStorage);
        text << '\n'
             << "timing: mesh " << comparison.meshMicroseconds / 1000 << " ms, " << name(comparison.other) << ' '
             << comparison.otherMicroseconds / 1000 << " ms, ratio "
             << (comparison.meshMicroseconds > 0 ? comparison.otherMicroseconds / comparison.meshMicroseconds : 0.0)
             << "x\n"
             << "states mesh " << comparison.meshContact << '/' << comparison.meshMiss << '/'
             << comparison.meshUnresolved << ", " << name(comparison.other) << ' ' << comparison.otherContact << '/'
             << comparison.otherMiss << '/' << comparison.otherUnresolved << " (contact/miss/unresolved)\n"
             << "mismatches " << comparison.mismatch << ", unresolved " << comparison.refusal << ", paired "
             << comparison.paired << '\n'
             << "contact point distance: mean " << comparison.meanPointDistance << " m, p95 "
             << comparison.p95PointDistance << " m, max " << comparison.maxPointDistance << " m\n";
        if (!sweepReport_.empty()) text << "csv: " << sweepReport_.string() << '\n';
        MessageBoxA(window_, text.str().c_str(), "Sweep test", MB_OK | MB_ICONINFORMATION);
    }

    // The Sweep footer page: pass header with the inspected cast, the geometry of
    // that cast (start, mesh answer M, backend answer S), the aggregate verdict over
    // every cast and the keyboard/mouse help for this mode.
    void appendSweepPage(std::wostream& out) const {
        if (sweepJob_) {
            out << L"Sweep comparison running" << (sweepStressMode_ ? L" (capsule stress)" : L"")
                << L"\r\nThe background job builds its own worlds; the result installs here when it finishes.";
            return;
        }
        if (!sweepComparison_) {
            out << L"No sweep comparison yet.\r\n"
                << L"G: sweep test (capsules ahead + towards the centre vs mesh)\r\n"
                << L"S: sweep stress (big tilted capsules, three boundary scenarios)\r\n"
                << L"Defaults: Mars craters, 0.0625 m voxels, 32 invokers, 2 shapes, 1 frame\r\n"
                << L"Layout follows the 3D Clipmap switch: on = 0.0625 m / LOD0 64, off = global 1 m / LOD0 32\r\n"
                << L"1-8: switch backend and revalidate\r\n"
                << L"Left/Right: step through casts (contact gap descending, then unpaired)\r\n"
                << L"Each run also writes a per-cast CSV (sweep-test-<backend>-<clipmap|global>.csv in the working\r\n"
                << L"directory, stress runs under results\\sweep-stress\\).";
            return;
        }
        static constexpr const wchar_t* shapeNames[] = {L"sphere", L"capsule", L"box"};
        const auto& sweep = *sweepComparison_;
        const auto& casts = sweep.casts;
        const double tol = 0.75 * sweep.density;
        double sumToi = 0, maxGap = 0, sumGap = 0;
        int toiCount = 0, early = 0, penetrating = 0, exact = 0, init = 0;
        for (const auto& cast : casts) {
            if (cast.mesh.initial || cast.field.initial) ++init;
            if (cast.mesh.state != Hit::State::Contact || cast.field.state != Hit::State::Contact) continue;
            const double toi = std::abs(cast.mesh.fraction - cast.field.fraction) * length(cast.to - cast.from);
            const double gap = length(cast.field.position - cast.mesh.position);
            sumToi += toi;
            maxGap = std::max(maxGap, gap);
            sumGap += gap;
            ++toiCount;
            const auto verdict = sweepVerdict(cast, tol);
            if (verdict[0] == L'E') ++early;
            else if (verdict[0] == L'P') ++penetrating;
            else ++exact;
        }
        const double meanToi = toiCount ? sumToi / toiCount : 0.0;

        out << methodLabels[int(sweep.other)] << L" vs mesh";
        if (sweep.placement == SweepPlacement::CapsuleStress) out << L" [capsule stress]";
        out << L" | " << terrainLabels[int(sweep.terrain)] << L" | layout " << sweepLayoutName(sweep.global);
        out << L" | " << sweep.frames << L" frames x " << sweep.castsPerFrame / std::max(1, sweep.invokers)
            << L" casts = " << int(casts.size()) << L" casts, terrain refreshed every " << sweep.streamEvery
            << L" frames (" << sweep.terrainUpdates << L" updates) | spacing " << std::fixed << std::setprecision(3)
            << sweep.density << L" m\r\n";
        out << L"build: mesh " << sweep.meshBuildMs << L" ms, " << name(sweep.other) << L' ' << sweep.otherBuildMs
            << L" ms | timing: mesh " << sweep.meshMicroseconds / 1000 << L" ms, " << name(sweep.other) << L' '
            << sweep.otherMicroseconds / 1000 << L" ms, ratio "
            << (sweep.meshMicroseconds > 0 ? sweep.otherMicroseconds / sweep.meshMicroseconds : 0.0) << L"x\r\n";
        out << L"states mesh " << sweep.meshContact << L"/" << sweep.meshMiss << L"/" << sweep.meshUnresolved
            << L", " << name(sweep.other) << L' ' << sweep.otherContact << L"/" << sweep.otherMiss << L"/"
            << sweep.otherUnresolved << L" (contact/miss/unresolved) | mismatches " << sweep.mismatch
            << L", unresolved " << sweep.refusal << L", paired " << sweep.paired << L"\r\n";
        out << L"contact point gap: mean " << sweep.meanPointDistance << L" m, p95 " << sweep.p95PointDistance
            << L" m, max " << sweep.maxPointDistance << L" m, TOI p95 " << sweep.p95PathDistance << L" m\r\n"
            << storageLine(L"mesh", sweep.meshStorage) << storageLine(methodLabels[int(sweep.other)], sweep.otherStorage);

        if (sweepRanked_.empty()) {
            out << L"\r\nnone of the casts could be paired | all " << int(casts.size()) << L" misses\r\n";
        } else {
            const auto& cast = casts[focusedSweepCast()];
            const int perInvoker = std::max(1, sweep.shapesPerInvoker);
            const double span = length(cast.to - cast.from);
            out << L"\r\ncast " << sweepFocus_ + 1 << L"/" << sweepRanked_.size() << L" (frame " << cast.frame
                << L", invoker " << cast.index / perInvoker + 1 << L", shape " << cast.index % perInvoker + 1 << L", "
                << shapeNames[int(cast.shape.kind)] << L")";
            if (cast.scenario >= 0) out << L" | scenario " << sweepScenarioNames[cast.scenario];
            out << L"\r\nstart (" << std::fixed << std::setprecision(0) << cast.from.x << L' ' << cast.from.y << L' '
                << cast.from.z << L") length " << span << L" m";
            if (cast.mesh.state == Hit::State::Contact)
                out << L"\r\nM (" << cast.mesh.position.x << L' ' << cast.mesh.position.y << L' ' << cast.mesh.position.z
                    << L") toi " << std::setprecision(3) << cast.mesh.fraction * span << L" m";
            else out << L"\r\nM " << sweepStateText(cast.mesh.state);
            if (cast.field.state == Hit::State::Contact)
                out << L"\r\nS (" << std::setprecision(0) << cast.field.position.x << L' ' << cast.field.position.y << L' '
                    << cast.field.position.z << L") toi " << std::setprecision(3) << cast.field.fraction * span << L" m";
            else out << L"\r\nS " << sweepStateText(cast.field.state);
            if (cast.mesh.state == Hit::State::Contact && cast.field.state == Hit::State::Contact)
                out << L"\r\ngap " << length(cast.field.position - cast.mesh.position) << L" m, toi difference "
                    << std::abs(cast.mesh.fraction - cast.field.fraction) * span << L" m | " << sweepVerdict(cast, tol);
            else
                out << L"\r\nunpaired cast | " << sweepStateText(cast.mesh.state) << L" / "
                    << sweepStateText(cast.field.state);
            out << L"\r\nall " << int(casts.size()) << L" | worst gap " << maxGap << L" m | mean gap/path "
                << sumGap / std::max(1, toiCount) << L"/" << meanToi << L" m | EA " << early << L" PT " << penetrating
                << L" OK " << exact << L" init " << init;
        }
        out << L"\r\n\r\nLeft/Right: step through casts | 1-8: switch backend and revalidate | G/S: rerun";
        if (!sweepReport_.empty()) out << L"\r\ncsv: " << sweepReport_.wstring();
    }

    // Solid poses for the inspected sweep cast: start pose muted steel, the mesh
    // answer orange, the active backend's answer cyan. Real geometry, so the poses
    // read as volumes instead of wireframe outlines.
    //
    // Hit::position is the *surface* point where the shape touches the terrain, not
    // its centre, so the centre is lifted by the shape's support radius along the
    // reported normal before the volume is drawn.
    void appendSweepSolids() {
        if (!sweepComparison_ || sweepRanked_.empty()) return;
        const SweepCastSample& cast = sweepComparison_->casts[focusedSweepCast()];
        const auto add = [&](Vec center, Vec tint) {
            if (cast.shape.kind == ShapeKind::Box) appendBox(objects_, cast.shape, center, color(tint, 254));
            else appendRound(objects_, cast.shape, center, color(tint, 253));
        };
        const auto resting = [&](const Hit& hit) {
            const double normal = length(hit.normal);
            const Vec outward = normal > 1e-9 ? hit.normal / normal : unit(hit.position);
            return hit.position + outward * shapeSupport(cast.shape, outward);
        };
        add(cast.from, {0.42, 0.52, 0.68});
        if (cast.mesh.state == Hit::State::Contact) add(resting(cast.mesh), {1.0, 0.55, 0.12});
        if (cast.field.state == Hit::State::Contact) add(resting(cast.field), {0.15, 0.85, 1.0});
    }

    void buildObjects() {
        objects_.clear();
        if (surface_ || freeView_) {
            const Vec focus = freeView_ ? flight_.position() : invokers_[selected_];
            for (const auto& body : shapes_) {
                const auto pose = world_->physics.bodyPose(body.index);
                if (!freeView_ && length(pose.position - focus) > (controlling_ ? followDistance_ : surfaceDistance_) * 2.7) continue;
                Shape shape = body.shape;
                shape.axes = pose.axes;
                const auto first = objects_.size();
                if (shape.kind == ShapeKind::Box) appendBox(objects_, shape, pose.position, body.material);
                else appendRound(objects_, shape, pose.position, body.material);
                for (auto i = first; i < objects_.size(); ++i) objects_[i].motionId = body.index + 1;
            }
        }
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const auto first = objects_.size();
            if (!invokerGround_[i].ready) continue;
            appendBeacon(objects_, invokers_[i], 1.0, i == selected_);
            for (auto j = first; j < objects_.size(); ++j) objects_[j].motionId = (1ull << 63) | (i + 1);
        }
        appendSweepSolids();
    }

    Camera camera() const {
        const auto textureSeed = std::uint32_t((opts_.seed ^ (opts_.seed >> 32)) % 1021);
        const auto cloudSeed=opts_.cloudWeatherSeed.value_or(opts_.seed);
        if (freeView_) {
            Camera view{flight_.position(), flight_.right(), flight_.up(), flight_.forward(), 0.05, 20 * planetRadius,
                    lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_, sunlightAt(flight_.position())};
            view.cloudWeatherSeed=cloudSeed;
            return view;
        }
        const Vec target = invokerGround_[selected_].ready ? invokers_[selected_] : invokerLodSources_[selected_];
        const Vec radial = unit(target);
        const auto basis = frameAt(radial);
        Vec eye, center, nominalUp;
        double nearPlane;
        if (surface_) {
            const double distance = controlling_ ? followDistance_ : surfaceDistance_;
            const Vec tangent = basis[0] * std::cos(bearing_) + basis[1] * std::sin(bearing_);
            const Vec offset = radial * std::sin(elevation_) + tangent * std::cos(elevation_);
            center = target + radial;
            eye = center + offset * distance;
            Vec ground = eye;
            const bool visibleGround = world_ && groundOnTerrain(ground, cameraGround_);
            const double clearance = visibleGround ? length(ground) + 0.3 - invokerGroundClearance - length(eye)
                                                  : length(planet_.surface(unit(eye))) + 0.3 - length(eye);
            if (clearance > 0) eye = eye + unit(eye) * clearance;
            nominalUp = radial;
            nearPlane = std::max(0.05, distance * 0.004);
        } else {
            const Vec orbit = radial * (std::cos(yaw_) * std::cos(pitch_)) + basis[0] * (std::sin(yaw_) * std::cos(pitch_))
                              + basis[1] * std::sin(pitch_);
            center = {};
            eye = orbit * orbitDistance_;
            nominalUp = basis[1];
            nearPlane = std::max(12.0, (orbitDistance_ - planetRadius) * 0.03);
        }
        const Vec forward = unit(center - eye), right = unit(cross(forward, nominalUp), basis[0]);
        Camera view{eye, right, unit(cross(right, forward)), forward, nearPlane, 20 * planetRadius,
                lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_, sunlightAt(eye)};
        view.cloudWeatherSeed=cloudSeed;
        return view;
    }

    Vec sunlightAt(Vec point) const {
        if (opts_.terrain != TerrainPreset::Ecology) return {0.45, 0.25, 0.86};
        const auto axes = frameAt(unit(point));
        return unit(axes[2] * 0.78 - axes[0] * 0.37 + axes[1] * 0.41);
    }

    Camera ecologyView(Biome biome) const {
        const auto direction = planet_.ecologySite(biome);
        const auto axes = frameAt(direction);
        const Vec ground = planet_.surface(direction);
        const double height = biome == Biome::Forest ? 3.6 : biome == Biome::Snow ? 5.0 : 2.2;
        const Vec eye = ground + direction * height;
        Vec facing = unit(axes[0] + axes[1] * .24);
        if (biome == Biome::Snow || biome == Biome::Desert) {
            double best = -std::numeric_limits<double>::infinity();
            for (int i = 0; i < 12; ++i) {
                const double angle = i * pi / 6;
                const Vec tangent = axes[0] * std::cos(angle) + axes[1] * std::sin(angle);
                const double distance = biome == Biome::Snow ? 940 : 480;
                const auto nearby = unit(ground + tangent * distance);
                const auto distantHeight = planet_.elevation(nearby);
                if (distantHeight > best) { best = distantHeight; facing = tangent; }
            }
        }
        const Vec forward = unit(facing - direction * .10);
        const Vec right = unit(cross(forward, direction));
        auto view = camera();
        view.eye = eye; view.forward = forward; view.right = right; view.up = cross(right, forward);
        view.nearPlane = .05;
        view.sunDirection = sunlightAt(eye);
        return view;
    }

    std::pair<Camera,Vec> alpineView(int index) const {
        struct Look { double offset,y,height, pitch; };
        constexpr Look looks[]{
            {180,-7900,19,.38}, {-1730,-8500,53,.49}, {-2800,-9800,5700,.57}
        };
        const auto& r=planet_.alpineRegion();
        const auto& l=looks[index];
        const auto peak=alpineSummit(r);
        const Vec dir=r.direction(r.canyonCenter(l.y)+l.offset,l.y);
        const Vec ground=planet_.surface(dir);
        auto view=camera();
        view.eye=ground+dir*l.height;
        const Vec target=r.direction(peak.x*.48,peak.y)*(planetRadius+r.floor+l.pitch*(peak.z-r.floor));
        view.forward=unit(target-view.eye);
        view.right=unit(cross(view.forward,dir));
        view.up=cross(view.right,view.forward);
        view.nearPlane=.15;
        view.sunDirection=sunlightAt(view.eye);
        return {view,ground};
    }

    Vec alpineSummit(const AlpineRegion& region) const {
        Vec highest{0,0,-1e9};
        for (unsigned i=0;i<region.summitCount;++i) {
            const auto& p=region.summits[i];
            const double altitude=planet_.elevation(region.direction(p.x,p.y));
            if (p.y>1700 && altitude>highest.z) highest={p.x,p.y,altitude};
        }
        return highest;
    }

    std::pair<Camera,Vec> alpineRockView() const {
        const auto& r=planet_.alpineRegion();
        const auto summit=alpineSummit(r);
        Vec ground,up,normal;
        double best=-1e9;
        for (int y=-2400;y<=2400;y+=200) for (int x=900;x<=3600;x+=95) {
            const double along=summit.y+y;
            const Vec d=r.direction(r.canyonCenter(along)+std::copysign(double(x),summit.x),along);
            const auto surface=planet_.sampleSurface(d,3);
            const auto weather=planet_.climate(d,surface.elevation);
            const double grade=1-dot(d,surface.normal);
            const Vec side=unit(d-surface.normal*dot(d,surface.normal),r.across);
            const auto nearby=planet_.sampleSurface(unit(d+side*(30/planetRadius)),3);
            const double relief=std::clamp((nearby.elevation-surface.elevation)/30,0.0,1.0);
            constexpr Vec wind{.69,-.16,.68};
            const double lee=std::clamp(.5-.65*dot(surface.normal,wind-d*dot(wind,d)),0.0,1.0);
            const double score=-std::abs(surface.elevation-(weather.snowline+390))/770-
                               3.0*std::abs(grade-.58)+.62*relief+.85*lee;
            if (score>best) {
                best=score;
                up=d;
                ground=d*(planetRadius+surface.elevation);
                normal=surface.normal;
            }
        }
        auto view=camera();
        const Vec along=unit(cross(up,normal),r.along);
        view.eye=ground+normal*11+up*2-along*7;
        for (int i=0;i<6 && planet_.sdf(view.eye)<2;++i) view.eye=view.eye+normal*2+up*2;
        view.forward=unit(ground+along*6.5+up*2-view.eye);
        view.right=unit(cross(view.forward,up));
        view.up=cross(view.right,view.forward);
        view.nearPlane=.20;
        view.sunDirection=unit(up*.46+along*.68+normal*.25);
        return {view,ground};
    }

    void moveEcologyView(const Camera& view,Vec ground) {
        detachInvoker();
        invokers_[selected_]=invokerLodSources_[selected_]=ground;
        invokerGround_[selected_]={};
        invokerRoutes_[selected_].reset(ground,int(selected_));
        returning_[selected_]=false;
        freeView_=true;
        flight_.reset(view.eye,view.forward,unit(ground));
        renderer_->resetTemporalHistory();
    }

    int captureAlpineCliff() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width,opts_.flightExport.height);
        const auto [view,ground]=alpineRockView();
        moveEcologyView(view,ground);
        updateTerrain(false);
        const auto warm=Clock::now();
        do { drawTerrain(view,{}); } while (milliseconds(warm)<2200);
        drawTerrain(view,{},opts_.captures/"cliff.bmp",true);
        std::ofstream mesh(opts_.captures/"cliff.csv");
        mesh << "anchor_elevation_m,anchor_distance_m,anchor_spacing_m,eye_sdf_m,gpu_ms\n"
             << length(ground)-planetRadius << ',' << length(view.eye-ground) << ','
             << world_->terrainSpacingAt(ground).value_or(-1) << ',' << planet_.sdf(view.eye) << ','
             << renderer_->materialGpuTiming().totalMs << '\n';
        return 0;
    }

    int captureAlpine() {
        std::filesystem::create_directories(opts_.captures);
        std::ofstream inventory(opts_.captures/"alpine-world.csv");
        inventory << "latitude_deg,longitude_deg,span_km,peaks,highest_sample_m,snowline_at_peak_m\n";
        for (const auto& region:planet_.alpineRegions()) {
            Vec summit;
            double height=-1e9;
            for (unsigned i=0;i<region.summitCount;++i) {
                const auto& p=region.summits[i];
                const Vec direction=region.direction(p.x,p.y);
                const double h=planet_.elevation(direction);
                if (h>height) { height=h; summit=direction; }
            }
            inventory << std::asin(region.up.z)*180/pi << ',' << std::atan2(region.up.y,region.up.x)*180/pi << ','
                      << 58.8*region.span << ',' << region.summitCount << ',' << height << ','
                      << planet_.climate(summit,height).snowline << '\n';
        }
        std::ofstream profile(opts_.captures/"alpine-profile.csv");
        profile << "x_m,y_m,elevation_m,slope_deg,temperature_c,moisture,snowline_m,tree,shrub,grass,scree,stone\n";
        const auto& r=planet_.alpineRegion();
        const auto log=[&](double x,double y) {
            const Vec d=r.direction(x,y);
            const auto s=planet_.sampleSurface(d);
            const auto weather=planet_.climate(d,s.elevation);
            const auto plants=vegetationElevationBands(weather,s.elevation);
            profile << x << ',' << y << ',' << s.elevation << ',' << std::acos(std::clamp(dot(d,s.normal),-1.0,1.0))*180/pi
                    << ',' << weather.temperature << ',' << weather.moisture << ',' << weather.snowline << ',' << plants.tree << ',' << plants.shrub
                    << ',' << plants.grass << ',' << plants.scree << ',' << plants.stone << '\n';
        };
        const Vec summit=alpineSummit(r);
        for (int x=-10300;x<=10300;x+=125) log(x,summit.y);
        for (unsigned i=0;i<r.summitCount;++i) log(r.summits[i].x,r.summits[i].y);
        log(r.canyonCenter(-7900),-7900);
        std::ofstream cover(opts_.captures/"alpine-cover.csv");
        cover << "x_m,y_m,elevation_m,trees,shrubs,herbs,stones\n";
        const auto sampleCover=[&](double x,double y) {
            const Vec dir=r.direction(x,y);
            std::array<unsigned,4> counts{};
            for (const auto& p : generateEcologyTile(planet_,opts_.seed,ecologyTileAt(dir))) {
                const auto kind=PlantKind(p.kind);
                const auto group=ecologyTree(kind)?0:ecologyHerb(kind)?2:
                                 kind>=PlantKind::Shale && kind<=PlantKind::Boulder?3:1;
                ++counts[group];
            }
            cover << x << ',' << y << ',' << planet_.elevation(dir);
            for (unsigned n : counts) cover << ',' << n;
            cover << '\n';
        };
        for (int x=-10500;x<=10500;x+=420) sampleCover(x,summit.y);
        sampleCover(r.canyonCenter(-7900),-7900);
        sampleCover(summit.x,summit.y);
        constexpr std::array names{"gorge", "overlook", "summits", "rock-detail"};
        std::ofstream mesh(opts_.captures/"alpine-mesh.csv");
        mesh << "view,anchor_elevation_m,anchor_distance_m,anchor_spacing_m,summit_distance_m,summit_spacing_m\n";
        const Vec summitPosition=planet_.surface(r.direction(summit.x,summit.y));
        for (int i=0;i<int(names.size());++i) {
            auto [view,ground]=i==3?alpineRockView():alpineView(i);
            moveEcologyView(view,ground);
            updateTerrain(false);
            mesh << names[i] << ',' << length(ground)-planetRadius << ',' << length(view.eye-ground) << ','
                 << world_->terrainSpacingAt(ground).value_or(-1) << ',' << length(view.eye-summitPosition) << ','
                 << world_->terrainSpacingAt(summitPosition).value_or(-1) << '\n';
            const auto start=Clock::now();
            do { drawTerrain(view,{}); } while (milliseconds(start)<2550);
            drawTerrain(view,{},opts_.captures/(std::string(names[i])+".bmp"),true);
            if (i==0) {
                view.settings.taaEnabled=false;
                view.settings.cloudTemporalEnabled=false;
                view.foliageTime=0.0f;
                drawTerrain(view,{},opts_.captures/"gorge-fog-on.bmp");
                view.settings.ecologyValleyFog=false;
                drawTerrain(view,{},opts_.captures/"gorge-fog-off.bmp");
            }
        }
        return 0;
    }

    auto alpineFlightPath() const {
        auto [base,ground]=alpineView(1);
        const auto& r=planet_.alpineRegion();
        const Vec summit=alpineSummit(r);
        const Vec focus=r.direction(summit.x*.44,summit.y)*(planetRadius+r.floor+.53*(summit.z-r.floor));
        const auto path=[base,focus,&r](double t) {
            auto view=base;
            const double y=-11300+3650*t;
            const double x=r.canyonCenter(y)-2550+1150*t;
            const Vec up=r.direction(x,y);
            view.eye=up*(planetRadius+r.floor+1880+1560*t);
            view.forward=unit(focus-view.eye);
            view.right=unit(cross(view.forward,up));
            view.up=cross(view.right,view.forward);
            view.timeSeconds=t*12;
            return view;
        };
        return std::pair{path,ground};
    }

    int captureAlpineFlight() {
        std::filesystem::create_directories(opts_.captures);
        const auto [path,ground]=alpineFlightPath();
        moveEcologyView(path(0),ground);
        updateTerrain(false);
        const auto warm=Clock::now();
        do { drawTerrain(path(0),{}); } while (milliseconds(warm)<2500);
        std::ofstream frames(opts_.captures/"alpine-flight.csv");
        frames << "t,frame_ms,gpu_ms,overlap_pages,terrain_revision,pending,capture,published_chunks,update_ms,selection_ms,sampling_ms\n";
        renderer_->setFramePipelining(true);
        const auto start=Clock::now();
        double lastRequest=-500;
        int number=0, overlapCaptures=0;
        bool sentFinal=false;
        for (;;) {
            const auto begins=Clock::now();
            const double elapsed=milliseconds(start), t=std::clamp(elapsed/14500,0.0,1.0);
            const auto view=path(t);
            flight_.reset(view.eye,view.forward,unit(view.eye));
            const auto ready=world_->pollUpdate([&] { return stagePreparedTerrain(false); });
            if (ready) applyTerrain(*ready,false);
            if (!world_->updatePending() && !sentFinal && elapsed-lastRequest>=340 && requestTerrainUpdate(view.eye)) {
                lastRequest=elapsed;
                sentFinal=t>=1;
            }
            const auto overlap=renderer_->terrainTransitionPages();
            std::filesystem::path image;
            if (number<=8 && t>=number*.125)
                image=opts_.captures/("flight-"+std::to_string(number++)+".bmp");
            else if (overlap && overlapCaptures<3) image=opts_.captures/("blend-"+std::to_string(overlapCaptures++)+".bmp");
            drawTerrain(view,{},image);
            frames << t << ',' << milliseconds(begins) << ',' << renderer_->materialGpuTiming().totalMs << ',' << overlap
                   << ',' << world_->terrainRevision() << ',' << world_->updatePending() << ',' << !image.empty() << ','
                   << (ready?ready->build.built:0) << ',' << (ready?ready->updateMs:0) << ','
                   << (ready?ready->selectMs:0) << ',' << (ready?ready->build.sampleMs:0) << '\n';
            if (sentFinal && !world_->updatePending() && !renderer_->terrainTransitionActive()) break;
            if (elapsed>90000) throw std::runtime_error("Alpine flight terrain streaming timed out");
        }
        renderer_->setFramePipelining(false);
        drawTerrain(path(1),{},opts_.captures/"flight-settled.bmp",true);
        return 0;
    }

    int captureMeadow() {
        if (!ecology_) throw std::runtime_error("Meadow capture needs ecology instances");
        std::filesystem::create_directories(opts_.captures);
        auto view = ecologyView(Biome::Grassland);
        const auto start = Clock::now();
        const EcologySnapshot* observed = nullptr;
        float settled = 0;
        do {
            drawTerrain(view, {});
            const auto* current = ecology_->snapshot();
            if (current && current != observed) {
                observed = current;
                for (const auto& item : current->instances)
                    settled = std::max(settled, item.transition + ecologyFadeSeconds);
            }
            if (milliseconds(start) > 30000) throw std::runtime_error("Meadow capture streaming timed out");
        } while (!observed || ecologyTime() < settled);
        if (!observed->counts[unsigned(PlantKind::Carpet)]) throw std::runtime_error("Meadow did not load dense grass");

        std::ofstream times(opts_.captures / "meadow-frames.csv");
        times << "frame,wall_ms,gpu_ms\n";
        renderer_->setFramePipelining(true);
        for (int frame=0; frame<240; ++frame) {
            const auto begins = Clock::now();
            drawTerrain(view, {});
            times << frame << ',' << milliseconds(begins) << ',' << renderer_->materialGpuTiming().totalMs << '\n';
        }
        drawTerrain(view, {}, opts_.captures / "meadow-ground.bmp", true);
        {
            const auto& snapshot=*ecology_->snapshot();
            std::array<std::size_t,plantKinds> nearby{};
            for (const auto& item : snapshot.instances) {
                const Vec anchor{double(item.hi[0])+item.lo[0],double(item.hi[1])+item.lo[1],double(item.hi[2])+item.lo[2]};
                if (length(anchor-view.eye)<110) ++nearby[item.kind];
            }
            std::ofstream species(opts_.captures / "meadow-species.csv");
            species << "kind,candidates,within_110_m\n";
            for (unsigned kind=0;kind<plantKinds;++kind) species << kind << ',' << snapshot.counts[kind] << ',' << nearby[kind] << '\n';
        }
        auto shadowView=view;
        shadowView.settings.taaEnabled=false;
        shadowView.settings.cloudsEnabled=false;
        shadowView.foliageTime=0.0f;
        drawTerrain(shadowView, {}, opts_.captures / "contact-enabled.bmp");
        shadowView.settings.ecologyContactShadows=false;
        drawTerrain(shadowView, {}, opts_.captures / "contact-disabled.bmp");
        shadowView.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        for (int frame=0;frame<24;++frame) drawTerrain(shadowView, {});
        drawTerrain(shadowView, {}, opts_.captures / "meadow-aa-enabled.bmp");

        auto shadowRange=shadowView;
        const Vec shadowUp=unit(shadowRange.eye);
        shadowRange.eye=shadowRange.eye+shadowUp*5;
        shadowRange.forward=unit(shadowRange.forward-shadowUp*.20);
        shadowRange.up=cross(shadowRange.right,shadowRange.forward);
        shadowRange.settings.ecologyContactShadows=opts_.render.ecologyContactShadows;
        const auto takeShadowRange=[&](const char* label) {
            renderer_->resetTemporalHistory();
            for (int frame=0;frame<18;++frame) drawTerrain(shadowRange,{});
            drawTerrain(shadowRange,{},opts_.captures/label,true);
        };
        takeShadowRange("shadow-handoff.bmp");
        shadowRange.settings.ecologyContactShadows=false;
        takeShadowRange("shadow-canopy-only.bmp");
        shadowRange.settings.shadowsEnabled=false;
        takeShadowRange("shadow-handoff-off.bmp");

        const Vec radial = unit(view.eye);
        view.eye = view.eye + radial*3.2;
        view.forward = unit(view.forward-radial*.18);
        view.up = cross(view.right,view.forward);
        view.settings.taaJitter = 0;
        view.foliageTime = 0.0f;
        renderer_->resetTemporalHistory();
        drawTerrain(view, {});
        for (int frame=0; frame<48; ++frame) {
            view.foliageTime = float(frame)/12;
            std::ostringstream label;
            label << "wave-" << std::setw(2) << std::setfill('0') << frame << ".bmp";
            drawTerrain(view, {}, opts_.captures / label.str());
        }
        return 0;
    }

    int captureEcology() {
        std::filesystem::create_directories(opts_.captures);
        std::ofstream report(opts_.captures / "ecology-views.csv");
        report << "biome,elevation_m,latitude_deg,temperature_c,moisture,rock,active_tiles,candidates,near_instances,middle_instances,"
                  "far_instances,shadow_instances,distance_casters,shadow_resolution\n";
        for (const auto biome : biomes) {
            const auto view = ecologyView(biome);
            const auto begins = Clock::now();
            do {
                drawTerrain(view, {});
                if (milliseconds(begins) > 30000) throw std::runtime_error("Ecology capture streaming timed out");
            } while (milliseconds(begins) < 2350 || (ecology_ && (!ecology_->snapshot() || !ecology_->snapshot()->activeTiles)));
            drawTerrain(view, {}, opts_.captures / (std::string(name(biome)) + ".bmp"));
            const auto stats = renderer_->ecologyDrawStats();
            const auto dir = planet_.ecologySite(biome);
            const double height = planet_.elevation(dir);
            const auto climate = planet_.climate(dir, height);
            if (climate.biome() != biome || stats.nearInstances + stats.middleInstances + stats.farInstances > stats.candidates * 2)
                throw std::runtime_error("Invalid ecology capture biome or indirect count");
            const auto* snapshot = ecology_ ? ecology_->snapshot() : nullptr;
            report << name(biome) << ',' << height << ',' << std::asin(dir.z) * 180 / pi << ','
                   << climate.temperature << ',' << climate.moisture << ',' << climate.rock << ','
                   << (snapshot ? snapshot->activeTiles : 0) << ',' << stats.candidates << ','
                   << stats.nearInstances << ',' << stats.middleInstances << ',' << stats.farInstances << ','
                   << stats.shadowInstances << ',' << stats.distanceCasters << ',' << opts_.render.shadowResolution << '\n';
            if ((biome == Biome::Forest || biome == Biome::Grassland) && ecology_) {
                // Camera stays fixed between these probes. The delay gives
                // foliage visibly different poses for the velocity readback.
                auto windView = view;
                windView.settings.taaJitter = 0;
                drawTerrain(windView, {});
                std::this_thread::sleep_for(std::chrono::milliseconds(180));
                const auto label = std::string(name(biome));
                drawTerrain(windView, {}, opts_.captures / (label + "-wind.bmp"), true);
                windView.settings.ecologyWind = false;
                drawTerrain(windView, {});
                drawTerrain(windView, {}, opts_.captures / (label + "-still.bmp"), true);
                if (biome == Biome::Forest && view.settings.ecologyDistanceShadows && view.settings.shadowsEnabled) {
                    windView.settings.taaEnabled = false;
                    windView.settings.cloudsEnabled = false;
                    drawTerrain(windView, {}, opts_.captures / "forest-distance-on.bmp");
                    windView.settings.ecologyDistanceShadows = false;
                    drawTerrain(windView, {}, opts_.captures / "forest-distance-off.bmp");
                }
            }
        }
        return 0;
    }

    int captureEcologyPick() {
        if (!ecology_) throw std::invalid_argument("Ecology picking capture requires --terrain ecology");
        std::filesystem::create_directories(opts_.captures);
        std::ofstream report(opts_.captures / "ecology-pick.csv");
        report << "kind,instance_id,raycast_id,visible_id,selected_id,after_escape_id\n";
        for (const auto biome : {Biome::Forest, Biome::Gobi}) {
            const bool tree = biome == Biome::Forest;
            const auto site = planet_.surface(planet_.ecologySite(biome));
            const auto [id,pose]=nearestEcologyObject(site,tree);
            const auto up = pose.axes[2];
            const auto target = pose.point({0,0,tree ? 1.8 : .38});
            auto shot = camera();
            shot.eye = target - pose.axes[0] * (tree ? 7 : 4) + up * (tree ? .7 : 2.4);
            shot.eye = shot.eye + up * std::max(0.0, .6 - double(planet_.sdf(shot.eye)));
            shot.forward = unit(target - shot.eye);
            shot.right = unit(cross(shot.forward, up));
            shot.up = cross(shot.right, shot.forward);
            shot.nearPlane = .15;
            shot.settings.taaEnabled = false;
            shot.foliageTime = 0.0f;
            moveEcologyView(shot, planet_.surface(unit(pose.position)));
            updateTerrain(true);
            const auto hit = world_->physics.ray(shot.eye, target);
            if (hit.state != Hit::State::Contact || !hit.ecology || hit.instance != id)
                throw std::runtime_error("Global RayCast did not hit the target ecology object");
            const auto begins = Clock::now();
            do {
                drawTerrain(shot, {});
                if (milliseconds(begins) > 20000) throw std::runtime_error("Ecology picking capture streaming timed out");
            } while (milliseconds(begins) < 2600 || !ecology_->snapshot());
            RECT client{};
            GetClientRect(viewport_, &client);
            const int x = client.right / 2, y = client.bottom / 2;
            const auto index = renderer_->pickEcology(x, y);
            const auto& visible = ecology_->snapshot()->objects;
            const auto object = std::find_if(visible.begin(), visible.end(), [&](EcologyObject o) { return index && o.index == *index; });
            if (object == visible.end() || object->id != id)
                throw std::runtime_error("Cursor and global RayCast picked different ecology objects");
            const auto visibleId = object->id;
            const auto mouse = MAKELPARAM(x, y);
            SendMessageW(viewport_, WM_LBUTTONDOWN, MK_LBUTTON, mouse);
            SendMessageW(viewport_, WM_LBUTTONUP, 0, mouse);
            if (selectedEcology_ != id) throw std::runtime_error("Free mode left click did not select the ecology object");
            const std::string kind = tree ? "tree" : "stone";
            drawTerrain(shot, {}, opts_.captures / (kind + "-selected.bmp"), true);
            if (!key(VK_ESCAPE, true) || selectedEcology_) throw std::runtime_error("Escape did not clear ecology selection");
            drawTerrain(shot, {}, opts_.captures / (kind + "-cleared.bmp"), true);
            report << kind << ',' << id << ',' << hit.instance << ',' << visibleId << ',' << id << ',' << selectedEcology_ << '\n';
        }
        return 0;
    }

    std::pair<std::uint64_t,ModelTransform> nearestEcologyObject(Vec site,bool tree) const {
        std::pair<std::uint64_t,ModelTransform> object{};
        double closest=std::numeric_limits<double>::infinity();
        for (const auto key : ecologyCollisionTiles({site})) {
            std::vector<std::uint64_t> ids;
            const auto plants=generateEcologyTile(planet_,opts_.seed,key,tree?1u:8u,&ids);
            for (std::size_t i=0;i<plants.size();++i) {
                if (!tree && plants[i].kind!=unsigned(PlantKind::Boulder)) continue;
                const auto pose=ecologyModelTransform(plants[i]);
                const auto distance=length(pose.position-site);
                if (distance>=closest) continue;
                closest=distance;
                object={ids[i],pose};
            }
        }
        if (!object.first) throw std::runtime_error("No suitable ecology object near capture route");
        return object;
    }

    auto forestFlightPath() const {
        const auto base=camera();
        const auto site=planet_.surface(planet_.ecologySite(Biome::Forest));
        const auto pose=nearestEcologyObject(site,true).second;
        const auto path=[this,pose,base](double t) {
            const double eased=t*t*(3-2*t);
            const double angle=-.43+eased*1.13;
            const Vec around=pose.axes[0]*std::cos(angle)+pose.axes[1]*std::sin(angle);
            const Vec up=pose.axes[2];
            auto shot=base;
            shot.eye=pose.position-around*(17.6-3.7*eased)+up*(3.9+1.45*eased);
            shot.eye=shot.eye+up*std::max(0.0,2.1-double(planet_.sdf(shot.eye)));
            const Vec look=pose.point({0,0,4.1+.6*eased});
            shot.forward=unit(look-shot.eye);
            shot.right=unit(cross(shot.forward,up));
            shot.up=cross(shot.right,shot.forward);
            shot.nearPlane=.22;
            shot.sunDirection=sunlightAt(shot.eye);
            return shot;
        };
        return std::pair{path,planet_.surface(unit(pose.position))};
    }

    struct FlightPose { double progress; Vec eye,forward; };
    static std::vector<FlightPose> readFlightPoses(const std::filesystem::path& path) {
        std::ifstream file(path);
        std::string line;
        constexpr auto header="frame,seconds,route_progress,eye_x_m,eye_y_m,eye_z_m,forward_x,forward_y,forward_z";
        if (!std::getline(file,line) || line!=header) throw std::invalid_argument("Invalid flight trajectory header");
        std::vector<FlightPose> result;
        while (std::getline(file,line)) {
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line);
            std::size_t frame{};
            double seconds{};
            FlightPose pose{};
            if (!(row>>frame>>seconds>>pose.progress>>pose.eye.x>>pose.eye.y>>pose.eye.z>>
                     pose.forward.x>>pose.forward.y>>pose.forward.z) ||
                frame!=result.size() || !(pose.progress>=0 && pose.progress<=1) ||
                (!result.empty() && pose.progress<=result.back().progress) ||
                !std::isfinite(length(pose.eye)) || !(std::abs(length(pose.forward)-1)<.001))
                throw std::invalid_argument("Invalid row in flight trajectory");
            result.push_back(pose);
        }
        if (!file.eof() || result.empty() || result.front().progress!=0 ||
            (result.size()>1 && result.back().progress!=1))
            throw std::invalid_argument("Incomplete flight trajectory");
        return result;
    }

    int exportFlight() {
        const auto& options=opts_.flightExport;
        const int frameCount=int(std::llround(options.seconds*options.fps));
        if (frameCount<1) throw std::invalid_argument("Flight duration must cover at least one frame");
        std::filesystem::create_directories(opts_.captures);
        for (const auto& entry : std::filesystem::directory_iterator(opts_.captures)) {
            const auto filename=entry.path().filename().wstring();
            if (filename==L"flight.json" || filename==L"trajectory.csv" ||
                (filename.rfind(L"frame-",0)==0 && entry.path().extension()==L".png"))
                throw std::runtime_error("The flight output directory already contains a frame sequence");
        }
        std::function<Camera(double)> path;
        Vec ground;
        switch (options.route) {
        case FlightRoute::Forest:
            if (!ecology_) throw std::invalid_argument("Forest flight requires ecology objects");
            std::tie(path,ground)=forestFlightPath();
            break;
        case FlightRoute::Alpine: std::tie(path,ground)=alpineFlightPath(); break;
        case FlightRoute::Cloud:
            path=[this](double t) { return cloudFlightCamera(t); };
            ground=planet_.surface(unit(cloudFlightTarget(opts_.render)));
            break;
        }
        const auto poses=options.trajectory.empty()?std::vector<FlightPose>{}:readFlightPoses(options.trajectory);
        renderer_->setCaptureResolution(options.width,options.height);
        renderer_->setFramePipelining(false);
        const auto viewAt=[&](double progress,double time) {
            auto view=path(progress);
            if (!poses.empty()) {
                const auto next=std::lower_bound(poses.begin(),poses.end(),progress,
                    [](const FlightPose& pose,double t){return pose.progress<t;});
                if (next==poses.begin() || poses.size()==1) {
                    view.eye=poses.front().eye;
                    view.forward=poses.front().forward;
                } else {
                    const auto& a=*std::prev(next);
                    const auto& b=*next;
                    const double t=(progress-a.progress)/(b.progress-a.progress);
                    view.eye=a.eye+(b.eye-a.eye)*t;
                    view.forward=unit(a.forward+(b.forward-a.forward)*t);
                }
                view.right=unit(cross(view.forward,unit(view.eye)),view.right);
                view.up=cross(view.right,view.forward);
            }
            view.timeSeconds=time;
            view.foliageTime=float(time);
            view.settings.vsyncEnabled=false;
            return view;
        };
        const auto first=viewAt(0,0);
        if (!poses.empty()) ground=planet_.surface(unit(first.eye));
        moveEcologyView(first,ground);
        updateTerrain(false);
        if (first.settings.cloudsEnabled && first.settings.cloudSeaStrength>0)
            settleCloudWeather(first);
        if (options.route==FlightRoute::Forest) {
            const auto start=Clock::now();
            while (!ecology_->snapshot() || ecology_->pending()) {
                drawTerrain(first,{});
                if (milliseconds(start)>30000) throw std::runtime_error("Flight ecology streaming timed out");
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            const auto ready=Clock::now();
            // Resolve the first tile fade before recording, then advance wind and
            // camera animation on the export clock regardless of encode speed.
            while (milliseconds(ready)<1000*(ecologyFadeSeconds+.22)) {
                drawTerrain(first,{});
                std::this_thread::sleep_for(std::chrono::milliseconds(35));
            }
        }
        for (int warmup=0;warmup<18;++warmup) drawTerrain(first,{});
        auto terrainEye=first.eye;
        std::ofstream trajectory(opts_.captures/"trajectory.csv");
        trajectory.exceptions(std::ios::badbit|std::ios::failbit);
        trajectory<<std::setprecision(17)<<"frame,seconds,route_progress,eye_x_m,eye_y_m,eye_z_m,forward_x,forward_y,forward_z\n";
        for (int i=0;i<frameCount;++i) {
            const double progress=frameCount==1?0:double(i)/(frameCount-1);
            const double time=double(i)/options.fps;
            const auto view=viewAt(progress,time);
            if (options.route==FlightRoute::Alpine && length(view.eye-terrainEye)>=240) {
                flight_.reset(view.eye,view.forward,unit(view.eye));
                updateTerrain(false);
                terrainEye=view.eye;
            }
            std::ostringstream filename;
            filename<<"frame-"<<std::setw(6)<<std::setfill('0')<<i<<".png";
            drawTerrain(view,{},opts_.captures/filename.str());
            trajectory<<i<<','<<time<<','<<progress<<','<<view.eye.x<<','<<view.eye.y<<','<<view.eye.z
                      <<','<<view.forward.x<<','<<view.forward.y<<','<<view.forward.z<<'\n';
            if (i%30==0) trajectory.flush();
        }
        trajectory.close();
        std::ofstream manifest(opts_.captures/"flight.json");
        manifest.exceptions(std::ios::badbit|std::ios::failbit);
        manifest<<std::setprecision(17)<<"{\n"
                <<"  \"route\": \""<<flightRouteNames[unsigned(options.route)]<<"\",\n"
                <<"  \"format\": \"png\",\n"
                <<"  \"pattern\": \"frame-%06d.png\",\n"
                <<"  \"width\": "<<options.width<<",\n"
                <<"  \"height\": "<<options.height<<",\n"
                <<"  \"fps\": "<<options.fps<<",\n"
                <<"  \"frames\": "<<frameCount<<",\n"
                <<"  \"duration_seconds\": "<<frameCount/options.fps<<"\n}\n";
        return 0;
    }

    Vec cloudFlightTarget(const RenderSettings& settings) const {
        // A daylit weather front in the default seed. A fixed planet-space
        // target makes the descent and ascent directly comparable.
        const Vec direction = unit(Vec{0.35485, -0.61883, 0.70081});
        return direction * (planetRadius + (settings.cloudBaseKm + settings.cloudThicknessKm * 0.45) * 1000);
    }

    Camera cloudFlightCamera(double progress) const {
        Camera view = camera();
        view.settings.cloudsEnabled = true;
        // Travel along the same line of sight on both legs so the frames can
        // be compared at matching camera positions.
        const double leg = 1 - std::abs(2 * progress - 1);
        const double eased = leg * leg * (3 - 2 * leg);
        const double distance = 900 * std::pow(4e6 / 900, 1 - eased);
        const Vec target = cloudFlightTarget(view.settings);
        const Vec normal = unit(target);
        const Vec offset = unit(normal * 0.77 + frameAt(normal)[0] * 0.64);
        view.eye = target + offset * distance;
        view.forward = offset * -1;
        view.right = unit(cross(view.forward, normal));
        view.up = cross(view.right, view.forward);
        view.nearPlane = std::max(0.3, distance * 0.0001);
        view.timeSeconds = 0;
        return view;
    }

    int replayCloudFlight() {
        auto start = Clock::now();
        for (;;) {
            MSG message{};
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT || (message.message == WM_KEYDOWN && message.wParam == VK_ESCAPE)) return 0;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (closed_) return 0;
            const double progress = std::chrono::duration<double>(Clock::now() - start).count() / 16;
            auto view = cloudFlightCamera(std::min(1.0, progress));
            view.timeSeconds = std::min(1.0, progress) * 16;
            drawTerrain(view, {});
            if (progress >= 1) return 0;
        }
    }

    CloudWeatherInfo settleCloudWeather(const Camera& view) {
        const auto start=Clock::now();
        for (;;) {
            const auto info=renderer_->cloudWeatherInfo(view.terrain,view.cloudWeatherSeed);
            if (info && info->visibility>=1) return *info;
            renderer_->draw(view,{});
            if (milliseconds(start)>15000) throw std::runtime_error("Planetary weather texture did not become ready");
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
    }

    int captureCloudSeas() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->clearTerrain();
        renderer_->setClipmapLines({});
        renderer_->setCaptureResolution(1280,720);
        renderer_->enableCloudGpuTiming();
        std::ofstream report(opts_.captures/"weather-systems.csv");
        report << "planet,weather_seed,weather_generation_ms,center_x,center_y,center_z\n";
        std::ofstream timing(opts_.captures/"cloud-sea-timing.csv");
        timing << "view,frame,integration_ms,reconstruction_ms,total_gpu_ms\n";
        const auto record=[&](const std::string& name,int frame) {
            const auto cloud=renderer_->cloudGpuTiming();
            timing << name << ',' << frame << ',' << cloud.integrationMs << ',' << cloud.reconstructionMs
                   << ',' << renderer_->materialGpuTiming().totalMs << '\n';
        };
        auto view=camera();
        view.settings.shadowsEnabled=false;
        view.settings.cloudsEnabled=true;
        view.settings.taaEnabled=false;
        view.timeSeconds=0;
        view.sunDirection=unit(Vec{.45,.25,.86});
        const auto look=[&](Vec eye,Vec target,Vec radial) {
            view.eye=eye;
            view.forward=unit(target-eye);
            view.right=unit(cross(view.forward,radial),frameAt(radial)[0]);
            view.up=cross(view.right,view.forward);
            view.nearPlane=std::max(.5,length(target-eye)*.00010);
        };
        const auto fixed=[&](const std::string& name) {
            renderer_->resetTemporalHistory();
            for (int i=0;i<16;++i) renderer_->draw(view,{});
            for (int i=0;i<48;++i) { renderer_->draw(view,{}); record(name,i); }
            renderer_->draw(view,{},opts_.captures/(name+".bmp"),true);
        };
        const auto seed=view.cloudWeatherSeed;
        constexpr std::array names{"classic","mars","volcanic","ecology"};
        for (const auto preset:terrainPresets) {
            view.terrain=preset;
            const auto defaults=defaultRenderSettings(preset);
            for (const auto field:terrainRenderFields) view.settings.*field=defaults.*field;
            auto info=settleCloudWeather(view);
            const auto name=std::string(names[unsigned(preset)]);
            const Vec up=info.denseRegion;
            report << name << ',' << seed << ',' << info.generationMs << ',' << up.x << ',' << up.y << ',' << up.z << '\n';
            const Vec root=up*(planetRadius+1000*(view.settings.cloudBaseKm+view.settings.cloudThicknessKm*.58));
            const auto basis=frameAt(up);
            const Vec side=unit(basis[0]*.84+basis[1]*.54);
            look(root+up*1350000+side*780000,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            fixed(name+"-orbit");
            const Vec orbitEye=view.eye;
            const Vec midEye=root+side*27500+up*(1650+view.settings.cloudThicknessKm*460);
            const Vec sideSun=unit(up*.47+unit(cross(up,side))*.79+side*.24);
            view.sunDirection=sideSun;
            look(midEye,root,up);
            fixed(name+"-mid");
            if (preset!=TerrainPreset::Ecology) continue;

            look(orbitEye,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            const double detail=view.settings.cloudDetailStrength;
            view.settings.cloudDetailStrength=0;
            fixed(name+"-orbit-no-detail");
            view.settings.cloudDetailStrength=detail;
            const double strength=view.settings.cloudSeaStrength;
            view.settings.cloudSeaStrength=0;
            fixed(name+"-orbit-legacy");
            view.settings.cloudSeaStrength=strength;

            view.settings.taaEnabled=true;
            view.sunDirection=sideSun;
            renderer_->resetTemporalHistory();
            for (int i=0;i<60;++i) {
                const double t=i/59.0;
                look(root+(midEye-root)*std::pow(.023,t),root-side*430,up);
                renderer_->draw(view,{});
                record("ecology-crossing",i);
                if (i%12==0 || i==59)
                    renderer_->draw(view,{},opts_.captures/("ecology-crossing-"+std::to_string(i)+".bmp"),true);
            }
            view.settings.taaEnabled=false;
            look(orbitEye,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            view.cloudWeatherSeed=seed^0xa0761d6478bd642full;
            info=settleCloudWeather(view);
            report << "ecology-alt," << view.cloudWeatherSeed << ',' << info.generationMs << ',' << info.denseRegion.x
                   << ',' << info.denseRegion.y << ',' << info.denseRegion.z << '\n';
            fixed("ecology-orbit-alt-seed");
        }
        return 0;
    }

    int captureCloudFlight() {
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        renderer_->clearTerrain();
        modelRenderPages_.clear();
        renderer_->enableCloudGpuTiming();
        std::ofstream measurements(opts_.captures / "cloud-flight.csv");
        measurements.exceptions(std::ios::badbit | std::ios::failbit);
        measurements << "mode,frame,phase,distance_m,integration_ms,reconstruction_ms\n";
        constexpr int orbitFrames = 16, flightFrames = 193;
        const auto route = [&](const char* mode, const auto& configure) {
            renderer_->resetTemporalHistory();
            const auto viewAt = [&](double progress) {
                Camera view = cloudFlightCamera(progress);
                view.settings.shadowsEnabled = false;
                view.settings.cloudStormStrength=0;
                view.settings.taaCutDistanceKm = 2000; // The recorded orbit leg advances in large, continuous increments.
                configure(view.settings);
                return view;
            };
            for (int i = 0; i < 24; ++i) renderer_->draw(viewAt(0), {});
            for (int i = 0; i < orbitFrames + flightFrames; ++i) {
                const bool orbit = i < orbitFrames;
                const double progress = orbit ? 0 : double(i - orbitFrames) / (flightFrames - 1);
                const auto view = viewAt(progress);
                const auto stem = std::string(mode) + "-" + std::to_string(i);
                renderer_->draw(view, {}, opts_.captures / (stem + ".bmp"));
                const auto timing = renderer_->cloudGpuTiming();
                const double distance = length(view.eye - cloudFlightTarget(view.settings));
                measurements << mode << ',' << i << ',' << (orbit ? "orbit" : progress <= 0.5 ? "descent" : "ascent") << ','
                             << distance << ',' << timing.integrationMs << ',' << timing.reconstructionMs << '\n';
            }
        };
        route("detail-off", [](RenderSettings& settings) { settings.cloudDetailStrength = 0; });
        route("enhanced", [](RenderSettings&) {});
        route("full", [](RenderSettings& settings) { settings.taaEnabled = false; settings.cloudTemporalEnabled = false; });
        route("full-detail-off", [](RenderSettings& settings) {
            settings.taaEnabled = false; settings.cloudTemporalEnabled = false; settings.cloudDetailStrength = 0;
        });
        route("shadow-off", [](RenderSettings& settings) { settings.cloudSelfShadowStrength = 0; });
        Camera view = cloudFlightCamera(0.5);
        view.settings.shadowsEnabled = false;
        view.settings.cloudStormStrength=0;
        renderer_->resetTemporalHistory();
        for (int i = 0; i < 24; ++i) renderer_->draw(view, {});
        for (int i = 0; i < orbitFrames; ++i)
            renderer_->draw(view, {}, opts_.captures / ("inside-" + std::to_string(i) + ".bmp"));
        view.settings.taaEnabled = false;
        for (int i = 0; i < 2; ++i) {
            view.sunDirection = i == 0 ? Vec{0.45, 0.25, 0.86} : Vec{-0.70, 0.25, 0.68};
            const auto stem = "sun-" + std::to_string(i);
            renderer_->draw(view, {}, opts_.captures / (stem + "-on.bmp"), true);
            Camera clear = view; clear.settings.cloudSelfShadowStrength = 0;
            renderer_->draw(clear, {}, opts_.captures / (stem + "-off.bmp"), true);
        }
        std::ofstream report(opts_.captures / "cloud-flight.txt");
        RECT viewport{};
        GetClientRect(viewport_, &viewport);
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware") << "\norbit_frames=" << orbitFrames
               << "\nflight_frames=" << flightFrames << "\ncoverage=" << opts_.render.cloudCoverage
               << "\nviewport=" << viewport.right << 'x' << viewport.bottom << '\n';
        return 0;
    }

    void setLod0Cells(std::uint32_t cells) {
        world_->setLod0Cells(cells);
        lod0Cells_ = cells;
        updateFooter();
    }

    int captureLodRanges() {
        std::filesystem::create_directories(opts_.captures);
        paused_ = true;
        lodTint_ = true;
        opts_.render.cloudsEnabled = opts_.render.atmosphereEnabled = opts_.render.shadowsEnabled = false;
        opts_.render.taaEnabled = false;
        const auto baseCells = world_->lod0Cells(), expandedCells = baseCells * 2;
        if (!validLod0Cells(expandedCells)) throw std::runtime_error("Capture range is too large to double");
        const auto rangeView = [&] {
            auto view = camera();
            if (world_->clipmapEnabled()) return view;
            const Vec target = invokerLodSources_.front(), up = unit(target);
            const auto axes = frameAt(up);
            view.eye = target + (up + axes[0] * 0.25 + axes[1] * 0.16) * (baseCells * world_->voxelDensity() * 3.5);
            view.forward = unit(target - view.eye);
            view.right = unit(cross(view.forward, up));
            view.up = cross(view.right, view.forward);
            view.sunDirection = unit(up + view.right * 0.4);
            view.nearPlane = 0.1;
            return view;
        };
        buildObjects();
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-before.bmp", true);
        const auto before = world_->lodCounts();
        std::ofstream report(opts_.captures / "lod-range-validation.txt");
        report << "clipmap=" << world_->clipmapEnabled() << '\n';
        const auto record = [&](const char* stage) {
            updateFooter();
            report << stage << "_cells_per_edge=" << world_->lod0Cells() << '\n'
                   << stage << "_spacing_m=" << world_->voxelDensity() << '\n'
                   << stage << "_nominal_side_m=" << world_->lod0Cells() * world_->voxelDensity() << '\n';
            if (world_->clipmapEnabled()) {
                const auto& box = world_->clipmapWindows().front().box;
                report << stage << "_window_side_m=" << box.hi.x - box.lo.x << '\n';
            }
            report << stage << "_counts=";
            for (const auto count : world_->lodCounts()) report << count << ',';
            const int bytes = WideCharToMultiByte(CP_UTF8, 0, status_.data(), int(status_.size()), nullptr, 0, nullptr, nullptr);
            std::string text(std::size_t(bytes), '\0');
            WideCharToMultiByte(CP_UTF8, 0, status_.data(), int(status_.size()), text.data(), bytes, nullptr, nullptr);
            report << '\n' << stage << "_status=" << text << '\n';
        };
        record("before");
        const auto replace = [&](std::uint32_t cells) {
            setLod0Cells(cells);
            if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true))
                throw std::runtime_error("LOD range capture could not schedule the update");
            if (cells == expandedCells) {
                if (world_->lodCounts() != before || world_->lod0Cells() != baseCells)
                    throw std::runtime_error("Pending LOD range was published before GPU upload");
                record("pending");
                drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-pending.bmp", true);
            }
            const auto start = Clock::now();
            for (;;) {
                if (const auto stats = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*stats, false);
                    report << "update_" << cells << "_ms=" << stats->updateMs << '\n';
                    break;
                }
                if (milliseconds(start) > 120000) throw std::runtime_error("LOD range publication timed out");
                drawTerrain(camera(), objects_); // Executes staged GPU copies, as in the interactive loop.
            }
            if (world_->lod0Cells() != cells || !renderer_->terrainUploadsReady())
                throw std::runtime_error("LOD range did not publish together with its GPU meshes");
        };
        replace(expandedCells);
        if (world_->lodCounts()[0] <= before[0]) throw std::runtime_error("Expanded cell range did not expand resident LOD0 blocks");
        record("expanded");
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-expanded.bmp", true);
        replace(baseCells);
        if (world_->lodCounts() != before) throw std::runtime_error("Original cell range did not restore resident block counts");
        record("restored");
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-restored.bmp", true);
        report << "scenarios=passed\n";
        return 0;
    }

    #include "viewer_materials.inl"
    #include "viewer_surfaces.inl"
    #include "viewer_cloud_grazing.inl"

    int captureShadows() {
        std::filesystem::create_directories(opts_.captures);
        SetWindowPos(window_, nullptr, 0, 0, 1280, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        surface_ = controlling_ = true; freeView_ = false;
        buildObjects();
        Camera local = camera();
        local.settings.shadowResolution = 2048;
        local.settings.taaEnabled = false;
        local.settings.shadowNearDistanceM = 4096;
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-wide.bmp", true);
        local.settings.shadowNearDistanceM = RenderSettings{}.shadowNearDistanceM;
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-near.bmp", true);
        local.settings.taaEnabled = true;
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 48; ++frame) drawTerrain(local, objects_);
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-near-taa.bmp", true);
        const Vec origin{0,0,planetRadius};
        std::vector<Vertex> ground, objects;
        Shape floor = sampleShape(3, {0,0,1}); floor.size = {150,150,0.1};
        appendBox(ground, floor, origin - Vec{0,0,0.1}, color({0.7,0.7,0.7}, 254));
        appendBeacon(objects, origin + Vec{-3,0,0}, 1, true);
        appendBox(objects, sampleShape(3, {0,0,1}), origin + Vec{0,0,1}, color({0.8,0.35,0.12}, 254));
        appendRound(objects, sampleShape(2, {0,0,1}), origin + Vec{3,0,1}, color({0.15,0.6,0.75}, 254));
        renderer_->setTerrain(ground);
        Camera view{};
        view.settings.vsyncEnabled = opts_.render.vsyncEnabled;
        view.eye = origin + Vec{5,-12,7};
        view.forward = unit(origin + Vec{0,0,0.7} - view.eye);
        view.right = unit(cross(view.forward, {0,0,1})); view.up = cross(view.right, view.forward);
        view.nearPlane = 0.05; view.farPlane = 20 * planetRadius;
        view.settings.atmosphereEnabled = view.settings.cloudsEnabled = view.settings.taaEnabled = false;
        const auto capture = [&](const std::string& name, Camera camera) {
            drawTerrain(camera, objects, opts_.captures / ("shadow-" + name + ".bmp"), true);
        };
        for (int edge : shadowResolutions) {
            view.settings.shadowResolution = edge;
            view.settings.shadowNearDistanceM = 4096;
            capture("wide-" + std::to_string(edge), view);
            view.settings.shadowNearDistanceM = RenderSettings{}.shadowNearDistanceM;
            capture("near-" + std::to_string(edge), view);
            auto off = view; off.settings.shadowsEnabled = false;
            capture("off-" + std::to_string(edge), off);
        }
        view.settings.shadowResolution = 2048;
        capture("precision-base", view);
        const Vec translation{1e12,-1e12,1e12};
        const auto baseGround = ground, baseObjects = objects;
        for (auto& vertex : ground) vertex.position = vertex.position + translation;
        for (auto& vertex : objects) vertex.position = vertex.position + translation;
        renderer_->setTerrain(ground);
        Camera translated = view; translated.eye = translated.eye + translation; translated.planetCenter = translation;
        capture("precision-translated", translated);
        ground = baseGround; objects = baseObjects;
        renderer_->setTerrain(ground);
        view.settings.taaEnabled = true;
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 48; ++frame) drawTerrain(view, objects);
        capture("near-2048-taa", view);
        std::ofstream report(opts_.captures / "shadow-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware")
               << "\nbox_dimensions_m=1,1,2\ncapsule_dimensions_m=1,1,2\nbeacon_dimensions_m=1,1,2"
               << "\nnear_range_m=" << RenderSettings{}.shadowNearDistanceM
               << "\nwide_range_m=4096\nfar_distance_cap_km=" << view.settings.shadowDistanceKm
               << "\nlog_split_weight=" << view.settings.shadowSplitBlend
               << "\nterrain=" << name(opts_.terrain) << "\nscenarios=15\n";
        return 0;
    }

    int captureStability() {
        std::filesystem::create_directories(opts_.captures);
        SetWindowPos(window_, nullptr, 0, 0, 960, 720, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        const auto sequence = [&](const std::string& name, const Camera& view) {
            renderer_->resetTemporalHistory();
            for (int frame = 0; frame < 64; ++frame) drawTerrain(view, {});
            for (int frame = 0; frame < 32; ++frame)
                drawTerrain(view, {}, opts_.captures / ("taa-stability-" + name + "-" + std::to_string(frame) + ".bmp"), true);
        };
        Camera orbit = camera();
        orbit.timeSeconds = 0;
        orbit.eye = Vec{0,-0.3,2.5} * planetRadius;
        orbit.forward = unit(orbit.eye * -1); orbit.right = unit(cross(orbit.forward, {0,1,0}));
        orbit.up = cross(orbit.right, orbit.forward); orbit.nearPlane = 10;
        orbit.settings = opts_.render;
        orbit.settings.shadowsEnabled = false;
        Camera clear = orbit; clear.settings.cloudsEnabled = false;
        sequence("clear", clear);
        Camera full = orbit; full.settings.cloudSampling = 0;
        sequence("orbit-full", full);
        sequence("orbit-checker", orbit);
        Camera horizon = orbit;
        horizon.eye = {0,0,planetRadius + 18000}; horizon.forward = unit(Vec{1,0,-0.14});
        horizon.right = {0,-1,0}; horizon.up = cross(horizon.right,horizon.forward); horizon.nearPlane = 0.3;
        horizon.settings.cloudCoverage = 0.75;
        sequence("horizon-checker", horizon);
        Camera quarter = horizon; quarter.settings.cloudSampling = 2;
        sequence("horizon-quarter", quarter);
        Camera noJitter = horizon; noJitter.settings.taaJitter = 0;
        sequence("horizon-no-projection-jitter", noJitter);
        Camera noRayJitter = horizon; noRayJitter.settings.cloudRayJitter = 0;
        sequence("horizon-no-ray-jitter", noRayJitter);
        return 0;
    }

    int captureTemporal() {
        std::filesystem::create_directories(opts_.captures);
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        const Vec origin{0, 0, planetRadius + 3000};
        std::vector<Vertex> floor;
        Shape tile = sampleShape(3, {0,0,1}); tile.size = {6, 6, 0.15};
        for (int y = -12; y <= 12; ++y) for (int x = -12; x <= 12; ++x)
            appendBox(floor, tile, origin + Vec{x * 12.0, y * 12.0, -0.15},
                      color(((x + y) & 1) ? Vec{0.045,0.045,0.045} : Vec{0.8,0.8,0.8}, 254));
        Shape slat = tile; slat.size = {0.12, 65, 0.3};
        const double angle = 0.47;
        slat.axes = {Vec{std::cos(angle),std::sin(angle),0}, Vec{-std::sin(angle),std::cos(angle),0}, Vec{0,0,1}};
        for (int i = -8; i <= 8; ++i) appendBox(floor, slat, origin + Vec{i * 5.0,0,0.3}, color({0.95,0.95,0.95},254));
        renderer_->setTerrain(floor);
        Camera view{};
        view.eye = origin + Vec{3,-150,95};
        view.forward = unit(origin - view.eye); view.right = unit(cross(view.forward, {0,0,1}));
        view.up = cross(view.right, view.forward); view.nearPlane = 0.3; view.farPlane = 100000;
        view.settings.cloudsEnabled = false; view.settings.atmosphereEnabled = false;
        view.settings.shadowsEnabled = false; view.settings.taaSharpen = 0;
        const auto capture = [&](const std::string& name, const Camera& camera, const std::vector<Vertex>& objects = std::vector<Vertex>{}) {
            drawTerrain(camera, objects, opts_.captures / (name + ".bmp"), true);
        };
        Camera off = view; off.settings.taaEnabled = false;
        capture("taa-off", off);
        renderer_->resetTemporalHistory();
        Camera reference = view; reference.settings.taaHistoryWeight = 0;
        for (int i = 0; i < 16; ++i) capture("taa-reference-" + std::to_string(i), reference);
        renderer_->resetTemporalHistory();
        for (int i = 0; i < 32; ++i) drawTerrain(view, {});
        capture("taa-static", view);
        if (!renderer_->diagnostics().temporalHistoryValid || renderer_->diagnostics().taaHistoryPixels < 1000)
            throw std::runtime_error("TAA did not accumulate a valid history");
        Shape moving = sampleShape(3, {0,0,1}); moving.size = {7,7,9};
        std::vector<Vertex> body;
        for (int frame = 0; frame < 24; ++frame) {
            body.clear();
            appendBox(body, moving, origin + Vec{-32 + frame * 2.8,0,9}, color({0.8,0.045,0.02},254));
            for (auto& vertex : body) vertex.motionId = 123;
            if (frame == 23) capture("taa-moving", view, body);
            else drawTerrain(view, body);
        }
        if (renderer_->diagnostics().movingObjectPixels < 100)
            throw std::runtime_error("Moving rigid-body vertices did not produce object motion vectors");
        capture("taa-moving-reference", off, body);
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 16; ++frame) {
            Camera pan = view; pan.eye = pan.eye + Vec{frame * 0.6,0,0}; drawTerrain(pan, {});
            if (frame == 15) capture("taa-camera-pan", pan);
        }
        Camera cut = view; cut.eye = cut.eye + Vec{1000000,0,0};
        capture("taa-camera-cut", cut);
        if (renderer_->diagnostics().temporalHistoryValid) throw std::runtime_error("Camera cut retained stale TAA history");
        renderer_->resetTemporalHistory(); capture("taa-cut-reference", cut);
        for (int i = 0; i < 16; ++i) drawTerrain(view, {});
        SetWindowPos(window_, nullptr, 0, 0, 1200, 850, SWP_NOMOVE | SWP_NOZORDER);
        capture("taa-resized", view);
        if (renderer_->diagnostics().temporalHistoryValid) throw std::runtime_error("Resize retained stale TAA history");
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        // Rebase both camera and planet without a fictitious 1e12 m motion.
        // Binary-exact visible geometry isolates temporal reprojection from the
        // source-coordinate quantization of the subpixel diagonal slats at 1e12 m.
        std::vector<Vertex> precisionFloor, precisionBody;
        Shape exactTile = tile; exactTile.size.z = 0.125;
        for (int y = -12; y <= 12; ++y) for (int x = -12; x <= 12; ++x)
            appendBox(precisionFloor, exactTile, origin + Vec{x * 12.0,y * 12.0,-0.125},
                      color(((x + y) & 1) ? Vec{0.045,0.045,0.045} : Vec{0.8,0.8,0.8},254));
        appendBox(precisionBody, moving, origin + Vec{32,0,9}, color({0.8,0.045,0.02},254));
        for (auto& vertex : precisionBody) vertex.motionId = 123;
        renderer_->setTerrain(precisionFloor);
        for (int i = 0; i < 16; ++i) drawTerrain(view, precisionBody);
        capture("taa-precision-base", view, precisionBody);
        const Vec translation{1e12,-1e12,1e12};
        auto shiftedFloor = precisionFloor, shiftedBody = precisionBody;
        for (auto& vertex : shiftedFloor) vertex.position = vertex.position + translation;
        for (auto& vertex : shiftedBody) vertex.position = vertex.position + translation;
        renderer_->setTerrain(shiftedFloor);
        Camera shifted = view; shifted.eye = shifted.eye + translation; shifted.planetCenter = translation;
        for (int i = 0; i < 16; ++i) drawTerrain(shifted, shiftedBody);
        capture("taa-precision-translated", shifted, shiftedBody);

        rebuild();
        Camera clouds = camera();
        clouds.eye = Vec{0,-0.3,2.5} * planetRadius;
        clouds.forward = unit(clouds.eye * -1); clouds.right = unit(cross(clouds.forward,{0,1,0}));
        clouds.up = cross(clouds.right,clouds.forward); clouds.nearPlane = 10;
        clouds.settings.taaEnabled = true; clouds.settings.cloudsEnabled = true;
        clouds.settings.cloudTemporalEnabled = true; clouds.settings.taaSharpen = 0;
        std::array<std::uint64_t,3> steps{};
        for (int pattern = 0; pattern < 3; ++pattern) {
            clouds.settings.cloudSampling = pattern;
            renderer_->resetTemporalHistory();
            for (int i = 0; i < 32; ++i) drawTerrain(clouds, {});
            capture("taa-cloud-pattern-" + std::to_string(pattern), clouds);
            steps[std::size_t(pattern)] = renderer_->diagnostics().cloudRaySteps;
            if (pattern && renderer_->diagnostics().cloudSkippedPixels == 0)
                throw std::runtime_error("Sparse cloud sampling did not skip any raymarches");
        }
        clouds.settings.taaEnabled = false;
        capture("taa-cloud-no-taa", clouds);
        if (renderer_->diagnostics().cloudSkippedPixels || renderer_->diagnostics().cloudFallbackPixels)
            throw std::runtime_error("Disabling TAA left sparse cloud rendering enabled");
        clouds.settings.taaEnabled = true;
        capture("taa-cloud-reenabled", clouds);
        if (renderer_->diagnostics().temporalHistoryValid || renderer_->diagnostics().cloudSkippedPixels)
            throw std::runtime_error("Enabling TAA reused invalid cloud history");
        if (!steps[0] || steps[1] >= steps[0] * 0.75 || steps[2] >= steps[0] * 0.55)
            throw std::runtime_error("Cloud temporal reconstruction did not reduce primary raymarch work");
        // A foreground object is introduced and removed WITHOUT clearing history.
        // Newly visible cloud pixels must trace immediately, even on skipped phases.
        Camera foreground = clouds;
        foreground.eye = {0,0,planetRadius + 2000}; foreground.forward = {0,0,1};
        foreground.right = {1,0,0}; foreground.up = {0,1,0}; foreground.nearPlane = 0.3;
        foreground.settings.cloudCoverage = 1; foreground.settings.shadowsEnabled = false;
        foreground.settings.cloudSampling = 2;
        std::vector<Vertex> blocker;
        Shape plate = sampleShape(3,{0,0,1}); plate.size = {20000,20000,5};
        appendBox(blocker, plate, foreground.eye + Vec{0,0,500}, color({0.65,0.08,0.025},254));
        for (auto& vertex : blocker) vertex.motionId = 888;
        for (int i = 0; i < 16; ++i) drawTerrain(foreground, {});
        capture("taa-cloud-occluded", foreground, blocker);
        capture("taa-cloud-occluded-reference", [&] { auto v = foreground; v.settings.taaEnabled = false; return v; }(), blocker);
        for (int i = 0; i < 16; ++i) drawTerrain(foreground, blocker);
        capture("taa-cloud-disoccluded", foreground);
        const auto disoccluded = renderer_->diagnostics();
        if (!disoccluded.cloudSkippedPixels || disoccluded.cloudFallbackPixels < disoccluded.cloudSkippedPixels * 0.9 ||
            disoccluded.maxCloudOpacity < 0.1)
            throw std::runtime_error("Disoccluded sparse cloud pixels did not raymarch missing history");
        renderer_->resetTemporalHistory(); capture("taa-cloud-disoccluded-reference", foreground);
        Camera wind = foreground;
        wind.eye.z = planetRadius + 18000; wind.forward = unit(Vec{1,0,-0.14});
        wind.right = {0,-1,0}; wind.up = cross(wind.right,wind.forward);
        wind.settings.cloudWindSpeed = 250; wind.settings.cloudFormationKm = 18;
        for (int i = 0; i < 32; ++i) { wind.timeSeconds = i / 60.0; drawTerrain(wind, {}); }
        wind.timeSeconds = 32 / 60.0; capture("taa-cloud-wind", wind);
        std::ofstream report(opts_.captures / "temporal-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware") << "\nfull_steps=" << steps[0]
               << "\nchecker_steps=" << steps[1] << "\nquarter_steps=" << steps[2] << "\nscenarios=passed\n";
        return 0;
    }

    int captureCloudStorm() {
        std::filesystem::create_directories(opts_.captures);
        const auto sites=makeCloudStormSites(std::uint32_t(opts_.seed));
        const Vec focus=planet_.preset()==TerrainPreset::Ecology?planet_.alpineRegion().up:Vec{.45,.25,.86};
        const auto score=[&](const CloudStormSite& s) {
            return dot(focus,s.up)+.22*dot(sunlightAt(s.up),s.up)+s.rise*.000004;
        };
        const auto selected=std::max_element(sites.begin(),sites.end(),[&](const auto& a,const auto& b) { return score(a)<score(b); });
        if (selected==sites.end()) throw std::runtime_error("No convective cloud sites in generated weather");
        const auto& storm=*selected;
        Vec up=storm.up;
        const Vec wind{.62,.31,.72};
        const Vec east=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
        const Vec tangent=unit(east*.25-cross(up,east));
        const double base=opts_.render.cloudBaseKm*1000+390;
        const Vec root=up*(planetRadius+base);
        renderer_->clearTerrain();
        renderer_->setClipmapLines({});
        renderer_->enableCloudGpuTiming();
        std::ofstream timings(opts_.captures/"storm-timing.csv");
        timings.exceptions(std::ios::badbit|std::ios::failbit);
        timings << "view,frame,integration_ms,reconstruction_ms,total_gpu_ms,storm_cache_ms,storm_cache_updates\n";
        const auto record=[&](const std::string& name,int frame) {
            const auto cloud=renderer_->cloudGpuTiming();
            timings << name << ',' << frame << ',' << cloud.integrationMs << ',' << cloud.reconstructionMs << ','
                    << renderer_->materialGpuTiming().totalMs << ',' << cloud.stormCacheMs << ',' << cloud.stormCacheUpdates << '\n';
        };
        Camera view=camera();
        view.timeSeconds=0;
        view.settings.shadowsEnabled=false;
        view.settings.cloudsEnabled=true;
        view.settings.cloudStormStrength=1;
        view.settings.taaEnabled=false;
        view.sunDirection=sunlightAt(up);
        view.nearPlane=.5;
        const auto look=[&](Vec eye,Vec target) {
            view.eye=eye;
            view.forward=unit(target-eye);
            view.right=unit(cross(view.forward,up));
            view.up=cross(view.right,view.forward);
        };
        const auto fixed=[&](const std::string& name,const Camera& shot,bool capture=true) {
            renderer_->resetTemporalHistory();
            for (int frame=0;frame<18;++frame) {
                renderer_->draw(shot,{});
                if (renderer_->cloudGpuTiming().stormCacheUpdates) record(name+"-cache-build",frame);
            }
            for (int frame=0;frame<80;++frame) {
                renderer_->draw(shot,{});
                record(name,frame);
            }
            if (capture) renderer_->draw(shot,{},opts_.captures/(name+".bmp"),true);
        };
        const auto paired=[&](const std::string& name) {
            fixed(name,view);
            Camera clear=view; clear.settings.cloudStormStrength=0;
            fixed(name+"-off",clear);
        };
        if (opts_.stormFormCaptures) {
            constexpr std::array names{"anvil","twin","line","cumulus"};
            std::array<const CloudStormSite*,names.size()> variants{};
            for (const auto& site:sites) {
                auto& best=variants[unsigned(site.form)];
                if (!site.companion && (!best || score(site)>score(*best))) best=&site;
            }
            std::ofstream report(opts_.captures/"cloud-forms.csv");
            report << "form,site_x,site_y,site_z,radius_m,rise_m,distance_m\n";
            for (unsigned i=0;i<variants.size();++i) {
                if (!variants[i]) throw std::runtime_error("A cloud form has no site in generated weather");
                const auto& site=*variants[i];
                up=site.up;
                view.sunDirection=sunlightAt(up);
                const Vec center=up*(planetRadius+base);
                const Vec eastward=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
                const Vec north=cross(up,eastward);
                const Vec side=i==0?unit(eastward*.25-north):i==3?unit(eastward*.19+north):unit(eastward+north*.16);
                const Vec target=center+up*(site.height()*.52);
                const double distance=i==2?33800:i==3?20600:24200;
                const double altitude=(i==3?1.37:.14)*site.height();
                look(center-side*distance+up*altitude,target);
                fixed(std::string("form-")+names[i],view);
                report << names[i] << ',' << up.x << ',' << up.y << ',' << up.z << ','
                       << site.radius << ',' << site.height() << ',' << length(view.eye-target) << '\n';
            }
            // Frame a tower and its low surroundings from above the cloud deck.
            const CloudStormSite* cluster=nullptr;
            const CloudStormSite* neighbor=nullptr;
            double clusterScore=-1;
            for (const auto& primary:sites) {
                if (primary.companion || primary.form!=CloudStormForm::Anvil) continue;
                const double quality=score(primary);
                if (quality<clusterScore) continue;
                const auto companion=std::find_if(sites.begin(),sites.end(),[&](const CloudStormSite& site) {
                    return site.companion && site.form==CloudStormForm::Cumulus &&
                           length(site.up-primary.up)*planetRadius<30000;
                });
                if (companion!=sites.end()) {
                    clusterScore=quality;
                    cluster=&primary;
                    neighbor=&*companion;
                }
            }
            if (cluster && neighbor) {
                up=unit(cluster->up*2+neighbor->up);
                view.sunDirection=sunlightAt(up);
                const Vec side=unit(neighbor->up-cluster->up);
                const Vec center=up*(planetRadius+base);
                const double separation=length(neighbor->up-cluster->up)*planetRadius;
                look(center+unit(cross(up,side))*(separation*.57+17500)+up*(1.28*cluster->height()),
                     center+up*(.30*cluster->height()));
                fixed("cloud-sea",view);
            }
            const auto& twin=*variants[unsigned(CloudStormForm::TwinTower)];
            up=twin.up;
            view.sunDirection=sunlightAt(up);
            const Vec twinRoot=up*(planetRadius+base);
            const Vec eastward=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
            const Vec left=unit(cross(up,eastward));
            const Vec crossTarget=twinRoot+up*(.60*twin.height())-left*(.50*twin.radius);
            view.settings.taaEnabled=true;
            renderer_->resetTemporalHistory();
            for (int i=0;i<60;++i) {
                look(crossTarget-eastward*(11300-i*182)-up*(1480-i*22),crossTarget+eastward*900);
                renderer_->draw(view,{});
                record("twin-crossing",i);
                if (i%12==0 || i==59)
                    renderer_->draw(view,{},opts_.captures/("twin-crossing-"+std::to_string(i)+".bmp"),true);
            }
            return 0;
        }
        look(root-up*950-tangent*23000,root+up*(storm.rise*.55));
        paired("storm-tower");
        auto unshadowed=view;
        unshadowed.settings.cloudSelfShadowStrength=0;
        fixed("storm-tower-unshadowed",unshadowed,false);
        unshadowed.settings.cloudStormStrength=0;
        fixed("storm-tower-off-unshadowed",unshadowed,false);
        look(root+up*(storm.rise*.95)-tangent*21000,root+up*(storm.rise*.67));
        paired("storm-anvil");
        look(up*(planetRadius+700000)-tangent*183000,root+up*(storm.rise*.60));
        paired("storm-orbit");
        view.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        for (int i=0;i<48;++i) {
            look(root+up*(storm.rise*.53)-tangent*(9000-i*134),root+up*(storm.rise*.58));
            renderer_->draw(view,{});
            record("storm-crossing",i);
        }
        renderer_->draw(view,{},opts_.captures/"storm-crossing.bmp",true);
        std::ofstream report(opts_.captures/"storm-site.txt");
        report << "views=7\nbase_m=" << base << "\ntop_m=" << base+storm.height() << "\ncore_radius_m=" << storm.radius << '\n';
        return 0;
    }

    int captureClouds() {
        std::filesystem::create_directories(opts_.captures);
        const bool previousClouds = opts_.render.cloudsEnabled;
        key('V', true);
        if (opts_.render.cloudsEnabled == previousClouds) throw std::runtime_error("V did not toggle planetary clouds");
        key('V', true);
        SetWindowPos(window_, nullptr, 0, 0, opts_.warp ? 960 : 1280, opts_.warp ? 720 : 900, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        Camera orbit = camera();
        orbit.settings.taaEnabled = false;
        orbit.settings.cloudStormStrength=0;
        orbit.eye = Vec{0, -0.3, 2.5} * planetRadius;
        orbit.forward = unit(orbit.eye * -1);
        orbit.right = unit(cross(orbit.forward, {0, 1, 0}));
        orbit.up = cross(orbit.right, orbit.forward);
        orbit.nearPlane = 10;
        orbit.settings.cloudsEnabled = true;
        orbit.timeSeconds = 0;
        const auto capture = [&](const char* name, const Camera& view) {
            drawTerrain(view, {}, opts_.captures / (std::string(name) + ".bmp"), true);
        };
        capture("cloud-orbit", orbit);
        const auto orbitClouds = renderer_->diagnostics().cloudPixels;
        if (orbitClouds < 500) throw std::runtime_error("Planetary cloud capture produced no significant cloud coverage");
        Camera clear = orbit; clear.settings.cloudsEnabled = false;
        capture("cloud-orbit-off", clear);
        clear = orbit; clear.settings.cloudCoverage = 0;
        capture("cloud-zero-coverage", clear);
        clear = orbit; clear.settings.cloudDensity = 0;
        capture("cloud-zero-density", clear);
        Camera quality = orbit; quality.settings.cloudSteps = 32;
        capture("cloud-orbit-low", quality);
        quality.settings.cloudSteps = 96;
        capture("cloud-orbit-high", quality);
        Camera local = orbit;
        local.eye = {0, 0, planetRadius + 2000};
        local.forward = unit(Vec{1, 0, 0.18});
        local.right = {0, -1, 0}; local.up = cross(local.right, local.forward);
        capture("cloud-below", local);
        local.eye.z = planetRadius + 60000;
        local.forward = unit(Vec{1, 0, -0.22}); local.up = cross(local.right, local.forward);
        capture("cloud-horizon", local);
        local.eye.z = planetRadius + 9000;
        local.forward = {1, 0, 0}; local.up = {0, 0, 1};
        local.settings.cloudCoverage = 1;
        local.settings.cloudWindSpeed = 250;
        capture("cloud-inside", local);
        local.timeSeconds = 600;
        capture("cloud-wind", local);
        local.timeSeconds = 0;
        // Cloud-only captures isolate the actual large-coordinate upload path.
        renderer_->setTerrain({});
        capture("cloud-precision-base", local);
        const Vec translation{1e12, -1e12, 1e12};
        local.eye = local.eye + translation; local.planetCenter = translation;
        capture("cloud-precision-translated", local);
        local.planetCenter = {};
        Camera approach=cloudFlightCamera(.5);
        approach.settings.taaEnabled=false;
        approach.settings.shadowsEnabled=false;
        approach.settings.cloudStormStrength=0;
        const Vec target=cloudFlightTarget(approach.settings);
        approach.eye=target-approach.forward*22000;
        capture("cloud-midrange",approach);
        approach.eye=target-approach.forward*900;
        capture("cloud-crossing-unfiltered",approach);
        approach.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        const Vec landing=approach.eye;
        for (int i=0;i<48;++i) {
            approach.eye=landing-approach.forward*(47-i)*36;
            drawTerrain(approach,{});
        }
        capture("cloud-crossing",approach);
        approach.eye=approach.eye+approach.forward*36;
        capture("cloud-crossing-next",approach);

        local.eye = {0, 0, planetRadius + 2000};
        local.forward = {0, 0, 1}; local.right = {1, 0, 0}; local.up = {0, 1, 0};
        Shape blocker = sampleShape(3, {0, 0, 1}); blocker.size = {20000, 20000, 5};
        std::vector<Vertex> occluder;
        appendBox(occluder, blocker, local.eye + Vec{0, 0, 500}, color({0.6, 0.12, 0.08}, 254));
        renderer_->setTerrain(occluder);
        capture("cloud-occluded-on", local);
        local.settings.cloudsEnabled = false;
        capture("cloud-occluded-off", local);
        std::ofstream report(opts_.captures / "cloud-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware")
               << "\norbit_cloud_pixels=" << orbitClouds
               << "\nprecision_translation=1000000000000\nscenarios=18\n";
        return 0;
    }

    int captureAll() {
        // Keep the existing atmosphere/terrain reference suite independent of
        // the new cloud art direction. --capture-clouds validates clouds.
        opts_.render.cloudsEnabled = false;
        opts_.render.taaEnabled = false;
        const auto referenceSettings = [] {
            RenderSettings settings;
            settings.cloudsEnabled = false;
            settings.taaEnabled = false;
            return settings;
        };
        std::filesystem::create_directories(opts_.captures);
        std::ofstream report(opts_.captures / "validation.txt");
        report.exceptions(std::ios::badbit | std::ios::failbit);
        report << "Direct3D 12 " << (renderer_->isWarp() ? "WARP" : "hardware") << '\n';
        report << "terrain=" << name(opts_.terrain) << '\n';
        for (int i = 0; i < int(methods.size()); ++i) {
            method_ = i;
            selected_ = 0;
            surface_ = false;
            rebuild();
            MSG message{};
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) return 1;
                DispatchMessageW(&message);
            }
            if (closed_) return 1;
            const std::string prefix = name(methods[i]);
            surface_ = false;
            lodTint_ = false;
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-orbit.bmp"));
            if (methods[i] == Method::Grid) {
                Camera orbitClear = camera();
                orbitClear.settings = referenceSettings();
                orbitClear.settings.atmosphereEnabled = false;
                orbitClear.settings.shadowsEnabled = false;
                drawTerrain(orbitClear, objects_, opts_.captures / (prefix + "-orbit-no-effects.bmp"));
                Camera atmosphereCheck = orbitClear;
                atmosphereCheck.settings.atmosphereEnabled = true;
                drawTerrain(atmosphereCheck, objects_, opts_.captures / "grid-atmosphere-100km.bmp");
                atmosphereCheck.settings.atmosphereHeightKm = 300;
                drawTerrain(atmosphereCheck, objects_, opts_.captures / "grid-atmosphere-300km.bmp");
            }
            Camera orbitWire = camera();
            orbitWire.wireframe = true;
            orbitWire.settings.atmosphereEnabled = false;
            drawTerrain(orbitWire, objects_, opts_.captures / (prefix + "-orbit-wireframe.bmp"));
            int maxContacts = 0;
            for (int step = 0; step < 190; ++step) {
                tick();
                maxContacts = std::max(maxContacts, world_->physics.terrainContacts());
            }
            updateTerrain(false);
            // Center the surface capture on the test bodies' original drop location.
            for (std::size_t index = 0; index < invokers_.size(); ++index)
                invokers_[index] = initialInvokerDirection(index, opts_.seed) * planetRadius;
            surface_ = true;
            updateTerrain(false);
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-surface.bmp"));
            const Camera anchored = camera();
            key('C', true);
            if (!freeView_ || length(camera().eye - anchored.eye) > 1e-8 ||
                length(camera().forward - anchored.forward) > 1e-8)
                throw std::runtime_error("Free camera did not preserve the entry view");
            const bool previousWireframe = wireframe_, previousAtmosphere = opts_.render.atmosphereEnabled;
            key('W', true);
            key('A', true);
            if (wireframe_ != previousWireframe || opts_.render.atmosphereEnabled != previousAtmosphere)
                throw std::runtime_error("WASD conflicts with a render shortcut");
            flight_.look(0.12, 0.08);
            flight_.move(1, 1, 0.5, 1, flightSpeed_);
            updateTerrain(false);
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-free.bmp"));
            key(VK_F2, true);
            if (wireframe_ == previousWireframe) throw std::runtime_error("F2 did not toggle wireframe");
            key(VK_F2, true);
            key('H', true);
            if (opts_.render.atmosphereEnabled == previousAtmosphere) throw std::runtime_error("H did not toggle atmosphere");
            key('H', true);
            key('C', true);
            if (freeView_ || length(camera().eye - anchored.eye) > 1e-8)
                throw std::runtime_error("Free camera did not restore the anchored view");
            updateTerrain(false);
            buildObjects();
            Camera noAtmosphere = camera();
            noAtmosphere.settings.atmosphereEnabled = false;
            drawTerrain(noAtmosphere, objects_, opts_.captures / (prefix + "-surface-no-atmosphere.bmp"));
            Camera horizon = camera();
            const Vec up = unit(invokers_[selected_]);
            const auto axes = frameAt(up);
            horizon.eye = up * (planetRadius + 12000);
            horizon.forward = unit(axes[0] - up * 0.04);
            horizon.right = unit(cross(horizon.forward, up));
            horizon.up = cross(horizon.right, horizon.forward);
            horizon.nearPlane = 10;
            drawTerrain(horizon, objects_, opts_.captures / (prefix + "-horizon.bmp"));
            Camera pullback = horizon;
            pullback.eye = up * (planetRadius + 100000);
            pullback.forward = up * -1;
            pullback.right = axes[0];
            pullback.up = cross(pullback.right, pullback.forward);
            pullback.wireframe = true;
            pullback.settings.atmosphereEnabled = false;
            pullback.lodTint = true;
            drawTerrain(pullback, objects_, opts_.captures / (prefix + "-global-lod-wireframe.bmp"));
            action(Wireframe);
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-wireframe.bmp"));
            action(Wireframe);
            showRanges_ = true;
            refreshRanges();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-ranges.bmp"));
            showRanges_ = false;
            refreshRanges();
            report << prefix << " triangles=" << triangles_ << " invokers=" << opts_.invoker.count << " bodies=" << shapes_.size()
                   << " peak_contacts=" << maxContacts << '\n';
            updateFooter();
            // The diagnostic labels and numeric formatting above are ASCII.
            for (const auto* line : {&processMemory_, &terrainMemory_}) {
                for (const wchar_t ch : *line) report.put(static_cast<char>(ch));
                report.put('\n');
            }
            if (maxContacts == 0) throw std::runtime_error("Capture scenario did not observe terrain contact");
            if (methods[i] == Method::Grid && opts_.terrain == TerrainPreset::Mars) captureRemoteMars();
        }
        // End-to-end check of the actual DX12 vertex/camera/planet upload paths
        // with a common trillion-meter world translation.
        const Vec up = unit(invokers_[selected_]);
        Shape box = sampleShape(3, up);
        box.size = {80, 80, 80};
        std::vector<Vertex> precisionGeometry;
        appendBox(precisionGeometry, box, invokers_[selected_] + up * 100, color({0.9, 0.45, 0.2}, 254));
        renderer_->setClipmapLines({});
        renderer_->setTerrain(precisionGeometry);
        Camera translated = camera();
        drawTerrain(translated, {}, opts_.captures / "precision-base.bmp");
        const Vec translation{1e12, -1e12, 1e12};
        for (auto& v : precisionGeometry) v.position = v.position + translation;
        translated.eye = translated.eye + translation;
        translated.planetCenter = translation;
        renderer_->setTerrain(precisionGeometry);
        drawTerrain(translated, {}, opts_.captures / "precision-translated.bmp");
        report << "precision_translation=1000000000000m\n";
        // Known receiver + caster for validating actual CSM/HDR GPU output.
        const Vec origin{0,0,planetRadius + 2000};
        std::vector<Vertex> ground, caster;
        Shape floor = sampleShape(3, {0,0,1}); floor.size = {400,400,2};
        appendBox(ground, floor, origin - Vec{0,0,2}, color({0.85,0.85,0.85}, 254));
        Shape cube = floor; cube.size = {18,18,45};
        appendBox(caster, cube, origin + Vec{0,0,45}, color({0.75,0.3,0.1}, 254));
        Camera validation{};
        validation.settings = referenceSettings();
        validation.eye = origin + Vec{0,-180,145};
        validation.forward = unit(origin + Vec{0,0,20} - validation.eye);
        validation.right = unit(cross(validation.forward, {0,0,1}));
        validation.up = cross(validation.right, validation.forward);
        validation.nearPlane = 0.3; validation.farPlane = 100000;
        renderer_->setTerrain(ground);
        drawTerrain(validation, caster, opts_.captures / "pipeline-csm-on.bmp", true);
        const auto diagnostic = renderer_->diagnostics();
        std::size_t shadowPixels = 0;
        for (auto pixels : diagnostic.shadowPixels) shadowPixels += pixels;
        if (diagnostic.invalidValues || diagnostic.maxHdrComponent <= 1 || diagnostic.geometryPixels < 1000 || !shadowPixels)
            throw std::runtime_error("Deferred/HDR/CSM validation did not produce expected GPU buffers");
        validation.settings.shadowsEnabled = false;
        drawTerrain(validation, caster, opts_.captures / "pipeline-csm-off.bmp");
        validation.settings.exposureEV = 1;
        drawTerrain(validation, caster, opts_.captures / "pipeline-exposure-plus1.bmp");
        RECT saved{}; GetWindowRect(window_, &saved);
        SetWindowPos(window_, nullptr, 0, 0, 1100, 700, SWP_NOMOVE | SWP_NOZORDER);
        drawTerrain(validation, caster, opts_.captures / "pipeline-resized.bmp", true);
        SetWindowPos(window_, nullptr, 0, 0, saved.right - saved.left, saved.bottom - saved.top, SWP_NOMOVE | SWP_NOZORDER);
        drawTerrain(validation, caster, opts_.captures / "pipeline-restored.bmp");
        report << "pipeline=deferred HDR_RGBA16F CSM4\nhdr_max_component=" << diagnostic.maxHdrComponent
               << "\nshadow_depth_pixels=" << shadowPixels << "\nd3d12_debug_layer=" << diagnostic.debugLayer << '\n';

        validation.settings = referenceSettings();
        for (int edge : shadowResolutions) {
            if (edge == RenderSettings{}.shadowResolution) continue;
            validation.settings.shadowResolution = edge;
            const auto name = "pipeline-shadow-" + std::to_string(edge) + ".bmp";
            drawTerrain(validation, caster, opts_.captures / name, true);
        }
        validation.settings = referenceSettings();
        validation.settings.toneMapping = ToneMapping::Reinhard;
        drawTerrain(validation, caster, opts_.captures / "pipeline-tone-reinhard.bmp");
        validation.settings.toneMapping = ToneMapping::Linear;
        drawTerrain(validation, caster, opts_.captures / "pipeline-tone-linear.bmp");
        validation.settings = referenceSettings();
        validation.settings.atmosphereHeightKm = 18;
        validation.settings.rayleighHeightKm = 4;
        validation.settings.mieHeightKm = 0.6;
        validation.settings.rayleighStrength = 5;
        validation.settings.mieStrength = 3;
        validation.settings.mieAnisotropy = 0.55;
        drawTerrain(validation, caster, opts_.captures / "pipeline-atmosphere-tuned.bmp");
        captureInvokerControls();
        report << "invoker_controls=passed\n";
        if (opts_.terrain == TerrainPreset::Classic) {
            for (const auto preset : {TerrainPreset::Mars, TerrainPreset::Volcanic, TerrainPreset::Classic}) {
                selectCaptureItem(TerrainStyle, int(preset));
                const Vec target = invokers_[selected_], direction = unit(target);
                const auto hit = world_->physics.ray(target + direction * 250, target - direction * 250);
                if (planet_.preset() != preset || camera().terrain != preset || triangles_ == 0 ||
                    !invokerGround_[selected_].ready ||
                    std::abs(planet_.sdf(invokerLodSources_[selected_])) > 0.001 || hit.state != Hit::State::Contact)
                    throw std::runtime_error("Terrain dropdown did not replace both the rendered and collision fields");
            }
            report << "terrain_controls=passed\n";
        }
        return 0;
    }

    // The reference arm uses exactly the same targets and casts with terrain alone.
    ModelInstances stressModelInstances() const {
        ModelInstances result;
        if (opts_.stressModel.empty()) return result;
        const auto asset = ModelAsset::loadObj(opts_.stressModel, opts_.modelSpacing, opts_.modelCoarsestSpacing);
        const auto box = asset->bounds();
        const Vec pivot{box.center().x, box.center().y, box.lo.z};
        for (const auto source : invokerLodSources_) {
            const auto tangent = frameAt(unit(source))[0];
            const Vec ground = planet_.surface(unit(source + tangent * 2));
            ModelTransform pose{ground, frameAt(unit(ground)), 1};
            pose.position = ground + pose.axes[2] * 0.3 - pose.direction(pivot);
            result.push_back({result.size() + 1, asset, pose});
        }
        return result;
    }

    void measureStressModelCasts(const ModelInstances& placements) const {
        if (placements.empty()) return;
        std::ofstream out(opts_.captures / "model-stress-casts.csv");
        out << "case,queries,contacts,model_hits,unresolved,p50_us,p95_us\n";
        for (int kind = 0; kind < 4; ++kind) {
            const char* names[] = {"ray", "sphere", "capsule", "box"};
            const ShapeKind kinds[] = {ShapeKind::Sphere, ShapeKind::Sphere, ShapeKind::Capsule, ShapeKind::Box};
            std::vector<double> times;
            std::size_t contacts = 0, modelHits = 0, unresolved = 0;
            for (int pass = -1; pass < 12; ++pass) for (const auto& model : placements) {
                const auto box = model.asset->bounds();
                Vec local = box.center();
                local.x += 0.025 * pass;
                local.z = box.hi.z + 2;
                const auto from = model.transform.point(local);
                local.z = box.lo.z - 3;
                const auto to = model.transform.point(local);
                const Shape shape{kinds[kind], {0.18, 0.18, 0.22}, model.transform.axes};
                const auto start = Clock::now();
                const auto hit = kind == 0 ? world_->physics.ray(from, to) : world_->physics.sweep(shape, from, to);
                const double us = milliseconds(start) * 1000;
                if (pass < 0) continue;
                times.push_back(us);
                contacts += hit.state == Hit::State::Contact;
                modelHits += hit.state == Hit::State::Contact && hit.instance == model.id;
                unresolved += hit.state == Hit::State::Unresolved;
            }
            std::sort(times.begin(), times.end());
            out << names[kind] << ',' << times.size() << ',' << contacts << ',' << modelHits << ',' << unresolved << ','
                << times[std::size_t(std::ceil(times.size() * 0.5)) - 1] << ','
                << times[std::size_t(std::ceil(times.size() * 0.95)) - 1] << '\n';
        }
    }

    int captureInvokerStress() {
        if (opts_.terrain != TerrainPreset::Ecology) selectCaptureItem(TerrainStyle, int(TerrainPreset::Mars));
        // A detached near-surface view exercises GPU page residency without
        // making camera attachment responsible for any actor's CPU requests.
        const Vec cameraGround = invokerLodSources_.front(), cameraUp = unit(cameraGround);
        freeView_ = true;
        flight_.reset(cameraGround + cameraUp * 12, unit(frameAt(cameraUp)[0] - cameraUp * 0.4), cameraUp);
        auto settings = opts_.invoker;
        settings.count = opts_.clipmapCaptureCount;
        applyInvokerSettings(settings);
        if (controlling_ || manualControl_) throw std::runtime_error("Stress test unexpectedly attached a camera");
        if (settings.cruiseSpeed <= 0) throw std::invalid_argument("Invoker stress capture requires a positive cruise speed");
        const auto expectedMoving = std::size_t(settings.count);
        if (invokers_.size() != expectedMoving) throw std::runtime_error("The stress population was reduced below the requested count");
        const auto fineCount = [&] {
            std::size_t ready = 0;
            for (Vec source : invokerLodSources_) ready += world_->hasFinestLod(source);
            return ready;
        };
        const auto checkRequest = [&] {
            const auto forecast = terrainForecast();
            if (forecast.minimumLod.size() != invokers_.size() + 1 ||
                std::any_of(forecast.minimumLod.begin(), forecast.minimumLod.end(), [](int lod) { return lod != 0; }))
                throw std::runtime_error("An unattached Invoker did not request the complete LOD hierarchy");
        };
        const auto advance = [&](double* physicsMs = nullptr) {
            tick(physicsMs);
            if (controlling_ || manualControl_ || movingInvokerCount_ != expectedMoving)
                throw std::runtime_error("The configured population did not advance together without attach");
        };
        // This check runs while the new actors still have no fine terrain.
        const auto initialSources = invokerLodSources_;
        for (int frame = 0; frame < 60; ++frame) advance();
        checkRequest();
        {
            std::ofstream contract(opts_.captures / "stress-contract.txt");
            contract << "requested_invokers=" << settings.count << "\nactual_invokers=" << invokers_.size()
                     << "\nlod0_cells_per_edge=" << lod0Cells_ << "\nvoxel_spacing_m=" << opts_.voxelDensity
                     << "\nattached=0\nmoving_before_fine_terrain=" << movingInvokerCount_
                     << "\nready_before_warmup=" << fineCount() << "\nrequested_lod0=" << invokers_.size()
                     << "\nadditional_camera_sources=1\nall_request_minimum_lod_zero=passed\nscenarios=passed\n";
            std::ofstream sources(opts_.captures / "stress-sources.csv");
            sources << std::setprecision(17) << "invoker,minimum_lod,start_x,start_y,start_z,current_x,current_y,current_z,route_phase\n";
            for (std::size_t i = 0; i < invokers_.size(); ++i) {
                const Vec start = initialSources[i], current = invokerLodSources_[i];
                sources << i + 1 << ",0," << start.x << ',' << start.y << ',' << start.z << ','
                        << current.x << ',' << current.y << ',' << current.z << ',' << invokerRoutes_[i].phase() << '\n';
            }
        }
        if (opts_.invokerContractCaptures) return 0;
        const auto modelPlacements = stressModelInstances();
        if (!modelPlacements.empty() && !opts_.stressModelBaseline) {
            modelInstances_ = modelPlacements;
            world_->setModelInstances(modelInstances_);
        }

        std::ofstream progress(opts_.captures / "stress-progress.csv");
        progress << "phase,elapsed_ms,moving,invokers,lod0_ready,working_set_mib,private_commit_mib,triangles,full_ranges,"
                    "voxel_mib,mesh_aabb_mib,cpu_mesh_mib,collision_mib,metadata_mib,gpu_process_mib,"
                    "sample_dag_bytes,world_dag_bytes,world_dag_branches,ecology_tiles,ecology_fading_tiles,ecology_instances\n";
        const auto checkpoint = [&](const char* phase, double elapsed) {
            PROCESS_MEMORY_COUNTERS_EX memory{};
            GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
            const auto terrain = world_->terrainMemory();
            const auto* dag = world_->terrainDag();
            const auto* vegetation = ecology_ ? ecology_->snapshot() : nullptr;
            const auto gpu = renderer_->gpuMemoryInfo();
            constexpr double mib = 1024.0 * 1024.0;
            const bool simulating = (opts_.invokerMovingLoadCaptures && std::strcmp(phase, "warmup") == 0) ||
                std::strcmp(phase, "moving") == 0 || std::strcmp(phase, "before_warmup") == 0;
            progress << phase << ',' << elapsed << ',' << (simulating ? movingInvokerCount_ : 0) << ',' << invokers_.size() << ','
                     << fineCount() << ',' << memory.WorkingSetSize / mib << ','
                     << memory.PrivateUsage / mib << ',' << triangles_ << ',' << world_->streamingStatus().fullRanges << ','
                     << terrain.fields / mib << ',' << terrain.meshAabb / mib << ',' << terrain.meshes / mib << ','
                     << terrain.physics / mib << ',' << terrain.metadata / mib << ',' << gpu.usage / mib
                     << ',' << (dag ? dag->fieldBytes() : 0) << ',' << (dag ? dag->indexBytes() : 0)
                     << ',' << (dag ? dag->branchCount() : 0)
                     << ',' << (vegetation ? vegetation->activeTiles : 0) << ',' << (vegetation ? vegetation->fadingTiles : 0)
                     << ',' << (vegetation ? vegetation->instances.size() : 0) << '\n';
            progress.flush();
        };
        checkpoint("before_warmup", 0);
        bool verifiedCenters = false;
        std::ofstream loadReport(opts_.captures / "load-publications.csv");
        loadReport << "phase,elapsed_ms,centers,full_ranges,built,removed,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms,storage_cpu_ms,"
                      "physics_ms,reused_triangles,moved_sources,pending_sources,sdf_worker_peak\n";
        const auto waitForTerrain = [&](const char* phase, bool refresh = false) {
            const auto start = Clock::now();
            double lastReport = -1000;
            auto lastFrame = start;
            double accumulator = 0;
            for (;;) {
                if (opts_.invokerMovingLoadCaptures && std::strcmp(phase, "warmup") == 0) {
                    const auto now = Clock::now();
                    const double elapsed = std::clamp(std::chrono::duration<double>(now - lastFrame).count(), 0.0, 0.1);
                    lastFrame = now;
                    accumulator += elapsed;
                    while (accumulator >= dt) { advance(); accumulator -= dt; }
                    trackClipmapMotion(camera().eye, elapsed);
                }
                if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*published, false);
                    const auto status = world_->streamingStatus();
                    loadReport << phase << ',' << milliseconds(start) << ',' << status.centers << ',' << status.fullRanges << ','
                        << published->build.built << ',' << published->build.removed << ',' << published->updateMs << ','
                        << published->selectMs << ',' << published->build.sampleMs << ',' << published->build.meshMs << ','
                        << published->build.storageMs << ',' << published->physicsLoadMs << ',' << published->build.reusedTriangles
                        << ',' << published->movedSources << ',' << published->pendingSources << ',' << published->sdfWorkerPeak << '\n';
                    loadReport.flush();
                    checkpoint(phase, milliseconds(start));
                    if (!verifiedCenters && fineCount() == invokers_.size()) {
                        verifyInvokerCenters();
                        verifiedCenters = true;
                    }
                    if (!refresh && (opts_.invokerLod0Captures || !world_->streamingStatus().pending()) &&
                        fineCount() == invokers_.size() && !published->pendingSources) break;
                    refresh = false;
                    requestTerrainUpdate(camera().eye);
                }
                drawTerrain(camera(), {});
                const double elapsed = milliseconds(start);
                if (elapsed - lastReport >= 1000) { checkpoint(phase, elapsed); lastReport = elapsed; }
            }
            const double elapsed = milliseconds(start);
            checkpoint(phase, elapsed);
            return elapsed;
        };
        // Warm-up holds the entire population at once, only in this benchmark.
        // Normal operation never pauses actors to wait for terrain.
        const double warmupSimulationStart = simulationTime_;
        if (!requestTerrainUpdate(camera().eye)) throw std::runtime_error("Could not start full-population warm-up");
        const double warmupMs = waitForTerrain("warmup");
        const double warmupSimulationSeconds = simulationTime_ - warmupSimulationStart;
        if (fineCount() != invokers_.size()) throw std::runtime_error("Warm-up did not load every requested Invoker LOD0");
        const auto warmupFullRanges = world_->streamingStatus().fullRanges;
        const auto modelStats = [&] {
            const auto* models = world_->models();
            std::size_t resident = 0;
            if (models) for (const auto& instance : models->instances()) resident += instance.voxels != nullptr;
            return std::make_pair(resident, models ? models->voxelBytes() : 0);
        };
        const auto warmupModels = modelStats();
        if (!opts_.invokerLod0Captures && warmupFullRanges != invokers_.size())
            throw std::runtime_error("Warm-up did not load every requested Invoker range");
        const auto motionStart = invokerLodSources_;
        std::ofstream frames(opts_.captures / "stress-frames.csv");
        frames << "frame,simulation_s,frame_ms,tick_ms,simulation_ticks,moving,invokers,lod0_ready,requested_lod0,update_pending,"
                  "built_chunks,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms,moved_sources,pending_sources,"
                  "physics_ms,navigation_ms,publication_ms,draw_ms,gpu_ms,present_ms,fence_wait_ms,sdf_worker_peak,model_prepare_ms\n";
        std::vector<double> frameTimes, tickTimes, updateTimes, modelPrepareTimes;
        std::size_t minReady = invokers_.size(), publications = 0, built = 0;
        constexpr int targetTicks = 600;
        int ticks = 0, frame = 0;
        int movingSdfWorkerPeak = 0;
        double accumulator = dt;
        renderer_->setFramePipelining(true);
        auto previous = Clock::now();
        const auto steadyStart = previous;
        while (ticks < targetTicks) {
            const auto frameStart = Clock::now();
            const double elapsed = std::clamp(std::chrono::duration<double>(frameStart - previous).count(), 0.0, 0.1);
            previous = frameStart;
            accumulator += elapsed;
            const auto tickStart = Clock::now();
            int frameTicks = 0;
            double physicsMs = 0;
            while (accumulator >= dt && ticks < targetTicks) {
                advance(&physicsMs); accumulator -= dt; ++ticks; ++frameTicks;
            }
            const double tickMs = milliseconds(tickStart);
            if (frameTicks) tickTimes.push_back(tickMs / frameTicks);
            const auto publicationStart = Clock::now();
            const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); });
            if (published) {
                applyTerrain(*published, false);
                movingSdfWorkerPeak = std::max(movingSdfWorkerPeak, published->sdfWorkerPeak);
                if (published->modelPrepareMs > 0) modelPrepareTimes.push_back(published->modelPrepareMs);
                if (published->build.built || published->build.removed) {
                    ++publications; built += published->build.built; updateTimes.push_back(published->updateMs);
                }
            }
            const double publicationMs = milliseconds(publicationStart);
            const auto view = camera();
            trackClipmapMotion(view.eye, elapsed);
            checkRequest();
            requestTerrainUpdate(view.eye);
            const auto drawStart = Clock::now();
            drawTerrain(view, {});
            const double drawMs = milliseconds(drawStart);
            const auto renderTiming = renderer_->materialGpuTiming();
            const double frameMs = milliseconds(frameStart);
            frameTimes.push_back(frameMs);
            const auto ready = fineCount();
            minReady = std::min(minReady, ready);
            frames << frame++ << ',' << ticks * dt << ',' << frameMs << ',' << tickMs << ',' << frameTicks << ','
                   << movingInvokerCount_ << ',' << invokers_.size() << ',' << ready << ',' << invokers_.size() << ','
                   << world_->updatePending() << ',' << (published ? published->build.built : 0) << ','
                   << (published ? published->updateMs : 0) << ',' << (published ? published->selectMs : 0) << ','
                   << (published ? published->build.sampleMs : 0) << ',' << (published ? published->build.meshMs : 0)
                   << ',' << (published ? published->movedSources : 0) << ',' << (published ? published->pendingSources : 0)
                   << ',' << physicsMs << ',' << tickMs - physicsMs << ',' << publicationMs << ',' << drawMs
                   << ',' << renderTiming.totalMs << ',' << renderTiming.presentMs << ',' << renderTiming.fenceWaitMs
                   << ',' << (published ? published->sdfWorkerPeak : 0)
                   << ',' << (published ? published->modelPrepareMs : 0) << '\n';
            if (frame % 60 == 0) { frames.flush(); checkpoint("moving", milliseconds(steadyStart)); }
        }
        frames.close();
        const double steadyMs = milliseconds(steadyStart);
        renderer_->setFramePipelining(false);
        const auto readyBeforeDrain = fineCount();
        double drainMs = 0;
        clipmapForecast_.displacement.clear();
        if (opts_.invokerLod0Captures && world_->updatePending()) {
            // The first publication can target positions captured before the
            // stop. Drain at least one request made at the final positions.
            drainMs = waitForTerrain("drain", true);
        } else {
            if (world_->updatePending()) drainMs += waitForTerrain("drain");
            if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, opts_.invokerLod0Captures, terrainForecast()))
                throw std::runtime_error("Could not request the final stress snapshot");
            drainMs += waitForTerrain("final_snapshot");
        }
        if (fineCount() != invokers_.size()) throw std::runtime_error("Final snapshot did not load every moving Invoker");
        verifyInvokerCenters();
        double minDistance = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec a = unit(motionStart[i]), b = unit(invokerLodSources_[i]);
            minDistance = std::min(minDistance, planetRadius * std::atan2(length(cross(a, b)), dot(a, b)));
        }
        const auto percentile = [](std::vector<double> values, double p) {
            if (values.empty()) return 0.0;
            std::sort(values.begin(), values.end());
            return values[std::max<std::size_t>(1, std::size_t(std::ceil(values.size() * p))) - 1];
        };
        PROCESS_MEMORY_COUNTERS_EX memory{};
        GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
        measureStressModelCasts(modelPlacements);
        const auto finalModels = modelStats();
        const auto* ecology = ecology_ ? ecology_->snapshot() : nullptr;
        const auto sdf = world_->sdfThreadStatus();
        std::ofstream report(opts_.captures / "stress-validation.txt");
        report << "terrain=" << name(planet_.preset()) << "\nbackend=" << name(methods[std::size_t(method_)])
               << "\ndag_encoding=" << name(opts_.dagEncoding)
               << "\nsdf_threads_requested=" << sdf.requested << "\nsdf_threads_limit=" << sdf.limit
               << "\nsdf_threads_available=" << sdf.available << "\nsdf_worker_peak_published_while_moving=" << movingSdfWorkerPeak
               << "\nclipmap=" << world_->clipmapEnabled() << "\nlod0_only=" << opts_.invokerLod0Captures
               << "\ninvokers=" << invokers_.size() << "\nattached=0\nrequested_lod0=" << invokers_.size()
               << "\nlod0_cells_per_edge=" << lod0Cells_ << "\nvoxel_spacing_m=" << opts_.voxelDensity
               << "\nmode=" << (settings.mode == InvokerCruiseMode::Area ? "area" : "great-circle")
               << "\ncruise_speed_mps=" << settings.cruiseSpeed << "\nprewarmup_all_advance=passed"
               << "\nwarmup_simulation_paused=" << !opts_.invokerMovingLoadCaptures << "\ndrain_simulation_paused=1"
               << "\nwarmup_ms=" << warmupMs << "\nwarmup_lod0_ready=" << invokers_.size()
               << "\nwarmup_full_ranges=" << warmupFullRanges
               << "\nsteady_simulation_s=" << ticks * dt << "\nsteady_wall_ms=" << steadyMs
               << "\nsteady_frames=" << frame << "\nsteady_fps=" << frame * 1000.0 / steadyMs
               << "\nsteady_ticks=" << ticks << "\nall_ticks_moving=" << expectedMoving
               << "\nmin_surface_displacement_m=" << minDistance << "\nmin_lod0_ready_while_moving=" << minReady
               << "\nready_before_drain=" << readyBeforeDrain << "\ndrain_ms=" << drainMs
               << "\nchanged_publications=" << publications << "\nbuilt_while_moving=" << built
               << "\nmodel_instances=" << (opts_.stressModelBaseline ? 0 : modelPlacements.size())
               << "\nwarmup_model_resident=" << warmupModels.first << "\nwarmup_model_voxel_bytes=" << warmupModels.second
               << "\nfinal_model_resident=" << finalModels.first << "\nfinal_model_voxel_bytes=" << finalModels.second
               << "\nmodel_prepare_p95_ms=" << percentile(modelPrepareTimes, 0.95)
               << "\necology_tiles=" << (ecology ? ecology->activeTiles : 0)
               << "\necology_fading_tiles=" << (ecology ? ecology->fadingTiles : 0)
               << "\necology_instances=" << (ecology ? ecology->instances.size() : 0)
               << "\nframe_p50_ms=" << percentile(frameTimes, 0.5) << "\nframe_p95_ms=" << percentile(frameTimes, 0.95)
               << "\ntick_p95_ms=" << percentile(tickTimes, 0.95) << "\nchanged_update_p95_ms=" << percentile(updateTimes, 0.95)
               << "\nfinal_lod0_ready=" << fineCount() << "\ntriangles=" << triangles_
               << "\nwarmup_moving=" << opts_.invokerMovingLoadCaptures
               << "\nwarmup_simulation_s=" << warmupSimulationSeconds
               << "\nworking_set_mib=" << memory.WorkingSetSize / (1024.0 * 1024.0)
               << "\npeak_working_set_mib=" << memory.PeakWorkingSetSize / (1024.0 * 1024.0)
               << "\nprivate_commit_mib=" << memory.PrivateUsage / (1024.0 * 1024.0)
               << "\nclouds=" << opts_.render.cloudsEnabled << "\natmosphere=" << opts_.render.atmosphereEnabled
               << "\nshadows=" << opts_.render.shadowsEnabled << "\ntaa=" << opts_.render.taaEnabled
               << "\nvsync=" << opts_.render.vsyncEnabled << "\nwarp=" << renderer_->isWarp()
               << "\nscenarios=passed\n";
        return 0;
    }

    void verifyInvokerCenters() {
        std::ofstream report(opts_.captures / "center-meshes.csv");
        report << "invoker,attached,lod0,ground_lod,error_m,collision\n";
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec point = invokerLodSources_[i], up = unit(point);
            Key owner;
            const auto ground = meshRay(world_->chunks, point + up * 2, point - up * 2, nullptr, &owner);
            const auto collision = world_->physics.ray(point + up * 2, point - up * 2);
            const bool fine = world_->hasFinestLod(point);
            const double error = ground.state == Hit::State::Contact ? length(ground.position - point) : -1;
            report << i + 1 << ',' << controlling_ << ',' << fine << ',' << owner.level << ',' << error << ','
                   << (collision.state == Hit::State::Contact) << '\n';
            if (!fine || ground.state != Hit::State::Contact || owner.level != 0 || error > 0.03 ||
                collision.state != Hit::State::Contact)
                throw std::runtime_error("Invoker " + std::to_string(i + 1) + " did not publish actual LOD0 mesh and collision");
        }
        report.close();
        for (int number : {8, 9, 12, 32, 64}) {
            if (number > int(invokers_.size())) continue;
            const Vec point = invokerLodSources_[std::size_t(number - 1)], up = unit(point);
            auto view = camera();
            view.eye = point + up * (2 * world_->voxelDensity() * world_->lod0Cells());
            view.forward = up * -1;
            view.right = frameAt(up)[0];
            view.up = cross(view.right, view.forward);
            view.settings.taaEnabled = view.settings.cloudsEnabled = view.settings.atmosphereEnabled = view.settings.shadowsEnabled = false;
            view.wireframe = view.lodTint = true;
            drawTerrain(view, {}, opts_.captures / ("fine-invoker-" + std::to_string(number) + ".bmp"));
        }
    }

    int captureInvokerLoading() {
        // Reproduce the actual control path, including an old update in flight:
        // Classic -> Mars -> increase count -> follow 8, 9 and 12 in order.
        selectCaptureItem(TerrainStyle, int(TerrainPreset::Mars));
        if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true, terrainForecast()))
            throw std::runtime_error("Could not start the pre-existing terrain update");
        auto settings = opts_.invoker;
        settings.count = opts_.clipmapCaptureCount;
        applyInvokerSettings(settings);
        captureLoadingTargets("pending");
        std::ofstream progress(opts_.captures / "loading-progress.csv");
        progress << "target,elapsed_ms,requested_invokers,published_lod0,working_set_mib,triangles\n";
        const auto start = Clock::now();
        for (int number : {8, 9, 12}) {
            if (number > int(invokers_.size())) continue;
            selectCaptureItem(CameraTarget, number);
            const auto targetStart = Clock::now();
            for (;;) {
                tick();
                if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*published, false);
                    PROCESS_MEMORY_COUNTERS memory{};
                    GetProcessMemoryInfo(GetCurrentProcess(), &memory, sizeof(memory));
                    progress << number << ',' << milliseconds(start) << ','
                             << invokers_.size() << ','
                             << world_->hasFinestLod(invokerLodSources_[selected_]) << ','
                             << memory.WorkingSetSize / (1024.0 * 1024.0) << ',' << triangles_ << '\n';
                    progress.flush();
                }
                const auto& windows = world_->clipmapWindows();
                const bool ownFineWindow = std::any_of(windows.begin(), windows.end(), [&](const ClipmapWindow& window) {
                    return window.invoker == selected_ && window.lod == 0;
                });
                if (ownFineWindow && world_->hasFinestLod(invokerLodSources_[selected_]) && !world_->updatePending()) break;
                const auto view = camera();
                trackClipmapMotion(view.eye, dt);
                requestTerrainUpdate(view.eye);
                drawTerrain(view, {});
                if (milliseconds(targetStart) > 180000)
                    throw std::runtime_error("Following Invoker " + std::to_string(number) + " did not publish its clipmap within three minutes");
            }
        }
        captureLoadingTargets("published");
        for (int number : {8, 9, 12}) if (number <= int(invokers_.size())) {
            const std::size_t index = std::size_t(number - 1);
            if (!world_->hasFinestLod(invokerLodSources_[index]) || !invokerGround_[index].ready || invokerGround_[index].owner.level != 0)
                throw std::runtime_error("A requested Invoker has no published fine ground after focus loading");
        }
        return 0;
    }

    int captureClipmaps() {
        setInvokerCount(opts_.clipmapCaptureCount);
        if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true))
            throw std::runtime_error("Could not request distributed Invoker terrain");
        const auto starting = invokers_;
        const bool newPending = invokers_.size() > 2 && !world_->hasFinestLod(invokerLodSources_[2]);
        for (int frame = 0; frame < 600; ++frame) tick();
        if (newPending && opts_.invoker.cruiseSpeed > 0 &&
            (length(invokers_[2] - starting[2]) == 0 || invokerRoutes_[2].phase() == 0))
            throw std::runtime_error("A pending Invoker incorrectly stopped cruising before LOD0 publication");
        for (;;) {
            if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(true); })) {
                applyTerrain(*published, false);
                bool fine = true;
                for (Vec source : invokerLodSources_) fine &= world_->hasFinestLod(source);
                if (!world_->streamingStatus().pending() && fine) break;
                requestTerrainUpdate(camera().eye);
            }
            drawTerrain(camera(), {});
            Sleep(1);
        }
        const double pendingPhase = invokers_.size() > 2 ? invokerRoutes_[2].phase() : 0;
        for (int frame = 0; frame < 120; ++frame) tick();
        if (invokers_.size() > 2 && opts_.invoker.cruiseSpeed > 0 && invokerRoutes_[2].phase() == pendingPhase)
            throw std::runtime_error("A pending Invoker did not resume cruise after LOD0 publication");
        std::ofstream report(opts_.captures / "clipmaps.csv");
        report << "invoker,lod,mesh_chunks,triangles,center_lod,ground_lod,ground_error_m\n";
        Layout layout;
        for (const auto& [key, chunk] : world_->chunks) layout.emplace(key, chunk->lod);
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec target = invokerLodSources_[i], up = unit(target);
            const auto axes = frameAt(up);
            Key groundOwner;
            const auto hit = meshRay(world_->chunks, target + up * 20000, target - up * 65536, nullptr, &groundOwner);
            const auto leaf = leafAt(layout, target);
            if (!leaf || leaf->level != 0 || hit.state != Hit::State::Contact || groundOwner.level != 0 ||
                length(hit.position - target) > 2 * world_->voxelDensity())
                throw std::runtime_error("Invoker " + std::to_string(i + 1) + " is missing its fine surface mesh");
            for (int lod = 0; lod < 8; ++lod) {
                const double radius = lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity), lod) / 2;
                const Box box{target - splat(2 * radius), target + splat(2 * radius)};
                std::size_t count = 0, triangles = 0;
                for (Key key : intersectingLeaves(layout, box)) {
                    const auto& chunk = *world_->chunks.at(key);
                    if (chunk.lod != lod || chunk.meshEmpty()) continue;
                    ++count;
                    triangles += chunk.triangleCount();
                }
                report << i + 1 << ',' << lod << ',' << count << ',' << triangles << ','
                       << (leaf ? leaf->level : -1) << ','
                       << (hit.state == Hit::State::Contact ? groundOwner.level : -1) << ','
                       << (hit.state == Hit::State::Contact ? length(hit.position - target) : -1) << '\n';
            }
            report.flush();
            if (i > 3 && i != 7 && i != 31 && i != 127 && i + 1 != invokers_.size() &&
                hit.state == Hit::State::Contact && length(hit.position - target) < 1) continue;
            Camera view = camera();
            view.eye = target + up * (lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity)) * 3.5);
            view.forward = up * -1;
            view.right = axes[0];
            view.up = cross(view.right, view.forward);
            view.sunDirection = unit(up + axes[0] * 0.4);
            view.nearPlane = 0.5;
            view.settings = RenderSettings{};
            view.settings.atmosphereEnabled = view.settings.shadowsEnabled = false;
            view.settings.cloudsEnabled = false;
            view.settings.taaEnabled = false;
            view.lodTint = true;
            view.wireframe = false;
            drawTerrain(view, {}, opts_.captures / ("invoker-" + std::to_string(i + 1) + "-lod.bmp"));
            view.wireframe = true;
            drawTerrain(view, {}, opts_.captures / ("invoker-" + std::to_string(i + 1) + "-wire.bmp"));
        }
        return 0;
    }

    void captureLoadingTargets(const char* stage) {
        std::ofstream report(opts_.captures / (std::string(stage) + ".csv"));
        report << "invoker,requested_count,terrain,finest_published,ground_lod,source_altitude,marker_altitude,camera_altitude,triangles\n";
        for (int number : {8, 9, 12}) {
            if (number > int(invokers_.size())) continue;
            selectCaptureItem(CameraTarget, number);
            auto view = camera();
            for (int frame = 0; frame < 4; ++frame) drawTerrain(view, {});
            const auto stem = std::string(stage) + "-invoker-" + std::to_string(number);
            drawTerrain(view, {}, opts_.captures / (stem + "-actual.bmp"));
            auto actualWire = view;
            actualWire.lodTint = actualWire.wireframe = true;
            drawTerrain(actualWire, {}, opts_.captures / (stem + "-actual-wire.bmp"));
            const auto& ground = invokerGround_[selected_];
            report << number << ',' << invokers_.size() << ',' << name(planet_.preset()) << ','
                   << world_->hasFinestLod(invokerLodSources_[selected_]) << ',' << (ground.ready ? ground.owner.level : -1) << ','
                   << length(invokerLodSources_[selected_]) - planetRadius << ',' << length(invokers_[selected_]) - planetRadius << ','
                   << length(view.eye) - planetRadius << ',' << triangles_ << '\n';
            const Vec target = invokerLodSources_[selected_], up = unit(target);
            view.eye = target + up * (lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity)) * 3.5);
            view.forward = up * -1;
            view.right = frameAt(up)[0];
            view.up = cross(view.right, view.forward);
            view.nearPlane = 0.5;
            view.sunDirection = unit(up + view.right * 0.4);
            view.settings.atmosphereEnabled = view.settings.cloudsEnabled = view.settings.shadowsEnabled = view.settings.taaEnabled = false;
            view.lodTint = view.wireframe = true;
            drawTerrain(view, {}, opts_.captures / (stem + "-wire.bmp"));
            report.flush();
        }
    }

    void captureRemoteMars() {
        constexpr std::array directions{Vec{0.34, -0.82, 0.46}, Vec{0.83, 0.52, -0.20}};
        for (std::size_t i = 0; i < directions.size(); ++i) {
            const Vec direction = unit(directions[i]);
            const Vec target = planet_.surface(direction);
            const auto local = frameAt(direction);
            Camera remote = camera();
            remote.eye = target + direction * 1760 + local[0] * 950;
            remote.forward = unit(target - remote.eye);
            remote.right = unit(cross(remote.forward, direction));
            remote.up = cross(remote.right, remote.forward);
            remote.nearPlane = 8;
            finishTerrainUpdate(world_->update({target}, true, remote.eye), false);
            if (!world_->hasFinestLod(target) ||
                world_->physics.ray(target + direction * 300, target - direction * 300).state != Hit::State::Contact)
                throw std::runtime_error("Remote Mars terrain did not publish fine collision coverage");
            drawTerrain(remote, {}, opts_.captures / ("grid-mars-remote-" + std::to_string(i + 1) + ".bmp"));
        }
    }

    void selectCaptureItem(int command, int item) {
        const HWND field = combo(command);
        if (SendMessageW(field, CB_SETCURSEL, WPARAM(item), 0) == CB_ERR)
            throw std::runtime_error("Unable to select a viewer dropdown item");
        SendMessageW(window_, WM_COMMAND, MAKEWPARAM(command, CBN_SELENDOK), reinterpret_cast<LPARAM>(field));
        if (std::exchange(pending_, 0) != command) throw std::runtime_error("Viewer dropdown did not dispatch its selection");
        action(command);
    }

    void captureInvokerControls() {
        const auto surfaceDistance = [](Vec a, Vec b) {
            const Vec u = unit(a), v = unit(b);
            return length(a) * std::atan2(length(cross(u, v)), dot(u, v));
        };
        const auto verifyGround = [&](std::size_t index) {
            const auto& ground = invokerGround_[index];
            if (!ground.ready) throw std::runtime_error("An Invoker did not find the published planetary surface");
            const Vec position = invokers_[index], up = unit(position);
            const Vec normal = unit(cross(ground.support.vertices[1] - ground.support.vertices[0],
                                          ground.support.vertices[2] - ground.support.vertices[0]));
            if (dot(up, normal) <= 0 ||
                std::abs(dot(position - up * invokerGroundClearance - ground.support.vertices[0], normal)) > 0.001)
                throw std::runtime_error("An Invoker was placed below or away from its visible terrain triangle");
        };
        for (std::size_t i = 0; i < invokers_.size(); ++i) verifyGround(i);
        // Exercise 10000 live navigation states and the last camera target,
        // then restore the small test scene before asking for terrain updates.
        // This is a count/state test, not a 10000-window terrain stress test.
        const auto originalSettings = opts_.invoker;
        const auto originalPositions = invokers_;
        const auto originalBodies = shapes_.size();
        auto maximum = originalSettings;
        maximum.count = maxInvokerCount;
        applyInvokerSettings(maximum);
        for (std::size_t i = 0; i < invokers_.size(); ++i) verifyGround(i);
        if (invokers_.size() != maxInvokerCount || returning_.size() != maxInvokerCount ||
            invokerRoutes_.size() != maxInvokerCount || shapes_.size() != originalBodies ||
            SendMessageW(combo(CameraTarget), CB_GETCOUNT, 0, 0) != maxInvokerCount + 1)
            throw std::runtime_error("10000 Invokers did not allocate coherent navigation states and camera targets");
        for (std::size_t i = 0; i < originalPositions.size(); ++i)
            if (length(invokers_[i] - originalPositions[i]) != 0)
                throw std::runtime_error("Growing the Invoker count moved an existing Invoker");
        selectCaptureItem(CameraTarget, maxInvokerCount);
        moveInvoker(1, 0, dt, false);
        const Vec last = invokers_.back();
        tick();
        if (selected_ != maxInvokerCount - 1 || !controlling_ || length(invokers_.back() - last) != 0)
            throw std::runtime_error("The 10000th Invoker could not be controlled independently");
        applyInvokerSettings(originalSettings);
        if (controlling_ || selected_ >= invokers_.size() || returning_.size() != invokers_.size() ||
            invokerRoutes_.size() != invokers_.size() || shapes_.size() != originalBodies)
            throw std::runtime_error("Shrinking the Invoker count did not safely detach the removed target");
        for (int frame = 0; frame < 60; ++frame) {
            const auto previous = invokers_;
            tick();
            for (std::size_t i = 0; i < invokers_.size(); ++i)
                if (surfaceDistance(previous[i], invokers_[i]) > opts_.invoker.cruiseSpeed * dt + 1e-5)
                    throw std::runtime_error("Automatic Invoker cruise exceeded configured speed");
        }
        const auto bodyCount = shapes_.size();
        const Vec first = invokers_.front();
        auto settings = opts_.invoker;
        settings.count = 3;
        applyInvokerSettings(settings);
        if (invokers_.size() != 3 || length(invokers_.front() - first) != 0 || shapes_.size() != bodyCount ||
            SendMessageW(combo(CameraTarget), CB_GETCOUNT, 0, 0) != 4)
            throw std::runtime_error("Changing Invoker count did not preserve the scene and update the camera list");
        const Vec pendingPosition = invokers_[2];
        const double pendingPhase = invokerRoutes_[2].phase();
        const bool pendingFine = !world_->hasFinestLod(invokerLodSources_[2]);
        tick();
        if (pendingFine && opts_.invoker.cruiseSpeed > 0 &&
            (length(invokers_[2] - pendingPosition) == 0 || invokerRoutes_[2].phase() == pendingPhase))
            throw std::runtime_error("Autonomous cruise was paused by a missing starting LOD0");
        updateTerrain(false);
        const double readyPhase = invokerRoutes_[2].phase();
        tick();
        if (opts_.invoker.cruiseSpeed > 0 && invokerRoutes_[2].phase() == readyPhase)
            throw std::runtime_error("Publishing LOD0 did not resume autonomous cruise");

        selectCaptureItem(CameraTarget, 2);
        if (!controlling_ || !surface_ || freeView_ || selected_ != 1 ||
            (GetActiveWindow() == window_ && GetFocus() != viewport_))
            throw std::runtime_error("Camera selection did not follow the selected Invoker");
        const Vec followed = invokers_[1];
        const double followedPhase = invokerRoutes_[1].phase();
        tick();
        if (manualControl_ || (opts_.invoker.cruiseSpeed > 0 &&
            (invokerRoutes_[1].phase() == followedPhase || length(invokers_[1] - followed) == 0)))
            throw std::runtime_error("Following an Invoker incorrectly paused its autonomous cruise");
        const Vec start = invokers_[1];
        const double baseSpeed = opts_.invoker.controlSpeed;
        if (!key(VK_ADD, true) || opts_.invoker.controlSpeed <= baseSpeed ||
            !key(VK_SUBTRACT, true) || std::abs(opts_.invoker.controlSpeed - baseSpeed) > 1e-10 ||
            length(invokers_[1] - start) != 0)
            throw std::runtime_error("Numpad +/- did not adjust controlled speed without moving the Invoker");
        moveInvoker(1, 1, 1, false);
        Vec driven = invokers_[1];
        const auto& support = invokerGround_[1];
        const Vec normal = unit(cross(support.support.vertices[1] - support.support.vertices[0],
                                      support.support.vertices[2] - support.support.vertices[0]));
        const double groundError = dot(driven - unit(driven) * invokerGroundClearance - support.support.vertices[0], normal);
        if (std::abs(surfaceDistance(start, driven) - baseSpeed) > 0.01 || !support.ready || std::abs(groundError) > 0.001)
            throw std::runtime_error("Invoker movement did not follow the ground at the configured speed; arc=" +
                std::to_string(surfaceDistance(start, driven)) + ", speed=" + std::to_string(baseSpeed) +
                ", mesh height error=" + std::to_string(groundError));
        const double heldPhase = invokerRoutes_[1].phase();
        tick();
        if (length(invokers_[1] - driven) != 0 || invokerRoutes_[1].phase() != heldPhase)
            throw std::runtime_error("Control did not pause the selected Invoker's route");

        updateTerrain(true);
        driven = invokers_[1];
        if (!world_->hasFinestLod(invokerLodSources_[1])) throw std::runtime_error("Controlled Invoker did not drive terrain LOD");
        buildObjects();
        drawTerrain(camera(), objects_, opts_.captures / "invoker-control.bmp");

        if (!key(VK_ESCAPE, true) || controlling_ || !returning_[1] || length(invokers_[1] - driven) != 0)
            throw std::runtime_error("Detaching did not start the Invoker's return from its current position");
        Vec route = planet_.surface(invokerRoutes_[1].direction(opts_.invoker));
        InvokerGround routeGround;
        groundOnTerrain(route, routeGround);
        if (opts_.invoker.returnSpeed == 0) {
            tick();
            if (length(invokers_[1] - driven) != 0) throw std::runtime_error("Zero return speed did not pause returning");
            settings = opts_.invoker;
            settings.returnSpeed = 3;
            applyInvokerSettings(settings);
        }
        const int returnFrames = int(std::ceil(surfaceDistance(driven, route) / opts_.invoker.returnSpeed / dt)) + 60;
        for (int i = 0; i < returnFrames && returning_[1]; ++i) {
            const Vec before = invokers_[1];
            tick();
            if (surfaceDistance(before, invokers_[1]) > opts_.invoker.returnSpeed * dt + 1e-5 ||
                invokerRoutes_[1].phase() != heldPhase)
                throw std::runtime_error("Returning did not respect its speed and frozen route");
        }
        if (returning_[1] || length(invokers_[1] - route) > 1e-5)
            throw std::runtime_error("Detached Invoker did not rejoin its route");

        const auto beforeMode = invokers_;
        settings = opts_.invoker;
        settings.mode = settings.mode == InvokerCruiseMode::Area ? InvokerCruiseMode::GreatCircle : InvokerCruiseMode::Area;
        settings.patrolRadius = 50;
        applyInvokerSettings(settings);
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            if (length(invokers_[i] - beforeMode[i]) != 0)
                throw std::runtime_error("Changing cruise mode moved an existing Invoker");
        tick();
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            if (surfaceDistance(beforeMode[i], invokers_[i]) > settings.cruiseSpeed * dt + 1e-5)
                throw std::runtime_error("Cruise mode transition exceeded the configured speed");
        selectCaptureItem(CameraTarget, 3);
        settings.count = 1;
        applyInvokerSettings(settings);
        if (controlling_ || selected_ != 0 || invokers_.size() != 1 || shapes_.size() != bodyCount ||
            SendMessageW(combo(CameraTarget), CB_GETCURSEL, 0, 0) != 0)
            throw std::runtime_error("Removing the controlled Invoker did not safely detach the camera");
    }

    void action(int command) {
        if (command >= Mesh && command <= TileAdaptive) {
            const auto method = methods[std::size_t(command - Mesh)];
            // Only the clipmap backends need the 3D clipmap; HashDAG and
            // TileAdaptive (and only those two) run in the global adaptive layout.
            if (!opts_.clipmap && clipmapMethod(method)) return;
            opts_.clipmap = clipmapMethod(method);
            if (method_ != command - Mesh) {
                method_ = command - Mesh;
                rebuild();
            } else world_->setClipmapEnabled(opts_.clipmap);
            // Switching backend invalidates the old answer set: rerun the sweep
            // comparison for the newly selected backend.
            if (sweepComparison_ || sweepJob_) startSweepTest(sweepStressMode_);
        } else if (command == SweepTest) {
            startSweepTest(false);
        } else if (command == SweepStress) {
            startSweepTest(true);
        } else if (command == UseClipmap) {
            if (!clipmapMethod(methods[std::size_t(method_)])) return;
            opts_.clipmap = !opts_.clipmap;
            world_->setClipmapEnabled(opts_.clipmap);
        } else if (command == Density) {
            const auto selected = SendMessageW(combo(Density), CB_GETCURSEL, 0, 0);
            if (selected >= 0 && selected < LRESULT(voxelDensities.size())) {
                opts_.voxelDensity = voxelDensities[std::size_t(selected)];
                world_->setVoxelDensity(opts_.voxelDensity);
            }
        } else if (command == CameraTarget) {
            const auto selected = SendMessageW(combo(CameraTarget), CB_GETCURSEL, 0, 0);
            if (selected >= 0) selectCameraTarget(std::size_t(selected));
        } else if (command == TerrainStyle) {
            const auto selected = SendMessageW(combo(TerrainStyle), CB_GETCURSEL, 0, 0);
            if (selected >= 0 && selected < LRESULT(terrainPresets.size())) {
                const auto preset = terrainPresets[std::size_t(selected)];
                if (preset != opts_.terrain) {
                    const bool wasEcology = opts_.terrain == TerrainPreset::Ecology;
                    if (preset == TerrainPreset::Ecology) standardShadowResolution_ = opts_.render.shadowResolution;
                    const auto defaults = defaultRenderSettings(preset);
                    if (opts_.render.cloudsEnabled && defaults.cloudSeaStrength>0)
                        renderer_->prepareCloudWeather(preset,opts_.cloudWeatherSeed.value_or(opts_.seed));
                    Planet next(opts_.seed, preset);
                    // The old streamer holds a reference to this planet. Join
                    // its work before installing the new procedural field.
                    ecology_.reset();
                    world_.reset();
                    planet_ = std::move(next);
                    opts_.terrain = preset;
                    renderer_->setMaterialEdits(materialPaint_[std::size_t(preset)]);
                    for (const auto field : terrainRenderFields) opts_.render.*field = defaults.*field;
                    if (preset == TerrainPreset::Ecology) opts_.render.shadowResolution = defaults.shadowResolution;
                    else if (wasEcology) opts_.render.shadowResolution = standardShadowResolution_;
                    freeView_ = false;
                    if (preset == TerrainPreset::Ecology) surface_ = true;
                    rebuild();
                }
            }
        } else if (command == RangeSettings) {
            if (editLodRanges(window_, lod0Cells_, voxelDensityShift(opts_.voxelDensity))) {
                setLod0Cells(lod0Cells_);
            }
        } else if (command == InvokerOptions) {
            auto settings = opts_.invoker;
            if (editInvokerSettings(window_, settings)) applyInvokerSettings(settings);
        } else if (command == GraphicsSettings) {
            auto next = opts_.render;
            if (editRenderSettings(window_, next, defaultRenderSettings(opts_.terrain))) {
                try {
                    renderer_->setShadowResolution(next.shadowResolution);
                    renderer_->resetTemporalHistory();
                    opts_.render = next;
                    constrainFreeCamera();
                } catch (const std::exception& error) {
                    const auto message = std::string("Could not apply the requested shadow-map size.\n") + error.what();
                    MessageBoxA(window_, message.c_str(), "Render settings", MB_OK | MB_ICONERROR);
                }
            }
        } else if (command == View) {
            freeView_ = false;
            detachInvoker();
            surface_ = !surface_;
        } else if (command == FreeView) {
            if (!freeView_) {
                const Camera current = camera();
                detachInvoker();
                flight_.reset(current.eye, current.forward, current.up);
                const double altitude = length(current.eye) - length(planet_.surface(unit(current.eye)));
                flightSpeed_ = std::clamp(altitude * 0.05, 1.0, 1000000.0);
            }
            freeView_ = !freeView_;
            constrainFreeCamera();
        } else if (command == Tint) lodTint_ = !lodTint_;
        else if (command == Wireframe) wireframe_ = !wireframe_;
        else if (command == Atmosphere) opts_.render.atmosphereEnabled = !opts_.render.atmosphereEnabled;
        else if (command == Clouds) opts_.render.cloudsEnabled = !opts_.render.cloudsEnabled;
        else if (command == Shadows) opts_.render.shadowsEnabled = !opts_.render.shadowsEnabled;
        else if (command == Ranges) {
            showRanges_ = !showRanges_;
            refreshRanges();
        }
        else if (command == Pause) paused_ = !paused_;
        else if (command == Drop) {
            freeView_ = false;
            surface_ = true;
            spawn(int(selected_));
        } else if (command == Reset) {
            freeView_ = false;
            selected_ = 0;
            yaw_ = 0.13;
            pitch_ = 0.16;
            orbitDistance_ = 2.5 * planetRadius;
            surfaceDistance_ = defaultSurfaceDistance;
            followDistance_ = defaultFollowDistance;
            bearing_ = 0.42;
            elevation_ = 0.90;
            paused_ = false;
            rebuild();
        }
        syncCameraTarget();
        repaintButtons();
        updateFooter();
        SetFocus(viewport_);
    }

    std::filesystem::path modelFile(bool save) const {
        wchar_t path[4096]{};
        OPENFILENAMEW dialog{};
        dialog.lStructSize = sizeof(dialog);
        dialog.hwndOwner = window_;
        dialog.lpstrFile = path;
        dialog.nMaxFile = DWORD(std::size(path));
        dialog.lpstrFilter = save ? L"VoxelWorld model scene (*.vmodels)\0*.vmodels\0" : L"Wavefront OBJ (*.obj)\0*.obj\0";
        dialog.lpstrDefExt = save ? L"vmodels" : L"obj";
        dialog.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | OFN_PATHMUSTEXIST |
                       (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
        return (save ? GetSaveFileNameW(&dialog) : GetOpenFileNameW(&dialog)) ? std::filesystem::path(path) : std::filesystem::path{};
    }

    void publishModelEdits() {
        world_->setModelInstances(modelInstances_);
        requestTerrainUpdate(camera().eye);
        navPreview_.clear();
    }

    void pickEcologyAt(POINT point) {
        if (!ecology_ || !ecology_->snapshot()) return;
        const auto& snapshot = *ecology_->snapshot();
        const auto index = renderer_->pickEcology(point.x, point.y);
        selectedModel_ = selectedEcology_ = 0;
        modelStatus_.clear();
        if (index) {
            const auto it = std::lower_bound(snapshot.objects.begin(), snapshot.objects.end(), *index,
                [](EcologyObject object, std::uint32_t value) { return object.index < value; });
            if (it != snapshot.objects.end() && it->index == *index) {
                selectedEcology_ = it->id;
                const auto kind = PlantKind(snapshot.instances[*index].kind);
                modelStatus_ = (ecologyTree(kind) ? L"Selected tree " : L"Selected stone ") +
                    std::to_wstring(selectedEcology_);
            }
        }
        updateFooter();
    }

    void navigationPick(Hit hit) {
        if (hit.state != Hit::State::Contact) {
            modelStatus_ = L"Aim the camera at a walkable surface";
            return;
        }
        if (!navStart_) {
            navStart_ = hit.position;
            navPreview_ = {hit.position};
            modelStatus_ = L"Navigation start set. Aim at the goal and press F11";
            return;
        }
        const Vec start = *navStart_, end = hit.position;
        if (length(end - start) > 30) {
            modelStatus_ = L"Navigation preview supports goals within 30 m";
            return;
        }
        GroundNavigation navigation(*world_, navigationRegionBetween(start, end));
        auto path = navigation.path(start, end);
        const auto state = path.state;
        navPreview_ = std::move(path.points);
        if (state == NavigationPath::State::Found) {
            navStart_.reset();
            modelStatus_ = L"Navigation path: " + std::to_wstring(navPreview_.size()) + L" points";
        } else if (state == NavigationPath::State::Pending) {
            modelStatus_ = L"Navigation needs more collision data. Press F11 to retry";
        } else {
            navStart_.reset();
            modelStatus_ = L"No ground path inside the preview region";
        }
    }

    void modelCommand(WPARAM command) {
        try {
            if (command == VK_F5) {
                const auto file = modelFile(false);
                if (file.empty()) return;
                const bool cached = modelAsset_ && modelAsset_->source() == std::filesystem::absolute(file).lexically_normal();
                if (!cached) {
                    for (const auto& placed : modelInstances_) if (placed.asset->source() == std::filesystem::absolute(file).lexically_normal()) {
                        modelAsset_ = placed.asset;
                        break;
                    }
                    if (!modelAsset_ || modelAsset_->source() != std::filesystem::absolute(file).lexically_normal())
                        modelAsset_ = ModelAsset::loadObj(file, opts_.modelSpacing, opts_.modelCoarsestSpacing);
                }
                modelStatus_ = modelAsset_->source().filename().wstring() + L" ready. Aim at terrain and press F6";
            } else if (command == 'S') {
                const auto file = opts_.modelScene.empty() ? modelFile(true) : opts_.modelScene;
                if (file.empty()) return;
                saveModelScene(file, modelInstances_);
                opts_.modelScene = file;
                modelStatus_ = L"Saved " + file.filename().wstring();
            } else if (command == VK_F12) {
                navStart_.reset();
                navPreview_.clear();
                modelStatus_.clear();
            } else {
                const auto view = camera();
                const auto aim = view.eye + view.forward * (2 * planetRadius);
                if (command == VK_F7 || command == VK_F11) {
                    const auto hit = world_->physics.ray(view.eye, aim);
                    if (command == VK_F11) navigationPick(hit);
                    else {
                        const auto id = hit.state == Hit::State::Contact ? hit.instance : 0;
                        selectedModel_ = hit.ecology ? 0 : id;
                        selectedEcology_ = hit.ecology ? id : 0;
                        modelStatus_ = id ? L"Selected instance " + std::to_wstring(id) : L"No model under screen center";
                    }
                } else {
                    const auto selected = std::find_if(modelInstances_.begin(), modelInstances_.end(),
                        [&](const auto& model) { return model.id == selectedModel_; });
                    if (command == VK_F6 || command == VK_F8) {
                        const bool create = command == VK_F6;
                        if ((create && !modelAsset_) || (!create && selected == modelInstances_.end())) {
                            modelStatus_ = create ? L"Import an OBJ with F5" : L"Pick a model with F7";
                        } else {
                            const auto hit = (GetKeyState(VK_CONTROL) & 0x8000)
                                ? Hit{Hit::State::Contact, 0, view.eye + view.forward * 5}
                                : world_->physics.terrainRay(view.eye, aim);
                            if (hit.state != Hit::State::Contact) {
                                modelStatus_ = L"Aim the camera at terrain";
                            } else {
                                ModelInstance instance = create ? ModelInstance{nextModelId_, modelAsset_, {}} : *selected;
                                auto& pose = instance.transform;
                                const auto frame = frameAt(unit(hit.position));
                                const auto old = frameAt(unit(pose.position));
                                const double yaw = create ? 0 : std::atan2(dot(pose.axes[0], old[1]), dot(pose.axes[0], old[0]));
                                pose.axes = {frame[0] * std::cos(yaw) + frame[1] * std::sin(yaw),
                                             frame[1] * std::cos(yaw) - frame[0] * std::sin(yaw), frame[2]};
                                const auto box = instance.asset->bounds();
                                const Vec pivot{box.center().x, box.center().y, box.lo.z};
                                pose.position = hit.position - pose.direction(pivot) * pose.scale;
                                if (!pose.valid()) throw std::invalid_argument("Model placement is outside world bounds");
                                if (create && nextModelId_ == UINT64_MAX) throw std::overflow_error("Model ID space exhausted");
                                if (create) { modelInstances_.push_back(instance); ++nextModelId_; }
                                else *selected = instance;
                                selectedModel_ = instance.id;
                                selectedEcology_ = 0;
                                modelStatus_ = L"Placed instance " + std::to_wstring(instance.id);
                                publishModelEdits();
                            }
                        }
                    } else if (selected != modelInstances_.end()) {
                        if (command == VK_DELETE) {
                            modelInstances_.erase(selected);
                            selectedModel_ = 0;
                            modelStatus_ = L"Removed model";
                        } else {
                            auto& pose = selected->transform;
                            const auto box = selected->asset->bounds();
                            const Vec pivot{box.center().x, box.center().y, box.lo.z};
                            const auto center = pose.point(pivot);
                            const bool reverse = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
                            if (command == VK_F9) {
                                const double angle = (reverse ? -1 : 1) * pi / 12;
                                const auto x = pose.axes[0], y = pose.axes[1];
                                pose.axes[0] = x * std::cos(angle) + y * std::sin(angle);
                                pose.axes[1] = y * std::cos(angle) - x * std::sin(angle);
                            } else pose.scale = std::clamp(pose.scale * (reverse ? 0.8 : 1.25), 0.01, 100.0);
                            pose.position = center - pose.direction(pivot) * pose.scale;
                            modelStatus_ = L"Updated instance " + std::to_wstring(selected->id);
                        }
                        publishModelEdits();
                    }
                }
            }
            updateFooter();
        } catch (const std::exception& e) {
            MessageBoxA(window_, e.what(), "VoxelWorld Models", MB_OK | MB_ICONERROR);
        }
    }

    bool key(WPARAM code, bool first) {
        if (first && opts_.terrain == TerrainPreset::Ecology && code >= '1' && code <= '8' &&
            (GetKeyState(VK_CONTROL) & 0x8000)) {
            const auto [view,ground]=code<='5' ? [&] {
                const auto biome=biomes[std::size_t(code-'1')];
                return std::pair{ecologyView(biome),planet_.surface(planet_.ecologySite(biome))};
            }() : alpineView(int(code-'6'));
            moveEcologyView(view,ground);
            requestTerrainUpdate(view.eye);
            return true;
        }
        if (first && ((code >= VK_F5 && code <= VK_F12) || code == VK_DELETE ||
                      (code == 'S' && (GetKeyState(VK_CONTROL) & 0x8000)))) {
            modelCommand(code);
            return true;
        }
        if (code == VK_ESCAPE) {
            if (first) {
                if (selectedModel_ || selectedEcology_) {
                    selectedModel_ = selectedEcology_ = 0;
                    modelStatus_.clear();
                    updateFooter();
                } else if (controlling_) action(View);
                else if (freeView_) return true;
                else PostMessageW(window_, WM_CLOSE, 0, 0);
            }
            return true;
        }
        if ((freeView_ || controlling_) && (code == 'W' || code == 'A' || code == 'S' || code == 'D' || code == VK_SHIFT)) return true;
        if (freeView_ && (code == 'Q' || code == 'E')) return true;
        if (!first) return false;
        if (controlling_ && (code == VK_ADD || code == VK_SUBTRACT)) {
            opts_.invoker.controlSpeed = adjustedInvokerControlSpeed(opts_.invoker.controlSpeed, code == VK_ADD);
            updateFooter();
            return true;
        }
        if (code >= '1' && code <= '8') action(int(code - '1' + Mesh));
        else if (code == 'F') action(View);
        else if (code == 'L') action(Tint);
        else if (code == 'K') {
            if (!world_->clipmapEnabled() && (GetKeyState(VK_SHIFT) & 0x8000)) {
                const auto counts = world_->lodCounts();
                for (int i = 1; i <= lodCount; ++i) {
                    const int next = (rangeDebugLod_ + i) % lodCount;
                    if (counts[next]) { rangeDebugLod_ = next; break; }
                }
                showRanges_ = true;
                refreshRanges();
                repaintButtons();
                updateFooter();
            } else action(Ranges);
        }
        else if (code == VK_F2) action(Wireframe);
        else if (code == VK_F3) { opts_.render.vsyncEnabled = !opts_.render.vsyncEnabled; updateFooter(); }
        else if (code == VK_F4) {opts_.render.freeCameraGroundGuard=!opts_.render.freeCameraGroundGuard;constrainFreeCamera();updateFooter();}
        else if (code == 'P') {
            auto& paint=materialPaint_[std::size_t(opts_.terrain)];
            if(GetKeyState(VK_CONTROL)&0x8000)paint.clear();
            else {
                const auto view=camera();const auto hit=meshRay(world_->chunks,view.eye,view.eye+view.forward*100000.0);
                if(hit.state!=Hit::State::Contact)return true;
                paint.push_back({hit.position-view.planetCenter,opts_.render.surfaceBrushRadius,unsigned(opts_.render.surfacePaintLayer),1});
            }
            renderer_->setMaterialEdits(paint);updateFooter();
        }
        else if (code == 'H') action(Atmosphere);
        else if (code == 'V') action(Clouds);
        else if (code == 'J') action(Shadows);
        else if (code == VK_OEM_4 || code == VK_OEM_6) {
            opts_.render.exposureEV = std::clamp(opts_.render.exposureEV + (code == VK_OEM_6 ? 0.5 : -0.5),
                                                hdrParameters.front().minimum, hdrParameters.front().maximum);
            updateFooter();
        }
        else if (code == 'C') action(FreeView);
        else if (code == 'B') action(Drop);
        else if (code == 'R') action(Reset);
        else if (code == VK_SPACE) action(Pause);
        else if (code == 'G') action(SweepTest);
        else if (code == 'S') action(SweepStress);
        else if (!sweepRanked_.empty() && (code == VK_RIGHT || code == VK_LEFT))
            stepSweepFocus(code == VK_RIGHT ? 1 : -1);
        else if (code == VK_TAB) {
            SendMessageW(combo(CameraTarget), CB_SETCURSEL, (selected_ + 1) % invokers_.size() + 1, 0);
            action(CameraTarget);
        } else return false;
        return true;
    }

    void arrange() {
        if (!viewport_) return;
        RECT client{};
        GetClientRect(window_, &client);
        int x = 12, y = 9;
        for (int i = 0; i < int(buttons_.size()); ++i) {
            const int width = toolbarButtons[i].width;
            if (x > 12 && x + width > client.right - 12) { x = 12; y += 40; }
            MoveWindow(buttons_[i], x, y, width, 34, TRUE);
            x += width + (i == Quant - 1 ? 21 : 6);
        }
        for (const auto& control : combos_) {
            if (!control.field) continue;
            const int width = control.labelWidth + control.fieldWidth;
            if (x > 12 && x + width > client.right - 12) { x = 12; y += 40; }
            MoveWindow(control.label, x, y + 8, control.labelWidth, 24, TRUE);
            MoveWindow(control.field, x + control.labelWidth, y + 4, control.fieldWidth, 220, TRUE);
            x += width + 12;
        }
        const int toolbarHeight = y + 43;
        const int height = std::max(0L, client.bottom - toolbarHeight - footerHeight);
        MoveWindow(viewport_, 0, toolbarHeight, client.right, height, TRUE);
        arrangeFooter();
        InvalidateRect(window_, nullptr, TRUE);
    }

    void repaintButtons() {
        SetWindowTextW(buttons_[View - 1], surface_ ? L"Orbit [F]" : L"Surface [F]");
        SetWindowTextW(buttons_[Pause - 1], paused_ ? L"Resume" : L"Pause");
        for (auto button : buttons_) InvalidateRect(button, nullptr, TRUE);
    }

    void createFooter(HINSTANCE instance) {
        for (int page = 0; page < FooterPageCount; ++page) {
            footerButtons_[page] = CreateWindowExW(0, L"BUTTON", footerPageLabels[page],
                WS_VISIBLE | WS_CHILD | WS_TABSTOP | BS_OWNERDRAW, 0, 0, 1, 1, window_,
                reinterpret_cast<HMENU>(INT_PTR(footerCommandFirst + page)), instance, nullptr);
            if (!footerButtons_[page]) throw std::runtime_error("Create status page button failed");
            SendMessageW(footerButtons_[page], WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        }
        footerText_ = CreateWindowExW(0, L"EDIT", L"Starting renderer...",
            WS_VISIBLE | WS_CHILD | WS_TABSTOP | WS_VSCROLL | ES_MULTILINE | ES_READONLY |
            ES_AUTOVSCROLL | ES_NOHIDESEL, 0, 0, 1, 1, window_, nullptr, instance, nullptr);
        if (!footerText_) throw std::runtime_error("Create status detail panel failed");
        SendMessageW(footerText_, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        SendMessageW(footerText_, EM_SETMARGINS, EC_LEFTMARGIN | EC_RIGHTMARGIN, MAKELPARAM(1, 4));
        SetWindowLongPtrW(footerText_, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(this));
        footerTextProcedure_ = reinterpret_cast<WNDPROC>(SetWindowLongPtrW(footerText_, GWLP_WNDPROC,
            reinterpret_cast<LONG_PTR>(footerTextProcedure)));
        if (!footerTextProcedure_) throw std::runtime_error("Create status text input handler failed");
    }

    void arrangeFooter() {
        if (!footerText_) return;
        RECT client{};
        GetClientRect(window_, &client);
        const auto panel = cameraPanelRect();
        const int top = std::max(0L, client.bottom - footerHeight);
        int x = 12;
        for (int page = 0; page < FooterPageCount; ++page) {
            MoveWindow(footerButtons_[page], x, top + 4, footerPageWidths[page], 24, TRUE);
            x += footerPageWidths[page] + 4;
        }
        MoveWindow(footerText_, 12, top + 33, std::max(1L, panel.left - 28),
                   std::max(1L, client.bottom - top - 39), TRUE);
    }

    void refreshFooterText(bool resetScroll = false) {
        if (!footerText_) return;
        // A live update must not destroy a selected range while it is copied.
        DWORD selectionStart = 0, selectionEnd = 0;
        SendMessageW(footerText_, EM_GETSEL, reinterpret_cast<WPARAM>(&selectionStart), reinterpret_cast<LPARAM>(&selectionEnd));
        if (!resetScroll && GetFocus() == footerText_ && selectionStart != selectionEnd) return;
        const auto& text = footerPages_[footerPage_];
        if (!resetScroll && text == displayedFooterText_) return;
        const auto firstLine = resetScroll ? 0 : SendMessageW(footerText_, EM_GETFIRSTVISIBLELINE, 0, 0);
        SendMessageW(footerText_, WM_SETREDRAW, FALSE, 0);
        SetWindowTextW(footerText_, text.c_str());
        if (!resetScroll) SendMessageW(footerText_, EM_SETSEL, selectionStart, selectionEnd);
        SendMessageW(footerText_, EM_LINESCROLL, 0, firstLine - SendMessageW(footerText_, EM_GETFIRSTVISIBLELINE, 0, 0));
        SendMessageW(footerText_, WM_SETREDRAW, TRUE, 0);
        displayedFooterText_ = text;
        InvalidateRect(footerText_, nullptr, TRUE);
    }

    void selectFooterPage(int page) {
        if (page < 0 || page >= FooterPageCount) return;
        footerPage_ = page;
        refreshFooterText(true);
        for (auto button : footerButtons_) InvalidateRect(button, nullptr, TRUE);
        SetFocus(footerText_);
    }

    static LRESULT CALLBACK footerTextProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = reinterpret_cast<App*>(GetWindowLongPtrW(window, GWLP_USERDATA));
        if (message == WM_KEYDOWN) {
            if (w == 'A' && (GetKeyState(VK_CONTROL) & 0x8000)) {
                SendMessageW(window, EM_SETSEL, 0, -1);
                return 0;
            }
            if (w == VK_ESCAPE) {
                SetFocus(app->viewport_);
                return 0;
            }
        }
        return CallWindowProcW(app->footerTextProcedure_, window, message, w, l);
    }

    void updateFooter() {
        updateCameraInfo(camera());
        const auto counts = world_->lodCounts();
        const auto streaming = world_->streamingStatus();
        int coarse = 0;
        for (int lod = 4; lod < lodCount; ++lod) coarse += counts[lod];
        std::size_t fineReady = 0;
        for (const Vec point : invokerLodSources_) fineReady += world_->hasFinestLod(point);
        std::wostringstream info;
        // Preserve the complete diagnostic summary for capture reports. The UI
        // groups these values into scrollable pages instead of truncating it.
        info << L"Moving " << (paused_ ? 0 : movingInvokerCount_) << L"/" << invokers_.size()
             << L"   |   Invoker LOD0 " << fineReady << L"/" << invokers_.size();
        if (fineReady < invokers_.size()) info << (world_->updatePending() ? L" loading" : L" queued");
        info << L"   |   LOD blocks 0/1/2/3/4+  " << counts[0] << L" / " << counts[1] << L" / " << counts[2]
             << L" / " << counts[3] << L" / " << coarse
             << L"   |   LOD0 " << world_->lod0Cells() << L" cells/edge ("
             << world_->lod0Cells() * world_->voxelDensity() << L" m side)";
        if (world_->lod0Cells() != lod0Cells_ || world_->voxelDensity() != opts_.voxelDensity)
            info << L" -> " << lod0Cells_ << L" cells, " << lod0Cells_ * opts_.voxelDensity << L" m (building)";
        info << L"   |   " << terrainModeLabel() << L"   |   " << terrainLabels[std::size_t(opts_.terrain)];
        info << L"   |   Step " << world_->voxelDensity() << L"x ("
             << chunkSize / fineCells * world_->voxelDensity() << L" m)";
        if (world_->voxelDensity() != opts_.voxelDensity) info << L" -> " << opts_.voxelDensity << L"x building";
        const auto pendingGround = std::count_if(invokerGround_.begin(), invokerGround_.end(),
            [](const InvokerGround& ground) { return !ground.ready; });
        if (pendingGround) info << L"   |   Surface pending " << pendingGround;
        const auto pendingFine = invokers_.size() - fineReady;
        if (pendingFine) info << L"   |   LOD0 data pending " << pendingFine;
        if (freeView_) info << L"   |   Free " << std::fixed << std::setprecision(0) << flightSpeed_ << L" m/s";
        info << L"   |   Invoker " << selected_ + 1 << L"/" << opts_.invoker.count << L" + camera"
             << (controlling_ ? (manualControl_ ? L" (manual)" : L" (following cruise)") : L"")
             << (world_->hasFinestLod(invokerLodSources_[selected_]) ? L"" : L" (LOD0 pending)")
             << L"   |   " << triangles_ << L" triangles   |   " << shapes_.size() << L" bodies   |   "
             << std::fixed << std::setprecision(1) << streamMs_ << L" ms LOD update (" << streamBuilt_ << L" built)";
        if (fps_ > 0) info << L"   |   " << std::setprecision(0) << fps_ << L" FPS";
        if (paused_) info << L"   |   Paused";
        if (renderer_->isWarp()) info << L"   |   WARP";
        status_ = info.str();
        const double spacing = chunkSize / fineCells * world_->voxelDensity();
        std::wostringstream legend;
        legend << L"LOD 0 Cyan " << spacing << L" m / 1 Green " << spacing * 2
               << L" m / 2 Gold " << spacing * 4 << L" m / 3 Violet " << spacing * 8
               << L" m / 4+ Red to Blue, x2 per LOD";
        lodLegend_ = legend.str();

        constexpr double mib = 1024.0 * 1024.0;
        PROCESS_MEMORY_COUNTERS_EX process{};
        process.cb = sizeof(process);
        std::wostringstream processInfo;
        processInfo << std::fixed << std::setprecision(1) << L"Process MiB: ";
        const bool haveProcessMemory = GetProcessMemoryInfo(GetCurrentProcess(),
            reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&process), DWORD(sizeof(process))) != FALSE;
        if (haveProcessMemory) {
            processInfo << L"RAM " << process.WorkingSetSize / mib
                        << L"   |   Private commit " << process.PrivateUsage / mib
                        << L"   |   Peak RAM " << process.PeakWorkingSetSize / mib;
        } else {
            processInfo << L"N/A";
        }
        processInfo << L"   |   HDR EV " << opts_.render.exposureEV << L"   |   CSM ";
        if (opts_.render.shadowsEnabled) processInfo << opts_.render.shadowResolution << L" x " << opts_.render.shadowResolution << L" [J]";
        else processInfo << L"Off [J]";
        processMemory_ = processInfo.str();

        // These are resident terrain allocations, not an additional process total.
        // Background builds, dynamic bodies, renderer resources and allocator overhead
        // are represented by the process counters above, not this estimate.
        const auto memory = world_->terrainMemory();
        std::wostringstream terrainInfo;
        terrainInfo << std::fixed << std::setprecision(1)
                    << L"Terrain est. MiB: Total " << memory.total() / mib
                    << L"   |   Fields " << memory.fields / mib
                    << L"   |   Meshes " << memory.meshes / mib
                    << L"   |   Collision " << memory.physics / mib
                    << L"   |   Metadata " << memory.metadata / mib;
        terrainMemory_ = terrainInfo.str();
        const auto gpu=renderer_->materialGpuTiming();
        std::wostringstream fpsInfo;
        if (fps_ > 0) fpsInfo << std::fixed << std::setprecision(0) << fps_ << L" FPS";
        else fpsInfo << L"-- FPS";
        fpsInfo << L" | GPU " << std::fixed << std::setprecision(2) << gpu.totalMs
                << L" ms | VSync " << (opts_.render.vsyncEnabled ? L"On" : L"Off");
        footerFps_ = fpsInfo.str();

        const auto gpuMemory = renderer_->gpuMemoryInfo();
        std::wostringstream overview;
        overview << terrainModeLabel();
        if (world_->clipmapEnabled() != opts_.clipmap) overview << L" (switching)";
        overview << L" | " << terrainLabels[std::size_t(opts_.terrain)]
                 << (paused_ ? L" | Paused" : L" | Running") << (renderer_->isWarp() ? L" | WARP" : L"") << L"\r\n"
                 << L"Invoker " << selected_ + 1 << L"/" << opts_.invoker.count;
        if (freeView_) overview << L" | Free camera " << std::fixed << std::setprecision(0) << flightSpeed_ << L" m/s";
        else if (controlling_) overview << (manualControl_ ? L" (manual)" : L" (following cruise)");
        else overview << L" | Camera detached";
        overview << L" | Moving " << (paused_ ? 0 : movingInvokerCount_) << L"/" << invokers_.size()
                 << L" | LOD0 ready " << fineReady << L"/" << invokers_.size()
                 << L" | Full ranges " << streaming.fullRanges << L"/" << invokers_.size() << L"\r\n"
                 << L"LOD update " << std::fixed << std::setprecision(1);
        if (const auto progress = world_->terrainUpdateProgress())
            overview << (progress->uploading ? L"Uploading " : L"Building ") << progress->elapsedMs << L" ms";
        else overview << L"Idle";
        if (streamMs_ > 0) overview << L" | Last " << streamMs_ << L" ms (" << streamBuilt_ << L" built)";
        const auto sdf = world_->sdfThreadStatus();
        overview << L" | SDF build threads " << sdf.active << L"/" << sdf.limit << L" active (";
        if (sdf.requested) overview << L"requested " << sdf.requested;
        else overview << L"auto";
        overview << L", " << sdf.available << L" available";
        if (lastSdfWorkerPeak_) overview << L", last peak " << lastSdfWorkerPeak_;
        overview << L")";
        overview << L"\r\nGeometry " << triangles_ << L" triangles | " << shapes_.size() << L" bodies | "
                 << std::defaultfloat << std::setprecision(6)
                 << L"Voxel step " << world_->voxelDensity() << L" m | LOD0 " << world_->lod0Cells()
                 << L" cells/edge (" << world_->lod0Cells() * world_->voxelDensity() << L" m side)";
        if (world_->lod0Cells() != lod0Cells_ || world_->voxelDensity() != opts_.voxelDensity)
            overview << L" | New range/step building (see LOD)";
        const bool meshBackend = world_->clipmapEnabled() && methods[method_] == Method::Mesh;
        overview << std::fixed << std::setprecision(1) << L"\r\n"
                 << (meshBackend ? L"Mesh AABB " : L"Voxel data ") << (meshBackend ? memory.meshAabb : memory.fields) / mib
                 << L" MiB\r\nChunks by LOD: ";
        for (int lod = 0; lod < lodCount; ++lod) {
            if (lod) overview << L" | ";
            overview << lod << L"=" << counts[lod];
        }
        overview << L"\r\nCPU surface mesh " << memory.meshes / mib << L" MiB | Process RAM ";
        if (haveProcessMemory)
            overview << process.WorkingSetSize / mib << L" MiB | Commit " << process.PrivateUsage / mib << L" MiB";
        else overview << L"N/A";
        if (gpuMemory.available)
            overview << (gpuMemory.shared ? L" | GPU shared " : L" | GPU local ")
                     << gpuMemory.usage / mib << L" / " << gpuMemory.budget / mib << L" MiB";
        else overview << L" | GPU memory N/A";
        const auto* models = world_->models();
        if (!modelInstances_.empty()) {
            const auto resident = models ? std::count_if(models->instances().begin(), models->instances().end(),
                [](const auto& model) { return !model.instance.ecology && model.voxels; }) : 0;
            overview << L"\r\nModels " << resident << L"/" << modelInstances_.size()
                     << L" resident | Model LOD data " << (models ? (models->voxelBytes() - models->ecologyVoxelBytes()) / mib : 0) << L" MiB";
            if (world_->modelsPending()) overview << L" | Pending";
        }
        if (!modelStatus_.empty()) overview << L"\r\n" << modelStatus_;
        if (opts_.terrain == TerrainPreset::Ecology) {
            if (models && models->residentEcology())
                overview << L"\r\nTree and rock colliders " << models->residentEcology()
                         << L" | Shared voxel data " << models->ecologyVoxelBytes() / mib << L" MiB";
            const Vec site = unit(camera().eye);
            const double height = planet_.elevation(site);
            const auto weather = planet_.climate(site, height);
            const std::string biome = name(weather.biome());
            const auto* ec = ecology_ ? ecology_->snapshot() : nullptr;
            overview << L"\r\n" << std::wstring(biome.begin(), biome.end()) << L" | "
                     << weather.temperature << L" C | Elevation " << height << L" m | Moisture " << weather.moisture * 100
                     << L"% | Ecology " << (ec ? ec->activeTiles : 0) << L" tiles / "
                     << (ec ? ec->instances.size() : 0) << L" instances";
        }
        footerPages_[FooterOverview] = overview.str();

        std::wostringstream lodInfo;
        lodInfo << L"LOD blocks 0 / 1 / 2 / 3 / 4+: " << counts[0] << L" / " << counts[1] << L" / "
                << counts[2] << L" / " << counts[3] << L" / " << coarse << L"\r\n"
                << L"Invoker LOD0 ready " << fineReady << L"/" << invokers_.size()
                << L" | Surface pending " << pendingGround << L" | LOD0 data pending " << pendingFine;
        if (pendingFine) lodInfo << (world_->updatePending() ? L" (loading)" : L" (queued)");
        lodInfo << L"\r\nApplied: " << world_->lod0Cells() << L" cells/edge | " << world_->voxelDensity()
                << L" m step | " << world_->lod0Cells() * world_->voxelDensity() << L" m side\r\n"
                << L"Requested: " << lod0Cells_ << L" cells/edge | " << opts_.voxelDensity
                << L" m step | " << lod0Cells_ * opts_.voxelDensity << L" m side";
        lodInfo << L"\r\nFull ranges published " << streaming.fullRanges << L"/" << invokers_.size();
        if (streaming.pending() || streaming.invokers != invokers_.size()) lodInfo << L" | Fine centers first, outer rings expanding";
        if (!world_->clipmapEnabled() && showRanges_)
            lodInfo << L"\r\nLeaf boundaries at LOD " << rangeDebugLod_ << L" [Shift+K]";
        footerPages_[FooterLod] = lodInfo.str();

        std::wostringstream memoryInfo;
        memoryInfo << std::fixed << std::setprecision(1);
        if (gpuMemory.available)
            memoryInfo << (gpuMemory.shared ? L"GPU shared" : L"GPU local") << L" MiB (process): "
                       << gpuMemory.usage / mib << L" / " << gpuMemory.budget / mib << L" budget\r\n";
        else memoryInfo << L"GPU memory (process): N/A\r\n";
        memoryInfo << L"Process MiB: ";
        if (haveProcessMemory)
            memoryInfo << L"RAM " << process.WorkingSetSize / mib << L" | Private commit " << process.PrivateUsage / mib
                       << L" | Peak RAM " << process.PeakWorkingSetSize / mib;
        else memoryInfo << L"N/A";
        memoryInfo << L"\r\nTerrain est. MiB: Total " << memory.total() / mib
                   << L" | Voxel data " << memory.fields / mib << L" | CPU surface mesh " << memory.meshes / mib
                   << L"\r\nTerrain est. MiB: Collision " << memory.physics / mib << L" (Mesh AABB " << memory.meshAabb / mib
                   << L") | Metadata " << memory.metadata / mib
                   << L"\r\nGPU allocations MiB: Material detail " << gpu.materialBytes / mib << L" | Atlas " << gpu.atlasBytes / mib;
        if (models && models->residentEcology())
            memoryInfo << L"\r\nTree and rock shared voxel data " << models->ecologyVoxelBytes() / mib << L" MiB";
        footerPages_[FooterMemory] = memoryInfo.str();

        std::wostringstream rendering;
        rendering << terrainMaterialLabels[int(opts_.render.terrainMaterial)] << L" | " << materialAtlasLabels[int(opts_.render.materialAtlas)];
        if (gpu.graphErrors || gpu.packFailures) rendering << L" | DIRECT FALLBACK";
        if(!opts_.render.surfaceEnabled || opts_.render.terrainMaterial==TerrainMaterial::Legacy)rendering<<L"\r\nSurface: original reference";
        else rendering << L"\r\nSurface: " << detilingLabels[opts_.render.surfaceDetiling] << L" | Layers "
                  << (opts_.render.surfaceLayers?opts_.render.surfaceLayerLimit:1) << L" | Height " << (opts_.render.surfaceHeightBlend?L"On":L"Off")
                  << L" | Paint volumes " << materialPaint_[std::size_t(opts_.terrain)].size();
        rendering << std::fixed << std::setprecision(3)
                  << L"\r\nGPU frame " << gpu.totalMs << L" ms | Uploads " << gpu.uploadMs << L" ms | CSM " << gpu.shadowMs << L" ms"
                  << L"\r\nGPU ms: GBuffer " << gpu.geometryMs << L" | Atlas " << gpu.atlasMs
                  << L" | Material " << gpu.materialMs << L" | Light " << gpu.lightingMs << L" | Pipeline " << gpu.frameMs
                  << L"\r\nCharts " << gpu.charts << L" | Scale " << gpu.atlasScale
                  << L" | Graph errors " << gpu.graphErrors << L" | Pack failures " << gpu.packFailures
                  << std::setprecision(1) << L"\r\nHDR EV " << opts_.render.exposureEV << L" | CSM ";
        if (opts_.render.shadowsEnabled) rendering << opts_.render.shadowResolution << L" x " << opts_.render.shadowResolution;
        else rendering << L"Off";
        rendering << L" | Atmosphere " << (opts_.render.atmosphereEnabled ? L"On" : L"Off")
                  << L" | Clouds " << (opts_.render.cloudsEnabled ? L"On" : L"Off")
                  << L" | TAA " << (opts_.render.taaEnabled ? L"On" : L"Off")
                  << L" | VSync " << (opts_.render.vsyncEnabled ? L"On" : L"Off") << L" [F3]";
        if (opts_.render.cloudsEnabled && opts_.render.cloudSeaStrength>0) {
            const auto seed=opts_.cloudWeatherSeed.value_or(opts_.seed);
            rendering << L"\r\nCloud weather seed " << seed;
            if (!renderer_->cloudWeatherInfo(opts_.terrain,seed)) rendering << L" | Generating";
        }
        footerPages_[FooterRendering] = rendering.str();

        std::wostringstream controls;
        if (freeView_) controls << L"WASD: move | Q/E: down/up | Shift: x5 | Wheel: speed\r\nDrag: look | C: free camera | F4: terrain guard " << (opts_.render.freeCameraGroundGuard?L"On":L"Off")
                                << L"\r\nLeft click: select tree or stone | Esc: clear selection";
        else if (controlling_)
            controls << (manualControl_ ? L"Manual: " : L"Cruise follow; WASD takes control: ")
                     << std::setprecision(5) << opts_.invoker.controlSpeed << L" m/s | Numpad +/-: speed | Shift: x3\r\n"
                     << L"WASD: move | Drag: look | Wheel: zoom | Tab: next Invoker | Esc: detach | C: free camera";
        else controls << L"Drag: orbit | Wheel: zoom | Tab: next Invoker | Space: pause | B: drop | C: free camera";
        if (opts_.terrain == TerrainPreset::Ecology) controls << L"\r\nCtrl+1 to Ctrl+5: grassland, forest, snow, desert, Gobi"
            << L"\r\nCtrl+6 to Ctrl+8: gorge, overlook, summits";
        controls << L"\r\nF2: wireframe | F3: VSync | H/J/V: atmosphere/shadows/clouds | [ / ]: exposure\r\nP: paint material at screen center | Ctrl+P: clear paint | Render settings > Surface\r\n" << lodLegend_
                 << L"\r\nModels: F5 import OBJ | F6 place | F7 pick | F8 move | F9 rotate | F10 scale | Delete remove"
                 << L"\r\nCtrl+F6/F8 place in air | Shift reverses rotation/scale | Ctrl+S save scene"
                 << L"\r\nF11 pick path endpoints | F12 clear path"
                 << L"\r\nStatus panel: wheel to scroll | Ctrl+A/C: select/copy | Esc: return to viewport";
        footerPages_[FooterControls] = controls.str();
        std::wostringstream sweepInfo;
        appendSweepPage(sweepInfo);
        footerPages_[FooterSweep] = sweepInfo.str();
        refreshFooterText();
        RECT footer{};
        GetClientRect(window_, &footer);
        footer.top = std::max(0L, footer.bottom - footerHeight);
        InvalidateRect(window_, &footer, FALSE);
    }

    RECT cameraPanelRect() const {
        RECT client{};
        GetClientRect(window_, &client);
        return {std::max(13L, client.right - cameraPanelWidth), client.bottom - cameraPanelHeight - 6,
                client.right - 12, client.bottom - 6};
    }

    double cameraTerrainRadius(Vec eye) {
        const Vec direction=unit(eye);
        if(!cameraTerrain_.valid || length(direction-cameraTerrain_.direction)*planetRadius>0.001) {
            cameraTerrain_.analyticRadius=planetRadius+planet_.elevation(direction);
            cameraTerrain_.direction=direction;
        }
        if(!cameraTerrain_.valid || length(eye-cameraTerrain_.eye)>1e-8 || cameraTerrain_.revision!=cameraTerrainRevision_) {
            Vec meshPoint=eye;
            const bool nearSurface=length(eye)<planetRadius+planet_.elevationRange().upper+10000;
            const bool mesh=nearSurface && world_ && groundOnTerrain(meshPoint,cameraTerrain_.support);
            cameraTerrain_.radius=std::max(cameraTerrain_.analyticRadius,mesh?length(meshPoint)-invokerGroundClearance:0.0);
            cameraTerrain_.eye=eye;cameraTerrain_.revision=cameraTerrainRevision_;cameraTerrain_.valid=true;
        }
        return cameraTerrain_.radius;
    }
    bool constrainFreeCamera() {
        if(!freeView_ || !opts_.render.freeCameraGroundGuard || !world_)return false;
        const Vec eye=flight_.position();const double minimum=cameraTerrainRadius(eye)+opts_.render.cameraClearanceM;
        if(length(eye)>=minimum)return false;
        flight_.setPosition(unit(eye)*minimum);
        return true;
    }
    void resolveFreeCameraMovement(Vec before) {
        if(!freeView_ || !opts_.render.freeCameraGroundGuard || !world_)return;
        if(length(flight_.position()-before)>1e-9) {
            const auto hit=meshRay(world_->chunks,before,flight_.position());
            if(hit.state==Hit::State::Contact)
                flight_.setPosition(hit.position+unit(hit.position)*opts_.render.cameraClearanceM);
        }
        constrainFreeCamera();
    }
    void updateCameraInfo(const Camera& view) {
        const auto mode = freeView_ ? std::wstring(L"Free") : controlling_
            ? L"Invoker " + std::to_wstring(selected_ + 1) : surface_ ? std::wstring(L"Surface") : std::wstring(L"Orbit");
        const Vec localEye=view.eye-view.planetCenter;
        const double agl=length(localEye)-cameraTerrainRadius(localEye);
        const auto title = agl < -0.01 ? L"Camera (m) | "+mode+L" | BELOW TERRAIN" : L"Camera world (m) | " + mode;
        const std::array<double, 5> values{view.eye.x, view.eye.y, view.eye.z,
            length(localEye) - planetRadius,agl};
        std::array<std::wstring, 5> text;
        for (std::size_t i = 0; i < values.size(); ++i) {
            std::wostringstream value;
            value << std::fixed << std::setprecision(3) << values[i];
            text[i] = value.str();
        }
        if (cameraTitle_ == title && cameraValues_ == text) return;
        cameraTitle_ = title;
        cameraValues_ = std::move(text);
        const auto panel = cameraPanelRect();
        InvalidateRect(window_, &panel, FALSE);
    }

    void paint() const {
        PAINTSTRUCT paintInfo{};
        HDC dc = BeginPaint(window_, &paintInfo);
        RECT client{};
        GetClientRect(window_, &client);
        FillRect(dc, &paintInfo.rcPaint, background_);
        SelectObject(dc, font_);
        SetBkMode(dc, TRANSPARENT);
        SetTextColor(dc, RGB(220, 231, 243));
        const auto panel = cameraPanelRect();
        int footerTabsRight = 12;
        for (int width : footerPageWidths) footerTabsRight += width + 4;
        RECT fpsRow{footerTabsRight + 8, client.bottom - footerHeight + 5, panel.left - 16, client.bottom - footerHeight + 27};
        SetTextColor(dc, RGB(117, 211, 231));
        DrawTextW(dc, footerFps_.c_str(), -1, &fpsRow, DT_SINGLELINE | DT_VCENTER | DT_RIGHT | DT_NOPREFIX);
        RECT cameraRow{panel.left, panel.top, panel.right, panel.top + 18};
        SetTextColor(dc, RGB(117, 211, 231));
        DrawTextW(dc, cameraTitle_.c_str(), -1, &cameraRow, DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX);
        constexpr const wchar_t* labels[]{L"X", L"Y", L"Z", L"Alt (sphere)", L"AGL (terrain)"};
        for (std::size_t i = 0; i < cameraValues_.size(); ++i) {
            cameraRow.top += 18; cameraRow.bottom += 18;
            SetTextColor(dc, RGB(152, 170, 193));
            DrawTextW(dc, labels[i], -1, &cameraRow, DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX);
            RECT valueRow = cameraRow;
            valueRow.left += 98;
            SetTextColor(dc, RGB(220, 231, 243));
            DrawTextW(dc, cameraValues_[i].c_str(), -1, &valueRow, DT_SINGLELINE | DT_VCENTER | DT_RIGHT | DT_NOPREFIX);
        }
        EndPaint(window_, &paintInfo);
    }

    std::wstring terrainModeLabel() const {
        const wchar_t* dagMode = opts_.dagEncoding == DagEncoding::Scomdag ? L"SCom DAG" :
                                 opts_.dagEncoding == DagEncoding::Ssvdag ? L"SSVDAG" : L"SVDAG";
        if (!world_->clipmapEnabled())
            return methods[std::size_t(method_)] == Method::Dag
                ? std::wstring(L"Adaptive HashDAG / ") + dagMode
                : std::wstring(methodLabels[std::size_t(method_)]) + L" / adaptive layout";
        if (methods[method_] == Method::Dag) return std::wstring(dagMode) + L" + 3D Clipmap";
        return std::wstring(methodLabels[method_]) + L" + 3D Clipmap";
    }

    void paintButton(const DRAWITEMSTRUCT& item) const {
        const int button = int(item.CtlID);
        const bool active = (button >= footerCommandFirst && button < footerCommandFirst + FooterPageCount &&
                             button - footerCommandFirst == footerPage_) || button == method_ + Mesh ||
                            (button == UseClipmap && opts_.clipmap && clipmapMethod(methods[std::size_t(method_)])) ||
                            (button == View && surface_) ||
                            (button == Tint && lodTint_) || (button == Ranges && showRanges_) ||
                            (button == Wireframe && wireframe_) || (button == Pause && paused_) ||
                            (button == Atmosphere && opts_.render.atmosphereEnabled) || (button == FreeView && freeView_) ||
                            (button == Shadows && opts_.render.shadowsEnabled) || (button == Clouds && opts_.render.cloudsEnabled);
        const bool pressed = (item.itemState & ODS_SELECTED) != 0;
        const HBRUSH fill = CreateSolidBrush(active ? RGB(34, 72, 88) : pressed ? RGB(52, 65, 84) : RGB(31, 42, 58));
        FillRect(item.hDC, &item.rcItem, fill);
        DeleteObject(fill);
        RECT edge = item.rcItem;
        const HBRUSH border = CreateSolidBrush(active ? RGB(85, 200, 222) : RGB(52, 65, 84));
        FrameRect(item.hDC, &edge, border);
        DeleteObject(border);
        SetBkMode(item.hDC, TRANSPARENT);
        SetTextColor(item.hDC, active ? RGB(190, 248, 255) : RGB(213, 224, 239));
        SelectObject(item.hDC, font_);
        wchar_t title[64]{};
        GetWindowTextW(item.hwndItem, title, 64);
        DrawTextW(item.hDC, title, -1, &edge, DT_VCENTER | DT_CENTER | DT_SINGLELINE | DT_NOPREFIX);
        if ((item.itemState & ODS_FOCUS) != 0) {
            InflateRect(&edge, -3, -3);
            DrawFocusRect(item.hDC, &edge);
        }
    }

    static App* attach(HWND window, UINT message, LPARAM parameter) {
        if (message == WM_NCCREATE) {
            auto* instance = static_cast<App*>(reinterpret_cast<CREATESTRUCTW*>(parameter)->lpCreateParams);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(instance));
            return instance;
        }
        return reinterpret_cast<App*>(GetWindowLongPtrW(window, GWLP_USERDATA));
    }

    static LRESULT CALLBACK windowProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = attach(window, message, l);
        if (!app) return DefWindowProcW(window, message, w, l);
        switch (message) {
            case WM_GETMINMAXINFO: {
                auto* limits = reinterpret_cast<MINMAXINFO*>(l);
                limits->ptMinTrackSize = {1080, 560};
                return 0;
            }
            case WM_COMMAND: {
                const int command = LOWORD(w), notification = HIWORD(w);
                if (command >= footerCommandFirst && command < footerCommandFirst + FooterPageCount && notification == BN_CLICKED) {
                    app->selectFooterPage(command - footerCommandFirst);
                } else if (command >= Density && command <= TerrainStyle) {
                    if (notification == CBN_SELENDOK || (notification == CBN_SELCHANGE &&
                        !SendMessageW(app->combo(command), CB_GETDROPPEDSTATE, 0, 0))) app->pending_ = command;
                } else if (command >= Mesh && command <= UseClipmap && notification == BN_CLICKED) app->pending_ = command;
                return 0;
            }
            case WM_CTLCOLOREDIT:
            case WM_CTLCOLORSTATIC:
                if (message == WM_CTLCOLOREDIT && reinterpret_cast<HWND>(l) != app->footerText_)
                    return DefWindowProcW(window, message, w, l);
                SetTextColor(reinterpret_cast<HDC>(w), RGB(220, 231, 243));
                SetBkMode(reinterpret_cast<HDC>(w), reinterpret_cast<HWND>(l) == app->footerText_ ? OPAQUE : TRANSPARENT);
                if (reinterpret_cast<HWND>(l) == app->footerText_)
                    SetBkColor(reinterpret_cast<HDC>(w), RGB(17, 23, 33));
                return reinterpret_cast<LRESULT>(app->background_);
            case WM_DRAWITEM: app->paintButton(*reinterpret_cast<DRAWITEMSTRUCT*>(l)); return TRUE;
            case WM_PAINT:
                if (!app->window_) return DefWindowProcW(window, message, w, l);
                app->paint();
                return 0;
            case WM_SIZE: app->arrange(); return 0;
            case WM_CLOSE: app->closed_ = true; return 0;
            case WM_DESTROY: PostQuitMessage(0); return 0;
            default: return DefWindowProcW(window, message, w, l);
        }
    }

    static LRESULT CALLBACK viewportProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = attach(window, message, l);
        if (!app) return DefWindowProcW(window, message, w, l);
        switch (message) {
            case WM_ERASEBKGND: return 1;
            case WM_LBUTTONDOWN:
            case WM_RBUTTONDOWN:
                if (message == WM_RBUTTONDOWN && !app->freeView_) break;
                SetCapture(window);
                SetFocus(window);
                app->dragging_ = true;
                app->clickEcology_ = message == WM_LBUTTONDOWN && app->freeView_ && app->ecology_;
                app->mouse_ = {GET_X_LPARAM(l), GET_Y_LPARAM(l)};
                return 0;
            case WM_MOUSEMOVE:
                if (app->dragging_) {
                    const POINT next{GET_X_LPARAM(l), GET_Y_LPARAM(l)};
                    if (app->clickEcology_) {
                        if (std::abs(next.x - app->mouse_.x) <= 3 && std::abs(next.y - app->mouse_.y) <= 3) return 0;
                        app->clickEcology_ = false;
                    }
                    const double dx = (next.x - app->mouse_.x) * 0.006, dy = (next.y - app->mouse_.y) * 0.006;
                    if (app->freeView_) {
                        app->flight_.look(dx, -dy);
                    } else if (app->surface_) {
                        app->bearing_ = std::remainder(app->bearing_ - dx, 2 * pi);
                        app->elevation_ = std::clamp(app->elevation_ + dy, 0.24, 1.46);
                    } else {
                        app->yaw_ = std::remainder(app->yaw_ - dx, 2 * pi);
                        app->pitch_ = std::clamp(app->pitch_ + dy, -1.35, 1.35);
                    }
                    app->mouse_ = next;
                }
                return 0;
            case WM_LBUTTONUP: {
                const bool click = app->clickEcology_ && GetCapture() == window;
                if (GetCapture() == window) ReleaseCapture();
                if (click) {
                    try {
                        app->pickEcologyAt({GET_X_LPARAM(l), GET_Y_LPARAM(l)});
                    } catch (const std::exception& error) {
                        MessageBoxA(app->window_, error.what(), "VoxelWorld selection", MB_OK | MB_ICONERROR);
                    }
                }
                return 0;
            }
            case WM_RBUTTONUP: if (GetCapture() == window) ReleaseCapture(); return 0;
            case WM_CAPTURECHANGED: app->dragging_ = app->clickEcology_ = false; return 0;
            case WM_MOUSEWHEEL: {
                const double factor = std::pow(0.84, double(GET_WHEEL_DELTA_WPARAM(w)) / WHEEL_DELTA);
                if (app->freeView_) app->flightSpeed_ = std::clamp(app->flightSpeed_ / factor, 1.0, 10000000.0);
                else if (app->controlling_) app->followDistance_ = std::clamp(app->followDistance_ * factor, 1.5, 10500.0);
                else if (app->surface_) app->surfaceDistance_ = std::clamp(app->surfaceDistance_ * factor, 2.5, 10500.0);
                else app->orbitDistance_ = std::clamp(app->orbitDistance_ * factor, 1.02 * planetRadius, 8 * planetRadius);
                if (app->freeView_) app->updateFooter();
                return 0;
            }
            default: return DefWindowProcW(window, message, w, l);
        }
        return DefWindowProcW(window, message, w, l);
    }

    Options opts_;
    std::array<std::vector<SurfaceMaterialEdit>, terrainPresets.size()> materialPaint_;
    std::unique_ptr<EcologyStream> ecology_;
    int standardShadowResolution_{shadowResolutions.front()};
    struct CameraTerrainCache {Vec eye{},direction{};double analyticRadius{},radius{};std::uint64_t revision{};InvokerGround support;bool valid{};};
    CameraTerrainCache cameraTerrain_;
    std::uint64_t cameraTerrainRevision_{};
    Planet planet_;
    int method_, pending_{}, rangeDebugLod_{};
    HWND window_{}, viewport_{};
    std::array<HWND, toolbarButtons.size()> buttons_{};
    std::array<ToolbarCombo, TerrainStyle - Density + 1> combos_{};
    std::array<HWND, FooterPageCount> footerButtons_{};
    HWND footerText_{};
    WNDPROC footerTextProcedure_{};
    int footerPage_{FooterOverview};
    std::array<std::wstring, FooterPageCount> footerPages_;
    std::wstring displayedFooterText_, footerFps_;
    HFONT font_{};
    HBRUSH background_{};
    std::unique_ptr<Dx12Renderer> renderer_;
    std::unique_ptr<World> world_;
    std::vector<Vec> invokers_;
    std::vector<Vec> invokerLodSources_;
    std::vector<InvokerGround> invokerGround_;
    std::size_t movingInvokerCount_{};
    mutable InvokerGround cameraGround_;
    std::vector<Vec> clipmapPositions_;
    ClipmapForecast clipmapForecast_;
    std::vector<std::uint8_t> returning_;
    std::vector<InvokerRoute> invokerRoutes_;
    std::uint32_t lod0Cells_{defaultLod0Cells};
    std::vector<VisibleBody> shapes_;
    std::vector<Vertex> objects_;
    std::map<Key, TerrainPage> terrainPages_;
    std::set<Key> residentTerrainPages_;
    Camera terrainBakeCamera_{};
    std::vector<PreparedTerrainPage> preparedTerrain_;
    std::size_t nextTerrainUpload_{};
    bool fullTerrainBuild_{};
    std::size_t selected_{}, triangles_{};
    std::wstring status_, processMemory_, terrainMemory_, lodLegend_;
    std::wstring cameraTitle_;
    std::array<std::wstring, 5> cameraValues_;
    bool closed_{}, dragging_{}, clickEcology_{}, surface_{}, lodTint_{}, showRanges_{}, wireframe_{}, paused_{};
    bool freeView_{}, controlling_{}, manualControl_{};
    FreeCamera flight_;
    double flightSpeed_{200};
    POINT mouse_{};
    double simulationTime_{}, streamMs_{}, fps_{};
    int streamBuilt_{};
    int lastSdfWorkerPeak_{};
    ModelInstances modelInstances_;
    std::shared_ptr<const ModelAsset> modelAsset_;
    InstanceId nextModelId_{1}, selectedModel_{}, selectedEcology_{};
    std::wstring modelStatus_;
    std::optional<Vec> navStart_;
    std::vector<Vec> navPreview_;
    std::vector<Vertex> modelDrawObjects_;
    std::map<InstanceId, ModelRenderPage> modelRenderPages_;
    double yaw_{0.13}, pitch_{0.16}, orbitDistance_{2.5 * planetRadius}, bearing_{0.42}, elevation_{0.90}, surfaceDistance_{defaultSurfaceDistance};
    double followDistance_{defaultFollowDistance};
    // Sweep test / sweep stress state, installed by pollSweepTest().
    bool sweepStressMode_{};
    std::shared_ptr<SweepJob> sweepJob_;
    std::optional<SweepComparison> sweepComparison_;
    std::vector<std::size_t> sweepRanked_;
    std::size_t sweepFocus_{};
    std::filesystem::path sweepReport_;
};

}  // namespace
}  // namespace voxel

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int show) {
    bool capture = false;
    std::filesystem::path errorPath;
    try {
        SetProcessDPIAware();
        auto options = voxel::readOptions();
        capture = !options.captures.empty();
        if (capture) {
            std::filesystem::create_directories(options.captures);
            errorPath = options.captures / "error.txt";
        }
        const bool offlineFlight=options.flightExport.enabled;
        voxel::App app(std::move(options));
        app.create(instance, offlineFlight ? SW_HIDE : show==SW_HIDE ? SW_SHOWNORMAL : show);
        return app.run();
    } catch (const std::exception& e) {
        if (capture && !errorPath.empty()) std::ofstream(errorPath) << e.what() << '\n';
        else MessageBoxA(nullptr, e.what(), "VoxelWorld Viewer", MB_OK | MB_ICONERROR);
        return 1;
    }
}
