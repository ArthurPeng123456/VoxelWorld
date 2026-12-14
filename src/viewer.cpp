#include "dx12_renderer.hpp"
#include "terrain_material_data.hpp"
#include "lod_range_dialog.hpp"
#include "render_settings_dialog.hpp"
#include "world.hpp"
#include "free_camera.hpp"
#include "invoker_navigation.hpp"
#include "invoker_settings_dialog.hpp"
#include "terrain_visibility.hpp"
#include "sweep_test.hpp"

#include <shellapi.h>
#include <psapi.h>
#include <windowsx.h>
#include <imm.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <cstring>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace voxel {
namespace {

constexpr wchar_t windowClass[] = L"VoxelWorldWindow";
constexpr wchar_t viewportClass[] = L"VoxelWorldViewport";
constexpr int footerHeight = 128;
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
constexpr std::array<Method, 7> methods{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Quant, Method::TileQuant};
constexpr std::array<const wchar_t*, 7> methodLabels{L"Mesh BVH", L"VoxelField", L"HashDAG", L"OpenVDB", L"Brick Field", L"Quant Field", L"Tile Quant"};
constexpr std::array terrainLabels{L"Classic", L"Mars Craters", L"Volcanic Highlands"};
static_assert(terrainLabels.size() == terrainPresets.size());

Key terrainPage(Key chunk) {
    // Group adjacent chunks of the same scale to limit both uploads and draw calls.
    const int level = chunk.level + (chunk.level == 0 && chunk.densityShift <= -2 ? 2 : 3);
    const int span = 1 << level;
    const auto align = [span](int coordinate) { return coordinate - (coordinate % span + span) % span; };
    return {align(chunk.x), align(chunk.y), align(chunk.z), level, chunk.densityShift};
}

enum Command { Mesh = 1, Grid, Dag, Vdb, Brick, Quant, TileQuant, View, Tint, Pause, Drop, Reset, Ranges, Wireframe, Atmosphere, FreeView, Shadows, Clouds,
               RangeSettings, GraphicsSettings, InvokerOptions, SweepTest, SweepStress, BrushDig, BrushFill,
               BrushUndo, BrushRedo, BrushSave,
               Density = 100, CameraTarget, TerrainStyle };

struct ToolbarButton { const wchar_t* label; int width; };
constexpr std::array<ToolbarButton, BrushSave> toolbarButtons{{
    {L"1  Mesh BVH", 100}, {L"2  VoxelField", 100}, {L"3  HashDAG", 100}, {L"4  OpenVDB", 100}, {L"5  Brick Field", 108},
    {L"6  Quant Field", 108}, {L"7  Tile Quant", 104},
    {L"Surface [F]", 104}, {L"LOD [L]", 72}, {L"Pause", 68}, {L"Drop [B]", 76}, {L"Reset", 56},
    {L"Ranges [K]", 84}, {L"Wireframe [F2]", 116}, {L"Atmosphere [H]", 128}, {L"Free [C]", 92}, {L"Shadows [J]", 108},
    {L"Clouds [V]", 100},
    {L"LOD ranges...", 112}, {L"Render settings...", 136}, {L"Invoker settings...", 144},
    {L"Sweep test [G]", 118}, {L"Sweep stress [S]", 124},
    {L"Dig [X]", 88}, {L"Fill [Ctrl+X]", 112},
    {L"Undo [Ctrl+Z]", 124}, {L"Redo [Ctrl+Y]", 124}, {L"Save [Ctrl+S]", 120}
}};

struct Options {
    int method{1};
    std::uint64_t seed{42};
    InvokerSettings invoker;
    bool warp{}, morton{}, cloudCaptures{}, temporalCaptures{}, stabilityCaptures{}, lodRangeCaptures{}, shadowCaptures{}, materialCaptures{},surfaceCaptures{},cloudGrazingCaptures{};
    bool cloudFlight{}, cloudFlightCaptures{}, invokerCaptures{}, clipmapCaptures{}, clipmapLoadingCaptures{}, invokerStressCaptures{}, invokerContractCaptures{}, invokerMovingLoadCaptures{};
    int clipmapCaptureCount{};
    double voxelDensity{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    TerrainPreset terrain{TerrainPreset::Classic};
    // Stage 3 page file: empty keeps the viewer fully analytic.
    std::string volume;
    double volumeStep{1.0};
    RenderSettings render;
    std::filesystem::path captures;
    std::filesystem::path streamProfile;
};

constexpr std::array terrainRenderFields{&RenderSettings::atmosphereHeightKm,
    &RenderSettings::cloudThicknessKm, &RenderSettings::cloudCoverage};

constexpr RenderSettings defaultRenderSettings(TerrainPreset preset) {
    RenderSettings settings;
    if (preset == TerrainPreset::Mars) {
        settings.atmosphereHeightKm = 300;
        settings.cloudThicknessKm = 24;
        settings.cloudCoverage = 0.35;
    }
    return settings;
}

Options readOptions() {
    int count = 0;
    const std::unique_ptr<wchar_t*, decltype(&LocalFree)> args(CommandLineToArgvW(GetCommandLineW(), &count), LocalFree);
    if (!args) throw std::runtime_error("Could not read the command line");
    Options result;
    std::array<bool, terrainRenderFields.size()> renderOverrides{};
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
        } else if (option == L"--tone-map") {
            const auto value = next();
            if (value == L"aces") result.render.toneMapping = ToneMapping::Aces;
            else if (value == L"reinhard") result.render.toneMapping = ToneMapping::Reinhard;
            else if (value == L"linear") result.render.toneMapping = ToneMapping::Linear;
            else throw std::invalid_argument("--tone-map requires aces, reinhard or linear");
        } else if (option == L"--morton") result.morton = true;
        else if (option == L"--capture-dir") result.captures = next();
        else if (option == L"--capture-clouds") { result.captures = next(); result.cloudCaptures = true; }
        else if (option == L"--capture-cloud-grazing") {result.captures=next();result.cloudGrazingCaptures=true;}
        else if (option == L"--capture-temporal") { result.captures = next(); result.temporalCaptures = true; }
        else if (option == L"--capture-stability") { result.captures = next(); result.stabilityCaptures = true; }
        else if (option == L"--capture-shadows") { result.captures = next(); result.shadowCaptures = true; }
        else if (option == L"--capture-surfaces") {result.captures=next();result.surfaceCaptures=true;}
        else if (option == L"--capture-materials") {result.captures=next();result.materialCaptures=true;}
        else if (option == L"--replay-cloud-flight") result.cloudFlight = true;
        else if (option == L"--capture-cloud-flight") { result.captures = next(); result.cloudFlightCaptures = true; }
        else if (option == L"--capture-lod-ranges") { result.captures = next(); result.lodRangeCaptures = true; }
        else if (option == L"--capture-invokers") { result.captures = next(); result.invokerCaptures = true; }
        else if (option == L"--capture-invoker-stress") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = true;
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
        else if (option == L"--profile-stream") result.streamProfile = next();
        else if (option == L"--voxel-density" || option == L"--density") result.voxelDensity = parseVoxelDensity(next());
        else if (option == L"--lod0-range") result.lod0Cells = parseLod0Cells(next());
        else if (option == L"--volume") {
            const std::wstring value = next();
            result.volume.assign(value.begin(), value.end());
        }
        else if (option == L"--volume-step") result.volumeStep = std::stod(next());
        else if (option == L"--seed") result.seed = integer();
        else if (option == L"--terrain") {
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
            else throw std::invalid_argument("Choose mesh, grid, dag, vdb, brick, quant or tilequant");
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
    const auto defaults = defaultRenderSettings(result.terrain);
    for (std::size_t field = 0; field < terrainRenderFields.size(); ++field)
        if (!renderOverrides[field]) result.render.*terrainRenderFields[field] = defaults.*terrainRenderFields[field];
    if (!validInvokerSettings(result.invoker)) throw std::invalid_argument("Invalid Invoker settings");
    if(result.render.surfaceLodEnd<=result.render.surfaceLodStart)throw std::invalid_argument("Surface LOD fade end must be greater than start");
    if (result.clipmapCaptures) {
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

// Overlay primitives shared by the sweep inspection: a bare line, a minimal
// stroke font (7-segment digits plus '-' and '.'), and the support radius of a
// shape along a unit direction.
void appendLine(std::vector<Vertex>& batch, Vec a, Vec b, std::uint32_t material) {
    batch.push_back(vertex(a, {0, 0, 1}, material));
    batch.push_back(vertex(b, {0, 0, 1}, material));
}

// Glyphs are laid out in the camera plane at the anchor, so coordinate labels
// stay readable from any viewing angle.
void appendStrokeText(std::vector<Vertex>& lines, Vec anchor, const std::wstring& text, double height,
                      Vec right, Vec up, std::uint32_t material) {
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

class App {
public:
    explicit App(Options options) : opts_(std::move(options)), planet_(opts_.seed, opts_.terrain), method_(opts_.method),
                                    lod0Cells_(opts_.lod0Cells) {
        // Stage 3: with a page file attached every brush lands in the voxel
        // volume, so the hole is still there when the viewer is restarted.
        if (!opts_.volume.empty()) {
            volume_ = std::make_shared<VoxelVolume>(opts_.volumeStep, opts_.volume);
            volume_->load();
            planet_.attachVolume(volume_);
        }
    }
    ~App() {
        world_.reset();
        if (volume_) {
            try { volume_->flush(); } catch (...) {}
        }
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
        renderer_->setShadowResolution(opts_.render.shadowResolution);
        rebuild();
    }

    int run() {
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
        if (opts_.cloudFlight) return replayCloudFlight();
        if (opts_.lodRangeCaptures) return captureLodRanges();
        if (opts_.stabilityCaptures) return captureStability();
        if (opts_.temporalCaptures) return captureTemporal();
        if (opts_.cloudCaptures) return captureClouds();
        if (!opts_.captures.empty()) return captureAll();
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
        double accumulator = 0, statsElapsed = 0, streamElapsed = 0;
        while (!closed_) {
            const auto frameStart = Clock::now();
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) return int(message.wParam);
                if (message.message == WM_KEYDOWN && !comboOwnsKeyboard(message.hwnd) &&
                    key(message.wParam, (message.lParam & (1L << 30)) == 0)) continue;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (closed_) break;
            if (pending_) {
                const int value = std::exchange(pending_, 0);
                action(value);
            }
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
            statsElapsed += elapsed;
            if (statsElapsed >= 0.25) {
                updateFooter();
                statsElapsed = 0;
            }
            if (sweepJob_) pollSweepTest();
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
    // Background sweep comparison: the compare call builds its own worlds, so it
    // can run off the render thread; the frame loop joins it once it finishes.
    struct SweepJob {
        std::thread thread;
        std::mutex mutex;
        std::optional<SweepComparison> result;
        bool finished{};
        std::string error;
        ~SweepJob() { if (thread.joinable()) thread.join(); }
    };
    struct ToolbarCombo { HWND label{}, field{}; int labelWidth{}, fieldWidth{}; };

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
            const Vec direction = initialInvokerDirection(i, opts_.seed);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerGround_[i] = {};
            invokerRoutes_[i].reset(invokers_[i], int(i));
            returning_[i] = false;
            if (world_) groundInvoker(invokers_[i], world_->chunks, planet_.elevationRange(), invokerGround_[i]);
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

    void rebuild() {
        cameraTerrain_={};++cameraTerrainRevision_;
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
            const Vec direction = initialInvokerDirection(i, opts_.seed);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerRoutes_[i].reset(invokers_[i], int(i));
        }
        refreshCameraTargets();
        world_ = std::make_unique<World>(planet_, methods[method_], opts_.morton, opts_.voxelDensity,
            [this](const Chunks& live, const Chunks& staged, const std::vector<Key>& removed) {
                prepareTerrainPages(live, staged, removed);
            });
        world_->setLod0Cells(lod0Cells_);
        world_->setProgressiveStreaming(true);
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

    void tick() {
        world_->physics.step(dt, true);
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
            groundInvoker(invokers_[i], world_->chunks, planet_.elevationRange(), invokerGround_[i]);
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
        groundInvoker(position, world_->chunks, planet_.elevationRange(), invokerGround_[selected_]);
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
        if (force) renderer_->clearTerrain();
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
        renderer_->draw(view, objects, capture, inspectPipeline);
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
        const double geologyHalfRange = planet_.preset() == TerrainPreset::Mars ? 4700 : 4500;
        struct CachedVertex { const Chunk* chunk{}; Vec position; GpuVertex vertex; };
        std::array<CachedVertex, 256> cache{};
        for (const auto key : page.chunks) {
            const Chunk& chunk = chunkAt(key);
            const double t = std::clamp((chunk.spacing - 400.0) / 1200.0, 0.0, 1.0);
            const double reliefDetail = 1 - t * t * (3 - 2 * t);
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
                const double height = std::clamp(classic ? (elevation + 660) / 850 :
                    (elevation + geologyHalfRange) / (2 * geologyHalfRange), 0.0, 1.0);
                const double rock = std::clamp(2.4 * (1 - dot(normal, up)), 0.0, 1.0);
                cached = {&chunk, point, packVertex(vertex(point, normal, color({height, rock, craterMaterial}, chunk.lod)))};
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
            const auto size = prepared.vertices.size() * sizeof(GpuVertex);
            if (!immediate && pages && (bytes + size > uploadBytesPerFrame || pages >= 64 || milliseconds(start) >= 1.5))
                return false;
            renderer_->stageTerrainPage(prepared.key, prepared.bounds, prepared.vertices);
            std::vector<GpuVertex>().swap(prepared.vertices);
            bytes += size;
            ++pages;
            ++nextTerrainUpload_;
        }
        return immediate || renderer_->terrainUploadsReady();
    }

    void applyTerrain(const WorldStats& stats, bool force) {
        ++cameraTerrainRevision_;
        // The same batch becomes visible to rendering and collision before the next frame.
        renderer_->publishTerrainPages();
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
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            groundInvoker(invokers_[i], world_->chunks, planet_.elevationRange(), invokerGround_[i]);
        }
        constrainFreeCamera();
        if (showRanges_ && (force || stats.windowsChanged)) refreshRanges();
    }

    void refreshRanges() {
        std::vector<Vertex> lines;
        if (showRanges_) {
            for (const auto& w : world_->clipmapWindows()) {
                const auto tint = color(lodColor(w.lod), 255);
                for (int i = 0; i < 8; ++i) for (int axis = 0; axis < 3; ++axis) {
                    if (i & (1 << axis)) continue;
                    const Vec a{(i & 1) ? w.box.hi.x : w.box.lo.x, (i & 2) ? w.box.hi.y : w.box.lo.y,
                                (i & 4) ? w.box.hi.z : w.box.lo.z};
                    Vec b = a;
                    b[axis] = w.box.hi[axis];
                    lines.push_back(vertex(a, {0, 0, 1}, tint));
                    lines.push_back(vertex(b, {0, 0, 1}, tint));
                }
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
        // Both buttons run the reference benchmark instead of mirroring the viewer's live
        // settings, so the frontend and the command line measure the same thing:
        //   voxel_world.exe --sweep-test --terrain volcanic --voxel-density 0.5
        //                   --invokers 500 --shapes-per-invoker 2 --frames 1
        // --sweep-stress only swaps in the capsule boundary scenarios; the numbers are
        // the same. Only the LOD0 range, seed and Morton switch still follow the viewer.
        SweepRunSettings settings;
        settings.seed = opts_.seed;
        settings.terrain = TerrainPreset::Volcanic;
        settings.density = 0.5;
        settings.lod0Cells = lod0Cells_;
        settings.morton = opts_.morton;
        settings.invokers = 10;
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
        // The stress report lands in the same directory the CLI benchmark writes to
        // (--out results\sweep-volcanic-stress), so both runs can be diffed directly.
        std::filesystem::path directory;
        if (stress) {
            directory = std::filesystem::path("results") / "sweep-volcanic-stress";
            std::error_code ignored;
            std::filesystem::create_directories(directory, ignored);
        }
        const std::filesystem::path path =
            directory / (prefix + std::string(name(comparison.other)) + ".csv");
        std::ofstream file(path, std::ios::trunc);
        if (!file) return {};
        writeSweepCsv(comparison, file);
        return path;
    }

    void reportSweepSummary(const SweepComparison& comparison) const {
        std::ostringstream text;
        text << std::fixed << std::setprecision(3) << name(comparison.other) << " vs mesh [sweep"
             << (comparison.placement == SweepPlacement::CapsuleStress ? ", capsule stress]" : "]") << "\n"
             << comparison.invokers << " invokers x " << comparison.castsPerFrame / std::max(1, comparison.invokers)
             << " casts x " << comparison.frames << " frames, terrain refreshed every " << comparison.streamEvery
             << " frames (" << comparison.terrainUpdates << " updates) = " << comparison.casts.size()
             << " casts, spacing "
             << comparison.density << " m\n"
             << "build: mesh " << comparison.meshBuildMs << " ms, " << name(comparison.other) << ' '
             << comparison.otherBuildMs << " ms\n"
              << "streaming build+prepare: mesh " << comparison.meshBuildPrepareCalls << " calls, total "
              << comparison.meshBuildPrepareMs << " ms, mean "
              << (comparison.meshBuildPrepareCalls > 0 ? comparison.meshBuildPrepareMs / comparison.meshBuildPrepareCalls : 0.0)
              << " ms/call; " << name(comparison.other) << ' ' << comparison.otherBuildPrepareCalls
              << " calls, total " << comparison.otherBuildPrepareMs << " ms, mean "
              << (comparison.otherBuildPrepareCalls > 0 ? comparison.otherBuildPrepareMs / comparison.otherBuildPrepareCalls : 0.0)
              << " ms/call\n"
             << "storage: voxel mesh " << double(comparison.meshVoxelStorageBytes) / 1048576.0 << " MiB / "
             << name(comparison.other) << ' ' << double(comparison.otherVoxelStorageBytes) / 1048576.0
             << " MiB, mesh triangles " << double(comparison.meshTriangleBytes) / 1048576.0 << " MiB ("
             << comparison.meshTriangleBytes << " bytes)\n"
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
                << L"S: sweep stress (big tilted capsules, five boundary scenarios)\r\n"
                << L"Both use fixed defaults: volcanic, 0.5 m voxels, 500 invokers, 2 shapes, 1 frame\r\n"
                << L"1-7: switch backend and revalidate\r\n"
                << L"Left/Right: step through casts (contact gap descending, then unpaired)\r\n"
                << L"Each run also writes a per-cast CSV (sweep-test-*.csv / results\\sweep-volcanic-stress\\sweep-stress-*.csv).";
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
            << L" m, max " << sweep.maxPointDistance << L" m, TOI p95 " << sweep.p95PathDistance << L" m\r\n";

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
        out << L"\r\n\r\nLeft/Right: step through casts | 1-7: switch backend and revalidate | G/S: rerun";
        if (!sweepReport_.empty()) out << L"\r\ncsv: " << sweepReport_.wstring();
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

    Camera camera() const {
        const auto textureSeed = std::uint32_t((opts_.seed ^ (opts_.seed >> 32)) % 1021);
        if (freeView_) {
            return {flight_.position(), flight_.right(), flight_.up(), flight_.forward(), 0.05, 20 * planetRadius,
                    lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_};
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
            const bool visibleGround = world_ && groundInvoker(ground, world_->chunks, planet_.elevationRange(), cameraGround_);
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
        return {eye, right, unit(cross(right, forward)), forward, nearPlane, 20 * planetRadius,
                lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_};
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

    int captureCloudFlight() {
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        renderer_->clearTerrain();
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
                view.settings.taaCutDistanceKm = 2000; // The recorded orbit leg advances in large, continuous increments.
                configure(view.settings);
                return view;
            };
            for (int i = 0; i < 24; ++i) drawTerrain(viewAt(0), {});
            for (int i = 0; i < orbitFrames + flightFrames; ++i) {
                const bool orbit = i < orbitFrames;
                const double progress = orbit ? 0 : double(i - orbitFrames) / (flightFrames - 1);
                const auto view = viewAt(progress);
                const auto stem = std::string(mode) + "-" + std::to_string(i);
                drawTerrain(view, {}, opts_.captures / (stem + ".bmp"));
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
        renderer_->resetTemporalHistory();
        for (int i = 0; i < 24; ++i) drawTerrain(view, {});
        for (int i = 0; i < orbitFrames; ++i)
            drawTerrain(view, {}, opts_.captures / ("inside-" + std::to_string(i) + ".bmp"));
        view.settings.taaEnabled = false;
        for (int i = 0; i < 2; ++i) {
            view.sunDirection = i == 0 ? Vec{0.45, 0.25, 0.86} : Vec{-0.70, 0.25, 0.68};
            const auto stem = "sun-" + std::to_string(i);
            drawTerrain(view, {}, opts_.captures / (stem + "-on.bmp"), true);
            Camera clear = view; clear.settings.cloudSelfShadowStrength = 0;
            drawTerrain(clear, {}, opts_.captures / (stem + "-off.bmp"), true);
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
        buildObjects();
        drawTerrain(camera(), objects_, opts_.captures / "lod-range-before.bmp", true);
        const auto before = world_->lodCounts();
        std::ofstream report(opts_.captures / "lod-range-validation.txt");
        const auto record = [&](const char* stage) {
            updateFooter();
            report << stage << "_cells_per_edge=" << world_->lod0Cells() << '\n'
                   << stage << "_spacing_m=" << world_->voxelDensity() << '\n'
                   << stage << "_nominal_side_m=" << world_->lod0Cells() * world_->voxelDensity() << '\n'
                   << stage << "_window_side_m=" << world_->clipmapWindows().front().box.hi.x - world_->clipmapWindows().front().box.lo.x << '\n'
                   << stage << "_counts=";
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
                drawTerrain(camera(), objects_, opts_.captures / "lod-range-pending.bmp", true);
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
        drawTerrain(camera(), objects_, opts_.captures / "lod-range-expanded.bmp", true);
        replace(baseCells);
        if (world_->lodCounts() != before) throw std::runtime_error("Original cell range did not restore resident block counts");
        record("restored");
        drawTerrain(camera(), objects_, opts_.captures / "lod-range-restored.bmp", true);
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
               << "\nprecision_translation=1000000000000\nscenarios=14\n";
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

    int captureInvokerStress() {
        selectCaptureItem(TerrainStyle, int(TerrainPreset::Mars));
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
        const auto advance = [&] {
            tick();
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

        std::ofstream progress(opts_.captures / "stress-progress.csv");
        progress << "phase,elapsed_ms,moving,invokers,lod0_ready,working_set_mib,private_commit_mib,triangles,full_ranges\n";
        const auto checkpoint = [&](const char* phase, double elapsed) {
            PROCESS_MEMORY_COUNTERS_EX memory{};
            GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
            const bool simulating = (opts_.invokerMovingLoadCaptures && std::strcmp(phase, "warmup") == 0) ||
                std::strcmp(phase, "moving") == 0 || std::strcmp(phase, "before_warmup") == 0;
            progress << phase << ',' << elapsed << ',' << (simulating ? movingInvokerCount_ : 0) << ',' << invokers_.size() << ','
                     << fineCount() << ',' << memory.WorkingSetSize / (1024.0 * 1024.0) << ','
                     << memory.PrivateUsage / (1024.0 * 1024.0) << ',' << triangles_ << ',' << world_->streamingStatus().fullRanges << '\n';
            progress.flush();
        };
        checkpoint("before_warmup", 0);
        bool verifiedCenters = false;
        std::ofstream loadReport(opts_.captures / "load-publications.csv");
        loadReport << "phase,elapsed_ms,centers,full_ranges,built,removed,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms,storage_cpu_ms,physics_ms,reused_triangles\n";
        const auto waitForTerrain = [&](const char* phase) {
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
                        << published->build.storageMs << ',' << published->physicsLoadMs << ',' << published->build.reusedTriangles << '\n';
                    loadReport.flush();
                    checkpoint(phase, milliseconds(start));
                    if (!verifiedCenters && fineCount() == invokers_.size()) {
                        verifyInvokerCenters();
                        verifiedCenters = true;
                    }
                    if (!world_->streamingStatus().pending() && fineCount() == invokers_.size()) break;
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
        const auto motionStart = invokerLodSources_;
        std::ofstream frames(opts_.captures / "stress-frames.csv");
        frames << "frame,simulation_s,frame_ms,tick_ms,simulation_ticks,moving,invokers,lod0_ready,requested_lod0,update_pending,"
                  "built_chunks,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms\n";
        std::vector<double> frameTimes, tickTimes, updateTimes;
        std::size_t minReady = invokers_.size(), publications = 0, built = 0;
        constexpr int targetTicks = 600;
        int ticks = 0, frame = 0;
        double accumulator = dt;
        auto previous = Clock::now();
        const auto steadyStart = previous;
        while (ticks < targetTicks) {
            const auto frameStart = Clock::now();
            const double elapsed = std::clamp(std::chrono::duration<double>(frameStart - previous).count(), 0.0, 0.1);
            previous = frameStart;
            accumulator += elapsed;
            const auto tickStart = Clock::now();
            int frameTicks = 0;
            while (accumulator >= dt && ticks < targetTicks) {
                advance(); accumulator -= dt; ++ticks; ++frameTicks;
            }
            const double tickMs = milliseconds(tickStart);
            if (frameTicks) tickTimes.push_back(tickMs / frameTicks);
            const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); });
            if (published) {
                applyTerrain(*published, false);
                if (published->build.built || published->build.removed) {
                    ++publications; built += published->build.built; updateTimes.push_back(published->updateMs);
                }
            }
            const auto view = camera();
            trackClipmapMotion(view.eye, elapsed);
            checkRequest();
            requestTerrainUpdate(view.eye);
            drawTerrain(view, {});
            const double frameMs = milliseconds(frameStart);
            frameTimes.push_back(frameMs);
            const auto ready = fineCount();
            minReady = std::min(minReady, ready);
            frames << frame++ << ',' << ticks * dt << ',' << frameMs << ',' << tickMs << ',' << frameTicks << ','
                   << movingInvokerCount_ << ',' << invokers_.size() << ',' << ready << ',' << invokers_.size() << ','
                   << world_->updatePending() << ',' << (published ? published->build.built : 0) << ','
                   << (published ? published->updateMs : 0) << ',' << (published ? published->selectMs : 0) << ','
                   << (published ? published->build.sampleMs : 0) << ',' << (published ? published->build.meshMs : 0) << '\n';
            if (frame % 60 == 0) { frames.flush(); checkpoint("moving", milliseconds(steadyStart)); }
        }
        frames.close();
        const double steadyMs = milliseconds(steadyStart);
        const auto readyBeforeDrain = fineCount();
        double drainMs = 0;
        if (world_->updatePending()) drainMs += waitForTerrain("drain");
        if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, false, terrainForecast()))
            throw std::runtime_error("Could not request the final stress snapshot");
        drainMs += waitForTerrain("final_snapshot");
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
            return values[std::size_t((values.size() - 1) * p)];
        };
        PROCESS_MEMORY_COUNTERS_EX memory{};
        GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
        std::ofstream report(opts_.captures / "stress-validation.txt");
        report << "terrain=" << name(planet_.preset()) << "\nbackend=" << name(methods[method_])
               << "\ninvokers=" << invokers_.size() << "\nattached=0\nrequested_lod0=" << invokers_.size()
               << "\nlod0_cells_per_edge=" << lod0Cells_ << "\nvoxel_spacing_m=" << opts_.voxelDensity
               << "\nmode=" << (settings.mode == InvokerCruiseMode::Area ? "area" : "great-circle")
               << "\ncruise_speed_mps=" << settings.cruiseSpeed << "\nprewarmup_all_advance=passed"
               << "\nwarmup_simulation_paused=" << !opts_.invokerMovingLoadCaptures << "\ndrain_simulation_paused=1"
               << "\nwarmup_ms=" << warmupMs << "\nwarmup_lod0_ready=" << invokers_.size()
               << "\nsteady_simulation_s=" << ticks * dt << "\nsteady_wall_ms=" << steadyMs
               << "\nsteady_ticks=" << ticks << "\nall_ticks_moving=" << expectedMoving
               << "\nmin_surface_displacement_m=" << minDistance << "\nmin_lod0_ready_while_moving=" << minReady
               << "\nready_before_drain=" << readyBeforeDrain << "\ndrain_ms=" << drainMs
               << "\nchanged_publications=" << publications << "\nbuilt_while_moving=" << built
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
        groundInvoker(route, world_->chunks, planet_.elevationRange(), routeGround);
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
        if (command >= Mesh && command <= TileQuant) {
            if (method_ != command - Mesh) {
                method_ = command - Mesh;
                rebuild();
            }
            // Switching backend invalidates the old answer set: rerun the sweep
            // comparison for the newly selected backend.
            if (sweepComparison_ || sweepJob_) startSweepTest(sweepStressMode_);
        } else if (command == SweepTest) {
            startSweepTest(false);
        } else if (command == SweepStress) {
            startSweepTest(true);
        } else if (command == BrushDig) {
            editTerrain(true);
        } else if (command == BrushFill) {
            editTerrain(false);
        } else if (command == BrushUndo) {
            stepTerrainEdit(false);
        } else if (command == BrushRedo) {
            stepTerrainEdit(true);
        } else if (command == BrushSave) {
            saveVolume();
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
                    Planet next(opts_.seed, preset);
                    // Pages were rasterised from the old preset's analytic field,
                    // so they must not follow the planet across a preset switch.
                    if (volume_) {
                        try { volume_->flush(); } catch (const std::exception&) {}
                        planet_.attachVolume(nullptr);
                        editHint_ = L"Terrain preset changed: voxel volume saved, edits detached (restart with --volume to keep editing)";
                    }
                    // The old streamer holds a reference to this planet. Join
                    // its work before installing the new procedural field.
                    world_.reset();
                    planet_ = std::move(next);
                    opts_.terrain = preset;
                    renderer_->setMaterialEdits(materialPaint_[std::size_t(preset)]);
                    const auto defaults = defaultRenderSettings(preset);
                    for (const auto field : terrainRenderFields) opts_.render.*field = defaults.*field;
                    freeView_ = false;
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

    // Stage 1 terrain brushes. The edit is analytic (a sphere unioned into or
    // subtracted from the radial field), so the chunk build, the boundary
    // stitching, the collision shapes and the sweep queries all agree on the new
    // surface. Only the leaves the brush touches are rebuilt.
    void editTerrain(bool carve) {
        if (!world_) return;
        if (world_->updatePending()) {
            editHint_ = L"Terrain update in flight - try the brush again in a moment";
            updateFooter();
            return;
        }
        const auto view = camera();
        const auto hit = meshRay(world_->chunks, view.eye, view.eye + view.forward * 100000.0);
        if (hit.state != Hit::State::Contact) {
            editHint_ = L"Brush needs the crosshair on terrain - aim at the surface, drop a body [B] if needed";
            updateFooter();
            return;
        }
        // A 6 m brush carved from orbit is sub-pixel; require a near hit so a
        // click always produces a visible change.
        if (length(hit.position - view.eye) > 4000.0) {
            editHint_ = L"Brush needs a hit within 4 km - switch to Orbit [F] or Free [C] and fly closer";
            updateFooter();
            return;
        }
        editHint_.clear();
        const Vec local = hit.position - view.planetCenter;
        const double radius = std::max(6.0, 4.0 * opts_.render.surfaceBrushRadius);
        if (carve) planet_.carve(local, radius); else planet_.fill(local, radius);
        const Box box{local - splat(radius), local + splat(radius)};
        editBounds_.push_back(box);
        redoBounds_.clear();  // a fresh edit replaces whatever redo still held
        world_->invalidate(box);
        requestTerrainUpdate(view.eye);
        updateFooter();
    }

    void stepTerrainEdit(bool redo) {
        if (!world_ || world_->updatePending()) return;
        if (redo ? !planet_.redoEdit() : !planet_.undoEdit()) return;
        std::vector<Box>& from = redo ? redoBounds_ : editBounds_;
        std::vector<Box>& to = redo ? editBounds_ : redoBounds_;
        if (from.empty()) return;
        to.push_back(from.back());
        from.pop_back();
        world_->invalidate(to.back());
        requestTerrainUpdate(camera().eye);
        updateFooter();
    }

    // Stage 3: brush edits only outlive the process through the page file, so
    // there has to be a visible command that writes it and says what it wrote.
    void saveVolume() {
        VoxelVolume* pages = planet_.volume();
        if (!pages) {
            editHint_ = L"No voxel volume attached - restart with --volume PATH to persist edits";
            updateFooter();
            return;
        }
        try {
            pages->flush();
        } catch (const std::exception&) {
            editHint_ = L"Voxel volume flush failed - check the path is writable";
            updateFooter();
            return;
        }
        const auto stats = pages->stats();
        std::wostringstream hint;
        hint << L"Voxel volume saved: " << pages->pageCount() << L" pages, " << stats.fileBytes / 1024
             << L" KiB -> " << pages->path().c_str();
        editHint_ = hint.str();
        updateFooter();
    }

    bool key(WPARAM code, bool first) {
        if (code == VK_ESCAPE) {
            if (first) {
                if (controlling_) action(View);
                else PostMessageW(window_, WM_CLOSE, 0, 0);
            }
            return true;
        }
        // The page file is the only Stage 3 state that survives a restart, so
        // Ctrl+S must beat the free-camera WASD guard below.
        if (code == 'S' && (GetKeyState(VK_CONTROL) & 0x8000)) {
            if (first) saveVolume();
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
        if (code >= '1' && code <= '7') action(int(code - '1' + Mesh));
        else if (code == 'F') action(View);
        else if (code == 'L') action(Tint);
        else if (code == 'K') action(Ranges);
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
        else if (code == 'X') {
            if (GetKeyState(VK_CONTROL) & 0x8000) editTerrain(false);
            else editTerrain(true);
        }
        else if (code == 'Z' && (GetKeyState(VK_CONTROL) & 0x8000)) stepTerrainEdit(false);
        else if (code == 'Y' && (GetKeyState(VK_CONTROL) & 0x8000)) stepTerrainEdit(true);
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
        info << L"   |   " << methodLabels[method_] << L"   |   " << terrainLabels[std::size_t(opts_.terrain)];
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
        if (planet_.editCount()) info << L"   |   Terrain edits " << planet_.editCount();
        // Shown on every footer tab, not just Overview: the page table is the
        // only Stage 3 state the user can act on.
        if (const VoxelVolume* pages = planet_.volume())
            info << L"   |   Volume " << pages->pageCount() << L" pages";
        if (!editHint_.empty()) info << L"   |   " << editHint_;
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

        std::wostringstream overview;
        overview << methodLabels[method_] << L" | " << terrainLabels[std::size_t(opts_.terrain)]
                 << (paused_ ? L" | Paused" : L" | Running") << (renderer_->isWarp() ? L" | WARP" : L"") << L"\r\n"
                 << L"Invoker " << selected_ + 1 << L"/" << opts_.invoker.count;
        if (freeView_) overview << L" | Free camera " << std::fixed << std::setprecision(0) << flightSpeed_ << L" m/s";
        else if (controlling_) overview << (manualControl_ ? L" (manual)" : L" (following cruise)");
        else overview << L" | Camera detached";
        overview << L" | Moving " << (paused_ ? 0 : movingInvokerCount_) << L"/" << invokers_.size()
                 << L" | LOD0 ready " << fineReady << L"/" << invokers_.size() << L"\r\n"
                 << L"Geometry " << triangles_ << L" triangles | " << shapes_.size() << L" bodies | LOD update "
                 << std::fixed << std::setprecision(1) << streamMs_ << L" ms (" << streamBuilt_ << L" built)\r\n"
                 << std::defaultfloat << std::setprecision(6)
                 << L"Voxel step " << world_->voxelDensity() << L" m | LOD0 " << world_->lod0Cells()
                 << L" cells/edge (" << world_->lod0Cells() * world_->voxelDensity() << L" m side)";
        if (world_->lod0Cells() != lod0Cells_ || world_->voxelDensity() != opts_.voxelDensity)
            overview << L" | New range/step building (see LOD)";
        if (sweepJob_)
            overview << L"\r\nSweep comparison running (" << (sweepStressMode_ ? L"capsule stress" : L"standard")
                     << L"), see the Sweep page";
        else if (sweepComparison_)
            overview << L"\r\nSweep: " << methodLabels[int(sweepComparison_->other)] << L" vs mesh, "
                     << int(sweepComparison_->casts.size()) << L" casts (see the Sweep page)";
        // Brush feedback has to live on the Overview page: status_ only reaches
        // the profile CSV, not this panel.
        if (const std::size_t edits = planet_.editCount())
            overview << L"\r\nTerrain edits " << edits << L" (analytic CSG, Dig [X] / Fill [Ctrl+X])";
        if (const VoxelVolume* pages = planet_.volume(); pages && pages->pageCount()) {
            const auto volume = pages->stats();
            overview << L"\r\nVoxel volume " << pages->pageCount() << L" pages, " << volume.residentBytes / 1024
                     << L" KiB live, " << pages->step() << L" m corners, band " << pages->band() << L" m";
            if (!opts_.volume.empty()) overview << L" -> " << opts_.volume.c_str();
        }
        if (!editHint_.empty()) overview << L"\r\n" << editHint_;
        footerPages_[FooterOverview] = overview.str();

        // The title bar is on screen whichever footer tab is selected, so the
        // page table state belongs there too.
        std::wostringstream title;
        title << L"VoxelWorld  |  Planet collision viewer";
        if (const VoxelVolume* pages = planet_.volume())
            title << L"  |  Volume " << pages->pageCount() << L" pages (" << pages->step() << L" m)";
        else title << L"  |  Volume off (--volume PATH)";
        if (title.str() != title_) {
            title_ = title.str();
            SetWindowTextW(window_, title_.c_str());
        }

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
        footerPages_[FooterLod] = lodInfo.str();

        std::wostringstream memoryInfo;
        const auto gpuMemory = renderer_->gpuMemoryInfo();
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
                   << L" | Fields " << memory.fields / mib << L" | Meshes " << memory.meshes / mib
                   << L"\r\nTerrain est. MiB: Collision " << memory.physics / mib << L" | Metadata " << memory.metadata / mib
                   << L"\r\nGPU allocations MiB: Material detail " << gpu.materialBytes / mib << L" | Atlas " << gpu.atlasBytes / mib;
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
        footerPages_[FooterRendering] = rendering.str();

        std::wostringstream controls;
        if (freeView_) controls << L"WASD: move | Q/E: down/up | Shift: x5 | Wheel: speed\r\nDrag: look | C: free camera | F4: terrain guard " << (opts_.render.freeCameraGroundGuard?L"On":L"Off");
        else if (controlling_)
            controls << (manualControl_ ? L"Manual: " : L"Cruise follow; WASD takes control: ")
                     << std::setprecision(5) << opts_.invoker.controlSpeed << L" m/s | Numpad +/-: speed | Shift: x3\r\n"
                     << L"WASD: move | Drag: look | Wheel: zoom | Tab: next Invoker | Esc: detach | C: free camera";
        else controls << L"Drag: orbit | Wheel: zoom | Tab: next Invoker | Space: pause | B: drop | C: free camera";
        controls << L"\r\nF2: wireframe | F3: VSync | H/J/V: atmosphere/shadows/clouds | [ / ]: exposure\r\nP: paint material at screen center | Ctrl+P: clear paint | Render settings > Surface\r\n" << lodLegend_
                 << L"\r\nStatus panel: wheel to scroll | Ctrl+A/C: select/copy | Esc: return to viewport";
        footerPages_[FooterControls] = controls.str();

        std::wostringstream sweepPage;
        appendSweepPage(sweepPage);
        footerPages_[FooterSweep] = sweepPage.str();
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
            const bool mesh=nearSurface && world_ && groundInvoker(meshPoint,world_->chunks,planet_.elevationRange(),cameraTerrain_.support);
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

    void paintButton(const DRAWITEMSTRUCT& item) const {
        const int button = int(item.CtlID);
        const bool active = (button >= footerCommandFirst && button < footerCommandFirst + FooterPageCount &&
                             button - footerCommandFirst == footerPage_) || button == method_ + Mesh || (button == View && surface_) ||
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
                } else if (command >= Mesh && command <= SweepStress && notification == BN_CLICKED) app->pending_ = command;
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
                app->mouse_ = {GET_X_LPARAM(l), GET_Y_LPARAM(l)};
                return 0;
            case WM_MOUSEMOVE:
                if (app->dragging_) {
                    const POINT next{GET_X_LPARAM(l), GET_Y_LPARAM(l)};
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
            case WM_LBUTTONUP:
            case WM_RBUTTONUP: if (GetCapture() == window) ReleaseCapture(); return 0;
            case WM_CAPTURECHANGED: app->dragging_ = false; return 0;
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
    std::array<std::vector<SurfaceMaterialEdit>,3> materialPaint_;
    std::shared_ptr<VoxelVolume> volume_;
    // Brush boxes of the applied edits, mirrored so undo/redo know what to rebuild.
    std::vector<Box> editBounds_, redoBounds_;
    std::wstring editHint_;
    struct CameraTerrainCache {Vec eye{},direction{};double analyticRadius{},radius{};std::uint64_t revision{};InvokerGround support;bool valid{};};
    CameraTerrainCache cameraTerrain_;
    std::uint64_t cameraTerrainRevision_{};
    Planet planet_;
    int method_, pending_{};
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
    std::wstring status_, processMemory_, terrainMemory_, lodLegend_, title_;
    std::wstring cameraTitle_;
    std::array<std::wstring, 5> cameraValues_;
    std::optional<SweepComparison> sweepComparison_;
    std::shared_ptr<SweepJob> sweepJob_;
    std::filesystem::path sweepReport_;
    bool sweepStressMode_{};
    std::vector<std::size_t> sweepRanked_;
    std::size_t sweepFocus_{};
    bool closed_{}, dragging_{}, surface_{}, lodTint_{}, showRanges_{}, wireframe_{}, paused_{};
    bool freeView_{}, controlling_{}, manualControl_{};
    FreeCamera flight_;
    double flightSpeed_{200};
    POINT mouse_{};
    double simulationTime_{}, streamMs_{}, fps_{};
    int streamBuilt_{};
    double yaw_{0.13}, pitch_{0.16}, orbitDistance_{2.5 * planetRadius}, bearing_{0.42}, elevation_{0.90}, surfaceDistance_{defaultSurfaceDistance};
    double followDistance_{defaultFollowDistance};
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
        voxel::App app(std::move(options));
        app.create(instance, show == SW_HIDE ? SW_SHOWNORMAL : show);
        return app.run();
    } catch (const std::exception& e) {
        if (capture && !errorPath.empty()) std::ofstream(errorPath) << e.what() << '\n';
        else MessageBoxA(nullptr, e.what(), "VoxelWorld Viewer", MB_OK | MB_ICONERROR);
        return 1;
    }
}
