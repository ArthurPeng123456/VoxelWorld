#include "world.hpp"
#include "ecology_mesh.hpp"

#include <limits>
#include <stdexcept>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>
#include <tbb/info.h>
#include <utility>

namespace voxel {
namespace {

constexpr int radii[] = {1, 2, 3, 4};
double anchorMargin(int densityShift) { return 0.125 * gridChunkSize(densityShift); }
constexpr std::size_t mapNodeOverhead = 4 * sizeof(void*);

SdfThreadStatus resolveSdfThreads(int requested) {
    if (requested < 0) throw std::invalid_argument("SDF thread count must be nonnegative");
    const int available = std::max(1, tbb::info::default_concurrency());
    const int limit = requested ? std::min(requested, available) : std::clamp(available * 3 / 4, 1, 16);
    return {requested, limit, available};
}

struct SdfBuildActivity {
    explicit SdfBuildActivity(std::atomic<int>& active, std::atomic<int>& peak) : active_(active) {
        const int count = active_.fetch_add(1, std::memory_order_relaxed) + 1;
        int high = peak.load(std::memory_order_relaxed);
        while (high < count && !peak.compare_exchange_weak(high, count, std::memory_order_relaxed)) {}
    }
    ~SdfBuildActivity() { active_.fetch_sub(1, std::memory_order_relaxed); }
    std::atomic<int>& active_;
};

struct KeyBox { Key lo, hi; }; // Half-open in chunk coordinates.

double lodAnchorStep(double radius, int lod, int densityShift) {
    const double chunkStride = std::ldexp(gridChunkSize(densityShift), lod);
    return std::min(radius / 2, chunkStride);
}

double maxComponent(Vec v) { return std::max({v.x, v.y, v.z}); }

bool hasVolume(Box box) {
    return box.lo.x < box.hi.x && box.lo.y < box.hi.y && box.lo.z < box.hi.z;
}

void appendDifference(const ClipmapWindow& window, Box other, std::vector<ClipmapSlab>& dirty) {
    Box box = window.box;
    const Box intersection{max(box.lo, other.lo), min(box.hi, other.hi)};
    if (!hasVolume(intersection)) {
        dirty.push_back({box, window.lod});
        return;
    }
    for (int axis = 0; axis < 3; ++axis) {
        Box lower = box, upper = box;
        lower.hi[axis] = intersection.lo[axis];
        upper.lo[axis] = intersection.hi[axis];
        if (hasVolume(lower)) dirty.push_back({lower, window.lod});
        if (hasVolume(upper)) dirty.push_back({upper, window.lod});
        box.lo[axis] = intersection.lo[axis];
        box.hi[axis] = intersection.hi[axis];
    }
}

KeyBox window(Key anchor, int lod) {
    const int r = radii[lod];
    return {{anchor.x - r, anchor.y - r, anchor.z - r, 0, anchor.densityShift},
            {anchor.x + r + 1, anchor.y + r + 1, anchor.z + r + 1, 0, anchor.densityShift}};
}

template<class Visit>
void visitBox(KeyBox box, Visit visit) {
    for (int z = box.lo.z; z < box.hi.z; ++z) for (int y = box.lo.y; y < box.hi.y; ++y) {
        for (int x = box.lo.x; x < box.hi.x; ++x) visit(Key{x, y, z, 0, box.lo.densityShift});
    }
}

template<class Visit>
void visitDifference(KeyBox box, KeyBox other, Visit visit) {
    KeyBox overlap;
    for (int axis = 0; axis < 3; ++axis) {
        overlap.lo[axis] = std::max(box.lo[axis], other.lo[axis]);
        overlap.hi[axis] = std::min(box.hi[axis], other.hi[axis]);
        if (overlap.lo[axis] >= overlap.hi[axis]) {
            visitBox(box, visit);
            return;
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        KeyBox lower = box, upper = box;
        lower.hi[axis] = overlap.lo[axis];
        upper.lo[axis] = overlap.hi[axis];
        visitBox(lower, visit);
        visitBox(upper, visit);
        box.lo[axis] = overlap.lo[axis];
        box.hi[axis] = overlap.hi[axis];
    }
}

std::size_t fieldSize(const Chunk& chunk, bool includeStorage) {
    return (includeStorage && chunk.field ? chunk.field->bytes() : 0) + chunk.rows.capacity() * sizeof(CellRow);
}

constexpr std::size_t chunkMetadata = sizeof(Chunk) + sizeof(Chunks::value_type) + mapNodeOverhead;

}  // namespace

std::set<Key> Clipmap::update(const std::vector<Vec>& invokers, bool global, std::size_t& visits,
                             std::uint32_t lod0Cells, bool rolling, const ClipmapForecast& forecast) {
    std::set<Key> changed;
    if (global) {
        const bool rebuild = !global_ || layoutDensityShift(layout_) != densityShift_;
        std::vector<GlobalAnchor> next;
        std::vector<ClipmapWindow> windows;
        std::vector<ClipmapSlab> dirty;
        constexpr int nearLevels = 3;
        const int windowCount = lodWindowCount(lod0Cells, densityShift_);
        if (!windowCount) throw std::invalid_argument("Invalid LOD0 cell count");
        const auto minimumLod = [&](std::size_t i) {
            return i < forecast.minimumLod.size() ? std::clamp(forecast.minimumLod[i], 0, windowCount) : 0;
        };
        bool anyEnabled = false;
        for (std::size_t i = 0; i < invokers.size(); ++i) anyEnabled |= minimumLod(i) < windowCount;
        const int fallback = anyEnabled ? windowCount : gridRootLevel(densityShift_);
        int oldFallback = 0;
        for (const auto& window : globalWindows_) if (window.enabled) oldFallback = std::max(oldFallback, window.lod + 1);
        if (!oldFallback) oldFallback = gridRootLevel(densityShift_);
        if (!rebuild && fallback != oldFallback) {
            const auto half = splat(fieldSideLength / 2);
            dirty.push_back({{half * -1, half}, std::min(fallback, oldFallback)});
        }
        const bool sameRange = lod0Cells_ == lod0Cells;
        const std::size_t noRoll = invokers.size() * windowCount;
        const bool phased = rolling && !rebuild && sameRange && noRoll == globalWindows_.size();
        struct RollChoice {
            double nearOverdue{}, outerOverdue{};
            std::size_t nearWindow, outerWindow, fineWindow;
            bool fineBuffer{true};
        };
        std::vector<RollChoice> choices(invokers.size(), {0, 0, noRoll, noRoll, noRoll, true});
        if (!phased) nearRolls_.assign(invokers.size(), 0);
        else nearRolls_.resize(invokers.size(), 0);
        for (std::size_t i = 0; i < invokers.size(); ++i) for (int lod = 0; lod < windowCount; ++lod) {
            const auto index = next.size();
            const bool centerOnly = i < forecast.centerOnly.size() && forecast.centerOnly[i];
            // Keep the outermost window so the full planet retains its coarse
            // fallback. 2:1 balancing supplies the intermediate transition rings.
            const bool enabled = lod >= minimumLod(i) && (!centerOnly || lod == 0 || lod == windowCount - 1);
            // LOD0 always uses the user's complete requested range. A smaller
            // bootstrap footprint lets moving actors outrun the published mesh.
            const double spacing=std::ldexp(gridSpacing(densityShift_),lod);
            const Vec position = invokers[i];
            const double nominal=lodSideLength(lod0Cells, densityShift_, lod) / 2;
            const bool detail=planet_ && planet_->preset()==TerrainPreset::Ecology && forecast.detailCamera==i &&
                spacing>=1 && spacing<=512;
            const double probeStep=std::max(64.0,spacing*24);
            Vec probe=position;
            if (detail) for (int axis=0;axis<3;++axis) probe[axis]=(std::floor(position[axis]/probeStep)+.5)*probeStep;
            const double relief=detail?std::round(4*planet_->alpineDetail(probe,std::min(26000.0,spacing*158)))*.25:0;
            const double extra=std::min(36000.0,spacing*(spacing<4?104:176));
            const double radius=nominal+(std::max(nominal,extra)-nominal)*relief;
            const double step = lodAnchorStep(radius, lod, densityShift_);
            const bool windowPhased = phased && globalWindows_[index].enabled && enabled;
            const double margin = step / 8;
            const bool tracksMotion = enabled && i < forecast.displacement.size();
            const bool primary = tracksMotion && i == forecast.primary;
            const Vec displacement = tracksMotion ? forecast.displacement[i] : Vec{};
            const double lead = maxComponent(abs(displacement));
            const bool predicting = lead >= std::min(8.0, radius / 8);
            const double leadFraction = primary && lod == 0 ? 0.78 : 0.65;
            const Vec target = predicting ? position + displacement * std::min(1.0, leadFraction * radius / lead) : position;
            const double guard = tracksMotion ? std::max(step / 2 + margin, 0.33 * radius) : step / 2 + margin;
            const double liveOffset = phased ? maxComponent(abs(position - globalWindows_[index].box.center())) : 0;
            double overdue = 0;
            int mostOverdueAxis = 0;
            Vec origin;
            for (int axis = 0; axis < 3; ++axis) {
                origin[axis] = std::floor(target[axis] / step) * step;
                if (!sameRange || index >= globalAnchors_.size() || globalAnchors_[index].step != step ||
                    globalWindows_[index].enabled != enabled) continue;
                const double previous = globalAnchors_[index].origin[axis];
                const double center = previous + step / 2;
                if (target[axis] >= center - guard && target[axis] < center + guard) origin[axis] = previous;
                else {
                    const double distance = std::abs(target[axis] - center);
                    if (distance > overdue) { overdue = distance; mostOverdueAxis = axis; }
                }
            }
            // Recover a small overrun in the same slab-sized increments as
            // normal movement. Larger jumps can recenter in a single batch.
            const double rollLimit = predicting ? (lod == 0 ? 1.40 * radius : std::numeric_limits<double>::infinity()) : radius;
            if (windowPhased && overdue > 0 && (tracksMotion ? liveOffset < rollLimit : overdue < radius)) {
                const auto previous = globalAnchors_[index].origin;
                const double delta = origin[mostOverdueAxis] - previous[mostOverdueAxis];
                const double chunkSpan = std::ldexp(gridChunkSize(densityShift_), lod);
                const double maxRoll = tracksMotion ? std::max(step, std::floor(std::min(0.48 * radius, chunkSpan) / step) * step)
                                                    : step;
                origin = previous;
                origin[mostOverdueAxis] += std::clamp(delta, -maxRoll, maxRoll);
            }
            next.push_back({origin, step});
            const auto box = Box{origin, origin + splat(step)}.expanded(splat(radius + margin));
            windows.push_back({i, lod, box, enabled});
            if (!windowPhased) continue;
            auto& choice = choices[i];
            const double urgency = overdue / radius;
            if (lod == 0 && overdue > 0) {
                const Vec future = position + displacement;
                const double risk = maxComponent(abs(future - globalWindows_[index].box.center())) / radius;
                const bool primaryCovers = tracksMotion && !primary && forecast.primary < invokers.size() &&
                    globalWindows_[forecast.primary * windowCount].box.contains(position) &&
                    globalWindows_[forecast.primary * windowCount].box.expanded(splat(-0.12 * radius)).contains(future);
                if (!primaryCovers && (liveOffset >= radius || (predicting && risk >= (primary ? 0.57 : 0.64)))) {
                    choice.fineWindow = index;
                }
            }
            if (lod < nearLevels) {
                if (urgency > choice.nearOverdue) { choice.nearOverdue = urgency; choice.nearWindow = index; }
            } else if (urgency > choice.outerOverdue) { choice.outerOverdue = urgency; choice.outerWindow = index; }
            if (lod == 0) choice.fineBuffer = globalWindows_[index].box.expanded(splat(-radius / 2)).contains(invokers[i]);
        }

        // Roll one window per source, not one for the entire planet. A distant
        // moving Invoker must not wait behind every other Invoker and camera.
        // Keep near/outer fairness independent while merging the dirty slabs
        // into a single balanced layout and atomic terrain publication.
        std::vector<std::uint8_t> active(windows.size(), 0);
        for (std::size_t i = 0; phased && i < choices.size(); ++i) {
            const auto& choice = choices[i];
            const bool doNear = choice.nearWindow != noRoll &&
                (choice.outerWindow == noRoll || nearRolls_[i] < 3 || !choice.fineBuffer);
            const auto selected = choice.fineWindow != noRoll ? choice.fineWindow :
                (doNear ? choice.nearWindow : choice.outerWindow);
            if (selected != noRoll) active[selected] = 1;
            nearRolls_[i] = selected != noRoll && selected % windowCount < nearLevels && choice.outerWindow != noRoll
                ? std::min(nearRolls_[i] + 1, 3) : 0;
        }
        for (std::size_t i = 0; i < windows.size(); ++i) {
            const bool wasEnabled = i < globalWindows_.size() && globalWindows_[i].enabled;
            if (phased && !active[i] && wasEnabled == windows[i].enabled) {
                next[i] = globalAnchors_[i];
                windows[i] = globalWindows_[i];
            } else if (!sameRange || i >= globalWindows_.size()) {
                if (windows[i].enabled) dirty.push_back({windows[i].box, windows[i].lod});
            } else if (wasEnabled != windows[i].enabled) {
                if (wasEnabled) dirty.push_back({globalWindows_[i].box, globalWindows_[i].lod});
                if (windows[i].enabled) dirty.push_back({windows[i].box, windows[i].lod});
            } else if (windows[i].enabled) {
                appendDifference(windows[i], globalWindows_[i].box, dirty);
                appendDifference(globalWindows_[i], windows[i].box, dirty);
            }
        }
        for (std::size_t i = sameRange ? windows.size() : 0; i < globalWindows_.size(); ++i)
            if (globalWindows_[i].enabled) dirty.push_back({globalWindows_[i].box, globalWindows_[i].lod});
        changed = updatePlanetLayout(idealLayout_, layout_, windows, dirty, densityShift_, rebuild, visits, elevationRange_, planet_);
        if (!dirty.empty() || rebuild) ++windowRevision_;
        globalAnchors_ = std::move(next);
        globalWindows_ = std::move(windows);
        lod0Cells_ = lod0Cells;
        anchors_.clear();
        coverage_.clear();
        global_ = true;
        return changed;
    }
    const bool wasGlobal = global_;
    if (global_ || (!layout_.empty() && layoutDensityShift(layout_) != densityShift_) ||
        (!anchors_.empty() && anchors_.front().densityShift != densityShift_)) {
        for (const auto& entry : layout_) changed.insert(entry.first);
        anchors_.clear(); coverage_.clear(); layout_.clear(); global_ = false;
        idealLayout_.clear();
        globalAnchors_.clear();
        globalWindows_.clear();
    }
    std::set<Key> touched;
    visits = 0;
    for (std::size_t i = 0; i < std::max(anchors_.size(), invokers.size()); ++i) {
        const bool had = i < anchors_.size(), has = i < invokers.size();
        const Key previous = had ? anchors_[i] : Key{};
        Key next = has ? keyAt(invokers[i], densityShift_) : Key{};
        if (had && has) {
            const Box retained = bounds(previous).expanded(splat(anchorMargin(densityShift_)));
            for (int axis = 0; axis < 3; ++axis) {
                if (invokers[i][axis] >= retained.lo[axis] && invokers[i][axis] < retained.hi[axis]) next[axis] = previous[axis];
            }
            if (next == previous) continue;
        }
        for (int lod = 0; lod < 4; ++lod) {
            auto add = [&](Key key) {
                ++visits;
                if (!intersectsPlanetShell(key, elevationRange_)) return;
                ++coverage_[key][lod];
                touched.insert(key);
            };
            auto remove = [&](Key key) {
                ++visits;
                const auto found = coverage_.find(key);
                if (found == coverage_.end() || found->second[lod] == 0) return;
                --found->second[lod];
                touched.insert(key);
            };
            if (had && has) {
                visitDifference(window(previous, lod), window(next, lod), remove);
                visitDifference(window(next, lod), window(previous, lod), add);
            } else if (has) visitBox(window(next, lod), add);
            else visitBox(window(previous, lod), remove);
        }
        if (has && had) anchors_[i] = next;
        else if (has) anchors_.push_back(next);
    }
    anchors_.resize(invokers.size());
    if (visits != 0 || wasGlobal) ++windowRevision_;
    for (const Key key : touched) {
        int lod = -1;
        const auto found = coverage_.find(key);
        if (found != coverage_.end()) {
            const auto& counts = found->second;
            auto level = std::find_if(counts.begin(), counts.end(), [](unsigned n) { return n != 0; });
            if (level != counts.end()) lod = int(level - counts.begin());
            else coverage_.erase(found);
        }
        auto prior = layout_.find(key);
        if (prior == layout_.end() ? lod < 0 : prior->second == lod) continue;
        changed.insert(key);
        if (lod < 0) layout_.erase(prior);
        else layout_.insert_or_assign(key, lod);
    }
    return changed;
}

std::vector<ClipmapWindow> Clipmap::windows() const {
    std::vector<ClipmapWindow> result;
    if (global_) {
        const double limit = fieldSideLength / 2;
        for (const auto& w : globalWindows_) {
            if (!w.enabled) continue;
            const Box box{max(splat(-limit), w.box.lo), min(splat(limit), w.box.hi)};
            if (hasVolume(box)) result.push_back({w.invoker, w.lod, box});
        }
        return result;
    }
    result.reserve(anchors_.size() * 4);
    for (std::size_t i = 0; i < anchors_.size(); ++i) for (int lod = 0; lod < 4; ++lod) {
        const auto box = window(anchors_[i], lod);
        const double size = gridChunkSize(densityShift_);
        result.push_back({i, lod, {asVec(box.lo) * size, asVec(box.hi) * size}});
    }
    return result;
}

std::size_t Clipmap::bytes() const {
    return sizeof(*this) + anchors_.capacity() * sizeof(Key)
         + nearRolls_.capacity() * sizeof(int)
         + globalAnchors_.capacity() * sizeof(GlobalAnchor) + globalWindows_.capacity() * sizeof(ClipmapWindow)
         + coverage_.size() * (sizeof(decltype(coverage_)::value_type) + mapNodeOverhead)
         + (layout_.size() + idealLayout_.size()) * (sizeof(Layout::value_type) + mapNodeOverhead);
}

World::World(const Planet& planet, Method method, bool morton, double density, TerrainPreparation prepareTerrain,
             DagEncoding dagEncoding, int sdfThreads, bool ecologyCollision)
    : physics(method, chunks), planet_(planet), method_(method), dagEncoding_(dagEncoding), morton_(morton),
      quantPalette_(std::make_shared<QuantPalette>()),
      tilePalette_(std::make_shared<TilePalette>()),
      adaptivePalettes_(std::make_shared<AdaptivePalettes>()),
      densityShift_(voxelDensityShift(density)), publishedDensityShift_(densityShift_),
      ecologyCollision_(ecologyCollision && planet.preset() == TerrainPreset::Ecology),
      prepareTerrain_(std::move(prepareTerrain)), sdfThreads_(resolveSdfThreads(sdfThreads)) {
    // HashDAG and TileAdaptive are never planned by the 3D clipmap.
    clipmapEnabled_ = !adaptiveStreaming();
}

SdfThreadStatus World::sdfThreadStatus() const {
    auto status = sdfThreads_;
    status.active = activeSdfWorkers_.load(std::memory_order_relaxed);
    return status;
}

void World::setLod0Cells(std::uint32_t cells) {
    if (!validLod0Cells(cells)) throw std::invalid_argument("LOD0 range must be a power-of-two cell count, at least 32");
    lod0Cells_ = cells;
}

World::Batch World::prepareUpdate(const std::vector<Vec>& sources, bool global, int densityShift,
                                  std::uint32_t lod0Cells, Clock::time_point start, bool rolling, const ClipmapForecast& forecast,
                                  std::size_t invokerCount, bool clipmapEnabled) {
    try {
        const auto retirement = Clock::now();
        // Destruction of VDB trees and mesh BVHs can be expensive. Detach them
        // at publication and free them before the next background build.
        retiredColliders_.clear();
        retiredChunks_.clear();
        retiredModels_.reset();
        const double retireMs = milliseconds(retirement);
        Batch batch{};
        batch.start = start;
        batch.clipmapEnabled = clipmapEnabled;
        batch.densityShift = densityShift;
        batch.lod0Cells = lod0Cells;
        batch.method = clipmapEnabled || method_ == Method::TileAdaptive ? method_ : Method::Dag;
        batch.stats.retireMs = retireMs;
        auto plannedForecast = forecast;
        if (global && sources.size()>invokerCount && planet_.preset()==TerrainPreset::Ecology)
            plannedForecast.detailCamera=invokerCount;
        batch.streaming = streamingPlan(plannedForecast, invokerCount, global || !clipmapEnabled, densityShift, lod0Cells);
        const bool replace = clipmapEnabled != publishedClipmapEnabled_ && !chunks.empty();
        std::optional<AdaptiveLayout> adaptive;
        const Layout* layout;
        std::vector<LodSource> nextSources;
        if (clipmapEnabled) {
            if (!clipmap_) clipmap_.emplace(densityShift, planet_.elevationRange(), &planet_);
            clipmap_->setDensityShift(densityShift);
            const auto revision = clipmap_->windowRevision();
            auto changed = clipmap_->update(sources, global, batch.stats.windowVisits, lod0Cells, rolling, plannedForecast);
            batch.stats.windowsChanged = clipmap_->windowRevision() != revision || recoverPlan_ || replace;
            if (batch.stats.windowsChanged || !changed.empty()) updateHasWork_.store(true, std::memory_order_relaxed);
            layout = &clipmap_->layout();
            planUpdate(batch, *layout, std::move(changed), global, replace);
        } else {
            const double radius = lodSideLength(lod0Cells, densityShift) / 2;
            const double step = std::min(radius / 2, gridChunkSize(densityShift));
            // The layout parameters are unchanged, and whoever streams here (HashDAG
            // through its index, TileAdaptive through its own planner) can reuse
            // the published anchoring instead of recomputing every anchor.
            const bool sameSettings = (dag_ || method_ == Method::TileAdaptive) && !recoverPlan_ &&
                densityShift == publishedDensityShift_ &&
                lod0Cells == publishedLod0Cells_ && dagRolling_ == rolling;
            const bool budgeted = batch.method == Method::Dag && rolling && progressiveStreaming_ && invokerCount >= 16;
            nextSources.reserve(sources.size());
            for (std::size_t i = 0; i < sources.size(); ++i) {
                Vec center = sources[i];
                for (int axis = 0; axis < 3; ++axis) {
                    if (rolling && sameSettings && i < dagSources_.size() &&
                        std::abs(center[axis] - dagSources_[i].center[axis]) <= step * 0.625)
                        center[axis] = dagSources_[i].center[axis];
                    else center[axis] = (std::floor(center[axis] / step) + 0.5) * step;
                }
                nextSources.push_back({center, i < plannedForecast.minimumLod.size() ? plannedForecast.minimumLod[i] : 0,
                                      i < plannedForecast.centerOnly.size() && plannedForecast.centerOnly[i]});
                nextSources.back().lookDetail=plannedForecast.detailCamera==i;
                if (!budgeted || i >= invokerCount) continue;
                if (sameSettings && i < streaming_.stages.size() && i < dagSources_.size() &&
                    maxComponent(abs(center - dagSources_[i].center)) == 0) {
                    // Keep the resident strip until the anchor moves, so a
                    // changing or stopped forecast cannot trigger a rebuild.
                    nextSources.back().lead = dagSources_[i].lead;
                } else if (i < plannedForecast.displacement.size()) {
                    const Vec displacement = plannedForecast.displacement[i];
                    const Vec extent = abs(displacement);
                    const int axis = extent.x >= extent.y && extent.x >= extent.z ? 0 : extent.y >= extent.z ? 1 : 2;
                    // Reserve one leading strip for continuous motion. The
                    // full nominal volume at the invoker remains requested.
                    if (extent[axis] >= step * 0.5)
                        nextSources.back().lead[axis] = std::copysign(step, displacement[axis]);
                }
            }
            if (budgeted) budgetDagMoves(batch, nextSources, sources, radius, invokerCount, sameSettings);
            if (sameSettings && dagSources_ == nextSources) {
                const auto preparation = Clock::now();
                batch.stats.selectMs = milliseconds(batch.start);
                prepareModels(batch, nullptr, sources);
                if (prepareTerrain_) prepareTerrain_(chunks, batch.staged, batch.remove);
                batch.stats.prepareMs = milliseconds(preparation);
                return batch;
            }
            updateHasWork_.store(true, std::memory_order_relaxed);
            adaptive.emplace(planet_, nextSources, densityShift, lod0Cells, batch.stats.windowVisits, rolling);
            layout = &adaptive->leaves();
            planAdaptiveUpdate(batch, *adaptive, replace);
        }
        const auto construction = Clock::now();
        build(batch, *layout, adaptive ? &*adaptive : nullptr);
        batch.stats.buildMs = milliseconds(construction);
        // The world DAG indexes chunk fields of the adaptive layout: HashDAG leaves
        // are its native nodes, and every other backend reuses it for its field
        // interning. TileAdaptive keeps its payloads in the shared palettes but its
        // chunk structure is deduplicated here as well.
        if (!clipmapEnabled && (!dag_ || !batch.build.empty() || !batch.remove.empty())) {
            const auto indexing = Clock::now();
            std::size_t addedFieldBytes = 0;
            batch.dag = std::make_unique<TerrainDag>(*adaptive, chunks, batch.staged, addedFieldBytes, dagEncoding_);
            batch.stats.dagIndexMs = milliseconds(indexing);
            batch.stats.stagingBytes += addedFieldBytes + batch.dag->indexBytes();
        }
        const auto preparation = Clock::now();
        prepareModels(batch, layout, sources);
        if (prepareTerrain_) prepareTerrain_(chunks, batch.staged, batch.remove);
        batch.stats.prepareMs = milliseconds(preparation);
        if (!clipmapEnabled) {
            dagSources_ = std::move(nextSources);
            dagRolling_ = rolling;
            clipmap_.reset();
        } else dagSources_ = std::vector<LodSource>{};
        recoverPlan_ = false;
        return batch;
    } catch (...) {
        clipmap_.reset();
        recoverPlan_ = true;
        throw;
    }
}

void World::budgetDagMoves(Batch& batch, std::vector<LodSource>& desired, const std::vector<Vec>& positions,
                           double radius, std::size_t invokerCount, bool sameSettings) const {
    auto& wait = batch.streaming.moveWait;
    if (!sameSettings) {
        wait.clear();
        batch.streaming.expansionWait = 0;
        return;
    }
    wait.resize(invokerCount, 0);
    struct Move { std::size_t source; double distance; };
    std::vector<Move> moves;
    const auto existing = std::min({invokerCount, streaming_.stages.size(), dagSources_.size()});
    for (std::size_t i = 0; i < existing; ++i) {
        const auto& live = dagSources_[i];
        const auto& next = desired[i];
        const bool moved = maxComponent(abs(live.center - next.center)) > 0;
        if (!moved || streaming_.stages[i] == 0 || batch.streaming.stages[i] == 0) {
            wait[i] = 0;
            continue;
        }
        moves.push_back({i, maxComponent(abs(positions[i] - live.center)) / radius});
    }
    std::sort(moves.begin(), moves.end(), [&](Move a, Move b) {
        // Process long-waiting invokers first, breaking ties by lost headroom.
        // Even sustained movement or manual control cannot starve other actors.
        if (wait[a.source] != wait[b.source]) return wait[a.source] > wait[b.source];
        if (a.distance != b.distance) return a.distance > b.distance;
        return a.source < b.source;
    });
    const bool admitting = std::find(streaming_.stages.begin(), streaming_.stages.end(), 0) != streaming_.stages.end();
    const auto budget = std::size_t(std::clamp(3000 / std::max(150.0, dagMoveCostMs_), 4.0, admitting ? 12.0 : 24.0));
    batch.stats.movedSources = std::min(budget, moves.size());
    batch.stats.pendingSources = moves.size() - batch.stats.movedSources;
    for (std::size_t n = 0; n < moves.size(); ++n) {
        const auto i = moves[n].source;
        if (n < budget) {
            wait[i] = 0;
        } else {
            ++wait[i];
            desired[i].center = dagSources_[i].center;
            desired[i].lead = dagSources_[i].lead;
        }
    }
    if (moves.empty()) {
        batch.streaming.expansionWait = 0;
        return;
    }
    // Spread outer-range promotion across movement batches. It still makes
    // progress with every actor moving and stays off most fine updates.
    constexpr unsigned expansionInterval = 4;
    bool deferred = false, promoted = false;
    for (std::size_t i = 0; i < existing; ++i) {
        if (streaming_.stages[i] != 1 || batch.streaming.stages[i] != 2) continue;
        if (batch.streaming.expansionWait + 1 >= expansionInterval && !promoted && wait[i] == 0) {
            promoted = true;
        } else {
            batch.streaming.stages[i] = 1;
            desired[i].centerOnly = true;
            deferred = true;
        }
    }
    batch.streaming.expansionWait = deferred && !promoted ? batch.streaming.expansionWait + 1 : 0;
}

World::StreamingState World::streamingPlan(ClipmapForecast& forecast, std::size_t invokerCount,
                                           bool global, int densityShift, std::uint32_t cells) const {
    StreamingState next = streaming_;
    if (!progressiveStreaming_ || !global) {
        next.stages.assign(invokerCount, 2);
    } else {
        if (next.densityShift != densityShift) next.stages.clear();
        // Existing fine centers remain resident while a new range is expanded.
        if (next.cells != cells)
            for (auto& stage : next.stages) stage = std::min<unsigned char>(stage, 1);
        next.stages.resize(invokerCount, 0);
        if (invokerCount <= 2) {
            std::fill(next.stages.begin(), next.stages.end(), 2);
        } else {
            // Complete every actor's fine center first. Attaching a camera and
            // selecting an actor never changes this fair order.
            unsigned centers = 0;
            for (auto& stage : next.stages) if (stage == 0 && centers < 4) { stage = 1; ++centers; }
            if (!centers) {
                unsigned expanded = 0;
                const unsigned budget = lastUpdateMs_ < 2500 ? 4 : lastUpdateMs_ < 5000 ? 2 : 1;
                for (auto& stage : next.stages) if (stage == 1 && expanded < budget) { stage = 2; ++expanded; }
            }
        }
        forecast.minimumLod.resize(invokerCount + 1, 0);
        forecast.centerOnly.resize(invokerCount + 1, false);
        for (std::size_t i = 0; i < invokerCount; ++i) {
            if (next.stages[i] == 0) forecast.minimumLod[i] = lodWindowCount(cells, densityShift);
            forecast.centerOnly[i] = next.stages[i] == 1;
        }
    }
    next.cells = cells;
    next.densityShift = densityShift;
    return next;
}

TerrainStreamingStatus World::streamingStatus() const {
    TerrainStreamingStatus status{streaming_.stages.size(), 0, 0};
    for (auto stage : streaming_.stages) {
        status.centers += stage >= 1;
        status.fullRanges += stage == 2;
    }
    return status;
}

void World::planUpdate(Batch& batch, const Layout& layout, std::set<Key> changed, bool global, bool replace) {
    const auto& published = chunks;
    batch.stats.changedOwners = changed.size();
    auto dirty = changed;
    if (recoverPlan_ || replace) for (const auto& entry : published) dirty.insert(entry.first);
    if (replace) for (const auto& entry : layout) dirty.insert(entry.first);
    std::set<Key> neighborProbes;
    if (!replace && !published.empty()) for (const Key key : changed) {
        if (global) {
            if (!key.level && key.densityShift == batch.densityShift) {
                // Every leaf touching a base chunk owns one of these sectors.
                // Neighboring changed chunks share probes, so resolve each once.
                visitBox(window(key, 0), [&](Key probe) { neighborProbes.insert(probe); });
            } else for (Key neighbor : intersectingLeaves(layout, bounds(key).expanded(splat(1e-4)))) {
                dirty.insert(neighbor);
            }
        } else {
            visitBox(window(key, 0), [&](Key neighbor) {
                if (layout.find(neighbor) != layout.end()) dirty.insert(neighbor);
            });
        }
    }
    for (const auto probe : neighborProbes) {
        if (const auto neighbor = leafAt(layout, bounds(probe).center())) dirty.insert(*neighbor);
    }
    for (const Key key : dirty) {
        const auto desired = layout.find(key);
        const auto previous = published.find(key);
        if (desired != layout.end()) {
            if (!replace && previous != published.end() && previous->second->lod == desired->second &&
                (!intersectsPlanetShell(key, planet_.elevationRange()) ||
                 previous->second->neighborhood == neighborhood(layout, key))) continue;
            batch.build.push_back(key);
        }
        if (previous != published.end()) batch.remove.push_back(key);
    }
    batch.stats.selectMs = milliseconds(batch.start);
}

void World::planAdaptiveUpdate(Batch& batch, const AdaptiveLayout& adaptive, bool replace) {
    auto previous = chunks.begin();
    for (const auto& [key, lod] : adaptive.leaves()) {
        while (previous != chunks.end() && previous->first < key) {
            batch.remove.push_back(previous++->first);
            ++batch.stats.changedOwners;
        }
        if (previous == chunks.end() || key < previous->first) {
            batch.build.push_back(key);
            ++batch.stats.changedOwners;
            continue;
        }
        if (replace || (intersectsPlanetShell(key, planet_.elevationRange()) &&
                        previous->second->neighborhood != adaptive.neighborhood(key))) {
            batch.build.push_back(key);
            batch.remove.push_back(key);
        }
        ++previous;
    }
    while (previous != chunks.end()) {
        batch.remove.push_back(previous++->first);
        ++batch.stats.changedOwners;
    }
    batch.stats.windowsChanged = batch.stats.changedOwners != 0 || !dag_;
    batch.stats.selectMs = milliseconds(batch.start);
}

void World::build(Batch& batch, const Layout& layout, const AdaptiveLayout* adaptive) {
    if (batch.build.empty()) return;
    struct BuiltChunk { std::unique_ptr<Chunk> chunk; BuildStats stats; Physics::Terrain collider; };
    std::vector<BuiltChunk> built(batch.build.size());
    // A layout and procedural field stay immutable for this entire batch.
    // Workers may reuse boundary values across adjacent bricks, but never
    // across a different layout, density or planet generation.
    const auto samplingEpoch = newTerrainSamplingEpoch();
    const Method previousMethod = publishedClipmapEnabled_ ? method_ : Method::Dag;
    const auto* previousDag = adaptive && batch.densityShift == publishedDensityShift_ ? dag_.get() : nullptr;
    std::atomic<int> workerPeak{};
    tbb::task_arena arena(sdfThreads_.limit);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, built.size(), 4), [&](const auto& range) {
            const SdfBuildActivity activity(activeSdfWorkers_, workerPeak);
            for (auto i = range.begin(); i != range.end(); ++i) {
                const auto key = batch.build[i];
                const auto previous = chunks.find(key);
                // A chunk only survives as the previous generation of a rebuild inside
                // the same planner: a clipmap window and an adaptive leaf with the
                // same key are different lattices, so switching between the two
                // planners reuses nothing. In the clipmap the method decides; in
                // the adaptive layout the HashDAG leaf is the older generation and
                // TileAdaptive keeps its own rebuilt chunks for reference.
                const bool samePlanner = publishedClipmapEnabled_ == batch.clipmapEnabled;
                const bool reusablePrior = batch.clipmapEnabled
                    ? previousMethod == batch.method
                    : batch.method == Method::Dag || batch.method == Method::TileAdaptive;
                const auto* prior = previous != chunks.end() && samePlanner && reusablePrior
                    ? previous->second.get() : nullptr;
                built[i].chunk = buildChunk(planet_, layout, key, batch.method, morton_, built[i].stats,
                                            prior, samplingEpoch, adaptive, previousDag, dagEncoding_, quantPalette_,
                                            tilePalette_, adaptivePalettes_, !storageOnly_);
                if (storageOnly_) continue;
                // Compact (packed 12 B vertices + 16-bit indices + ray groups) is
                // a pure encoding win: every backend gets it, not only the global
                // adaptive layout. indexMesh() keeps the raw triangles whenever the
                // packed form would not be at least 10% smaller.
                built[i].chunk->indexMesh(true);
                built[i].collider = Physics::prepareTerrain(*built[i].chunk, batch.method);
            }
        });
    });
    batch.stats.sdfWorkerPeak = workerPeak.load(std::memory_order_relaxed);
    for (auto& item : built) {
        auto& chunk = item.chunk;
        batch.stats.build.sampleMs += item.stats.sampleMs;
        batch.stats.build.storageMs += item.stats.storageMs;
        batch.stats.build.meshMs += item.stats.meshMs;
        batch.stats.build.built += item.stats.built;
        batch.stats.build.reusedTriangles += item.stats.reusedTriangles;
        batch.stats.build.reusedLodSamples += item.stats.reusedLodSamples;
        batch.stats.build.deferredSamples += item.stats.deferredSamples;
        // The world DAG owns the field bytes of every indexed leaf (TileAdaptive
        // included); the clipmap has no index, so its per-chunk store is counted here.
        chunk->fieldBytes = fieldSize(*chunk, batch.clipmapEnabled);
        batch.stats.stagingBytes += chunkMetadata + chunk->fieldBytes + chunk->meshMemoryBytes()
                                 + Physics::preparedTerrainBytes(item.collider);
        if (item.collider) batch.colliders.emplace(chunk->key, std::move(item.collider));
        batch.staged.emplace(chunk->key, std::move(chunk));
    }
}

void World::setModelInstances(ModelInstances instances) {
    std::set<InstanceId> ids;
    for (const auto& instance : instances) {
        if (!instance.id || !ids.insert(instance.id).second || !instance.asset || instance.ecology || !instance.transform.valid())
            throw std::invalid_argument("Invalid model instance");
    }
    std::atomic_store(&desiredModels_, std::make_shared<const ModelInstances>(std::move(instances)));
}

bool World::modelsPending() const {
    const auto desired = std::atomic_load(&desiredModels_);
    return desired && (!models_ || desired != models_->source());
}

bool World::updateEcologyModels(const std::vector<Vec>& sources) {
    if (!ecologyCollision_) return false;
    if (sources.size() == ecologyAnchors_.size() &&
        std::equal(sources.begin(), sources.end(), ecologyAnchors_.begin(),
                   [](Vec a, Vec b) { return length(a - b) < 8; })) return false;

    std::vector<Vec> nearSurface;
    for (const Vec source : sources) if (length(source) > planetRadius / 2 && std::abs(planet_.sdf(source)) < 400)
        nearSurface.push_back(source);
    const auto tiles = ecologyCollisionTiles(nearSurface);
    std::vector<EcologyTileKey> missing;
    for (const auto key : tiles)
        if (!ecologyModelTiles_.count(key)) missing.push_back(key);
    const bool changed = !missing.empty() || tiles.size() != ecologyModelTiles_.size();
    if (changed) {
        updateHasWork_.store(true, std::memory_order_relaxed);
        struct GeneratedTile {
            std::vector<EcologyGpuInstance> plants;
            std::vector<std::uint64_t> ids;
        };
        std::vector<GeneratedTile> generated(missing.size());
        tbb::task_arena arena(std::min(4, sdfThreads_.limit));
        arena.execute([&] {
            tbb::parallel_for(std::size_t(0), missing.size(), [&](std::size_t i) {
                auto& tile = generated[i];
                tile.plants = generateEcologyTile(planet_, planet_.seed(), missing[i], (1u << 0) | (1u << 3), &tile.ids);
            });
        });
        for (std::size_t i = 0; i < missing.size(); ++i) {
            const auto& tile = generated[i];
            ModelInstances instances;
            instances.reserve(tile.plants.size());
            for (std::size_t j = 0; j < tile.plants.size(); ++j) {
                const auto& plant = tile.plants[j];
                auto& asset = ecologyAssets_[plant.kind];
                if (!asset) asset = makeEcologyCollisionAsset(PlantKind(plant.kind));
                instances.push_back({tile.ids[j], asset, ecologyModelTransform(plant), true});
            }
            ecologyModelTiles_.emplace(missing[i], std::move(instances));
        }
        for (auto tile = ecologyModelTiles_.begin(); tile != ecologyModelTiles_.end();) {
            if (std::binary_search(tiles.begin(), tiles.end(), tile->first)) ++tile;
            else tile = ecologyModelTiles_.erase(tile);
        }
    }
    ecologyAnchors_ = sources;
    return changed;
}

void World::prepareModels(Batch& batch, const Layout* layout, const std::vector<Vec>& sources) {
    const auto start = Clock::now();
    const bool ecologyChanged = updateEcologyModels(sources);
    const auto desired = std::atomic_load(&desiredModels_);
    if (!desired && ecologyModelTiles_.empty() && !models_) return;
    if (models_ && models_->source() == desired && !ecologyChanged && !recoverPlan_ &&
        ((batch.staged.empty() && batch.remove.empty()) ||
         ((!desired || desired->empty()) && ecologyModelTiles_.empty()))) return;
    updateHasWork_.store(true, std::memory_order_relaxed);
    const auto terrainSpacing = [&](Box box) -> std::optional<double> {
        double best = std::numeric_limits<double>::infinity();
        if (layout) {
            for (const auto key : intersectingLeaves(*layout, box)) {
                const auto staged = batch.staged.find(key);
                if (staged != batch.staged.end()) best = std::min(best, staged->second->spacing);
                else if (const auto live = chunks.find(key); live != chunks.end()) best = std::min(best, live->second->spacing);
            }
        } else if (dag_) {
            const auto center = box.center();
            dag_->trace(center, center, box.hi - center, [&](Key key, const Storage&) {
                best = std::min(best, chunks.at(key)->spacing);
            });
        }
        return std::isfinite(best) ? std::optional<double>(best) : std::nullopt;
    };
    ModelInstances ecology;
    for (const auto& [key, instances] : ecologyModelTiles_)
        ecology.insert(ecology.end(), instances.begin(), instances.end());
    batch.models = std::make_unique<ModelSnapshot>(desired, terrainSpacing, &ecology);
    batch.stats.modelPrepareMs = milliseconds(start);
}

WorldStats World::publish(Batch batch) {
    const auto activation = Clock::now();
    if (!batch.remove.empty() || !batch.staged.empty()) ++terrainRevision_;
    for (const Key key : batch.remove) {
        const auto old = chunks.find(key);
        --lodCounts_[old->second->lod];
        fieldBytes_ -= old->second->fieldBytes;
        meshBytes_ -= old->second->meshMemoryBytes();
        batch.stats.build.removedTriangles += old->second->triangleCount();
        if (auto collider = physics.removeTerrain(key)) retiredColliders_.push_back(std::move(collider));
        retiredChunks_.insert(retiredChunks_.end(), chunks.extract(old));
        ++batch.stats.build.removed;
    }
    while (!batch.staged.empty()) {
        auto inserted = chunks.insert(batch.staged.extract(batch.staged.begin()));
        auto& chunk = *inserted.position->second;
        chunk.revision = terrainRevision_;
        ++lodCounts_[chunk.lod];
        fieldBytes_ += chunk.fieldBytes;
        meshBytes_ += chunk.meshMemoryBytes();
        batch.stats.build.addedTriangles += chunk.triangleCount();
        const auto collider = batch.colliders.find(chunk.key);
        if (collider != batch.colliders.end()) physics.addTerrain(chunk, std::move(collider->second));
    }
    batch.stats.physicsLoadMs = milliseconds(activation);
    publishedDensityShift_ = batch.densityShift;
    publishedLod0Cells_ = batch.lod0Cells;
    publishedClipmapEnabled_ = batch.clipmapEnabled;
    publishedPlannerBytes_ = clipmap_ ? clipmap_->bytes() : dagSources_.capacity() * sizeof(LodSource);
    if (batch.clipmapEnabled) {
        dag_.reset();
        if (batch.stats.windowsChanged) publishedWindows_ = clipmap_->windows();
    } else {
        if (batch.dag) dag_ = std::move(batch.dag);
        publishedWindows_ = std::vector<ClipmapWindow>{};
    }
    physics.setTerrainSource(batch.method, dag_.get());
    if (batch.models) {
        retiredModels_ = std::move(models_);
        models_ = std::move(batch.models);
        physics.setModels(models_.get());
    }
    batch.stats.updateMs = milliseconds(batch.start);
    // Admission and outer promotion have their own budgets. Their one-time
    // construction must not be charged to the already-resident movers.
    if (batch.stats.movedSources && batch.stats.build.built && streaming_.stages == batch.streaming.stages) {
        const double perSource = (batch.stats.updateMs - batch.stats.selectMs - batch.stats.dagIndexMs) /
            batch.stats.movedSources;
        dagMoveCostMs_ = dagMoveCostMs_ > 0 ? (dagMoveCostMs_ + perSource) * 0.5 : perSource;
    }
    streaming_ = std::move(batch.streaming);
    lastUpdateMs_ = batch.stats.updateMs;
    return batch.stats;
}

WorldStats World::update(const std::vector<Vec>& invokers, bool global, std::optional<Vec> camera, ClipmapForecast forecast) {
    if (building_.valid() || ready_) throw std::logic_error("An asynchronous terrain update is pending");
    const auto start = Clock::now();
    auto sources = invokers;
    if (camera) sources.push_back(*camera);
    return publish(prepareUpdate(sources, global, densityShift_, lod0Cells_, start, false, forecast, invokers.size(), clipmapEnabled_));
}

bool World::requestUpdate(const std::vector<Vec>& invokers, bool global, Vec camera, bool rolling, ClipmapForecast forecast) {
    if (building_.valid() || ready_) return false;
    const auto start = Clock::now();
    updateStart_ = start;
    updateHasWork_.store(false, std::memory_order_relaxed);
    auto sources = invokers;
    sources.push_back(camera);
    // Published chunks are read-only until this worker finishes. Only the worker
    // touches the planner; queries and physics continue using the published chunks.
    building_ = std::async(std::launch::async, [this, densityShift = densityShift_, lod0Cells = lod0Cells_,
            global, start, rolling, clipmapEnabled = clipmapEnabled_, invokerCount = invokers.size(), sources = std::move(sources), forecast = std::move(forecast)] {
        return prepareUpdate(sources, global, densityShift, lod0Cells, start, rolling, forecast, invokerCount, clipmapEnabled);
    });
    return true;
}

std::optional<TerrainUpdateProgress> World::terrainUpdateProgress() const {
    // Unchanged anchors can trigger short asynchronous checks even at rest.
    if (!updatePending() || !updateHasWork_.load(std::memory_order_relaxed)) return std::nullopt;
    return TerrainUpdateProgress{milliseconds(updateStart_), ready_.has_value()};
}

std::optional<WorldStats> World::pollUpdate(const std::function<bool()>& uploadReady) {
    if (building_.valid() && building_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        ready_.emplace(building_.get());
    }
    if (ready_ && (!uploadReady || uploadReady())) {
        auto batch = std::move(*ready_);
        ready_.reset();
        return publish(std::move(batch));
    }
    return std::nullopt;
}

bool World::hasFinestLod(Vec point) const {
    const auto found = chunks.find(keyAt(point, publishedDensityShift_));
    return found != chunks.end() && found->second->lod == 0;
}

std::optional<double> World::terrainSpacingAt(Vec point) const {
    const auto base = keyAt(point, publishedDensityShift_);
    for (int level = 0; level <= gridRootLevel(publishedDensityShift_); ++level) {
        const int stride = 1 << level;
        const auto lower = [stride](int x) { return int(std::floor(double(x) / stride)) * stride; };
        const auto found = chunks.find({lower(base.x), lower(base.y), lower(base.z), level, publishedDensityShift_});
        if (found != chunks.end()) return found->second->spacing;
    }
    return std::nullopt;
}

std::uint64_t World::collisionRevision(Box box) const {
    std::uint64_t result = 0xcbf29ce484222325ULL;
    const auto add = [&](std::uint64_t value) { result = (result ^ value) * 0x100000001b3ULL; };
    const auto chunk = [&](const Chunk& value) {
        for (const auto word : {value.key.x, value.key.y, value.key.z, value.key.level, value.key.densityShift})
            add(std::uint32_t(word));
        add(value.revision);
    };
    const auto overlaps = [&](Box other) {
        for (int axis = 0; axis < 3; ++axis) if (box.lo[axis] > other.hi[axis] || other.lo[axis] > box.hi[axis]) return false;
        return true;
    };
    if (dag_) {
        const Vec center = box.center();
        dag_->trace(center, center, box.hi - center, [&](Key key, const Storage&) { chunk(*chunks.at(key)); });
    } else for (const auto& entry : chunks) if (overlaps(entry.second->box)) chunk(*entry.second);
    if (models_) for (const auto& model : models_->instances()) if (overlaps(model.bounds)) {
        add(model.instance.id);
        if (model.instance.ecology) add(1);
        add(reinterpret_cast<std::uintptr_t>(model.instance.asset.get()));
        add(model.voxels ? std::hash<double>{}(model.voxels->spacing) : 0);
        const auto& pose = model.instance.transform;
        add(std::hash<double>{}(pose.scale));
        for (const Vec v : {pose.position, pose.axes[0], pose.axes[1], pose.axes[2]})
            for (int axis = 0; axis < 3; ++axis) add(std::hash<double>{}(v[axis]));
    }
    return result;
}

std::array<int, lodCount> World::lodCounts() const {
    return lodCounts_;
}

std::array<std::size_t, lodCount> World::lodTriangles() const {
    std::array<std::size_t, lodCount> triangles{};
    for (const auto& entry : chunks)
        triangles[entry.second->lod] += entry.second->triangleCount();
    return triangles;
}

TerrainMemory World::terrainMemory() const {
    // Quant payloads live in one palette for the whole world; charging them once
    // here keeps every chunk's own bytes() free of double counting.
    const std::size_t sharedQuantBytes = sharedFieldBytes();
    return {fieldBytes_ + (dag_ ? dag_->fieldBytes() + dag_->indexBytes() : 0) + sharedQuantBytes, physics.terrainBytes(), meshBytes_,
            publishedPlannerBytes_ + chunks.size() * chunkMetadata + publishedWindows_.capacity() * sizeof(ClipmapWindow),
            physics.meshAabbBytes()};
}

std::size_t World::sharedFieldBytes() const {
    if (method_ == Method::Quant) return quantPalette_->bytes();
    if (method_ == Method::TileQuant) return tilePalette_->bytes();
    if (method_ == Method::TileAdaptive) return adaptivePalettes_->bytes();
    return 0;
}

std::size_t World::sharedFieldBricks() const {
    if (method_ == Method::Quant) return quantPalette_->blockCount();
    if (method_ == Method::TileQuant) return tilePalette_->blockCount();
    if (method_ == Method::TileAdaptive) return adaptivePalettes_->slots();
    return 0;
}

std::size_t World::sharedFieldReferences() const {
    if (method_ == Method::Quant) return quantPalette_->blockCount() + quantPalette_->dedupHits();
    if (method_ == Method::TileQuant) return tilePalette_->blockCount() + tilePalette_->dedupHits();
    if (method_ == Method::TileAdaptive) return adaptivePalettes_->references();
    return 0;
}

std::size_t World::meshBytes() const {
    return meshBytes_;
}

std::vector<Vec> invokerPositions(const Planet& planet, int count, double frame) {
    std::vector<Vec> result;
    result.reserve(std::size_t(count));
    for (int i = 0; i < count; ++i) result.push_back(planet.surface(planet.invokerDirection(i, frame)));
    return result;
}

std::vector<Vec> invokerOrbitPositions(const Planet& planet, int count, double frame, double metersPerFrame) {
    std::vector<Vec> result;
    result.reserve(std::size_t(count));
    for (int i = 0; i < count; ++i)
        result.push_back(planet.surface(planet.invokerOrbitDirection(i, frame, metersPerFrame)));
    return result;
}

std::array<Vec, 3> frameAt(Vec up) {
    const Vec reference = std::abs(up.z) < 0.9 ? Vec{0, 0, 1} : Vec{0, 1, 0};
    const Vec x = unit(cross(reference, up));
    return {x, cross(up, x), up};
}

Shape sampleShape(int kind, Vec up) {
    if (kind == 1) return {ShapeKind::Sphere, {0.5, 0, 0}, frameAt(up)};
    // Radius 0.5m + a 1m cylindrical segment gives a 2m total height.
    if (kind == 2) return {ShapeKind::Capsule, {0.5, 0, 0.5}, frameAt(up)};
    return {ShapeKind::Box, {0.5, 0.5, 1.0}, frameAt(up)};
}

}  // namespace voxel
