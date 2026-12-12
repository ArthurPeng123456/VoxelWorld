#include "terrain.hpp"

namespace voxel {
namespace {
int floorTo(int x, int step) { return x - (x % step + step) % step; }
bool overlaps(Box a, Box b) {
    return a.lo.x <= b.hi.x && a.hi.x >= b.lo.x && a.lo.y <= b.hi.y && a.hi.y >= b.lo.y
        && a.lo.z <= b.hi.z && a.hi.z >= b.lo.z;
}
bool overlapsInterior(Box a, Box b) {
    return a.lo.x < b.hi.x && a.hi.x > b.lo.x && a.lo.y < b.hi.y && a.hi.y > b.lo.y
        && a.lo.z < b.hi.z && a.hi.z > b.lo.z;
}
template<class Visit> void children(Key key, Visit visit) {
    const int step = 1 << (key.level - 1);
    for (int i = 0; i < 8; ++i)
        visit(Key{key.x + (i & 1) * step, key.y + ((i >> 1) & 1) * step,
                  key.z + (i >> 2) * step, key.level - 1, key.densityShift});
}
template<class Visit> void roots(Visit visit, int densityShift) {
    const int level = gridRootLevel(densityShift), step = 1 << level;
    for (int i = 0; i < 8; ++i)
        visit(Key{(i & 1) ? 0 : -step, (i & 2) ? 0 : -step, (i & 4) ? 0 : -step, level, densityShift});
}
}

std::optional<Key> leafAt(const Layout& layout, Vec point) {
    const int densityShift = layoutDensityShift(layout);
    const Key base = keyAt(point, densityShift);
    const int limit = layout.empty() ? 0 : layout.rbegin()->first.level;
    for (int level = 0; level <= limit; ++level) {
        const int step = 1 << level;
        const Key key{floorTo(base.x, step), floorTo(base.y, step), floorTo(base.z, step), level, densityShift};
        if (layout.find(key) != layout.end()) return key;
    }
    return {};
}

std::vector<Key> intersectingLeaves(const Layout& layout, Box box) {
    std::vector<Key> result;
    if (layout.empty()) return result;
    const int shift = layoutDensityShift(layout);
    const double size = gridChunkSize(shift);
    const Vec lo{box.lo.x / size, box.lo.y / size, box.lo.z / size};
    const Vec hi{box.hi.x / size, box.hi.y / size, box.hi.z / size};
    const auto intersects = [&](Key key) {
        const int span = 1 << key.level;
        return key.x <= hi.x && key.x + span >= lo.x && key.y <= hi.y && key.y + span >= lo.y &&
               key.z <= hi.z && key.z + span >= lo.z;
    };
    if (layout.rbegin()->first.level == 0) {
        for (const auto& entry : layout) if (intersects(entry.first)) result.push_back(entry.first);
        return result;
    }
    auto visit = [&](const auto& self, Key key) -> void {
        if (!intersects(key)) return;
        const auto found = layout.find(key);
        if (found != layout.end()) { result.push_back(key); return; }
        if (key.level) children(key, [&](Key child) { self(self, child); });
    };
    roots([&](Key key) { visit(visit, key); }, shift);
    return result;
}

namespace {
std::set<Key> balanceLayout(const Layout& ideal, Layout& balanced, const std::set<Key>& idealChanges,
                            bool rebuild, std::size_t& visits) {
    // Save only the published leaves touched by the patch or its balance closure.
    std::map<Key, std::optional<int>> previous;
    const auto remember = [&](Key key) {
        const auto it = balanced.find(key);
        previous.try_emplace(key, it == balanced.end() ? std::nullopt : std::optional<int>(it->second));
    };
    std::set<Key> queue, relax;
    const auto enqueueNeighbors = [&](Key key) {
        const auto neighbors = intersectingLeaves(balanced, bounds(key));
        queue.insert(neighbors.begin(), neighbors.end());
    };
    if (rebuild) {
        for (const auto& leaf : balanced) previous.emplace(leaf.first, leaf.second);
        balanced = ideal;
        for (const auto& leaf : ideal) {
            previous.try_emplace(leaf.first, std::nullopt);
            queue.insert(leaf.first);
        }
    } else {
        std::set<Key> reset;
        for (Key key : idealChanges) {
            const auto box = bounds(key);
            if (!key.level) {
                // Base cells cannot contain smaller leaves. Only the leaf
                // owning the center can overlap this cell's interior.
                if (const auto leaf = leafAt(ideal, box.center())) reset.insert(*leaf);
                continue;
            }
            for (Key leaf : intersectingLeaves(ideal, box))
                if (overlapsInterior(bounds(leaf), box)) reset.insert(leaf);
        }
        std::set<Key> removed;
        for (Key key : reset) {
            const auto box = bounds(key);
            if (!key.level) {
                const auto actual = leafAt(balanced, box.center());
                if (actual && removed.insert(*actual).second) {
                    const auto neighbors = intersectingLeaves(balanced, bounds(*actual));
                    relax.insert(neighbors.begin(), neighbors.end());
                }
                continue;
            }
            for (Key actual : intersectingLeaves(balanced, box)) {
                const auto actualBox = bounds(actual);
                if (!overlapsInterior(actualBox, box) || !removed.insert(actual).second) continue;
                const auto neighbors = intersectingLeaves(balanced, actualBox);
                relax.insert(neighbors.begin(), neighbors.end());
            }
        }
        for (Key key : removed) { remember(key); balanced.erase(key); }
        for (Key key : reset) { remember(key); balanced.insert_or_assign(key, ideal.at(key)); }
        for (Key key : reset) enqueueNeighbors(key);
    }

    while (!queue.empty()) {
        const Key key = *queue.begin();
        queue.erase(queue.begin());
        const auto found = balanced.find(key);
        if (found == balanced.end()) continue;
        int target = found->second;
        for (Key neighbor : intersectingLeaves(balanced, bounds(key)))
            target = std::min(target, balanced.at(neighbor) + 1);
        if (target == found->second) continue;
        remember(key);
        if (key.level) {
            balanced.erase(found);
            children(key, [&](Key child) {
                remember(child);
                balanced.emplace(child, child.level);
                ++visits;
            });
            children(key, enqueueNeighbors);
        } else {
            found->second = target;
            enqueueNeighbors(key);
        }
    }

    // A single ideal air or solid node can contain transition leaves from
    // several invokers. Coarsen actual siblings locally, leaving unrelated
    // portions of that same ideal node intact.
    while (!relax.empty()) {
        const Key key = *relax.begin();
        relax.erase(relax.begin());
        const auto found = balanced.find(key);
        if (found == balanced.end()) continue;
        const Box box = bounds(key);
        const auto owner = leafAt(ideal, box.center());
        if (!owner || found->second >= ideal.at(*owner)) continue;
        if (key.level >= owner->level) continue;
        const int parentSpan = 1 << (key.level + 1);
        const Key parent{floorTo(key.x, parentSpan), floorTo(key.y, parentSpan), floorTo(key.z, parentSpan),
                         key.level + 1, key.densityShift};
        bool allChildren = true;
        children(parent, [&](Key child) { allChildren &= balanced.find(child) != balanced.end(); });
        if (!allChildren) continue;
        const Box parentBox = bounds(parent);
        const auto neighbors = intersectingLeaves(balanced, parentBox);
        const int parentLod = parent.level;
        if (std::any_of(neighbors.begin(), neighbors.end(), [&](Key neighbor) {
                return !overlapsInterior(bounds(neighbor), parentBox) && balanced.at(neighbor) < parentLod - 1;
            })) continue;
        children(parent, [&](Key child) { remember(child); balanced.erase(child); });
        remember(parent);
        balanced.emplace(parent, parentLod);
        relax.insert(neighbors.begin(), neighbors.end());
        relax.insert(parent);
    }

    std::set<Key> changed;
    for (const auto& item : previous) {
        const auto next = balanced.find(item.first);
        if (next == balanced.end() ? item.second.has_value() : item.second != next->second) changed.insert(item.first);
    }
    return changed;
}
} // namespace

std::set<Key> updatePlanetLayout(Layout& ideal, Layout& balanced, const std::vector<ClipmapWindow>& windows,
                                 const std::vector<ClipmapSlab>& dirty, int densityShift, bool rebuild, std::size_t& visits,
                                 TerrainElevationRange range, const Planet* planet) {
    visits = 0;
    if (!rebuild && dirty.empty()) return {};
    std::array<std::vector<Box>, lodCount - 1> levels;
    int fallbackLod = 0;
    for (const auto& window : windows) if (window.enabled && window.lod < int(levels.size())) {
        levels[window.lod].push_back(window.box);
        fallbackLod = std::max(fallbackLod, window.lod + 1);
    }
    if (!fallbackLod) fallbackLod = gridRootLevel(densityShift);
    const auto requestedLod = [&](Box box, bool surface) {
        // Subdividing a uniformly solid or empty node adds no SDF information.
        if (!surface) return lodCount - 1;
        for (int lod = 0; lod < int(levels.size()); ++lod) {
            for (Box window : levels[lod]) if (overlaps(box, window)) return lod;
        }
        return fallbackLod;
    };

    std::set<Key> idealChanges;
    if (rebuild) ideal.clear();
    const auto eraseSubtree = [&](const auto& self, Key key) -> void {
        if (ideal.erase(key)) idealChanges.insert(key);
        else if (key.level) children(key, [&](Key child) { self(self, child); });
    };
    const auto select = [&](const auto& self, Key key, bool force) -> void {
        const auto box = bounds(key);
        // A change at this node's own resolution or coarser cannot split it
        // or undo an existing split: either decision depends on finer levels.
        if (!force && std::none_of(dirty.begin(), dirty.end(), [&](const ClipmapSlab& slab) {
                return slab.lod <= key.level && overlaps(box, slab.box);
            })) return;
        ++visits;
        const bool surface = intersectsPlanetShell(key, range) && (!planet || planet->mayContainSurface(box));
        const int requested = requestedLod(box, surface);
        const auto previous = ideal.find(key);
        if (key.level && key.level > requested) {
            const bool wasLeaf = previous != ideal.end();
            if (wasLeaf) {
                ideal.erase(previous);
                idealChanges.insert(key);
            }
            children(key, [&](Key child) { self(self, child, force || wasLeaf); });
            return;
        }
        const int lod = key.level;
        if (previous != ideal.end() && previous->second == lod) return;
        if (previous == ideal.end() && key.level && !force) {
            children(key, [&](Key child) { eraseSubtree(eraseSubtree, child); });
        }
        ideal.insert_or_assign(key, lod);
        idealChanges.insert(key);
    };
    roots([&](Key key) { select(select, key, rebuild); }, densityShift);
    if (!rebuild && idealChanges.empty()) return {};

    return balanceLayout(ideal, balanced, idealChanges, rebuild, visits);
}

std::optional<AdaptiveLayout::Leaf> AdaptiveLayout::locate(Key point) const {
    const int span = 1 << rootLevel_;
    if (point.x < -span || point.y < -span || point.z < -span ||
        point.x >= span || point.y >= span || point.z >= span) return {};
    const auto octant = [&](int bit) {
        return int((std::uint32_t(point.x) & bit) != 0) +
             2 * int((std::uint32_t(point.y) & bit) != 0) + 4 * int((std::uint32_t(point.z) & bit) != 0);
    };
    std::size_t index = octant(span) ^ 7;
    int level = rootLevel_;
    while (const auto first = firstChild_[index]) {
        --level;
        index = first + octant(1 << level);
    }
    const int mask = -(1 << level);
    return Leaf{{point.x & mask, point.y & mask, point.z & mask, level, densityShift_}, index};
}

std::size_t AdaptiveLayout::split(std::size_t index) {
    const auto first = firstChild_.size();
    firstChild_[index] = first;
    firstChild_.resize(first + 8);
    return first;
}

std::optional<Key> AdaptiveLayout::leafAt(Vec point) const {
    const auto leaf = locate(keyAt(point, densityShift_));
    return leaf ? std::optional<Key>(leaf->key) : std::nullopt;
}

namespace {
template<class Visit> void neighboringSectors(Key key, Visit visit) {
    const int span = 1 << key.level;
    const auto x = std::array{key.x - 1, key.x + span / 2, key.x + span};
    const auto y = std::array{key.y - 1, key.y + span / 2, key.y + span};
    const auto z = std::array{key.z - 1, key.z + span / 2, key.z + span};
    int sector = 0;
    for (int pz : z) for (int py : y) for (int px : x)
        visit(sector++, Key{px, py, pz, 0, key.densityShift});
}

Key parentOf(Key key) {
    const int level = key.level + 1;
    const int mask = -(1 << level);
    return {key.x & mask, key.y & mask, key.z & mask, level, key.densityShift};
}

// The 26 neighboring sectors touch at most seven other parents. Any leaf
// coarser than key covers an entire one of those parent-sized regions.
template<class Visit> void adjacentParentRegions(Key key, Key parent, Visit visit) {
    const int span = 1 << parent.level;
    const int x = key.x == parent.x ? -1 : span;
    const int y = key.y == parent.y ? -1 : span;
    const int z = key.z == parent.z ? -1 : span;
    for (int region = 1; region < 8; ++region)
        visit(region, Key{parent.x + ((region & 1) ? x : 0), parent.y + ((region & 2) ? y : 0),
                          parent.z + ((region & 4) ? z : 0), 0, key.densityShift});
}
} // namespace

std::array<int, 27> AdaptiveLayout::neighborhood(Key key) const {
    std::array<int, 27> result;
    result.fill(key.level);
    if (key.level == rootLevel_) return result;
    // In a 2:1 balanced layout only the eight adjacent parent-sized regions
    // can constrain this leaf. Regions in the same parent always contain
    // this leaf, so that parent cannot itself be a coarser neighbor.
    const auto parent = parentOf(key);
    const int parentSpan = 1 << parent.level;
    std::array<int, 8> coarser{};
    adjacentParentRegions(key, parent, [&](int region, Key point) {
        const auto neighbor = locate(point);
        coarser[region] = neighbor && neighbor->key.level == parent.level;
    });
    if (std::none_of(coarser.begin(), coarser.end(), [](int value) { return value != 0; })) return result;
    neighboringSectors(key, [&](int sector, Key point) {
        const int mask = int(point.x < parent.x || point.x >= parent.x + parentSpan) +
                      2 * int(point.y < parent.y || point.y >= parent.y + parentSpan) +
                      4 * int(point.z < parent.z || point.z >= parent.z + parentSpan);
        result[sector] += coarser[mask];
    });
    return result;
}

AdaptiveLayout::AdaptiveLayout(const Planet& planet, const std::vector<LodSource>& sources,
                               int densityShift, std::uint32_t lod0Cells, std::size_t& visits, bool rolling)
    : densityShift_(densityShift), rootLevel_(gridRootLevel(densityShift)), firstChild_(8) {
    const int top = rootLevel_;
    const int levels = lodWindowCount(lod0Cells, densityShift);
    const double radius = lodSideLength(lod0Cells, densityShift) / 2;
    const double step = std::min(radius / 2, gridChunkSize(densityShift));
    const double padding = step * 0.625;
    std::array<double, lodCount> reaches{};
    std::vector<std::array<Box, lodCount>> footprints(sources.size());
    // Nested anchors keep coarse octants resident across fine motion. The
    // padding covers each level's anchor displacement and fine hysteresis.
    for (int lod = 0; lod < top; ++lod) {
        const double stride = std::ldexp(step, lod);
        reaches[lod] = std::ldexp(radius + padding, lod);
        for (std::size_t i = 0; i < sources.size(); ++i) {
            Vec anchor = sources[i].center;
            if (rolling) for (int axis = 0; axis < 3; ++axis)
                anchor[axis] = (std::floor(anchor[axis] / stride) + 0.5) * stride;
            const Vec lead = lod == 0 ? sources[i].lead : Vec{};
            footprints[i][lod] = {min(anchor, anchor + lead), max(anchor, anchor + lead)};
        }
    }
    std::array<std::vector<std::size_t>, lodCount> candidates;
    for (std::size_t i = 0; i < sources.size(); ++i)
        if (sources[i].minimumLod < levels) candidates[top].push_back(i);
    const int fallback = candidates[top].empty() ? top : levels;
    const auto elevation = planet.elevationRange();
    const bool terrainError=planet.preset()==TerrainPreset::Ecology;
    std::array<std::vector<Leaf>, lodCount> levelsToBalance;
    visits = 0;
    const auto select = [&](const auto& self, Key key, std::size_t index) -> void {
        ++visits;
        const Box box = bounds(key);
        if (key.level && intersectsPlanetShell(key, elevation) && planet.mayContainSurface(box)) {
            auto& nearer = candidates[key.level - 1];
            nearer.clear();
            const int finer = key.level - 1;
            const auto fineBox = box.expanded(splat(reaches[finer]));
            const auto centerBox = box.expanded(splat(reaches[0]));
            const double spacing=std::ldexp(gridSpacing(densityShift),finer);
            double terrainRelief=-1;
            for (std::size_t i : candidates[key.level]) {
                const auto& source = sources[i];
                if (source.minimumLod > finer) continue;
                const int target = source.centerOnly && finer < levels - 1 ? 0 : finer;
                if (target < source.minimumLod) continue;
                bool requested=overlaps(target == 0 ? centerBox : fineBox, footprints[i][target]);
                if (!requested && terrainError && !source.centerOnly && spacing>=1 && spacing<=512 &&
                    (source.lookDetail || spacing>=16)) {
                    const bool closeDetail=spacing<4;
                    const double distantBonus=spacing>=16?20:0;
                    const double viewReach=closeDetail?114:236+distantBonus;
                    const double maxReach=source.lookDetail?std::min(36000.0,spacing*viewReach):std::min(16000.0,spacing*154);
                    const auto& focus=footprints[i][target];
                    if (overlaps(box.expanded(splat(maxReach)),focus)) {
                        if (terrainRelief<0) terrainRelief=planet.alpineDetail(box.center(),length(box.hi-box.lo)*.5);
                        const double relief=terrainRelief;
                        const double ridge=std::clamp((relief-.72)/.28,0.0,1.0);
                        const double viewScale=closeDetail?86+28*relief:152+84*relief+distantBonus*ridge;
                        const double reach=std::min(maxReach,spacing*(source.lookDetail?viewScale:104+50*relief));
                        const double minimumRelief=source.lookDetail?(spacing<16?.48:.13):.72;
                        requested=relief>minimumRelief && overlaps(box.expanded(splat(reach)),focus);
                    }
                }
                if (requested)
                    nearer.push_back(i);
            }
            if (!nearer.empty() || key.level > fallback) {
                auto childIndex = split(index);
                children(key, [&](Key child) { self(self, child, childIndex++); });
                return;
            }
        }
        levelsToBalance[key.level].push_back({key, index});
    };
    std::size_t rootIndex = 0;
    roots([&](Key key) { select(select, key, rootIndex++); }, densityShift);

    // Propagate constraints from fine to coarse. A coarser leaf touching a
    // fine leaf covers at least one whole neighboring sector on its lattice.
    // Each split adds work strictly above the level currently being processed.
    std::vector<Leaf> orderedLeaves;
    for (int level = 0; level <= top; ++level) {
        for (const auto leaf : levelsToBalance[level]) {
            if (firstChild_[leaf.index]) continue;
            orderedLeaves.push_back(leaf);
            if (level + 1 >= top) continue;
            adjacentParentRegions(leaf.key, parentOf(leaf.key), [&](int, Key point) {
                auto neighbor = locate(point);
                while (neighbor && neighbor->key.level > level + 1) {
                    auto index = split(neighbor->index);
                    children(neighbor->key, [&](Key child) {
                        levelsToBalance[child.level].push_back({child, index++});
                        ++visits;
                    });
                    neighbor = locate(point);
                }
            });
        }
    }
    std::sort(orderedLeaves.begin(), orderedLeaves.end(), [](Leaf a, Leaf b) { return a.key < b.key; });
    leafIndices_.reserve(orderedLeaves.size());
    for (const auto& leaf : orderedLeaves) {
        leaves_.emplace_hint(leaves_.end(), leaf.key, leaf.key.level);
        leafIndices_.push_back(leaf.index);
    }
}

Layout planetLayout(const std::vector<Vec>& invokers, std::size_t* visits, int densityShift, std::uint32_t lod0Cells) {
    std::vector<ClipmapWindow> windows;
    const int windowCount = lodWindowCount(lod0Cells, densityShift);
    for (std::size_t i = 0; i < invokers.size(); ++i) for (int lod = 0; lod < windowCount; ++lod) {
        const auto extent = splat(lodSideLength(lod0Cells, densityShift, lod) / 2);
        windows.push_back({i, lod, {invokers[i] - extent, invokers[i] + extent}});
    }
    Layout ideal, layout;
    std::size_t count = 0;
    updatePlanetLayout(ideal, layout, windows, {}, densityShift, true, count);
    if (visits) *visits = count;
    return layout;
}
} // namespace voxel
