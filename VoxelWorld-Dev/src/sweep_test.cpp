#include "sweep_test.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <ostream>
#include <random>

namespace voxel {
    namespace {

        double percentile(std::vector<double>& sorted, double percent) {
            if (sorted.empty()) return 0;
            return sorted[std::max<std::size_t>(1, std::size_t(std::ceil(sorted.size() * percent))) - 1];
        }

        constexpr const char* kindNames[] = { "sphere", "capsule", "box" };

        struct Cast {
            Shape shape;
            Vec from, to;
            int scenario{ -1 };
        };

        // Casts are regenerated from a (frame, salt) seeded generator, so the timed pass,
        // the validation pass and any replay all see exactly the same shapes, placements
        // and order without keeping a copy of the whole run.
        void fillFrame(const std::vector<Vec>& anchors, const Planet& planet, double scale, int shapesPerInvoker,
            int frame, std::uint64_t salt, SweepPlacement placement, std::vector<Cast>& casts) {
            std::mt19937_64 rng(salt ^ (0x9e3779b97f4a7c15ULL * std::uint64_t(frame + 1)));
            auto random = [&] { return (rng() >> 11) * 0x1p-53; };
            casts.clear();
            if (placement == SweepPlacement::CapsuleStress) {
                // Five boundary scenarios per invoker, every frame. The capsule is the shape
                // that stresses support mapping, shallow contacts and multi-chunk traversal at
                // the same time, so it is isolated here at deliberately awkward sizes. All
                // distances are expressed in voxel steps (scale) so the same list still fits
                // the local clipmap at 1 m, 0.5 m or 0.125 m spacing.
                for (std::size_t i = 0; i < anchors.size(); ++i) {
                    const Vec up = unit(anchors[i]);
                    const auto axes = frameAt(up);
                    for (int scenario = 0; scenario < 5; ++scenario) {
                        const double azimuth = 6.283185307179586 * random();
                        const Vec side = axes[0] * std::cos(azimuth) + axes[1] * std::sin(azimuth);
                        const Vec dir = unit(up * planetRadius + side * (55.0 * scale * (random() - 0.5)));
                        const Vec surface = planet.surface(dir);
                        const auto basis = frameAt(dir);
                        const Vec along = unit(basis[0] * std::cos(azimuth) + basis[1] * std::sin(azimuth));
                        const double tilt = (0.14 + 1.40 * random()) * ((i + std::size_t(scenario)) % 2 == 0 ? 1 : -1);
                        const Vec axis = unit(dir * std::cos(tilt) + along * std::sin(tilt));
                        Shape shape{ ShapeKind::Capsule,{ 0, 0, 0 }, frameAt(axis) };
                        shape.size = Vec{ 1.5 + 3.5 * random(), 0, 2.0 + 8.0 * random() } * scale;
                        const double height = shape.size.x + std::abs(dot(axis, dir)) * shape.size.z;
                        const Vec tangent = along * (45.0 * scale * random());
                        Vec from, to;
                        switch (scenario) {
                        case 0:  // tilted dive: enters from above and ends well underground
                            from = surface + dir * (height + 55.0 * scale) - tangent;
                            to = surface - dir * (height * 0.35 + 40.0 * scale) + tangent;
                            break;
                        case 1:  // grazing: rides the surface, second endpoint a step under
                            from = surface + dir * (height + 5.0 * scale) - along * (45.0 * scale);
                            to = surface + dir * (height - 1.0 * scale) + along * (46.0 * scale);
                            break;
                        case 2:  // cross-chunk: the path is longer than a base chunk diagonal
                            from = surface + dir * (height + 75.0 * scale) - along * (55.0 * scale);
                            to = surface - dir * (height + 25.0 * scale) + along * (55.0 * scale);
                            break;
                        case 3:  // clear miss: the whole path stays above the surface
                            from = surface + dir * (75.0 * scale) - tangent;
                            to = surface + dir * (73.0 * scale) + tangent;
                            break;
                        default:  // initial overlap: the start pose already touches terrain
                            from = surface + dir * (height * 0.40);
                            to = surface + dir * (55.0 * scale);
                            break;
                        }
                        casts.push_back({ shape, from, to, scenario });
                    }
                }
                return;
            }
            for (std::size_t i = 0; i < anchors.size(); ++i) {
                const Vec up = unit(anchors[i]);
                const auto axes = frameAt(up);
                for (int k = 0; k < shapesPerInvoker; ++k) {
                    // Rotate through the three kinds; the up axis is tilted by up to ~0.2 rad
                    // in a random azimuth, and the size is scaled 0.7x..1.5x.
                    const double azimuth = 6.283185307179586 * random();
                    const double tilt = 0.45 * (random() - 0.5);
                    const Vec tilted = unit(up + (axes[0] * std::cos(azimuth) + axes[1] * std::sin(azimuth)) * tilt);
                    Shape shape = sampleShape(k % 3 + 1, tilted);  // 1 sphere, 2 capsule, 3 box
                    shape.size = shape.size * (0.7 + 0.8 * random());
                    // Targets stay within ~100 m of the invoker, inside the local clipmap
                    // coverage, so neither backend turns the whole cast into a miss outside
                    // loaded terrain. The margins scale with the voxel step.
                    const Vec dir = unit(up * planetRadius + axes[0] * (100.0 * scale * (random() - 0.5))
                        + axes[1] * (100.0 * scale * (random() - 0.5)));
                    const Vec surface = planet.surface(dir);
                    const double support = dot(abs(dir), shape.extents());
                    casts.push_back({ shape, surface + dir * (support + 60.0 * scale),
                                            surface - dir * (support + 45.0 * scale) });
                }
            }
        }

    }  // namespace

    const char* const sweepScenarioNames[5] = { "tilted", "grazing", "cross_chunk", "clear_miss", "initial_overlap" };

    SweepProfile measureSweep(const Planet& planet, Method backend, double density, int invokers, int shapesPerInvoker,
        int frames, int warmup, bool keepCasts, SweepPlacement placement) {
        constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
        constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

        SweepProfile profile;
        profile.backend = backend;
        profile.placement = placement;
        profile.density = density;
        profile.invokers = invokers;
        profile.shapesPerInvoker = shapesPerInvoker;
        profile.frames = frames;

        // Only this backend is built; no mesh world exists in this path at all.
        World world(planet, backend, false, density);
        const auto anchors = invokerPositions(planet, invokers, 0.0);
        profile.castsPerFrame =
            int(anchors.size()) * (placement == SweepPlacement::CapsuleStress ? 5 : shapesPerInvoker);
        profile.buildMs = world.update(anchors, false, std::nullopt).updateMs;

        const double scale = std::pow(2.0, double(voxelDensityShift(density)));
        const auto generate = [&](int frame, std::uint64_t salt, std::vector<Cast>& casts) {
            fillFrame(anchors, planet, scale, shapesPerInvoker, frame, salt, placement, casts);
            };

        std::vector<Cast> casts;
        for (int frame = 0; frame < warmup; ++frame) {
            generate(frame, warmupSalt, casts);
            for (const Cast& cast : casts) world.physics.sweep(cast.shape, cast.from, cast.to);
        }

        // Timed pass: the clock sits outside the frame loop so only sweeps are measured.
        std::vector<Cast> local;
        local.reserve(std::size_t(profile.castsPerFrame));
        double micro = 0.0;
        for (int frame = 0; frame < frames; ++frame) {
            generate(frame, measuredSalt, local);
            //const auto start = Clock::now();
            for (const Cast& cast : local) world.physics.sweep(cast.shape, cast.from, cast.to);
            //micro += milliseconds(start) * 1000;
        }
        profile.microseconds = micro;

        // Separate untimed pass for the state tally, so counting never pollutes the timing.
        if (keepCasts) profile.casts.reserve(std::size_t(frames) * local.capacity());
        int index = 0;
        for (int frame = 0; frame < frames; ++frame) {
            generate(frame, measuredSalt, local);
            index = 0;
            for (const Cast& cast : local) {
                const Hit hit = world.physics.sweep(cast.shape, cast.from, cast.to);
                const int kind = int(cast.shape.kind);
                const bool contact = hit.state == Hit::State::Contact;
                const bool miss = hit.state == Hit::State::Miss;
                profile.contact += contact;
                profile.miss += miss;
                profile.unresolved += hit.state == Hit::State::Unresolved;
                profile.contactByKind[kind] += contact;
                profile.missByKind[kind] += miss;
                profile.unresolvedByKind[kind] += hit.state == Hit::State::Unresolved;
                if (cast.scenario >= 0) {
                    const std::size_t scenario = std::size_t(cast.scenario);
                    ++profile.scenarioCasts[scenario];
                    profile.scenarioContact[scenario] += contact;
                    profile.scenarioMiss[scenario] += miss;
                    profile.scenarioUnresolved[scenario] += hit.state == Hit::State::Unresolved;
                }
                if (keepCasts)
                    profile.casts.push_back({ frame, index, cast.shape, cast.from, cast.to, Hit{}, hit, cast.scenario });
                ++index;
            }
        }
        return profile;
    }

    void printSweepProfile(const SweepProfile& profile, std::ostream& out) {
        const double sweeps = double(profile.frames) * profile.castsPerFrame;
        out << std::fixed << std::setprecision(3) << "  sweep " << name(profile.backend) << " only";
        if (profile.placement == SweepPlacement::CapsuleStress) out << " [capsule stress]";
        out << ": " << profile.invokers << " invokers x "
            << profile.castsPerFrame / std::max(1, profile.invokers) << " casts x " << profile.frames << " frames = "
            << std::size_t(sweeps) << " sweeps\n"
            << "    build " << name(profile.backend) << ' ' << profile.buildMs << " ms\n"
            << "    total " << profile.microseconds / 1000 << " ms, mean "
            << (sweeps > 0 ? profile.microseconds / sweeps : 0.0) << " us per sweep\n"
            << "    states " << profile.contact << '/' << profile.miss << '/' << profile.unresolved
            << " (contact/miss/unresolved)\n";
        for (int kind = 0; kind < 3; ++kind)
            out << "    " << kindNames[kind] << ": contact " << profile.contactByKind[kind] << ", miss "
            << profile.missByKind[kind] << ", unresolved " << profile.unresolvedByKind[kind] << '\n';
        if (profile.placement == SweepPlacement::CapsuleStress) {
            for (int scenario = 0; scenario < 5; ++scenario)
                out << "    scenario " << sweepScenarioNames[scenario] << ": " << profile.scenarioCasts[scenario]
                << " casts, contact " << profile.scenarioContact[scenario] << ", miss "
                << profile.scenarioMiss[scenario] << ", unresolved " << profile.scenarioUnresolved[scenario]
                << '\n';
        }
    }

    SweepComparison compareSweepToMesh(const Planet& planet, Method other, double density, int invokers,
        int shapesPerInvoker, int frames, int warmup, bool keepCasts,
        SweepPlacement placement) {
        constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
        constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

        SweepComparison comparison;
        comparison.other = other;
        comparison.placement = placement;
        comparison.density = density;
        comparison.invokers = invokers;
        comparison.shapesPerInvoker = shapesPerInvoker;
        comparison.frames = frames;
        comparison.castsPerFrame = placement == SweepPlacement::CapsuleStress ? 5 : shapesPerInvoker;

        World meshWorld(planet, Method::Mesh, false, density);
        World otherWorld(planet, other, false, density);
        const auto anchors = invokerPositions(planet, invokers, 0.0);
        comparison.castsPerFrame = int(anchors.size()) * (placement == SweepPlacement::CapsuleStress ? 5 : shapesPerInvoker);
        comparison.meshBuildMs = meshWorld.update(anchors, false, std::nullopt).updateMs;
        comparison.otherBuildMs = otherWorld.update(anchors, false, std::nullopt).updateMs;

        // A base chunk is always chunkSize cells wide, so 2^shift metres in world units;
        // the local clipmap coverage and every placement margin scale with it.
        const double scale = std::pow(2.0, double(voxelDensityShift(density)));
        const auto generate = [&](int frame, std::uint64_t salt, std::vector<Cast>& casts) {
            fillFrame(anchors, planet, scale, shapesPerInvoker, frame, salt, placement, casts);
            };

        // Warmup only primes both caches; nothing here is measured.
        std::vector<Cast> casts;
        for (int frame = 0; frame < warmup; ++frame) {
            generate(frame, warmupSalt, casts);
            for (const Cast& cast : casts) meshWorld.physics.sweep(cast.shape, cast.from, cast.to);
            for (const Cast& cast : casts) otherWorld.physics.sweep(cast.shape, cast.from, cast.to);
        }

        // A single sweep is only a few microseconds, so the clock read around one call
        // would eat a large part of it; the stamp sits outside the frame loop and only
        // the sweep calls are inside, and the per-sweep figure is total / sweeps.
        auto timePass = [&](World& world) {
            std::vector<Cast> local;
            local.reserve(std::size_t(comparison.castsPerFrame));
            double micro = 0.0;
            for (int frame = 0; frame < frames; ++frame) {
                generate(frame, measuredSalt, local);
                //const auto start = Clock::now();
                for (const Cast& cast : local) world.physics.sweep(cast.shape, cast.from, cast.to);
                //micro += milliseconds(start) * 1000;
            }
            return micro;  // microseconds
            };

        comparison.meshMicroseconds = timePass(meshWorld);
        comparison.otherMicroseconds = timePass(otherWorld);

        // Correctness lives in a separate untimed pass: both backends answer the same
        // cast, so their states, times of impact and contact points can be paired up.
        std::vector<Cast> local;
        local.reserve(std::size_t(comparison.castsPerFrame));
        if (keepCasts) comparison.casts.reserve(std::size_t(frames) * local.capacity());
        int index = 0;
        for (int frame = 0; frame < frames; ++frame) {
            generate(frame, measuredSalt, local);
            index = 0;
            for (const Cast& cast : local) {
                const Hit mesh = meshWorld.physics.sweep(cast.shape, cast.from, cast.to);
                const Hit field = otherWorld.physics.sweep(cast.shape, cast.from, cast.to);
                const int kind = int(cast.shape.kind);
                comparison.meshContact += mesh.state == Hit::State::Contact;
                comparison.meshMiss += mesh.state == Hit::State::Miss;
                comparison.meshUnresolved += mesh.state == Hit::State::Unresolved;
                comparison.otherContact += field.state == Hit::State::Contact;
                comparison.otherMiss += field.state == Hit::State::Miss;
                comparison.otherUnresolved += field.state == Hit::State::Unresolved;
                if (mesh.state != field.state) {
                    ++comparison.mismatchByKind[kind];
                    ++comparison.mismatch;
                    if (mesh.state == Hit::State::Unresolved || field.state == Hit::State::Unresolved) {
                        ++comparison.refusalByKind[kind];
                        ++comparison.refusal;
                    }
                }
                if (cast.scenario >= 0) {
                    const std::size_t scenario = std::size_t(cast.scenario);
                    ++comparison.scenarioCasts[scenario];
                    comparison.scenarioMeshContact[scenario] += mesh.state == Hit::State::Contact;
                    comparison.scenarioOtherContact[scenario] += field.state == Hit::State::Contact;
                    comparison.scenarioMismatch[scenario] += mesh.state != field.state;
                }
                const double span = length(cast.to - cast.from);
                if (mesh.state == Hit::State::Contact && field.state == Hit::State::Contact) {
                    ++comparison.paired;
                    comparison.pointDistances.push_back(length(field.position - mesh.position));
                    comparison.pathDistances.push_back(std::abs(mesh.fraction - field.fraction) * span);
                }
                if (keepCasts)
                    comparison.casts.push_back({ frame, index, cast.shape, cast.from, cast.to, mesh, field, cast.scenario });
                ++index;
            }
        }

        std::sort(comparison.pointDistances.begin(), comparison.pointDistances.end());
        std::sort(comparison.pathDistances.begin(), comparison.pathDistances.end());
        comparison.p95PathDistance = percentile(comparison.pathDistances, 0.95);
        if (!comparison.pointDistances.empty()) {
            comparison.meanPointDistance = std::accumulate(comparison.pointDistances.begin(),
                comparison.pointDistances.end(), 0.0) /
                double(comparison.pointDistances.size());
            comparison.p95PointDistance = percentile(comparison.pointDistances, 0.95);
            comparison.maxPointDistance = comparison.pointDistances.back();
        }
        return comparison;
    }

    void printSweepComparison(const SweepComparison& comparison, std::ostream& out) {
        const double sweeps = double(comparison.frames) * comparison.castsPerFrame;
        out << std::fixed << std::setprecision(3) << "  sweep " << name(comparison.other) << " vs mesh";
        if (comparison.placement == SweepPlacement::CapsuleStress) out << " [capsule stress]";
        out << ": " << comparison.invokers << " invokers x " << comparison.castsPerFrame / std::max(1, comparison.invokers)
            << " casts x " << comparison.frames << " frames = " << std::size_t(sweeps) << " sweeps per backend\n"
            << "    build mesh " << comparison.meshBuildMs << " ms, " << name(comparison.other) << ' '
            << comparison.otherBuildMs << " ms\n"
            << "    mesh " << comparison.meshMicroseconds / 1000 << " ms, " << name(comparison.other) << ' '
            << comparison.otherMicroseconds / 1000 << " ms, mean " << comparison.meshMicroseconds / sweeps << " / "
            << comparison.otherMicroseconds / sweeps << " us, ratio "
            << (comparison.meshMicroseconds > 0 ? comparison.otherMicroseconds / comparison.meshMicroseconds : 0.0)
            << "x\n"
            << "    states mesh " << comparison.meshContact << '/' << comparison.meshMiss << '/'
            << comparison.meshUnresolved << ", " << name(comparison.other) << ' ' << comparison.otherContact << '/'
            << comparison.otherMiss << '/' << comparison.otherUnresolved << " (contact/miss/unresolved)\n"
            << "    mismatches " << comparison.mismatch << ", of which unresolved " << comparison.refusal << '\n';
        for (int kind = 0; kind < 3; ++kind)
            out << "    " << kindNames[kind] << ": mismatch " << comparison.mismatchByKind[kind] << ", unresolved "
            << comparison.refusalByKind[kind] << '\n';
        if (comparison.placement == SweepPlacement::CapsuleStress) {
            for (int scenario = 0; scenario < 5; ++scenario)
                out << "    scenario " << sweepScenarioNames[scenario] << ": " << comparison.scenarioCasts[scenario]
                << " casts, mesh contact " << comparison.scenarioMeshContact[scenario] << ", "
                << name(comparison.other) << " contact " << comparison.scenarioOtherContact[scenario]
                << ", mismatch " << comparison.scenarioMismatch[scenario] << '\n';
        }
        if (comparison.paired > 0)
            out << "    paired contacts " << comparison.paired << ", contact point gap mean "
            << comparison.meanPointDistance << " m, p95 " << comparison.p95PointDistance << " m, max "
            << comparison.maxPointDistance << " m, TOI p95 difference " << comparison.p95PathDistance << " m\n";
    }

}  // namespace voxel
