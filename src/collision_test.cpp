#include "collision_test.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

namespace voxel {
namespace {

constexpr double dt = 1.0 / 60;

void require(bool condition, const std::string& description) {
    if (!condition) throw std::runtime_error("Collision test failed: " + description);
}

const char* kindName(ShapeKind kind) {
    return kind == ShapeKind::Sphere ? "sphere" : kind == ShapeKind::Capsule ? "capsule" : "box";
}

double elapsedMs(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

// Prescribed spawn list: both worlds receive exactly these drops, so any
// difference in the measurements can only come from the terrain representation.
struct Drop {
    Shape shape;
    Vec position, velocity;
};

// Grid index of the k-th shape around one invoker: three columns, rows below
// and above the invoker.
void gridOffset(int k, double& column, double& row) {
    column = double(k % 3) - 1.0;
    row = double(k / 3) - 3.0;
}

// Spacing between neighbouring spawn points. The codes harness used a fixed
// 160 m, which assumes a much larger loaded area; here 0 means "fit the whole
// grid inside 80% of the loaded LOD0 half extent", so every body actually lands
// on built terrain instead of free-falling through unbuilt space.
double gridSpacing(const CollisionRunSettings& settings) {
    if (settings.spacing > 0) return settings.spacing;
    double widest = 1.0;
    for (int k = 0; k < settings.shapesPerInvoker; ++k) {
        double column, row;
        gridOffset(k, column, row);
        widest = std::max(widest, std::sqrt(column * column + row * row));
    }
    const double halfCoverage = 0.5 * double(settings.lod0Cells) * settings.density;
    return std::max(4.0, 0.55 * halfCoverage / widest);
}

// One spawn point: a grid offset above the invoker, tilted, with the shape
// scaled between 0.7x and 1.5x and dropped from lift..lift+spread meters at
// 18 m/s.
Drop spawnAt(const Planet& planet, Vec invoker, double column, double row, double spacing, int kind,
             std::mt19937_64& rng, double lift = 40.0, double spread = 25.0) {
    const auto random = [&] { return (rng() >> 11) * 0x1p-53; };
    const auto axes = frameAt(unit(invoker));
    const Vec up = unit(invoker + axes[0] * (spacing * column) + axes[1] * (spacing * row));
    const auto basis = frameAt(up);
    const double azimuth = 6.283185307179586 * random();
    const double tilt = 0.45 * (random() - 0.5);
    const Vec tilted = unit(up + (basis[0] * std::cos(azimuth) + basis[1] * std::sin(azimuth)) * tilt);
    Shape shape = sampleShape(kind, tilted);
    shape.size = shape.size * (0.7 + 0.8 * random());
    const double support = dot(abs(up), shape.extents());
    return {shape, planet.surface(up) + up * (support + lift + spread * random()), up * -18.0};
}

std::vector<Drop> dropList(const Planet& planet, const std::vector<Vec>& invokers,
                           const CollisionRunSettings& settings) {
    std::mt19937_64 rng(settings.seed ^ 0x2545f4914f6cdd1dULL);
    const double spacing = gridSpacing(settings);
    std::vector<Drop> drops;
    drops.reserve(invokers.size() * std::size_t(std::max(0, settings.shapesPerInvoker)));
    for (const Vec invoker : invokers) {
        for (int k = 0; k < settings.shapesPerInvoker; ++k) {
            double column, row;
            gridOffset(k, column, row);
            drops.push_back(spawnAt(planet, invoker, column, row, spacing, k % 3 + 1, rng));
        }
    }
    return drops;
}

// The viewer's Drop command: nine bodies on a golden-angle spiral around one
// invoker, 3 m apart, launched downward at 1.5 m/s from 2.5..5.3 m.
std::vector<Drop> viewerDrop(const Planet& planet, Vec point) {
    std::vector<Drop> drops;
    const auto basis = frameAt(unit(point));
    for (int i = 0; i < 9; ++i) {
        const double angle = i * 2.3999632;
        const double distance = 3 * std::sqrt(double(i));
        const Vec up = unit(point + (basis[0] * std::cos(angle) + basis[1] * std::sin(angle)) * distance);
        drops.push_back({sampleShape(i % 3 + 1, up), planet.surface(up) + up * (2.5 + 0.35 * i), up * -1.5});
    }
    return drops;
}

// Positive means the two boxes cannot touch on at least one world axis.
double pairGap(Vec a, Vec ea, Vec b, Vec eb) {
    const Vec delta = abs(a - b);
    const Vec reach = ea + eb;
    return std::max(std::max(delta.x - reach.x, delta.y - reach.y), delta.z - reach.z);
}

struct RunResult {
    int firstContactStep{-1};
    long long contactsSum{};
    int maxContacts{};
    int bodyFrames{};
    double closestGap{std::numeric_limits<double>::max()};
    int below{};
    std::vector<Vec> positions;
    std::vector<double> speeds;
    double buildMs{}, physicsMs{};
};

// Builds one world, drops the prescribed bodies into it, settles, then measures
// the requested number of steps.
RunResult runDrop(const Planet& planet, const CollisionRunSettings& settings, Method method,
                  const std::vector<Vec>& invokers, const std::vector<Drop>& drops) {
    World world(planet, method, settings.morton, settings.density);
    world.setLod0Cells(settings.lod0Cells);
    const auto buildStart = std::chrono::steady_clock::now();
    world.update(invokers, settings.global, std::nullopt);
    RunResult result;
    result.buildMs = elapsedMs(buildStart);
    for (const Drop& drop : drops) world.physics.addBody(drop.shape, drop.position, drop.velocity);

    const auto physicsStart = std::chrono::steady_clock::now();
    for (int step = 0; step < settings.settle; ++step) {
        world.physics.step(dt, true);
        if (result.firstContactStep < 0 && world.physics.terrainContacts() > 0) result.firstContactStep = step + 1;
    }
    std::vector<Vec> centers(drops.size()), halfExtents(drops.size());
    for (int frame = 0; frame < settings.frames; ++frame) {
        world.physics.step(dt, true);
        const int contacts = world.physics.terrainContacts();
        result.contactsSum += contacts;
        result.maxContacts = std::max(result.maxContacts, contacts);
        for (std::size_t i = 0; i < drops.size(); ++i) {
            const BodyPose pose = world.physics.bodyPose(i);
            Shape posed = drops[i].shape;
            posed.axes = pose.axes;
            centers[i] = pose.position;
            halfExtents[i] = posed.extents();
        }
        bool overlap = false;
        for (std::size_t i = 0; i < centers.size(); ++i) {
            for (std::size_t j = i + 1; j < centers.size(); ++j) {
                const double gap = pairGap(centers[i], halfExtents[i], centers[j], halfExtents[j]);
                result.closestGap = std::min(result.closestGap, gap);
                overlap = overlap || gap <= 0;
            }
        }
        result.bodyFrames += overlap;
    }
    result.physicsMs = elapsedMs(physicsStart);
    result.positions.reserve(drops.size());
    result.speeds.reserve(drops.size());
    for (std::size_t i = 0; i < drops.size(); ++i) {
        const Vec position = world.physics.bodyPosition(i);
        result.positions.push_back(position);
        result.speeds.push_back(world.physics.bodySpeed(i));
        result.below += planet.sdf(position) < -1;
    }
    return result;
}

CollisionBodySample sample(const Drop& drop, Vec position, Vec velocity, double speed, double sdf) {
    CollisionBodySample body;
    body.kind = drop.shape.kind;
    body.size = drop.shape.size;
    body.spawn = drop.position;
    body.position = position;
    body.velocity = velocity;
    body.speed = speed;
    body.sdf = sdf;
    return body;
}

}  // namespace

CollisionComparison compareCollisionToMesh(const CollisionRunSettings& settings, Method other, bool keepBodies) {
    const Planet planet(settings.seed, settings.terrain);
    const auto invokers = invokerPositions(planet, settings.invokers, 0);
    const auto drops = dropList(planet, invokers, settings);
    const RunResult mesh = runDrop(planet, settings, Method::Mesh, invokers, drops);
    const RunResult field = runDrop(planet, settings, other, invokers, drops);

    CollisionComparison comparison;
    comparison.settings = settings;
    comparison.other = other;
    comparison.density = settings.density;
    comparison.invokers = settings.invokers;
    comparison.shapesPerInvoker = settings.shapesPerInvoker;
    comparison.frames = settings.frames;
    comparison.settle = settings.settle;
    comparison.meshFirstContact = mesh.firstContactStep;
    comparison.otherFirstContact = field.firstContactStep;
    comparison.meshMaxContacts = mesh.maxContacts;
    comparison.otherMaxContacts = field.maxContacts;
    comparison.worstContactGap = std::abs(mesh.maxContacts - field.maxContacts);
    comparison.bodyFrames = field.bodyFrames;
    comparison.meshBelow = mesh.below;
    comparison.otherBelow = field.below;
    comparison.closestBodyGap = field.closestGap == std::numeric_limits<double>::max() ? 0 : field.closestGap;
    comparison.meshBuildMs = mesh.buildMs;
    comparison.otherBuildMs = field.buildMs;
    comparison.meshPhysicsMs = mesh.physicsMs;
    comparison.otherPhysicsMs = field.physicsMs;
    const double steps = std::max(1, settings.frames);
    comparison.meshContactsPerStep = double(mesh.contactsSum) / steps;
    comparison.otherContactsPerStep = double(field.contactsSum) / steps;
    comparison.meshSdfMin = std::numeric_limits<double>::max();
    comparison.otherSdfMin = std::numeric_limits<double>::max();
    double driftSum = 0;
    for (std::size_t i = 0; i < drops.size(); ++i) {
        const double meshSdf = planet.sdf(mesh.positions[i]);
        const double fieldSdf = planet.sdf(field.positions[i]);
        comparison.meshSdfMin = std::min(comparison.meshSdfMin, meshSdf);
        comparison.otherSdfMin = std::min(comparison.otherSdfMin, fieldSdf);
        const double drift = length(mesh.positions[i] - field.positions[i]);
        driftSum += drift;
        comparison.maxDrift = std::max(comparison.maxDrift, drift);
        if (keepBodies) {
            comparison.meshBodies.push_back(
                sample(drops[i], mesh.positions[i], {}, mesh.speeds[i], meshSdf));
            comparison.otherBodies.push_back(
                sample(drops[i], field.positions[i], {}, field.speeds[i], fieldSdf));
        }
    }
    if (drops.empty()) {
        comparison.meshSdfMin = 0;
        comparison.otherSdfMin = 0;
    }
    comparison.meanDrift = driftSum / double(std::max<std::size_t>(1, drops.size()));
    return comparison;
}

std::vector<CollisionComparison> compareAllBackendsToMesh(const CollisionRunSettings& settings,
                                                          const std::vector<Method>& backends, bool keepBodies) {
    std::vector<CollisionComparison> rows;
    rows.reserve(backends.size());
    for (Method backend : backends) rows.push_back(compareCollisionToMesh(settings, backend, keepBodies));
    return rows;
}

void printAlignmentTable(const std::vector<CollisionComparison>& rows, std::ostream& out) {
    if (rows.empty()) return;
    const CollisionComparison& first = rows.front();
    const long long bodies = static_cast<long long>(first.invokers) * first.shapesPerInvoker;
    out << std::fixed << std::setprecision(3) << "collision alignment: " << first.invokers << " invokers x "
        << first.shapesPerInvoker << " shapes = " << bodies << " bodies, settle " << first.settle << " + "
        << first.frames << " measured steps\n"
        << "backend   contacts/step     peak    buried    sdf_min    vs_mesh_peak   vs_mesh_buried   build_ms  physics_ms\n"
        << std::left << std::setw(10) << "mesh" << std::right << std::setw(15) << first.meshContactsPerStep
        << std::setw(9) << first.meshMaxContacts << std::setw(10) << first.meshBelow << std::setw(11)
        << first.meshSdfMin << std::setw(15) << 0 << std::setw(17) << 0 << std::setw(11) << first.meshBuildMs
        << std::setw(12) << first.meshPhysicsMs << '\n';
    for (const CollisionComparison& row : rows) {
        out << std::left << std::setw(10) << name(row.other) << std::right << std::setw(15)
            << row.otherContactsPerStep << std::setw(9) << row.otherMaxContacts << std::setw(10) << row.otherBelow
            << std::setw(11) << row.otherSdfMin << std::setw(15) << (row.otherMaxContacts - row.meshMaxContacts)
            << std::setw(17) << (row.otherBelow - row.meshBelow) << std::setw(11) << row.otherBuildMs << std::setw(12)
            << row.otherPhysicsMs << '\n';
    }
}

void printCollisionComparison(const CollisionComparison& c, std::ostream& out) {
    const std::size_t bodies = c.meshBodies.empty()
        ? std::size_t(std::max(0, c.invokers)) * std::size_t(std::max(0, c.shapesPerInvoker))
        : c.meshBodies.size();
    out << std::fixed << std::setprecision(3)
        << name(c.other) << " vs mesh [collision]: " << c.invokers << " static invokers x " << c.shapesPerInvoker
        << " shapes = " << bodies << " bodies, settle " << c.settle << ", " << c.frames << " measured steps\n"
        << "  build mesh " << c.meshBuildMs << " ms, " << name(c.other) << ' ' << c.otherBuildMs << " ms\n"
        << "  physics " << c.frames + c.settle << " steps: mesh " << c.meshPhysicsMs << " ms, " << name(c.other) << ' '
        << c.otherPhysicsMs << " ms\n"
        << "  terrain contacts per step: mesh mean " << c.meshContactsPerStep << " max " << c.meshMaxContacts << ", "
        << name(c.other) << " mean " << c.otherContactsPerStep << " max " << c.otherMaxContacts << ", worst gap "
        << c.worstContactGap << '\n'
        << "  first terrain contact at step: mesh " << c.meshFirstContact << ", " << name(c.other) << ' '
        << c.otherFirstContact << '\n'
        << "  bodies below analytic surface: mesh " << c.meshBelow << ", " << name(c.other) << ' ' << c.otherBelow
        << '\n'
        << "  body-body overlap frames: " << c.bodyFrames << ", closest AABB gap " << c.closestBodyGap
        << " m (positive means no pair)\n"
        << "  body drift after " << c.settle << '+' << c.frames << " steps: mean " << c.meanDrift << " m, max "
        << c.maxDrift << " m\n";
}

void writeCollisionCsv(const CollisionComparison& c, std::ostream& out) {
    out << std::fixed << std::setprecision(6);
    out << "# run: seed " << c.settings.seed << ", terrain " << name(c.settings.terrain) << ", density "
        << c.settings.density << " m, lod0 " << c.settings.lod0Cells << ", morton " << int(c.settings.morton)
        << ", global " << int(c.settings.global) << ", invokers " << c.settings.invokers << ", shapes/invoker "
        << c.settings.shapesPerInvoker << ", spacing " << gridSpacing(c.settings) << " m, settle "
        << c.settings.settle << ", frames " << c.settings.frames << ", lift 40-65 m, launch -18 m/s\n";
    out << "# backend " << name(c.other) << ", mesh baseline, contact peak mesh " << c.meshMaxContacts << " vs "
        << name(c.other) << ' ' << c.otherMaxContacts << ", below mesh " << c.meshBelow << " vs " << name(c.other) << ' '
        << c.otherBelow << '\n';
    out << "id,kind,size_x,size_y,size_z,spawn_x,spawn_y,spawn_z,mesh_x,mesh_y,mesh_z,"
           "other_x,other_y,other_z,drift,mesh_sdf,other_sdf,mesh_speed,other_speed\n";
    for (std::size_t i = 0; i < c.otherBodies.size(); ++i) {
        const CollisionBodySample& a = c.meshBodies[i];
        const CollisionBodySample& b = c.otherBodies[i];
        out << i << ',' << kindName(a.kind) << ',' << a.size.x << ',' << a.size.y << ',' << a.size.z << ',' << a.spawn.x
            << ',' << a.spawn.y << ',' << a.spawn.z << ',' << a.position.x << ',' << a.position.y << ','
            << a.position.z << ',' << b.position.x << ',' << b.position.y << ',' << b.position.z << ','
            << length(a.position - b.position) << ',' << a.sdf << ',' << b.sdf << ',' << a.speed << ',' << b.speed
            << '\n';
    }
}

TrajectoryProfile measureTrajectory(const CollisionRunSettings& settings, Method backend, bool keepBodies) {
    const Planet planet(settings.seed, settings.terrain);
    World world(planet, backend, settings.morton, settings.density);
    world.setLod0Cells(settings.lod0Cells);
    const auto start = invokerOrbitPositions(planet, settings.invokers, 0, settings.metersPerFrame);
    const auto buildStart = std::chrono::steady_clock::now();
    world.update(start, settings.global, std::nullopt);

    TrajectoryProfile profile;
    profile.settings = settings;
    profile.backend = backend;
    profile.density = settings.density;
    profile.invokers = settings.invokers;
    profile.shapesPerInvoker = settings.shapesPerInvoker;
    profile.frames = settings.frames;
    profile.streamEvery = settings.streamEvery;
    profile.spawnEvery = settings.spawnEvery;
    profile.buildMs = elapsedMs(buildStart);

    std::mt19937_64 rng(settings.seed ^ 0x5f2b7cd19e4a83c7ULL);
    struct Spawned {
        Drop drop;
        int frame;
    };
    std::vector<Spawned> spawned;
    long long contactsSum = 0;
    double updateMs = 0;
    const auto physicsStart = std::chrono::steady_clock::now();
    for (int frame = 0; frame < settings.frames; ++frame) {
        const auto moving = invokerOrbitPositions(planet, settings.invokers, frame, settings.metersPerFrame);
        if (frame > 0 && frame % settings.streamEvery == 0) {
            const auto updateStart = std::chrono::steady_clock::now();
            const WorldStats stats = world.update(moving, settings.global, std::nullopt);
            updateMs += elapsedMs(updateStart);
            profile.chunksBuilt += int(stats.build.built);
            ++profile.terrainUpdates;
        }
        // Terrain first, then the batch, so the new bodies land on the coverage
        // that already includes this frame's invoker positions.
        if (frame % std::max(1, settings.spawnEvery) == 0) {
            const double spacing = gridSpacing(settings);
            for (std::size_t i = 0; i < moving.size(); ++i) {
                for (int k = 0; k < settings.shapesPerInvoker; ++k) {
                    double column, row;
                    gridOffset(k, column, row);
                    const Drop drop = spawnAt(planet, moving[i], column, row, spacing, k % 3 + 1, rng, 6.0, 10.0);
                    world.physics.addBody(drop.shape, drop.position, drop.velocity);
                    spawned.push_back({drop, frame});
                }
            }
        }
        world.physics.step(dt, true);
        const int contacts = world.physics.terrainContacts();
        contactsSum += contacts;
        profile.maxContacts = std::max(profile.maxContacts, contacts);
    }
    profile.physicsMs = elapsedMs(physicsStart);
    profile.bodies = spawned.size();
    // Bodies whose spawn point has since left the loaded area lose their terrain
    // by design (chunks behind the invokers are removed), so they can only
    // free-fall. Count them separately instead of reporting them as tunnelling.
    const auto finalInvokers =
        invokerOrbitPositions(planet, settings.invokers, std::max(0, settings.frames - 1), settings.metersPerFrame);
    const double covered = 0.9 * 0.5 * double(settings.lod0Cells) * settings.density;
    double speedSum = 0, speedMax = 0;
    int coveredBodies = 0;
    for (std::size_t i = 0; i < spawned.size(); ++i) {
        const Vec position = world.physics.bodyPosition(i);
        const double speed = world.physics.bodySpeed(i);
        double nearest = std::numeric_limits<double>::max();
        for (const Vec invoker : finalInvokers) nearest = std::min(nearest, length(position - invoker));
        if (nearest > covered) {
            ++profile.stranded;
        } else {
            ++coveredBodies;
            profile.below += planet.sdf(position) < -1;
            profile.resting += speed < 0.5;
            speedSum += speed;
            speedMax = std::max(speedMax, speed);
        }
        if (keepBodies) profile.samples.push_back(sample(spawned[i].drop, position, {}, speed, planet.sdf(position)));
    }
    const double frames = double(std::max(1, settings.frames));
    profile.contactsPerStep = double(contactsSum) / frames;
    profile.meanSpeed = speedSum / double(std::max(1, coveredBodies));
    profile.maxSpeed = speedMax;
    profile.updateMs = updateMs;
    return profile;
}

void printTrajectoryProfile(const TrajectoryProfile& p, std::ostream& out) {
    out << std::fixed << std::setprecision(3) << name(p.backend) << " [trajectory]: " << p.invokers
        << " moving invokers, spawn " << p.shapesPerInvoker << " shapes every " << p.spawnEvery << " frames for "
        << p.frames << " frames (" << p.frames * dt << " s) -> " << p.bodies << " bodies\n"
        << "  build " << p.buildMs << " ms, " << p.terrainUpdates << " terrain updates " << p.updateMs << " ms ("
        << p.chunksBuilt << " chunks built), physics " << p.physicsMs << " ms\n"
        << "  terrain contacts per step: mean " << p.contactsPerStep << " max " << p.maxContacts << '\n'
        << "  at the end: " << (int(p.bodies) - p.stranded) << '/' << p.bodies
        << " bodies still inside the moving coverage (" << p.stranded << " stranded behind), of them at rest "
        << p.resting << " (mean " << p.meanSpeed << " m/s, max " << p.maxSpeed << " m/s)\n"
        << "  covered bodies below analytic surface: " << p.below << '\n';
}

void writeTrajectoryCsv(const TrajectoryProfile& p, std::ostream& out) {
    out << std::fixed << std::setprecision(6);
    out << "# run: seed " << p.settings.seed << ", terrain " << name(p.settings.terrain) << ", density "
        << p.settings.density << " m, lod0 " << p.settings.lod0Cells << ", morton " << int(p.settings.morton)
        << ", global " << int(p.settings.global) << ", invokers " << p.settings.invokers << ", shapes/invoker "
        << p.settings.shapesPerInvoker << ", spacing " << gridSpacing(p.settings) << " m, frames " << p.settings.frames
        << ", stream every " << p.settings.streamEvery << ", spawn every " << p.settings.spawnEvery
        << ", orbit " << p.settings.metersPerFrame << " m/frame, lift 6-16 m, launch -18 m/s\n";
    out << "# backend " << name(p.backend) << ", one row per spawned body, positions are centres of mass\n";
    out << "id,kind,size_x,size_y,size_z,spawn_x,spawn_y,spawn_z,px,py,pz,speed\n";
    for (std::size_t i = 0; i < p.samples.size(); ++i) {
        const CollisionBodySample& b = p.samples[i];
        out << i << ',' << kindName(b.kind) << ',' << b.size.x << ',' << b.size.y << ',' << b.size.z << ',' << b.spawn.x
            << ',' << b.spawn.y << ',' << b.spawn.z << ',' << b.position.x << ',' << b.position.y << ',' << b.position.z
            << ',' << b.speed << '\n';
    }
}

DropParity dropParity(const CollisionRunSettings& settings, Method reference, Method other) {
    const Planet planet(settings.seed, settings.terrain);
    const Vec point = invokerPositions(planet, 1, 0).front();
    const auto drops = viewerDrop(planet, point);
    const RunResult a = runDrop(planet, settings, reference, {point}, drops);
    const RunResult b = runDrop(planet, settings, other, {point}, drops);

    DropParity parity;
    parity.reference = reference;
    parity.other = other;
    parity.referenceContacts = a.maxContacts;
    parity.otherContacts = b.maxContacts;
    parity.referenceBuried = a.below;
    parity.otherBuried = b.below;
    for (std::size_t i = 0; i < drops.size(); ++i) {
        parity.worstDistance = std::max(parity.worstDistance, length(a.positions[i] - b.positions[i]));
    }
    require(a.maxContacts > 0 && b.maxContacts > 0, "drop produces terrain manifolds");
    require(a.maxContacts == b.maxContacts, std::string("drop contact counts match ") + name(reference) + " and "
                                                + name(other) + " (" + std::to_string(a.maxContacts) + " vs "
                                                + std::to_string(b.maxContacts) + ")");
    require(a.below == 0 && b.below == 0, "drop bodies stay on the surface");
    require(parity.worstDistance < 0.01, std::string("drop bodies settle at the same points on ") + name(reference)
                                             + " and " + name(other) + ", worst " + std::to_string(parity.worstDistance)
                                             + " m");
    return parity;
}

void printDropParity(const DropParity& p, std::ostream& out) {
    out << std::fixed << std::setprecision(3) << "drop: " << name(p.reference) << " max manifolds " << p.referenceContacts
        << " buried " << p.referenceBuried << ", " << name(p.other) << " max manifolds " << p.otherContacts
        << " buried " << p.otherBuried << ", worst body delta " << p.worstDistance << " m\n";
}

}  // namespace voxel
