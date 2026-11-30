"""Validate an actual native multi-Invoker residency run, not just layout requests."""
import argparse
import csv
import json
from pathlib import Path


def validate_lod0(directory):
    """Bounded cold-load observation; deliberately does not certify outer LODs."""
    contract = dict(line.split("=", 1) for line in
                    (directory / "stress-contract.txt").read_text().splitlines())
    count = int(contract["requested_invokers"])
    assert int(contract["actual_invokers"]) == count and contract["attached"] == "0"
    with (directory / "center-meshes.csv").open() as file:
        centers = list(csv.DictReader(file))
    assert len(centers) == count and {int(row["invoker"]) for row in centers} == set(range(1, count + 1))
    assert all(row["attached"] == "0" and row["lod0"] == "1" and row["ground_lod"] == "0" and
               row["collision"] == "1" and 0 <= float(row["error_m"]) <= 0.03 for row in centers)
    with (directory / "stress-progress.csv").open() as file:
        progress = list(csv.DictReader(file))
    first = next(i for i, row in enumerate(progress) if int(row["lod0_ready"]) == count)
    observations = progress[first:]
    elapsed = float(observations[-1]["elapsed_ms"]) - float(observations[0]["elapsed_ms"])
    assert elapsed >= 60000 and len(observations) >= 60
    assert all(int(row["moving"]) == int(row["invokers"]) == int(row["lod0_ready"]) == count
               for row in observations)
    result = {"scope": "LOD0 cold loading and moving coverage; outer hierarchy not certified",
              "invokers": count, "cells_per_edge": int(contract["lod0_cells_per_edge"]),
              "spacing_m": float(contract["voxel_spacing_m"]), "actual_fine_meshes": len(centers),
              "first_all_lod0_ms": float(observations[0]["elapsed_ms"]), "observed_moving_ms": elapsed,
              "min_lod0_ready": count, "observations": len(observations),
              "max_ground_error_m": max(float(row["error_m"]) for row in centers),
              "last_full_outer_ranges": int(observations[-1]["full_ranges"])}
    (directory / "lod0-validation.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    print("Actual LOD0 meshes, collision and continuous unattached moving coverage passed.")


def validate(directory):
    summary = dict(line.split("=", 1) for line in
                   (directory / "stress-validation.txt").read_text().splitlines())
    count = int(summary["invokers"])
    assert summary["scenarios"] == "passed" and int(summary["attached"]) == 0
    assert int(summary["requested_lod0"]) == count
    assert int(summary["warmup_lod0_ready"]) == int(summary["final_lod0_ready"]) == count
    assert int(summary["all_ticks_moving"]) == count and int(summary["steady_ticks"]) == 600
    assert int(summary["min_lod0_ready_while_moving"]) == count
    assert float(summary["min_surface_displacement_m"]) > 0
    if summary.get("warmup_moving") == "1":
        assert summary["warmup_simulation_paused"] == "0" and float(summary["warmup_simulation_s"]) > 0
    with (directory / "center-meshes.csv").open() as file:
        centers = list(csv.DictReader(file))
    assert len(centers) == count and {int(row["invoker"]) for row in centers} == set(range(1, count + 1))
    assert all(row["attached"] == "0" and row["lod0"] == "1" and row["ground_lod"] == "0"
               and row["collision"] == "1" and 0 <= float(row["error_m"]) <= 0.03 for row in centers)
    with (directory / "stress-progress.csv").open() as file:
        progress = list(csv.DictReader(file))
    assert int(progress[-1]["full_ranges"]) == count
    with (directory / "stress-frames.csv").open() as file:
        frames = list(csv.DictReader(file))
    assert frames and all(int(row["moving"]) == int(row["invokers"]) ==
                          int(row["requested_lod0"]) == int(row["lod0_ready"]) == count for row in frames)
    with (directory / "stress-sources.csv").open() as file:
        sources = list(csv.DictReader(file))
    assert len(sources) == count and all(row["minimum_lod"] == "0" and float(row["route_phase"]) > 0
                                         for row in sources)
    for number in (8, 9, 12, 32, 64):
        if number <= count:
            assert (directory / f"fine-invoker-{number}.bmp").stat().st_size > 1000
    result = {"invokers": count, "cells_per_edge": int(summary["lod0_cells_per_edge"]),
              "spacing_m": float(summary["voxel_spacing_m"]), "attached": False,
              "actual_fine_meshes": len(centers), "full_ranges": count,
              "moving_ticks": 600, "min_moving_lod0_ready": count,
              "max_ground_error_m": max(float(row["error_m"]) for row in centers),
              "warmup_moving": summary.get("warmup_moving") == "1",
              "warmup_ms": float(summary["warmup_ms"]),
              "private_commit_mib": float(summary["private_commit_mib"])}
    (directory / "streaming-validation.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    print("Actual mesh, collision, complete ranges and simultaneous unattached movement passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--lod0-only", action="store_true", help="Only validate a bounded moving LOD0 observation")
    args = parser.parse_args()
    (validate_lod0 if args.lod0_only else validate)(args.directory)
