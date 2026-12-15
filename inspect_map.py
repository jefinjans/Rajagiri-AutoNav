"""Capture rendered overhead views and probe the Rajagiri road surface in CARLA."""

import argparse
from collections import Counter
from math import ceil
from pathlib import Path
from queue import Queue, Empty

import carla

from validate_map import default_map_path, number, require, verify


def capture(world, path, height, x=0, y=0, pitch=-90, yaw=-90, matte=False):
    require(not path.exists(), f"Image already exists: {path}")
    camera = world.get_blueprint_library().find("sensor.camera.rgb")
    camera.set_attribute("image_size_x", "1400")
    camera.set_attribute("image_size_y", "1400")
    camera.set_attribute("fov", "90")
    camera.set_attribute("sensor_tick", "0.1")
    if matte:
        from road_markings import configure_driver_camera
        configure_driver_camera(camera)
    view = carla.Transform(carla.Location(x=x, y=y, z=height),
                           carla.Rotation(pitch=pitch, yaw=yaw))
    sensor = world.spawn_actor(camera, view)
    images = Queue()
    try:
        sensor.listen(images.put)
        images.get(timeout=20)
        images.get(timeout=20).save_to_disk(str(path))
    except Empty as error:
        raise RuntimeError("The simulator returned no camera frame. Rendering must be enabled.") from error
    finally:
        sensor.stop()
        sensor.destroy()


def probe_surface(world, carla_map, roads, edges):
    labels = Counter()
    misses = []
    for road_id, lane_id in sorted(edges):
        length = number(roads[road_id], "length")
        steps = max(1, ceil(length / 1.5))
        for step in range(steps + 1):
            s = 0.12 + (length - 0.24) * step / steps
            waypoint = carla_map.get_waypoint_xodr(road_id, lane_id, s)
            p = waypoint.transform.location
            hit = world.ground_projection(carla.Location(p.x, p.y, p.z + 2), 3)
            if hit is None or abs(hit.location.z - p.z) > 0.15:
                misses.append((road_id, lane_id, round(s, 2)))
            else:
                labels[str(hit.label)] += 1
    require(not misses, f"Missing or displaced surfaces at {len(misses)} probes: {misses[:12]}")
    print(f"{sum(labels.values())} lane-centre ground probes within 0.15 m of the waypoint. "
          f"CARLA surface labels: {dict(labels)}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=default_map_path())
    parser.add_argument("--port", type=int, default=2100)
    parser.add_argument("--output", type=Path, default=Path.cwd())
    parser.add_argument("--probe", action="store_true")
    args = parser.parse_args()
    roads, edges, _ = verify(args.map)
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(25)
    world = client.get_world()
    carla_map = world.get_map()
    require(carla_map.to_opendrive().strip() == args.map.read_text(encoding="utf-8").strip(),
            "Load the requested map before capturing diagnostic views.")
    capture(world, args.output / "rajagiri_carla_overview.png", 310)
    capture(world, args.output / "rajagiri_carla_roundabout.png", 65)
    if roads.get(31) is not None:
        from generate_satellite_campus import xy
        building = xy((1335, 470))
        capture(world, args.output / "rajagiri_carla_rset.png", 56,
                x=building.real, y=-building.imag + 38, pitch=-57)
    if args.probe:
        probe_surface(world, carla_map, roads, edges)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError) as error:
        raise SystemExit(f"Inspection failed: {error}") from error
