"""Drive the rebuilt Rajagiri map at low speed on a dedicated CARLA test server."""

import argparse
from math import atan2, ceil, degrees
from pathlib import Path

import carla

from validate_map import default_map_path, number, require, verify


def route_points(carla_map, roads, route, approach=None):
    points = []
    for index, (road, lane) in enumerate(route):
        length = number(roads[road], "length")
        first, last = 0.08, length - 0.08
        if lane < 0:
            first, last = last, first
        if approach is not None:
            if index == 0:
                first = last - (1 if lane > 0 else -1) * min(approach, length / 2)
            elif index == len(route) - 1:
                last = first + (1 if lane > 0 else -1) * min(approach, length / 2)
        steps = max(1, ceil(abs(last - first) / 0.35))
        for step in range(steps + 1):
            s = first + (last - first) * step / steps
            wp = carla_map.get_waypoint_xodr(road, lane, s)
            require(wp is not None, f"Missing waypoint {road}/{lane} at {s:.2f} m")
            points.append(wp.transform)
    return points


def clamp(value, low, high):
    return min(high, max(low, value))


def drive(world, blueprint, points, name, lap):
    start = points[0]
    spawn = carla.Transform(start.location + carla.Location(z=0.35), start.rotation)
    actor = world.try_spawn_actor(blueprint, spawn)
    require(actor is not None, f"{name}: vehicle spawn blocked")
    locations = [point.location for point in points]
    cursor = 0
    worst_error = 0.0
    speed_limit = 3.6 if lap else 2.7
    distance = sum(a.distance(b) for a, b in zip(locations, locations[1:]))
    try:
        actor.apply_control(carla.VehicleControl(brake=1.0))
        for _ in range(12):
            world.tick()
        for tick in range(200 + ceil(distance / 1.5 / 0.05)):
            pose = actor.get_transform()
            position = pose.location
            flat = carla.Location(position.x, position.y, 0)
            window = range(max(0, cursor - 2), min(len(points), cursor + 14))
            cursor = max(cursor, min(window, key=lambda i: flat.distance(locations[i])))
            error = flat.distance(locations[cursor])
            worst_error = max(worst_error, error)
            require(error < 1.5 and -0.6 < position.z < 2.0,
                    f"{name}: left the road near route sample {cursor}, "
                    f"error {error:.2f} m, elevation {position.z:.2f} m")
            if cursor >= len(points) - 3 and flat.distance(locations[-1]) < 0.8:
                return distance, worst_error, tick * 0.05
            target = min(cursor + 1, len(points) - 1)
            while target < len(points) - 1 and flat.distance(locations[target]) < 3.0:
                target += 1
            delta = locations[target] - flat
            heading = degrees(atan2(delta.y, delta.x))
            turn = (heading - pose.rotation.yaw + 180) % 360 - 180
            steer = clamp(turn / 36, -0.8, 0.8)
            target_speed = speed_limit - 1.0 * abs(steer)
            speed = actor.get_velocity().length()
            throttle = clamp(0.10 + 0.24 * (target_speed - speed), 0, 0.42)
            brake = clamp((speed - target_speed - 0.15) * 0.3, 0, 0.5)
            actor.apply_control(carla.VehicleControl(throttle=throttle, steer=steer, brake=brake))
            world.tick()
        raise ValueError(f"{name}: timed out at sample {cursor}/{len(points)}")
    finally:
        if actor.is_alive:
            actor.destroy()
        world.tick()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=default_map_path())
    parser.add_argument("--port", type=int, default=2100)
    parser.add_argument("--all-movements", action="store_true")
    parser.add_argument("--off-road", action="store_true",
                        help="Also drive from open campus ground onto the western access spur.")
    args = parser.parse_args()
    roads, edges, loops = verify(args.map)
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(45)
    world = client.get_world()
    carla_map = world.get_map()
    require(carla_map.to_opendrive().strip() == args.map.read_text(encoding="utf-8").strip(),
            "The dedicated server has a different map. Load it with validate_map.py --server.")
    library = world.get_blueprint_library()
    dodge = library.filter("vehicle.dodge.charger_2020")
    blueprint = dodge[0] if dodge else library.find("vehicle.tesla.model3")
    print(f"Physics test vehicle: {blueprint.id}", flush=True)
    old_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    settings.no_rendering_mode = True
    tests = [(name, route + [route[0]], True) for name, route in loops.items()]
    if args.all_movements:
        for source, targets in sorted(edges.items()):
            if int(roads[source[0]].get("junction")) >= 0:
                continue
            for connector in sorted(targets):
                destination, = edges[connector]
                tests.append((f"junction movement {connector[0]}",
                              [source, connector, destination], False))
    failures = []
    try:
        world.apply_settings(settings)
        for name, route, lap in tests:
            if lap:
                points = route_points(carla_map, roads, route[:-1])
                tail = route_points(carla_map, roads, route[:1])
                middle = len(tail) // 2
                points = points[middle:] + tail[:middle + 1]
            else:
                points = route_points(carla_map, roads, route, approach=12.0)
            try:
                distance, error, duration = drive(world, blueprint, points, name, lap)
                print(f"PASS {name}: {distance:.0f} m, {error:.2f} m max path error, "
                      f"{duration:.1f} simulated seconds", flush=True)
            except ValueError as error:
                failures.append(name)
                print(f"FAIL {error}", flush=True)
        if args.off_road:
            # Cross the open ground at right angles to the straight RCBS spur.
            # Aim beyond the pavement so the car must use ground on both sides.
            s = number(roads[10], "length") * 0.72
            waypoint = carla_map.get_waypoint_xodr(10, 1, s)
            pose = waypoint.transform
            right = pose.get_right_vector()
            heading = carla.Rotation(yaw=pose.rotation.yaw + 90)
            points = [
                carla.Transform(pose.location + carla.Location(
                    x=right.x * (i / 4 - 15), y=right.y * (i / 4 - 15)), heading)
                for i in range(121)
            ]
            distance, error, duration = drive(world, blueprint, points, "off-road crossing", False)
            print(f"PASS off-road crossing: {distance:.0f} m, {error:.2f} m max path error, "
                  f"{duration:.1f} simulated seconds", flush=True)
    finally:
        world.apply_settings(old_settings)
    require(not failures, f"{len(failures)} physics tests failed: {', '.join(failures)}")
    print(f"Completed all {len(tests) + int(args.off_road)} vehicle tests.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError) as error:
        raise SystemExit(f"Navigation test failed: {error}") from error
