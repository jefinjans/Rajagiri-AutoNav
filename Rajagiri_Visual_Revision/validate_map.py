"""Validate the rebuilt Rajagiri OpenDRIVE file and optionally test it in CARLA."""

import argparse
from collections import defaultdict
from itertools import combinations
from math import atan2, ceil, degrees, isclose
from pathlib import Path
import xml.etree.ElementTree as ET

from generate_campus import DIVIDED_ROADS, LOOPS, MEDIAN_HALF, WIDTH, vector


TERMINALS = {(1, "start"), (2, "end"), (8, "end"), (9, "end"), (10, "end")}


def default_map_path():
    wide = Path(__file__).with_name("rajagiri_campus_wide.xodr")
    if wide.exists():
        return wide
    paved = Path(__file__).with_name("rajagiri_campus_paved.xodr")
    if paved.exists():
        return paved
    revised = Path(__file__).with_name("rajagiri_campus_satellite.xodr")
    return revised if revised.exists() else Path(__file__).with_name("rajagiri_campus_rebuilt.xodr")


def is_satellite_map(root):
    return root.find("header").get("name") == "Rajagiri Campus Satellite Reference"


def is_paved_map(root):
    return is_satellite_map(root) and root.find("header").get("version") in ("3.10", "3.20")


def is_wide_map(root):
    return is_satellite_map(root) and root.find("header").get("version") == "3.20"


def map_profile(root):
    if is_satellite_map(root):
        from generate_satellite_campus import LOOPS as routes, MEDIANS, TERMINALS as terminals
        if root.find("./road[@id='20']//lane[@id='2']") is not None:
            routes = {name:tuple((r,2 if 20 <= r <= 23 else l) for r,l in route)
                      for name,route in routes.items()}
            routes["inner roundabout"] = tuple((r,1) for r in range(20,24))
        return MEDIANS, terminals, routes
    medians = {road: MEDIAN_HALF for road in DIVIDED_ROADS}
    routes = {
        f"{name} {sign:+}": tuple((road, sign) for road in ids)
        for name, ids in LOOPS.items()
        for sign in ((1,) if name == "roundabout" else (1, -1))
    }
    return medians, TERMINALS, routes


def require(ok, message):
    if not ok:
        raise ValueError(message)


def number(node, key):
    return float(node.attrib[key])


def geometry_at(geometry, p):
    start = complex(number(geometry, "x"), number(geometry, "y"))
    tangent = vector(number(geometry, "hdg"))
    distance = p * number(geometry, "length")
    shape = geometry[0]
    if shape.tag == "line":
        return start + distance * tangent, tangent, 0.0
    if shape.tag == "arc":
        curvature = number(shape, "curvature")
        end = tangent * vector(distance * curvature)
        return start + (end - tangent) / (1j * curvature), end, curvature
    require(shape.tag == "paramPoly3" and shape.get("pRange") == "normalized",
            f"Unexpected geometry {shape.tag}")
    a, b, c, d = (complex(number(shape, key + "U"), number(shape, key + "V"))
                  for key in "abcd")
    value = a + p * (b + p * (c + p * d))
    derivative = b + p * (2 * c + p * 3 * d)
    second = 2 * c + 6 * p * d
    curvature = (derivative.conjugate() * second).imag / abs(derivative) ** 3
    return start + tangent * value, tangent * derivative / abs(derivative), curvature


def angle_between(a, b):
    rotation = a.conjugate() * b
    return abs(degrees(atan2(rotation.imag, rotation.real)))


def polynomial(node, s):
    a, b, c, d = (number(node, term) for term in "abcd")
    return a + s * (b + s * (c + s * d))


def lane_cross_section(road, s=0):
    offset = road.find("./lanes/laneOffset")
    center = polynomial(offset, s) if offset is not None else 0
    driving = {}
    for side, sign in (("left", 1), ("right", -1)):
        edge = center
        for lane in road.findall(f"./lanes/laneSection/{side}/lane"):
            lane_id = int(lane.get("id"))
            require(lane_id * sign > 0, f"Lane {lane_id} is on the wrong side")
            width = polynomial(lane.find("width"), s)
            require(width > 0, f"Lane {lane_id} has invalid width")
            if lane.get("type") == "driving":
                driving[lane_id] = (edge + sign * width / 2, width)
            edge += sign * width
    return driving


def lane_pose(road, lane_id, contact):
    geometry = road.findall("./planView/geometry")
    at_start = contact == "start"
    point, tangent, _ = geometry_at(geometry[0] if at_start else geometry[-1],
                                    0 if at_start else 1)
    s = 0 if at_start else number(road, "length")
    point += 1j * tangent * lane_cross_section(road, s)[lane_id][0]
    return point, tangent if lane_id > 0 else -tangent


def checked_seam(a, b, label):
    require(abs(a[0] - b[0]) < 0.002, f"{label}: lane gap {abs(a[0] - b[0]):.3f} m")
    require(angle_between(a[1], b[1]) < 0.02, f"{label}: lane heading mismatch")


def pavement_intersects(a, b):
    """Apply the separating-axis test to two sampled lane-surface quadrilaterals."""
    for polygon in (a, b):
        for start, end in zip(polygon, polygon[1:] + polygon[:1]):
            edge = end - start
            if abs(edge) < 1e-8:
                continue
            axis = 1j * edge.conjugate() / abs(edge)
            pa = [(point * axis).real for point in a]
            pb = [(point * axis).real for point in b]
            if min(max(pa), max(pb)) - max(min(pa), min(pb)) <= 0.12:
                return False
    return True


def check_clearance(roads):
    """Detect crossing lane surfaces outside the authored junctions."""
    cells = defaultdict(list)
    collisions = set()
    for road_id, road in roads.items():
        junction = int(road.get("junction"))
        previous = {}
        for geometry in road.findall("./planView/geometry"):
            length = number(geometry, "length")
            steps = ceil(length / 0.85)
            for index in range(steps + 1):
                point, tangent, _ = geometry_at(geometry, index / steps)
                s = number(geometry, "s") + length * index / steps
                for lane_id, (offset, width) in lane_cross_section(road, s).items():
                    half = width / 2
                    left = point + 1j * tangent * (offset + half)
                    right = point + 1j * tangent * (offset - half)
                    old = previous.get(lane_id)
                    previous[lane_id] = (left, right)
                    if old is None or max(abs(left - old[0]), abs(right - old[1])) < 1e-6:
                        continue
                    surface = (old[0], old[1], right, left)
                    xs = [p.real for p in surface]
                    ys = [p.imag for p in surface]
                    for i in range(int(min(xs) // 4), int(max(xs) // 4) + 1):
                        for j in range(int(min(ys) // 4), int(max(ys) // 4) + 1):
                            cell = cells[i, j]
                            for other_id, other_junction, other in cell:
                                pair = tuple(sorted((road_id, other_id)))
                                if (other_id != road_id
                                        and (junction < 0 or other_junction != junction)
                                        and pair not in collisions
                                        and pavement_intersects(surface, other)):
                                    collisions.add(pair)
                            cell.append((road_id, junction, surface))
    return collisions


def verify(path):
    root = ET.parse(path).getroot()
    require(root.tag == "OpenDRIVE" and root.find("header") is not None,
            "Missing OpenDRIVE root or header")
    medians, expected_terminals, loop_specs = map_profile(root)
    paved = is_paved_map(root)
    roads = {int(road.get("id")): road for road in root.findall("road")}
    junctions = {int(j.get("id")): j for j in root.findall("junction")}
    require(roads and junctions and len(roads) == len(root.findall("road"))
            and len(junctions) == len(root.findall("junction"))
            and not roads.keys() & junctions.keys(), "Missing or duplicate IDs")
    lanes = {key: lane_cross_section(road) for key, road in roads.items()}
    if paved:
        from generate_satellite_campus import INNER_LANE_WIDTH, INNER_ROADS, WIDE_INNER_LANE_WIDTH
        target_width = WIDE_INNER_LANE_WIDTH if is_wide_map(root) else INNER_LANE_WIDTH
        for road_id in INNER_ROADS:
            require({width for _, width in lanes[road_id].values()} == {target_width},
                    f"Wrong paved width on inner road {road_id}")
    terminals, connectors = set(), set()
    edges = {(road, lane): set() for road, group in lanes.items() for lane in group}
    minimum_radius = (float("inf"), None)
    for road_id, road in roads.items():
        require(road.get("rule") == "LHT", f"Road {road_id} uses the wrong traffic rule")
        require(len(road.findall("./lanes/laneSection")) == 1 and lanes[road_id],
                f"Unexpected lane sections on {road_id}")
        lane_ids = [lane.get("id") for lane in road.findall("./lanes/laneSection/*/lane")]
        require(len(lane_ids) == len(set(lane_ids)), f"Duplicate lane ID on {road_id}")
        if road_id in medians:
            offset = medians[road_id] + WIDTH / 2
            require(lanes[road_id] == {1: (offset, WIDTH)}
                    and lanes.get(road_id + 30)
                    == {-1: (-offset, WIDTH)}
                    and ET.tostring(road.find("planView"))
                    == ET.tostring(roads[road_id + 30].find("planView")),
                    f"Road {road_id} lost its divided carriageways or median gap")
        if paved:
            for lane in road.findall("./lanes/laneSection/*/lane[@type='driving']"):
                require(lane.find("material[@surface='asphalt']") is not None,
                        f"Missing asphalt surface on road {road_id}")
                if int(road.get("junction")) < 0 and not (2 in lanes[road_id] and lane.get("id")=="1"):
                    require(lane.find("roadMark[@type='solid'][@color='yellow']") is not None,
                            f"Missing yellow edge line on road {road_id}")
            if -1 in lanes[road_id] and 1 in lanes[road_id]:
                require(road.find("./lanes/laneSection/center/lane/"
                                  "roadMark[@type='broken'][@color='white']") is not None,
                        f"Missing white centre line on road {road_id}")
        chain = road.findall("./planView/geometry")
        length = 0.0
        last = None
        require(chain, f"No geometry on road {road_id}")
        for geometry in chain:
            require(isclose(number(geometry, "s"), length, abs_tol=1e-6)
                    and number(geometry, "length") > 0, f"Geometry chainage on {road_id}")
            start = geometry_at(geometry, 0)
            if last:
                checked_seam(last, start, f"Road {road_id} geometry")
            last = geometry_at(geometry, 1)
            length += number(geometry, "length")
            for index in range(101):
                curvature = geometry_at(geometry, index / 100)[2]
                if abs(curvature) > 1e-10:
                    radius = 1 / abs(curvature)
                    if radius < minimum_radius[0]:
                        minimum_radius = (radius, road_id)
                    s = number(geometry, "s") + number(geometry, "length") * index / 100
                    section = lane_cross_section(road, s)
                    require(radius > max(abs(o) + w / 2 for o, w in section.values()),
                            f"Lane envelope folds on road {road_id} (radius {radius:.2f} m)")
        require(isclose(length, number(road, "length"), abs_tol=1e-6),
                f"Road {road_id} length disagrees with geometry")
        junction_id = int(road.get("junction"))
        if junction_id >= 0:
            require(junction_id in junctions, f"Unresolved junction {junction_id}")
            connectors.add(road_id)
        for contact, role in (("start", "predecessor"), ("end", "successor")):
            link = road.find(f"./link/{role}")
            if link is None:
                terminals.add((road_id, contact))
                continue
            target = int(link.get("elementId"))
            if junction_id >= 0:
                require(link.get("elementType") == "road" and target in roads,
                        f"Invalid connector endpoint on {road_id}")
            else:
                require(link.get("elementType") == "junction" and target in junctions,
                        f"Invalid junction link on {road_id}")

    seen = set()
    for junction_id, junction in junctions.items():
        moves = junction.findall("connection")
        require(moves and len({move.get("id") for move in moves}) == len(moves),
                f"Missing or duplicate connection in junction {junction_id}")
        for move in moves:
            connector = int(move.get("connectingRoad"))
            require(connector in connectors and connector not in seen and
                    int(roads[connector].get("junction")) == junction_id and
                    move.get("contactPoint") == "start" and set(lanes[connector]) == {int(link.get("to")) for link in move.findall("laneLink")},
                    f"Invalid connecting road {connector}")
            seen.add(connector)
            road = roads[connector]
            from_road = int(move.get("incomingRoad"))
            for lane_link in move.findall("laneLink"):
                travel_lane = int(lane_link.get("to"))
                from_lane = int(lane_link.get("from"))
                for role, incoming in (("predecessor", True), ("successor", False)):
                    link = road.find(f"./link/{role}")
                    adjacent = int(link.get("elementId"))
                    contact = link.get("contactPoint")
                    lane = int(road.find(f".//lane[@id='{travel_lane}']/link/{role}").get("id"))
                    if incoming:
                        require((adjacent, lane) == (from_road, from_lane),
                                f"Incoming road/lane mismatch on {connector}")
                    require(contact in ("start", "end") and lane in lanes[adjacent]
                            and (lane > 0) == (incoming == (contact == "end")),
                            f"Incorrect driving direction on {connector}")
                    opposite = "predecessor" if contact == "start" else "successor"
                    backlink = roads[adjacent].find(f"./link/{opposite}")
                    require(backlink is not None and backlink.get("elementId") == str(junction_id),
                            f"Missing junction reference on approach {adjacent}")
                    seam = "start" if incoming else "end"
                    checked_seam(lane_pose(roads[adjacent], lane, contact),
                                 lane_pose(road, travel_lane, seam), f"Connector {connector}")
                    if paved:
                        adjacent_s = 0 if contact == "start" else number(roads[adjacent], "length")
                        connector_s = 0 if incoming else number(road, "length")
                        require(isclose(lane_cross_section(roads[adjacent], adjacent_s)[lane][1],
                                        lane_cross_section(road, connector_s)[travel_lane][1], abs_tol=1e-6),
                                f"Lane width jump on connector {connector}")
                    if incoming:
                        edges[adjacent, lane].add((connector, travel_lane))
                    else:
                        edges[connector, travel_lane].add((adjacent, lane))
    require(seen == connectors, "A connecting road is missing its junction connection")
    require(terminals == expected_terminals,
            f"Unexpected terminal contacts: {terminals ^ expected_terminals}")
    starts = {(r, l) for r, contact in terminals for l in lanes[r] if (l > 0) == (contact == "start")}
    ends = {(r, l) for r, contact in terminals for l in lanes[r] if (l > 0) == (contact == "end")}
    incoming_keys = set().union(*edges.values())
    require(set(edges) - incoming_keys == starts, "Unintended lane source")
    require({key for key, targets in edges.items() if not targets} == ends,
            "Unintended lane dead end")
    def reachable(start):
        reached, pending = set(), [start]
        while pending:
            node = pending.pop()
            if node not in reached:
                reached.add(node)
                pending.extend(edges[node])
                if 20 <= node[0] <= 23 and 2 in lanes[node[0]]:
                    pending.append((node[0],3-node[1]))
        return reached

    all_reached = set()
    for start in starts:
        reached = reachable(start)
        all_reached.update(reached)
        require(ends <= reached, f"Campus exits unreachable from {start}: {ends - reached}")
    require(all_reached == edges.keys(), f"Unreachable lanes: {edges.keys() - all_reached}")
    for key in edges:
        require(reachable(key) & ends, f"No path to a campus exit from {key}")
    routes = {}
    for name, lanes_in_loop in loop_specs.items():
        route = []
        for source, destination in zip(lanes_in_loop, lanes_in_loop[1:] + lanes_in_loop[:1]):
            choices = [key for key in edges[source] if destination in edges[key]]
            require(len(choices) == 1, f"Missing {name} loop movement {source} -> {destination}")
            route.extend((source, choices[0]))
        routes[name] = route
    print(f"Validated {len(roads)} roads, {len(junctions)} junctions, {len(connectors)} "
          f"movements and {len(routes)} directed loops. Minimum reference radius "
          f"{minimum_radius[0]:.2f} m on road {minimum_radius[1]}.")
    # Adjacent tapered lanes meet at their designed seams. Look for conflicts
    # between surfaces without a direct lane connection.
    adjacent = {tuple(sorted((a[0], b[0]))) for a, targets in edges.items() for b in targets}
    unexpected = check_clearance(roads) - adjacent
    require(not unexpected, f"Possible out-of-junction pavement overlap: {sorted(unexpected)}")
    return roads, edges, routes


def carla_waypoints(carla_map, roads, edges, routes):
    def waypoint(key, s):
        result = carla_map.get_waypoint_xodr(*key, s)
        require(result is not None and (result.road_id, result.lane_id) == key,
                f"CARLA missing waypoint {key} at {s:.2f} m")
        return result

    for key, expected in edges.items():
        length = number(roads[key[0]], "length")
        middle = waypoint(key, length / 2)
        step, = middle.next(0.25)
        require((step.s > middle.s) == (key[1] > 0), f"CARLA reversed lane {key}")
        finish = waypoint(key, length - 0.25 if key[1] > 0 else 0.25)
        actual = {(wp.road_id, wp.lane_id): wp for wp in finish.next(0.5)}
        require(actual.keys() == expected, f"CARLA successors for {key}: {actual.keys()} != {expected}")
        for following in actual.values():
            a, b = finish.transform, following.transform
            require(a.location.distance(b.location) < 0.75, f"CARLA waypoint gap at {key}")
            angle = abs((a.rotation.yaw - b.rotation.yaw + 180) % 360 - 180)
            require(angle < 15, f"CARLA waypoint yaw jump at {key}: {angle:.1f} degrees")

    for name, route in routes.items():
        start = route[0]
        wp = waypoint(start, number(roads[start[0]], "length") / 2)
        start_s = wp.s
        cursor = 0
        for _ in range(2500):
            options = {(item.road_id, item.lane_id): item for item in wp.next(1)}
            following = route[(cursor + 1) % len(route)]
            if following in options:
                wp = options[following]
                cursor += 1
            else:
                require(route[cursor % len(route)] in options, f"CARLA lost {name} route")
                wp = options[route[cursor % len(route)]]
            if cursor == len(route) and (wp.s >= start_s if start[1] > 0 else wp.s <= start_s):
                break
        else:
            raise ValueError(f"CARLA did not finish {name}")
        print(f"CARLA waypoint traversal completed: {name}")
    print(f"CARLA agreed with all {len(edges)} driving-lane successor sets.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", nargs="?", type=Path, default=default_map_path())
    parser.add_argument("--carla", action="store_true", help="Test the Python API's local map parser.")
    parser.add_argument("--server", action="store_true",
                        help="Load and test the map on a running CARLA server. Replaces its world.")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    roads, edges, routes = verify(args.map)
    if args.carla or args.server:
        import carla

        xodr = args.map.read_text(encoding="utf-8")
        if args.carla:
            carla_waypoints(carla.Map(args.map.stem, xodr), roads, edges, routes)
        if args.server:
            client = carla.Client("127.0.0.1", args.port)
            client.set_timeout(90)
            print(f"CARLA client {client.get_client_version()}, server {client.get_server_version()}")
            params = carla.OpendriveGenerationParameters(
                vertex_distance=0.5, max_road_length=50.0, wall_height=0.0,
                additional_width=0.0, smooth_junctions=True, enable_mesh_visibility=True)
            world = client.generate_opendrive_world(xodr, params)
            carla_waypoints(world.get_map(), roads, edges, routes)
            root = ET.fromstring(xodr)
            if is_satellite_map(root):
                from campus_scene import add_scene, check_scene
                add_scene(client, world)
                check_scene(world)
            if is_paved_map(root):
                from road_markings import paint_road_markings
                paint_road_markings(world, root)
            spectator = world.get_spectator()
            spectator.set_transform(carla.Transform(carla.Location(z=260),
                                                    carla.Rotation(pitch=-90)))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError, ET.ParseError) as error:
        raise SystemExit(f"Validation failed: {error}") from error
