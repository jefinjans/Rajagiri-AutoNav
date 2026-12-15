"""Trace the supplied Rajagiri street map using local east/north metres."""

import argparse
from copy import deepcopy
from collections import defaultdict
from math import pi, radians
from pathlib import Path
import xml.etree.ElementTree as ET

from generate_campus import (
    Arm, Campus, Geometry, Pose, Road, WIDTH, port, reverse, ring_arc, unit, vector,
)


# Pixel reference from the north-up street map. Its 72 px scale bar denotes 20 m.
METRES_PER_PIXEL = 20 / 72
GROUND_BOUNDS = (-270, 270, -240, 150)
MEDIANS = {4: 0.65, 5: 1.7, 6: 2.5, 7: 2.7}
INNER_LANE_WIDTH = 3.55
WIDE_INNER_LANE_WIDTH = 5.0
INNER_ROADS = (8, 9, 10, 12, 13, 16, 17, 18, 19, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33)
TERMINALS = {(1, "start"), (2, "end"), (8, "end"), (9, "end"),
             (10, "end"), (11, "start"), (16, "end"), (17, "end"), (18, "end")}
# Traversal follows the indicated road order and lane signs. The engineering
# circuit passes both the roundabout and The Woods before returning along RSET.
LOOPS = {
    "central roundabout": ((20, 1), (21, 1), (22, 1), (23, 1)),
    "western loop counterclockwise": ((12, 1), (13, 1), (33, 1)),
    "western loop clockwise": ((33, -1), (13, -1), (12, -1)),
    "engineering perimeter": ((4, 1), (24, 1), (25, 1), (26, 1), (27, 1),
                              (28, 1), (32, 1), (29, 1), (35, -1), (22, 1), (23, 1), (20, 1)),
    "auditorium loop outbound": ((30, 1), (28, -1), (27, -1), (26, -1)),
    "auditorium loop return": ((26, 1), (27, 1), (28, 1), (30, -1)),
    "inner RSET loop outbound": ((27, 1), (31, 1)),
    "inner RSET loop return": ((31, -1), (27, -1)),
}
BUILDING_OUTLINE = (
    (1292, 310), (1357, 297), (1401, 346), (1387, 367), (1422, 405),
    (1452, 383), (1509, 448), (1478, 507), (1452, 496), (1405, 548),
    (1423, 563), (1350, 640), (1281, 587), (1301, 562), (1260, 525),
    (1229, 552), (1157, 486), (1181, 450), (1169, 440), (1201, 405),
    (1222, 418), (1276, 351), (1268, 337),
)
COURTYARDS = (
    ((1337, 411), (1392, 462), (1341, 522), (1283, 476)),
    ((1225, 448), (1248, 470), (1227, 497), (1202, 474)),
    ((1338, 543), (1358, 563), (1338, 591), (1311, 566)),
)


def xy(pixel):
    x, y = pixel
    return complex(x - 920, 309 - y) * METRES_PER_PIXEL


def turn_handles(start, end):
    """Pick tangent lengths that avoid pinching a tight turn at either seam."""
    delta = end.point - start.point
    chord = abs(delta)

    def maximum_curvature(first, last):
        b = start.tangent * (3 * first)
        tail = end.tangent * (3 * last)
        c = 3 * delta - 2 * b - tail
        d = -2 * delta + b + tail
        peak = 0
        for index in range(33):
            p = index / 32
            velocity = b + p * (2 * c + p * 3 * d)
            acceleration = 2 * c + p * 6 * d
            curvature = abs((velocity.conjugate() * acceleration).imag) / max(
                abs(velocity) ** 3, 1e-10)
            peak = max(curvature, peak)
        return peak

    default = chord / 3
    if maximum_curvature(default, default) <= 1 / 5:
        return default, default
    lengths = [chord * multiplier for multiplier in
               (0.12, 0.17, 0.22, 0.27, 1 / 3, 0.40, 0.48, 0.56, 0.65, 0.75)]
    return min(((a, b) for a in lengths for b in lengths),
               key=lambda handles: maximum_curvature(*handles))


def build_campus(paved=False, wide=False):
    lane_width = WIDE_INNER_LANE_WIDTH if wide else INNER_LANE_WIDTH
    widths = {road_id: lane_width for road_id in INNER_ROADS} if paved else {}
    campus = Campus(MEDIANS, widths, campus_markings=paved)
    arms = defaultdict(list)
    title = {
        1004: "Campus Entry Gate", 1005: "Football Ground branch",
        1006: "RSET parking access", 1007: "Engineering and Auditorium split",
        1008: "RSET Innovation lower junction", 1009: "Inner RSET loop split",
        1010: "Chavara Hall access near The Woods", 1011: "Chavara Hall turnaround",
        1012: "The Woods access spur", 1013: "TRUE CODE",
        1014: "MBA College access", 1015: "West divided road and RCBS spur",
        1016: "Auditorium west access", 1017: "MBA College return split",
    }
    angles = list(map(radians, (88.5, 5, -88, -175, -271.5)))
    radius = 18.3
    aperture = radians(24)
    spokes = {
        key: Pose(36.5 * vector(angle), vector(angle))
        for key, angle in zip((1000, 1001, 1002, 1003), angles)
    }
    nodes = {
        1004: ((924, 126), 10), 1005: ((1376, 256), 9),
        1006: ((1499, 367), 8), 1007: ((1443, 589), 8),
        1008: ((1357, 686), 9), 1009: ((1240, 641), 11),
        1010: ((935, 549), 12), 1011: ((951, 770), 0),
        1012: ((1073, 554), 7), 1013: ((552, 334), 12),
        1014: ((402, 493), 8), 1015: ((650, 343), 11),
        1016: ((1168, 585), 9), 1017: ((511, 408), 7),
    }
    arm_setbacks = {(1012, 17): 13, (1012, 32): 11, (1016, 30): 15}
    if wide:
        arm_setbacks.update({(1016, 28): 12, (1016, 30): 17,
                             (1013, 19): 9, (1015, 19): 8, (1017, 33): 5})

    def corridor(road_id, name, start_id, end_id, *pixels):
        points = list(map(xy, pixels))
        knots = points[:]

        def edge(node_id, toward, sequence, start):
            if node_id in spokes:
                return spokes[node_id] if start else reverse(spokes[node_id])
            if node_id is None:
                point = knots.pop(0 if start else -1)
                return Pose(point, unit(toward - point) * (1 if start else -1))
            center, setback = nodes[node_id]
            setback = arm_setbacks.get((node_id, road_id), setback)
            point = xy(center)
            candidate = next((p for p in sequence if abs(p - point) > setback + 3),
                             sequence[-1])
            while knots and abs(knots[0 if start else -1] - point) < setback + 3:
                knots.pop(0 if start else -1)
            pose = port(point, candidate, setback)
            return pose if start else reverse(pose)

        start = edge(start_id, points[1] if start_id is None else points[0],
                     points, True)
        end = edge(end_id, points[-2] if end_id is None else points[-1],
                   points[::-1], False)
        while knots and abs(knots[0] - start.point) < 3:
            knots.pop(0)
        while knots and abs(knots[-1] - end.point) < 3:
            knots.pop()
        road = campus.corridor(road_id, name, start,
                               [(p.real, p.imag) for p in knots], end)
        for key, contact in ((start_id, "start"), (end_id, "end")):
            if key is not None:
                arms[key].append(Arm(road, contact))
        return road

    corridor(1, "Pappakudath Road west", None, 1004,
             (25, 12), (100, 43), (230, 78), (415, 110), (566, 123), (756, 126))
    corridor(2, "Pappakudath Road east", 1004, None,
             (1070, 121), (1247, 103), (1360, 65), (1525, -9))
    corridor(3, "Campus entry gate", 1000, 1004, (925, 176))
    corridor(11, "Public road north of the entrance", None, 1004, (918, -52), (920, 24))
    corridor(4, "Divided engineering corridor", 1001, 1005,
             (1120, 291), (1245, 279), (1321, 256))
    corridor(9, "Amphitheatre and football ground access", 1005, None,
             (1426, 201), (1516, 181), (1561, 173))
    corridor(8, "RSET east car parking spur", 1006, None, (1534, 345), (1554, 332))
    corridor(24, "Engineering perimeter northeast curve", 1005, 1006,
             (1431, 294), (1466, 326))
    corridor(25, "Eastern side of main RSET building", 1006, 1007,
             (1526, 424), (1531, 464), (1514, 505), (1480, 549))
    corridor(26, "RSET south perimeter", 1007, 1008,
             (1413, 624), (1381, 661))
    corridor(27, "RSET courtyard return frontage", 1008, 1009,
             (1324, 677), (1284, 658))
    corridor(28, "RSET west frontage", 1009, 1016, (1202, 611))
    corridor(32, "The Woods to RSET access", 1016, 1012, (1131, 568))
    corridor(29, "The Woods cross-campus connector", 1012, 1010, (1064, 555), (1007, 552))
    corridor(17, "South-facing spur beside The Woods", 1012, None,
             (1078, 618), (1098, 666))
    corridor(30, "Auditorium outer loop", 1007, 1016,
             (1500, 641), (1546, 678), (1555, 709), (1503, 778),
             (1437, 853), (1382, 910), (1353, 929), (1296, 912),
             (1250, 868), (1211, 808), (1172, 718), (1150, 680))
    inner_knots = (
        ((1240, 702), (1253, 732), (1274, 754), (1312, 779), (1345, 781), (1366, 751))
        if wide else
        ((1237, 717), (1270, 751), (1312, 779), (1345, 781), (1366, 757), (1373, 733))
    )
    corridor(31, "Inner loop by RSET Innovation", 1009, 1008, *inner_knots)
    corridor(5, "Divided south avenue", 1002, 1010,
             (929, 471), (932, 503))
    lower = corridor(7, "Divided Chavara Hall approach", 1010, 1011,
                     (942, 633), (949, 722))

    corridor(6, "Divided western corridor", 1003, 1015,
             (755, 326), (709, 335))
    true_code_knots = ((601, 338.5),) if wide else ((609, 348), (591, 346))
    corridor(19, "TRUE CODE approach", 1015, 1013, *true_code_knots)
    corridor(10, "Straight south-facing RCBS spur", 1015, None,
             (658, 421), (682, 697))
    corridor(12, "Social Sciences and water body perimeter", 1013, 1014,
             (557, 262), (539, 234), (512, 214), (464, 201), (392, 198),
             (303, 207), (217, 211), (113, 208), (80, 234), (85, 285),
             (93, 356), (113, 417), (146, 464), (197, 482),
             (256, 482), (303, 471), (350, 469), (372, 476))
    return_knots = ((426, 449), (454, 430), (481, 419)) if wide else (
        (422, 450), (454, 430), (481, 419))
    corridor(13, "Western perimeter return from MBA College", 1014, 1017, *return_knots)
    corridor(33, "Western perimeter return to TRUE CODE", 1017, 1013, (532, 375))
    corridor(16, "MBA College southwest access", 1014, None,
             (408, 511), (420, 535))
    corridor(18, "TRUE CODE path toward MBA College", 1017, None,
             (527, 456), (520, 494), (503, 523), (477, 546))

    for junction in sorted(title):
        if junction == 1011:
            continue
        for incoming in arms[junction]:
            for outgoing in arms[junction]:
                if incoming == outgoing:
                    continue
                source_lane, target_lane = incoming.lane(True), outgoing.lane(False)
                source = campus.carriageways.get((incoming.road.id, source_lane), incoming.road)
                target = campus.carriageways.get((outgoing.road.id, target_lane), outgoing.road)
                control = turn_handles(source.lane_pose(incoming.contact, source_lane),
                                       target.lane_pose(outgoing.contact, target_lane))
                campus.movement(junction, title[junction], incoming, outgoing, control=control)

    exit_arm = arms[1011][0]
    incoming = campus.carriageways[lower.id, 1]
    outgoing = campus.carriageways[lower.id, -1]
    start, end = incoming.lane_pose("end", 1), outgoing.lane_pose("end", -1)
    turn_radius = abs(start.point - end.point) / 2
    turn = Geometry(start, end, pi * turn_radius, "arc", {"curvature": -1 / turn_radius})
    campus.movement(1011, title[1011], exit_arm, exit_arm, geometry=[turn])

    ring = [campus.add(Road(20 + i, f"Clockwise roundabout sector {i + 1}",
                           [ring_arc(a - aperture, b + aperture, radius)], single_lane=1,
                           lane_offset=-WIDTH / 2, campus_markings=paved))
            for i, (a, b) in enumerate(zip(angles, angles[1:]))]
    for index, direction in enumerate(("North", "East", "South", "West")):
        approach = arms[1000 + index][0]
        before, after = Arm(ring[index - 1], "end"), Arm(ring[index], "start")
        junction, name = 1000 + index, f"{direction} roundabout junction"
        angle = angles[index]
        campus.movement(junction, name, before, after,
                        geometry=[ring_arc(angle + aperture, angle - aperture, radius)])
        campus.movement(junction, name, before, approach, control=(7, 9))
        campus.movement(junction, name, approach, after, control=(9, 7))
    return campus


def add_inner_roundabout_lane(root):
    sectors = set(range(20,24))
    for road in root.findall("road"):
        rid = int(road.get("id"))
        junction = int(road.get("junction"))
        if rid not in sectors and junction not in range(1000,1004):
            continue
        left = road.find("./lanes/laneSection/left")
        lane = left.find("lane")
        for role in ("predecessor","successor"):
            endpoint = road.find(f"./link/{role}")
            if endpoint.get("elementType") == "road" and int(endpoint.get("elementId")) in sectors:
                lane.find(f"link/{role}").set("id","2")
        if rid not in sectors and road.find("./planView/geometry/arc") is None:
            continue
        offset = road.find("./lanes/laneOffset")
        offset.set("a",str(float(offset.get("a")) - WIDTH))
        inner = deepcopy(lane)
        for link in inner.findall("./link/*"):
            link.set("id","1")
        mark = inner.find("roadMark")
        if mark is None:
            Road.mark(inner,"broken","white")
            mark = inner.find("roadMark")
        mark.attrib.update(type="broken",color="white",laneChange="both")
        lane.set("id","2")
        left.insert(0,inner)
    for connection in root.findall("./junction/connection"):
        if int(connection.get("incomingRoad")) in sectors:
            link = connection.find("laneLink")
            link.set("from","2")
            if root.find(f"./road[@id='{connection.get('connectingRoad')}']//lane[@id='2']") is not None:
                link.set("to","2")
                ET.SubElement(connection,"laneLink",{"from":"1","to":"1"})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", type=Path)
    parser.add_argument("--overwrite", action="store_true")
    style = parser.add_mutually_exclusive_group()
    style.add_argument("--paved", action="store_true", help="Generate the first paved revision.")
    style.add_argument("--wide", action="store_true", help="Generate the wider matte-paint revision.")
    args = parser.parse_args()
    paved = args.paved or args.wide
    if args.output is None:
        if args.wide:
            name = "rajagiri_campus_wide.xodr"
        else:
            name = "rajagiri_campus_paved.xodr" if paved else "rajagiri_campus_satellite.xodr"
        args.output = Path(__file__).with_name(name)
    campus = build_campus(paved, args.wide)
    root = campus.xml()
    if args.wide:
        add_inner_roundabout_lane(root)
    root.find("header").attrib.update(
        name="Rajagiri Campus Satellite Reference",
        version="3.20" if args.wide else ("3.10" if paved else "3.00"),
        north="150", south="-240", east="270", west="-270")
    ET.indent(root)
    with args.output.open("wb" if args.overwrite else "xb") as output:
        ET.ElementTree(root).write(output, encoding="utf-8", xml_declaration=True)
    print(f"Generated {len(campus.roads)} roads and {len(campus.junctions)} junctions.")


if __name__ == "__main__":
    main()
