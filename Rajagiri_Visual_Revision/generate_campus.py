"""Generate an approximate Rajagiri campus network in local east/north metres."""

import argparse
from dataclasses import dataclass, field
from math import atan2, cos, pi, radians, sin
from pathlib import Path
import xml.etree.ElementTree as ET


WIDTH = 3.25
MEDIAN_HALF = 1.15
DIVIDED_ROADS = (4, 5, 6, 7)
LOOPS = {
    "roundabout": (20, 21, 22, 23),
    "west": (12, 13),
    "southeast": (14, 15),
}


def element(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {
        key: format(value, ".12g") if isinstance(value, float) else str(value)
        for key, value in attrs.items()
    })


def unit(vector):
    return vector / abs(vector)


def vector(angle):
    return complex(cos(angle), sin(angle))


@dataclass(frozen=True)
class Pose:
    point: complex
    tangent: complex


@dataclass(frozen=True)
class Geometry:
    start: Pose
    end: Pose
    length: float
    kind: str
    attrs: dict = field(default_factory=dict)


def cubic(start, end, control=None):
    """Cubic Hermite curve with known position and heading at each seam."""
    delta = (end.point - start.point) / start.tangent
    chord = abs(delta)
    first, last = control or (chord / 3, chord / 3)
    b = 3 * first
    end_derivative = 3 * last * end.tangent / start.tangent
    c = 3 * delta - 2 * b - end_derivative
    d = -2 * delta + b + end_derivative
    if abs(c) + abs(d) < 1e-10:
        return Geometry(start, end, chord, "line")
    # Composite Simpson integration of the derivative's magnitude.
    length = 0.0
    for index in range(257):
        p = index / 256
        weight = 1 if index in (0, 256) else (4 if index % 2 else 2)
        length += weight * abs(b + (2 * c + 3 * d * p) * p)
    return Geometry(start, end, length / (3 * 256), "paramPoly3",
                    dict(aU=0, bU=b, cU=c.real, dU=d.real,
                         aV=0, bV=0, cV=c.imag, dV=d.imag, pRange="normalized"))


def spline(start, knots, end):
    points = [start.point, *knots, end.point]
    poses = [start]
    for previous, current, following in zip(points, points[1:], points[2:]):
        tangent = unit(unit(current - previous) + unit(following - current))
        poses.append(Pose(current, tangent))
    poses.append(end)
    return [cubic(a, b) for a, b in zip(poses, poses[1:])]


def ring_pose(angle, radius=22):
    radial = vector(angle)
    return Pose(radius * radial, -1j * radial)


def ring_arc(start, end, radius=22):
    return Geometry(ring_pose(start, radius), ring_pose(end, radius), radius * (start - end),
                    "arc", dict(curvature=-1 / radius))


def port(center, towards, setback):
    outward = unit(towards - center)
    return Pose(center + setback * outward, outward)


def reverse(pose):
    return Pose(pose.point, -pose.tangent)


def pair(xy):
    return complex(*xy)


@dataclass
class Road:
    id: int
    name: str
    geometry: list
    single_lane: int = 0
    lane_offset: float = 0
    junction: int = -1
    links: dict = field(default_factory=dict)
    lane_links: dict = field(default_factory=dict)
    width: float = WIDTH
    end_width: float | None = None
    campus_markings: bool = False

    def lane_pose(self, contact, lane_id):
        pose = self.geometry[0].start if contact == "start" else self.geometry[-1].end
        offset = self.lane_offset + lane_id * (self.width / 2)
        point = pose.point + 1j * pose.tangent * offset
        return Pose(point, pose.tangent if lane_id > 0 else -pose.tangent)

    def write(self, root):
        length = sum(piece.length for piece in self.geometry)
        road = element(root, "road", name=self.name, id=self.id, junction=self.junction,
                       rule="LHT", length=length)
        if self.links:
            links = element(road, "link")
            for role in ("predecessor", "successor"):
                if role in self.links:
                    element(links, role, **self.links[role])
        speed = element(road, "type", s=0, type="town")
        element(speed, "speed", max=20, unit="km/h")
        plan = element(road, "planView")
        s = 0.0
        for piece in self.geometry:
            pose = piece.start
            geometry = element(plan, "geometry", s=s, x=pose.point.real, y=pose.point.imag,
                               hdg=atan2(pose.tangent.imag, pose.tangent.real),
                               length=piece.length)
            element(geometry, piece.kind, **piece.attrs)
            s += piece.length
        lanes = element(road, "lanes")
        change = 0 if self.end_width is None else self.end_width - self.width
        width_c, width_d = 3 * change / length**2, -2 * change / length**3
        if self.lane_offset:
            element(lanes, "laneOffset", s=0, a=self.lane_offset, b=0,
                    c=-width_c / 2, d=-width_d / 2)
        section = element(lanes, "laneSection", s=0)
        for side, sign in (("left", 1), ("center", 0), ("right", -1)):
            if self.single_lane and sign not in (0, self.single_lane):
                continue
            group = element(section, side)
            if sign == 0:
                lane = element(group, "lane", id=0, type="none", level="false")
                if self.campus_markings and self.junction < 0:
                    self.mark(lane, "solid" if self.single_lane else "broken",
                              "yellow" if self.single_lane else "white")
                elif not self.single_lane:
                    self.mark(lane, "broken", "yellow")
                elif self.junction < 0:
                    self.mark(lane, "solid", "yellow" if self.id in DIVIDED_ROADS
                              or self.id - 30 in DIVIDED_ROADS else "white")
                continue
            lane = element(group, "lane", id=sign, type="driving", level="false")
            if self.lane_links:
                link = element(lane, "link")
                for role, target in self.lane_links.items():
                    element(link, role, id=target)
            element(lane, "width", sOffset=0, a=self.width, b=0, c=width_c, d=width_d)
            if self.junction < 0:
                self.mark(lane, "solid", "yellow" if self.campus_markings else "white")
            if self.campus_markings:
                element(lane, "material", sOffset=0, surface="asphalt", friction=1.0, roughness=0)

    @staticmethod
    def mark(lane, style, color):
        element(lane, "roadMark", sOffset=0, type=style, weight="standard",
                color=color, width=0.12, laneChange="none")


@dataclass(frozen=True)
class Arm:
    road: Road
    contact: str

    def lane(self, incoming):
        positive = incoming == (self.contact == "end")
        sign = 1 if positive else -1
        if self.road.single_lane and self.road.single_lane != sign:
            raise ValueError(f"Wrong-way movement on road {self.road.id}")
        return sign


class Campus:
    def __init__(self, median_widths=None, lane_widths=None, campus_markings=False):
        self.roads = {}
        self.junctions = {}
        self.carriageways = {}
        self.median_widths = ({road_id: MEDIAN_HALF for road_id in DIVIDED_ROADS}
                              if median_widths is None else median_widths)
        self.lane_widths = {} if lane_widths is None else lane_widths
        self.campus_markings = campus_markings

    def add(self, road):
        if road.id in self.roads:
            raise ValueError(f"Duplicate road ID {road.id}")
        self.roads[road.id] = road
        return road

    def corridor(self, road_id, name, start, knots, end):
        geometry = spline(start, list(map(pair, knots)), end)
        width = self.lane_widths.get(road_id, WIDTH)
        corridor = Road(road_id, name, geometry, width=width,
                        campus_markings=self.campus_markings)
        if road_id in self.median_widths:
            for sign, physical_id in ((1, road_id), (-1, road_id + 30)):
                self.carriageways[road_id, sign] = self.add(Road(
                    physical_id, f"{name} carriageway {'A' if sign > 0 else 'B'}",
                    geometry, single_lane=sign, lane_offset=sign * self.median_widths[road_id],
                    width=width, campus_markings=self.campus_markings))
            return corridor
        return self.add(corridor)

    def bind(self, junction, arm):
        role = "predecessor" if arm.contact == "start" else "successor"
        link = dict(elementType="junction", elementId=junction)
        if arm.road.links.setdefault(role, link) != link:
            raise ValueError(f"Road {arm.road.id} already linked at {arm.contact}")

    def movement(self, junction, name, incoming, outgoing, geometry=None, control=None):
        moves = self.junctions.setdefault(junction, (name, []))[1]
        from_lane, to_lane = incoming.lane(True), outgoing.lane(False)
        incoming = Arm(self.carriageways.get((incoming.road.id, from_lane), incoming.road),
                       incoming.contact)
        outgoing = Arm(self.carriageways.get((outgoing.road.id, to_lane), outgoing.road),
                       outgoing.contact)
        for arm in (incoming, outgoing):
            self.bind(junction, arm)
        start = incoming.road.lane_pose(incoming.contact, from_lane)
        end = outgoing.road.lane_pose(outgoing.contact, to_lane)
        # Junctions with more than ten movements use a separate ID range.
        index = len(moves)
        road_id = (100 + 10 * (junction - 1000) + index if index < 10
                   else 10000 + junction * 20 + index)
        road = self.add(Road(
            road_id, f"{incoming.road.name} to {outgoing.road.name}",
            geometry or [cubic(start, end, control)], single_lane=1,
            lane_offset=-incoming.road.width / 2, width=incoming.road.width,
            end_width=outgoing.road.width, campus_markings=self.campus_markings,
            junction=junction,
            links={
                "predecessor": dict(elementType="road", elementId=incoming.road.id,
                                    contactPoint=incoming.contact),
                "successor": dict(elementType="road", elementId=outgoing.road.id,
                                  contactPoint=outgoing.contact),
            },
            lane_links=dict(predecessor=from_lane, successor=to_lane),
        ))
        moves.append((incoming.road.id, road.id, from_lane))

    def tee(self, junction, name, *arms):
        for incoming in arms:
            for outgoing in arms:
                if incoming != outgoing:
                    self.movement(junction, name, incoming, outgoing)

    def xml(self):
        root = ET.Element("OpenDRIVE")
        element(root, "header", revMajor=1, revMinor=6, name="Rajagiri Campus",
                version="2.00", north=300, south=-310, east=240, west=-225,
                vendor="AVT")
        for road in sorted(self.roads.values(), key=lambda road: road.id):
            road.write(root)
        for junction_id, (name, moves) in self.junctions.items():
            junction = element(root, "junction", name=name, id=junction_id, type="default")
            for index, (incoming, connector, from_lane) in enumerate(moves):
                connection = element(junction, "connection", id=index, incomingRoad=incoming,
                                     connectingRoad=connector, contactPoint="start")
                element(connection, "laneLink", **{"from": from_lane, "to": 1})
        return root


def build_campus():
    campus = Campus()
    corridor = campus.corridor
    north, east, south, west = map(radians, (85, 20, -90, -165))
    n, e, s, w = (Pose(46 * vector(a), vector(a)) for a in (north, east, south, west))

    gate = 20 + 90j
    gate_nw = port(gate, -13 + 136j, 14)
    gate_ne = port(gate, 71 + 116j, 14)
    gate_s = port(gate, 10 + 59j, 14)
    boundary_nw = corridor(1, "Pappakudath Road northwest",
                            Pose(-76 + 275j, unit(23 - 69j)),
                            [(-53, 206), (-28, 162), (-13, 136)], reverse(gate_nw))
    boundary_ne = corridor(2, "Pappakudath Road northeast", gate_ne, [(67, 112)],
                            Pose(104 + 141j, unit(37 + 29j)))
    north_spoke = corridor(3, "Campus entry gate", n, [(10, 59)], reverse(gate_s))

    engineering = 111 + 48j
    engineering_w = port(engineering, 77 + 29j, 15)
    engineering_ne = port(engineering, 133 + 85j, 20)
    engineering_se = port(engineering, 146 + 38j, 20)
    east_spoke = corridor(4, "Divided engineering corridor", e, [(77, 29)],
                           reverse(engineering_w))
    rset = corridor(8, "RSET and Department of CSE", engineering_se, [(146, 38)],
                     Pose(191 + 28j, unit(45 - 10j)))
    football = corridor(9, "Amphitheater, parking and football ground", engineering_ne,
                         [(134, 87), (150, 115)], Pose(172 + 142j, unit(22 + 27j)))

    chavara = 48 - 173j
    chavara_w = port(chavara, 9 - 155j, 15)
    chavara_e = port(chavara, 96 - 176j, 15)
    chavara_s = port(chavara, 47 - 214j, 15)
    south_spoke = corridor(5, "Divided avenue past The Woods and Chavara Hall", s,
                            [(0, -111), (9, -155)], reverse(chavara_w))
    southeast = 162 - 218j
    se_n = port(southeast, 146 - 185j, 12)
    se_s = port(southeast, 143 - 260j, 12)
    se_out = corridor(14, "Innovation and Entrepreneurship to Auditorium",
                      chavara_e, [(101, -176), (146, -185)], reverse(se_n))
    se_back = corridor(15, "Auditorium south perimeter and Chavara return",
                       se_s, [(143, -260), (99, -274), (58, -250), (47, -214)],
                       reverse(chavara_s))

    spur = -81 - 24j
    spur_e = port(spur, -44 - 12j, 10)
    spur_w = port(spur, -133 - 43j, 18)
    spur_s = port(spur, -81 - 66j, 20)
    west_spoke = corridor(6, "Divided western corridor", w, [], reverse(spur_e))
    dead_end = corridor(10, "South-facing dead-end spur", spur_s, [], Pose(-81 - 66j, -1j))
    true_code = -130 - 44j
    true_e = port(true_code, spur, 13)
    true_n = port(true_code, -148 - 11j, 13)
    true_sw = port(true_code, -144 - 81j, 14)
    west_divided = corridor(7, "Divided approach to TRUE CODE", spur_w, [], reverse(true_e))
    west_perimeter = -188 - 73j
    perimeter_n = port(west_perimeter, -190 - 34j, 11)
    perimeter_s = port(west_perimeter, -186 - 104j, 11)
    west_out = corridor(12, "College of Social Sciences and water body",
                        true_n, [(-148, -11), (-176, -14), (-190, -34)],
                        reverse(perimeter_n))
    west_back = corridor(13, "MBA College and RCBS return", perimeter_s,
                         [(-186, -104), (-162, -112), (-150, -101), (-148, -82)],
                         reverse(true_sw))

    campus.tee(1004, "Pappakudath Road and campus entrance",
               Arm(boundary_nw, "end"), Arm(boundary_ne, "start"), Arm(north_spoke, "end"))
    campus.tee(1005, "Engineering corridor and football ground access",
               Arm(east_spoke, "end"), Arm(rset, "start"), Arm(football, "start"))
    campus.tee(1006, "Chavara Hall and southeast loop",
               Arm(south_spoke, "end"), Arm(se_out, "start"), Arm(se_back, "end"))
    campus.tee(1007, "Western corridor and south-facing spur",
               Arm(west_spoke, "end"), Arm(west_divided, "start"), Arm(dead_end, "start"))
    campus.tee(1008, "TRUE CODE split",
               Arm(west_divided, "end"), Arm(west_out, "start"), Arm(west_back, "end"))
    campus.tee(1009, "Auditorium perimeter bend", Arm(se_out, "end"), Arm(se_back, "start"))
    campus.tee(1010, "Water body perimeter bend", Arm(west_out, "end"), Arm(west_back, "start"))

    angles = [north, east, south, west, north - 2 * pi]
    aperture = radians(23)
    arcs = [campus.add(Road(20 + i, f"Clockwise roundabout sector {i + 1}",
                            [ring_arc(a - aperture, b + aperture)], single_lane=1,
                            lane_offset=-WIDTH / 2))
            for i, (a, b) in enumerate(zip(angles, angles[1:]))]
    for i, (direction, angle, spoke) in enumerate(zip(
            ("North", "East", "South", "West"), angles,
            (north_spoke, east_spoke, south_spoke, west_spoke))):
        junction = 1000 + i
        name = f"{direction} roundabout junction"
        upstream, downstream = Arm(arcs[i - 1], "end"), Arm(arcs[i], "start")
        approach = Arm(spoke, "start")
        campus.movement(junction, name, upstream, downstream,
                        geometry=[ring_arc(angle + aperture, angle - aperture)])
        campus.movement(junction, name, upstream, approach, control=(9, 12))
        campus.movement(junction, name, approach, downstream, control=(12, 9))
    return campus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", type=Path,
                        default=Path(__file__).with_name("rajagiri_campus_rebuilt.xodr"))
    parser.add_argument("--overwrite", action="store_true",
                        help="Replace the requested output file if it already exists.")
    args = parser.parse_args()
    campus = build_campus()
    root = campus.xml()
    ET.indent(root)
    with args.output.open("wb" if args.overwrite else "xb") as output:
        ET.ElementTree(root).write(output, encoding="utf-8", xml_declaration=True)
    print(f"Generated {len(campus.roads)} roads and {len(campus.junctions)} junctions: "
          f"{args.output}")


if __name__ == "__main__":
    main()
