"""Render the paved OpenDRIVE markings in CARLA 0.9.16 standalone worlds."""

from math import ceil

from validate_map import geometry_at, is_wide_map, number, polynomial


def configure_driver_camera(blueprint):
    for name in ("bloom_intensity", "lens_flare_intensity"):
        if blueprint.has_attribute(name):
            blueprint.set_attribute(name, "0.0")


def road_lines(road):
    """Yield each marked line as sampled east/north positions and paint metadata."""
    is_junction = int(road.get("junction")) != -1
    offset = road.find("./lanes/laneOffset")
    left = road.find("./lanes/laneSection/left/lane")
    right = road.find("./lanes/laneSection/right/lane")
    center = road.find("./lanes/laneSection/center/lane")
    marks = []
    for lane, side in ((left, 1), (right, -1), (center, 0)):
        mark = lane.find("roadMark") if lane is not None else None
        if mark is not None:
            marks.append((side, lane.find("width"), number(mark, "width"),
                          mark.get("color"), mark.get("type") == "broken"))
    outer = road.find("./lanes/laneSection/left/lane[@id='2']")
    if outer is not None and not is_junction:
        marks.append((2, outer.find("width"), .12, "yellow", False))
    geometries = road.findall("./planView/geometry")
    if is_junction and len(geometries) == 1 and geometries[0].find("arc") is not None:
        # Inside edge of the clockwise circle and the Chavara Hall turnaround.
        # The outside edge is open at the entry / exit transitions.
        marks.append((0, None, 0.12, "yellow", False))
        if int(road.get("junction")) == 1011:
            marks.append((1, left.find("width"), 0.12, "yellow", False))
    if not marks:
        return

    for geometry in geometries:
        length = number(geometry, "length")
        station = number(geometry, "s")
        linear = geometry.find("line") is not None
        for side, lane_width, thickness, color, broken in marks:
            begin, end = station, station + length
            spans = [(begin, end)]
            if broken:
                spans = [(max(begin, dash), min(end, dash + 2.6))
                         for index in range(int(begin // 6), ceil(end / 6))
                         if (dash := 6 * index) + 2.6 > begin]
            for start, stop in spans:
                if stop - start < 0.001:
                    continue
                steps = 1 if linear else ceil((stop - start) / 0.8)
                vertices = []
                for i in range(steps + 1):
                    s = start + (stop - start) * i / steps
                    point, tangent, _ = geometry_at(geometry, (s - station) / length)
                    lateral = polynomial(offset, s) if offset is not None else 0
                    if lane_width is not None:
                        lateral += side * (polynomial(lane_width, s) - 0.14)
                    elif left is None or right is None:
                        lateral += 0.14 if left is not None else -0.14
                    vertices.append(point + 1j * tangent * lateral)
                yield color, thickness, vertices


def paint_road_markings(world, root):
    """Draw paint just above the collision mesh without adding collision objects."""
    import carla

    if is_wide_map(root):
        colors = {"white": carla.Color(200, 201, 196), "yellow": carla.Color(157, 108, 14)}
        weather = carla.WeatherParameters.ClearNoon
        weather.sun_altitude_angle = 38.0
        weather.sun_azimuth_angle = 125
        world.set_weather(weather)
    else:
        colors = {"white": carla.Color(247, 247, 242), "yellow": carla.Color(252, 210, 39)}
    strokes = 0
    for road in root.findall("road"):
        if int(road.get("id")) in (3,4,34,20,21,22,23) or 1000 <= int(road.get("junction")) <= 1003:
            continue
        for color, thickness, vertices in road_lines(road):
            points = [carla.Location(pos.real, -pos.imag, 0.033) for pos in vertices]
            for start, end in zip(points, points[1:]):
                world.debug.draw_line(start, end, thickness, colors[color], life_time=0)
                strokes += 1
    print(f"Rendered {strokes} yellow-edge and white-centre paint segments.", flush=True)



