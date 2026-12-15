"""Load the Rajagiri campus buildings and ground into a standalone CARLA world."""

from collections import defaultdict
from dataclasses import dataclass
from math import ceil, degrees, floor, radians, atan2

from campus_buildings import BUILDINGS
from generate_campus import vector
from generate_satellite_campus import GROUND_BOUNDS, xy


CUBE = "/Engine/BasicShapes/Cube.Cube"
BUILDING_ASSETS = "/Game/Carla/Static/Building"
ROOF = BUILDING_ASSETS + "/Apartment03/SM_Ap_Roof.SM_Ap_Roof"
WINDOW = (BUILDING_ASSETS + "/01_Procedural_WindowModules/FixedModuleWindows/"
          "WindowOfficeStyle1_00.WindowOfficeStyle1_00")
GROUND_ROLE = "rajagiri_campus_ground"
GROUND_Z = -0.12
TILED_BUILDINGS = {"main_rset_building", "social_sciences", "mba_college",
                   "business_studies", "innovation_centre", "chavara_hall",
                   "social_sciences_north_wing", "west_courtyard_block"}


def hip_roof(grid, height, yaw, role):
    """Raise shared roof corners inward from every eave, including courtyard eaves."""
    cells = grid.cells
    vertices = {(i+di, j+dj) for i,j in cells for di,dj in ((0,0),(1,0),(0,1),(1,1))}
    interior = {v for v in vertices if all((v[0]-di,v[1]-dj) in cells
                for di,dj in ((0,0),(1,0),(0,1),(1,1)))}
    levels = dict.fromkeys(vertices, 0)
    while interior:
        for v in interior:
            levels[v] += 1
        interior = {(i,j) for i,j in interior if all((i+x,j+y) in interior
                    for x in (-1,0,1) for y in (-1,0,1))}
    for i,j in sorted(cells):
        corners = [levels[v] for v in ((i,j+1),(i+1,j+1),(i+1,j),(i,j))]
        low = min(corners)
        mask = sum((z-low) << k for k,z in enumerate(corners))
        path = f"/Game/RajagiriCampus/Tile{mask}/SM_Ap_Roof.SM_Ap_Roof"
        yield role, path, grid.point(i+0.5,j+0.5), height+low*0.3625*grid.step, grid.step/4, yaw


def entrance_gate(carla_map):
    # Road 3 has two adjacent lanes with a painted centreline. Suspend the
    # central bell over the centreline to keep both lanes' full width available.
    left, right = [carla_map.get_waypoint_xodr(3, lane, 1.0) for lane in (1,-1)]
    p, q = [wp.transform.location for wp in (left, right)]
    center = complex((p.x+q.x)/2, -(p.y+q.y)/2)
    axis = complex(p.x-q.x, q.y-p.y)
    axis /= abs(axis)
    if axis.real < 0:
        axis = -axis
    yaw = -degrees(atan2(axis.imag, axis.real))
    role = "rajagiri_entrance_gate"
    from rajagiri_gate import gate_faces
    for index in range(len(gate_faces())):
        yield role, f"/Game/RajagiriVisual/Gate{index}/SM_Ap_Roof.SM_Ap_Roof", center, 8, 1, yaw
    # Physical cores sit within the visible piers. The beam clears both lanes.
    for x in (-4.6,4.6):
        for k in range(5):
            yield role, CUBE, center+x*axis, .55+k*1.1, 1.1, yaw
    for k in range(-8,9):
        yield role, CUBE, center+k*.55*axis, 5.96, .55, yaw


def inside(point, polygon):
    crossings = 0
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if (a.imag > point.imag) != (b.imag > point.imag):
            x = a.real + (b.real - a.real) * (point.imag - a.imag) / (b.imag - a.imag)
            crossings += point.real < x
    return crossings % 2 == 1


def dot(a, b):
    return a.real * b.real + a.imag * b.imag


class RoadClearance:
    """Test oriented building tiles against short strips covering every driving lane."""

    def __init__(self, carla_map):
        self.bins = defaultdict(list)
        self.radius = 0
        for waypoint in carla_map.generate_waypoints(0.6):
            pose = waypoint.transform
            point = complex(pose.location.x, -pose.location.y)
            heading = vector(radians(-pose.rotation.yaw))
            half_width = waypoint.lane_width / 2 + 0.5
            self.radius = max(self.radius, half_width + 0.6)
            self.bins[floor(point.real / 8), floor(point.imag / 8)].append(
                (point, heading, half_width))

    def intersects(self, center, axis, side):
        # Separating axis test between an oriented square and each nearby lane strip.
        half = side / 2
        radius = self.radius + side * 0.71
        for x in range(floor((center.real-radius)/8), floor((center.real+radius)/8)+1):
            for y in range(floor((center.imag-radius)/8), floor((center.imag+radius)/8)+1):
                for point, forward, width in self.bins.get((x, y), ()):
                    delta = center - point
                    along = abs(dot(axis, forward))
                    across = abs(dot(axis, 1j * forward))
                    reach = half * (along + across)
                    if (abs(dot(delta, forward)) <= 0.63 + reach
                            and abs(dot(delta, 1j * forward)) <= width + reach
                            and abs(dot(delta, axis)) <= half + 0.63 * along + width * across
                            and abs(dot(delta, 1j * axis)) <= half + 0.63 * across + width * along):
                        return True
        return False


@dataclass
class Grid:
    origin: complex
    axis: complex
    step: float
    cells: set

    def point(self, i, j):
        # j increases to the right of the building axis in CARLA's world.
        return self.origin + self.axis * complex(i, -j) * self.step


def footprint(building, roads):
    outline = tuple(map(xy, building.outline))
    holes = [tuple(map(xy, hole)) for hole in building.holes]
    axis = vector(radians(-building.yaw))
    local = [point / axis for point in outline]
    xmin, xmax = min(p.real for p in local), max(p.real for p in local)
    ymin, ymax = min(p.imag for p in local), max(p.imag for p in local)
    step = building.step
    grid = Grid(axis * complex((xmin+xmax)/2, (ymin+ymax)/2), axis, step, set())
    ni, nj = ceil((xmax-xmin)/(2*step)), ceil((ymax-ymin)/(2*step))
    for i in range(-ni, ni+1):
        for j in range(-nj, nj+1):
            point = grid.point(i, j)
            if inside(point, outline) and not any(inside(point, hole) for hole in holes):
                if not roads.intersects(point, axis, step):
                    grid.cells.add((i, j))
    if not grid.cells:
        raise ValueError(f"No safe footprint for {building.name} on this road layout.")
    return grid


def tiled_squares(cells):
    """Pack adjacent footprint cells, keeping roof and collision actor counts down."""
    remaining = cells.copy()
    # Dynamic programming gives the largest filled square starting at any cell.
    sizes = {}
    for i, j in sorted(cells, reverse=True):
        sizes[i, j] = 1 + min(sizes.get((i+1, j), 0), sizes.get((i, j+1), 0),
                              sizes.get((i+1, j+1), 0))
    for width in range(max(sizes.values()), 0, -1):
        for i, j in sorted(remaining):
            if (i, j) not in remaining or sizes[i, j] < width:
                continue
            patch = {(x, y) for x in range(i, i+width) for y in range(j, j+width)}
            if patch <= remaining:
                remaining.difference_update(patch)
                yield i + (width-1)/2, j + (width-1)/2, width


def facade_runs(cells):
    """Merge adjacent exposed tile edges, including the edges around courtyards.

    A panel faces local +Y. Walk each edge with the exterior on the right.
    """
    edges = defaultdict(list)
    for i, j in cells:
        for (di, dj), angle, line, station in (
                ((0, 1), 0, j+0.5, i), ((-1, 0), 90, i-0.5, j),
                ((0, -1), 180, j-0.5, -i), ((1, 0), 270, i+0.5, -j)):
            if (i+di, j+dj) not in cells:
                edges[angle, line].append(station)
    for (angle, line), stations in sorted(edges.items()):
        stations.sort()
        start = previous = stations[0]
        for station in stations[1:] + [stations[-1]+2]:
            if station != previous+1:
                middle = (start+previous)/2
                i, j = {0: (middle, line), 90: (line, middle),
                        180: (-middle, line), 270: (line, -middle)}[angle]
                yield i, j, previous-start+1, angle
                start = station
            previous = station


def building_meshes(building, grid):
    role = "rajagiri_" + building.name
    roof_z = GROUND_Z + building.height
    for i, j, width in tiled_squares(grid.cells):
        center = grid.point(i, j)
        side = width * grid.step
        for level in range(ceil(building.height / side)):
            # The lowest cube may extend below grade. Every roof is at the design height.
            yield role, CUBE, center, roof_z - (level+0.5) * side, side, building.yaw
        # The stock 4 m square roof has its pivot at its positive X/Y corner.
        pivot = center + grid.axis * complex(0.5, -0.5) * side
        if building.name not in TILED_BUILDINGS:
            yield role + "_roof", ROOF, pivot, roof_z + 0.025, side/4, building.yaw

    if building.name in TILED_BUILDINGS:
        yield from hip_roof(grid, roof_z+0.05, building.yaw, role+"_roof")

    storeys = max(1, round(building.height / 3.65))
    floor_height = building.height/storeys
    for i, j, units, angle in facade_runs(grid.cells):
        length = units * grid.step
        if length < 2.8:
            continue
        bays = max(1, round(length/5))
        pitch = length / bays
        # The cooked window panel spans -5..0 m in local X and 0..3.5 m in Z.
        scale = min((pitch-0.35)/5, (floor_height-0.65)/3.5, 1.12)
        direction = vector(radians(-building.yaw-angle))
        center = grid.point(i, j) - 0.09j * direction
        for bay in range(bays):
            pivot = center + direction * ((bay+0.5)*pitch - length/2 + 2.5*scale)
            for floor_number in range(storeys):
                bottom = GROUND_Z + floor_number*floor_height + (floor_height-3.5*scale)/2
                yield role + "_windows", WINDOW, pivot, bottom, scale, building.yaw+angle


def add_scene(client, world):
    import carla

    existing = world.get_actors().filter("static.prop.mesh")
    if any(a.attributes.get("role_name", "").startswith("rajagiri_") for a in existing):
        raise RuntimeError("Rajagiri scene meshes already exist in this world.")
    west, east, south, north = GROUND_BOUNDS
    size = max(east-west, north-south) + 2
    meshes = [(GROUND_ROLE, CUBE, complex((west+east)/2, (south+north)/2),
               GROUND_Z-size/2, size, 0)]
    roads = RoadClearance(world.get_map())
    meshes.extend(entrance_gate(world.get_map()))
    for building in BUILDINGS:
        meshes.extend(building_meshes(building, footprint(building, roads)))
    from campus_planting import planting
    from campus_surfaces import ground_cover, park_buses
    from entrance_gardens import garden_meshes
    meshes.extend(garden_meshes(world.get_map()))
    meshes.extend(planting(roads))
    meshes.extend(ground_cover(roads))
    spawn_meshes(client, world, meshes)
    park_buses(world)
    print(f"Loaded {len(BUILDINGS)} building footprints, planting and solid ground "
          f"({len(meshes)} static meshes).", flush=True)


def spawn_meshes(client, world, meshes):
    import carla
    actor_ids = []
    bp = world.get_blueprint_library().find("static.prop.mesh")
    bp.set_attribute("mass", "0")
    try:
        for start in range(0, len(meshes), 200):
            commands = []
            for role, path, point, height, scale, yaw in meshes[start:start+200]:
                bp.set_attribute("mesh_path", path)
                bp.set_attribute("role_name", role)
                bp.set_attribute("scale", str(scale))
                pose = carla.Transform(carla.Location(point.real, -point.imag, height),
                                       carla.Rotation(yaw=yaw))
                commands.append(carla.command.SpawnActor(bp, pose))
            results = client.apply_batch_sync(commands, False)
            actor_ids.extend(r.actor_id for r in results if not r.error)
            errors = [r.error for r in results if r.error]
            if errors:
                raise RuntimeError(f"Could not load campus scenery: {errors[0]}")
        world.wait_for_tick(15)
    except Exception:
        client.apply_batch_sync([carla.command.DestroyActor(i) for i in actor_ids], False)
        raise


def check_scene(world):
    """Ray-test each building, campus ground, courtyards, and pavement near the edges."""
    import carla

    def surface(x, y):
        hit = world.ground_projection(carla.Location(x, y, 30), 35)
        if hit is None:
            raise RuntimeError(f"Missing collision near ({x:.1f}, {y:.1f}).")
        return hit.location.z

    west, east, south, north = GROUND_BOUNDS
    for x in range(west+12, east, 20):
        for y in range(south+12, north, 20):
            if surface(x, -y) < GROUND_Z-0.08:
                raise RuntimeError(f"Missing campus ground near ({x}, {y}).")
    bodies = defaultdict(list)
    for actor in world.get_actors().filter("static.prop.mesh"):
        bodies[actor.attributes.get("role_name")].append(actor)
    for building in BUILDINGS:
        blocks = bodies["rajagiri_" + building.name]
        if not blocks:
            raise RuntimeError(f"Missing exterior for {building.name}.")
        broadest = max(blocks, key=lambda a: float(a.attributes["scale"]))
        pos = broadest.get_location()
        roof_delta = surface(pos.x, pos.y) - (GROUND_Z+building.height)
        if not -0.12 <= roof_delta <= (10 if building.name in TILED_BUILDINGS else 0.12):
            raise RuntimeError(f"Unexpected roof elevation for {building.name}.")
        for hole in building.holes:
            center = sum(map(xy, hole)) / len(hole)
            if abs(surface(center.real, -center.imag)-GROUND_Z) > 0.15:
                raise RuntimeError(f"Blocked courtyard in {building.name}.")
    court, wall = xy((1337, 465)), xy((1300, 406))
    if not world.cast_ray(carla.Location(court.real, -court.imag, 3),
                          carla.Location(wall.real, -wall.imag, 3)):
        raise RuntimeError("The RSET courtyard wall has no collision.")
    waypoints = world.get_map().generate_waypoints(1.5)
    for wp in waypoints:
        pose = wp.transform
        right = pose.get_right_vector()
        for offset in (-0.48, 0, 0.48):
            p = pose.location + right*(offset * wp.lane_width)
            pavement = world.ground_projection(carla.Location(p.x,p.y,p.z+4.5), 5.0)
            if pavement is None or abs(pavement.location.z - p.z) > 0.18:
                raise RuntimeError(f"Blocked road {wp.road_id}, lane {wp.lane_id}, s={wp.s:.1f}.")
    print(f"Checked roofs on all {len(BUILDINGS)} footprints, open courtyards, campus ground "
          f"and {3 * len(waypoints)} pavement samples.", flush=True)

