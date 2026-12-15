"""Ground-cover overlays and the parked buses at the engineering bus bay."""

from math import radians

from campus_scene import GROUND_Z, inside
from generate_campus import vector
from generate_satellite_campus import xy


BUS_BAY = tuple(map(xy, ((1553,497),(1696,472),(1735,591),(1640,612),
                        (1577,637),(1505,594),(1523,558))))
CAMPUS_LAWN = tuple(map(xy, ((40,169),(102,103),(479,110),(932,123),
                            (1374,91),(1630,54),(1830,126),(1820,748),
                            (1665,900),(1420,948),(945,948),(640,871),
                            (510,806),(322,651),(96,473))))


def ground_cover(roads):
    def tile(surface, center, side, height, yaw=0):
        axis = vector(radians(-yaw))
        pivot = center + axis * complex(.5,-.5)*side
        path = f"/Game/RajagiriCampus/{surface}/SM_Ap_Roof.SM_Ap_Roof"
        return ("rajagiri_ground_"+surface.lower(),path,pivot,height,side/4,yaw)

    # Grass is a flat finish just above the existing solid ground. It lies
    # below the asphalt and leaves the original ground collision in place.
    for x in range(-244,253,8):
        for y in range(-176,65,8):
            p = complex(x,y)
            if inside(p,CAMPUS_LAWN):
                yield tile("SodGras",p,8,GROUND_Z+.007)

    axis = vector(radians(13))
    origin = xy((1616,557))
    for i in range(-8,9):
        for j in range(-7,8):
            p = origin+axis*complex(4*i,4*j)
            if inside(p,BUS_BAY) and not roads.intersects(p,axis,4):
                yield tile("PaveRed",p,4,GROUND_Z+.021,-13)


def park_buses(world):
    import carla

    bus = world.get_blueprint_library().find("vehicle.mitsubishi.fusorosa")
    bus.set_attribute("color","255,197,22")
    bus.set_attribute("role_name","rajagiri_bus_bay")
    panel = world.get_blueprint_library().find("static.prop.mesh")
    panel.set_attribute("role_name","rajagiri_bus_livery")
    parked = []
    try:
        for pixel in ((1654,537),(1665,562)):
            p = xy(pixel)
            pose = carla.Transform(carla.Location(x=p.real,y=-p.imag,z=.15),
                                   carla.Rotation(yaw=-13))
            actor = world.spawn_actor(bus,pose)
            parked.append(actor)
            actor.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            actor.set_simulate_physics(False)
            pose.location.z = GROUND_Z+.02
            actor.set_transform(pose)
            for index in range(3):
                panel.set_attribute("mesh_path",
                    f"/Game/RajagiriCampus/BusGold/Panel{index}/SM_Ap_Roof.SM_Ap_Roof")
                parked.append(world.spawn_actor(panel,pose))
    except Exception:
        for actor in reversed(parked):
            actor.destroy()
        raise
