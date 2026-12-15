"""Photo-guided planting and paving on the first eastbound exit."""
from math import cos, sin, tau, radians, ceil
from campus_scene import CUBE, GROUND_Z

def prop(name, point, height=GROUND_Z, scale=1, yaw=0):
    path = "/Game/Carla/Static/" + name
    return ("rajagiri_preview_"+name.split("/")[-1], path+"."+name.split("/")[-1],
            point, height, scale, yaw)

def tile(surface, point, axis, width, height):
    import cmath
    narrow = .10 if surface == "VisCurb" else 1
    pivot = point + axis*complex(.5,-.5*narrow)*width
    return ("rajagiri_preview_"+surface, f"/Game/RajagiriVisual/{surface}/SM_Ap_Roof.SM_Ap_Roof",
            pivot,height,width/4,-cmath.phase(axis)*180/3.14159265)

def garden_meshes(cmap):
    flower = "Vegetation/Plants_and_Flowers/SM_plantPot_bloom"
    bush = "Vegetation/Bushes/SM_Bush_M_v2"
    palm = "Vegetation/Trees/SM_CoconutPalm_01"
    pine = "Vegetation/Trees/SM_TreePine_1"
    pot = "Static/SM_PlantPot03"
    yield "rajagiri_statue_plinth", CUBE, 0j,.6,1.4,0
    yield "rajagiri_statue_plinth", CUBE, 0j,1.55,.85,0
    yield prop("Building/Skyscraper_02/Mannequins/SM_Mannequin_01",0j,1.98,1.45,-90)
    for k in range(52):
        axis=complex(cos(tau*k/52),sin(tau*k/52))
        yield prop(flower,axis*11.6,scale=.85,yaw=k*29)
        if k%2==0:
            yield prop(bush,axis*4.2,scale=1.15,yaw=k*17)
    for k in range(5):
        yield prop("Dynamic/Construction/SM_ConstructionCone",complex(-2+k*.85,12.1),-.02,.9)
    road = 4
    length = 82.56
    count = ceil(length/3.5)
    for k in range(count):
        wp=cmap.get_waypoint_xodr(road,1,(k+.5)*length/count)
        p=wp.transform.location
        center=complex(p.x,-p.y)
        yaw=wp.transform.rotation.yaw
        axis=complex(cos(radians(yaw)),-sin(radians(yaw)))
        left=1j*axis
        yield tile("VisPave",center,axis,length/count+.025,.019)
        yield tile("VisCurb",center-left*(wp.lane_width/2+.18),axis,length/count+.02,.13)
        for shift in (-1.2,0,1.2):
            yield prop(flower,center+left*(wp.lane_width/2+1)+axis*shift,scale=1.03,yaw=29*k)
        if k%3==0:
            yield prop(palm,center+left*5.8,scale=.85,yaw=k*27)
            # Beyond the paired carriageway, on the building side of the garden.
            yield prop(pine,center-left*11,scale=.8,yaw=k*32)
        if k%3==1:
            yield prop("Vegetation/Trees/SM_Sassafras_02",center+left*12,scale=1.25,yaw=k*17)
        yield prop(bush,center-left*10,scale=.65,yaw=k*19)
    for k in range(8):
        yield prop(flower,complex(5.7,20+k*2.7),scale=1.1,yaw=k*17)
    for x in (-6,6):
        yield prop(pot,complex(x,39),scale=1.15)

