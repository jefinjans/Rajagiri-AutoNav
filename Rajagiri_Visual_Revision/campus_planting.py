"""Planting in campus-map coordinates. All distances and crown bounds are metres."""

from math import cos, hypot, pi, sin
from random import Random

from campus_buildings import BUILDINGS
from campus_scene import GROUND_Z, dot, inside
from campus_surfaces import BUS_BAY
from generate_satellite_campus import xy


# Radius includes the mesh pivot offset and the furthest corner of its bounds.
PALM = ("Trees/SM_CoconutPalm_01", 4.0)
FAN = ("Trees/SM_FanPalm_02", 4.0)
SHADE = ("Trees/SM_Sassafras_02", 6.8)
BUSH = ("Bushes/SM_Bush_M_v2", 1.3)


def planting(roads):
    rng = Random(4917)
    polygons = [tuple(map(xy, b.outline)) for b in BUILDINGS]
    occupied = []
    meshes = []

    def place(point, species, scale, group):
        name, reach = species
        radius = reach * scale
        if any(inside(point+radius*d,BUS_BAY) for d in (0,1,-1,1j,-1j)):
            return
        if roads.intersects(point, 1+0j, 2*radius):
            return
        for outline in polygons:
            if inside(point, outline):
                return
            for a,b in zip(outline, outline[1:]+outline[:1]):
                edge = b-a
                t = max(0, min(1, dot(point-a,edge)/abs(edge)**2)) if edge else 0
                if abs(point-(a+t*edge)) < radius+2.4:
                    return
        if any(abs(point-p) < radius+r for p,r in occupied):
            return
        occupied.append((point,radius))
        mesh = "/Game/Carla/Static/Vegetation/"+name+"."+name.split("/")[-1]
        meshes.append(("rajagiri_plant_"+group,mesh,point,GROUND_Z,scale,rng.randrange(360)))

    # Paired palms frame the entrance and continue toward the roundabout.
    for y in (167,200,233):
        for x in (877,972):
            place(xy((x,y)),PALM,1.08,"gate_palm")
    for px,py in ((868,156),(981,156),(867,195),(982,195)):
        place(xy((px,py)),FAN,.72,"gate_palm")
    for k in range(6):
        angle = k*pi/3
        place(7.5*complex(cos(angle),sin(angle)),PALM,.70,"island_palm")

    # Groves occupy landscaped pockets near the teaching blocks. Elliptical
    # planting beds avoid the river, sports grounds and car park.
    beds = ((767,495,108,144),(827,690,50,89),(1072,395,75,98),
            (1050,703,52,92),(1228,229,117,36),(509,271,54,36),
            (466,366,51,42),(352,230,65,21),(593,560,44,92),
            (448,637,50,42),(1219,730,42,69),(1314,723,37,40),
            (1589,575,74,56),(1484,610,45,38),(1722,484,47,90))
    for species, attempts in ((SHADE,24),(PALM,6),(FAN,10),(BUSH,34)):
        for cx,cy,rx,ry in beds:
            for _ in range(attempts):
                x,y = rng.uniform(-1,1),rng.uniform(-1,1)
                if hypot(x,y)<=1:
                    place(xy((cx+rx*x,cy+ry*y)),species,rng.uniform(.65,1.03),"garden")
    return meshes
