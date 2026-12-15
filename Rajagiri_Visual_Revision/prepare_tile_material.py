"""Build the Rajagiri roof tile from the locally installed CARLA 0.9.16 assets."""

from pathlib import Path
import argparse
import struct


def name_entry(header, name):
    raw = name.encode("ascii") + b"\0"
    start = header.index(struct.pack("<i", len(raw)) + raw)
    return header[start:start + len(raw) + 8]


def build(content):
    buildings = content / "Carla/Static/Building"
    template = buildings / "Apartment03/SM_Ap_Roof.uasset"
    header = template.read_bytes()
    donor = (buildings / "SM_House06.uasset").read_bytes()
    # Preserve serialized UE name hashes from the donor packages. Keeping the
    # total name-map length fixed also preserves all export and bulk offsets.
    original = "/Game/Carla/Static/Building/Apartment03/Textures/MI_Ap_Body"
    red = "/Game/Carla/Static/Building/Materials/House06/MI_House06Roof"
    changes = [(original, red), ("MI_Ap_Body", "MI_House06Roof")]
    difference = sum(len(b)-len(a) for a,b in changes)
    old_slot = "Material #41"
    for slot in ("PhysXPC", "DefaultInstance", "FloatProperty", "StaticMesh"):
        if len(old_slot)-len(slot) == difference:
            break
    else:
        raise ValueError("Incompatible CARLA roof material name table")
    result = header.replace(name_entry(header, old_slot), name_entry(header, slot))
    for before, after in changes:
        result = result.replace(name_entry(header, before), name_entry(donor, after))
    if len(header) != len(result):
        raise ValueError("Unexpected roof package offsets")
    payload = template.with_suffix(".uexp").read_bytes()
    marker = struct.pack("<4I", 12, 4, 12, 4)
    buffers = [i+16 for i in range(len(payload)) if payload.startswith(marker, i)]
    if len(buffers) != 4:
        raise ValueError("Unexpected CARLA roof LOD layout")
    for mask in range(16):
        data = bytearray(payload)
        for start in buffers:
            heights = [(mask >> corner) & 1 for corner in range(4)]
            for corner, (u, v) in enumerate(((0, 1), (1, 1), (1, 0), (0, 0))):
                struct.pack_into("<f", data, start+12*corner+8, 145.0*heights[corner])
                struct.pack_into("<2e", data, start+114+8*corner,
                                 0.12+0.51*u+0.045*v, 0.71-0.16*u+0.15*v)
            dx = (heights[1]+heights[2]-heights[0]-heights[3])*0.18125
            dy = (heights[0]+heights[1]-heights[2]-heights[3])*0.18125
            norm = (1+dx*dx+dy*dy)**0.5
            for corner in range(4):
                struct.pack_into("<3b", data, start+78+8*corner,
                                 round(-127*dx/norm), round(-127*dy/norm), round(127/norm))
        target = content / f"RajagiriVisual/Tile{mask}/SM_Ap_Roof.uasset"
        target.parent.mkdir(parents=True, exist_ok=True)
        for dest, contents in ((target.with_suffix(".uexp"), data), (target, result)):
            if not dest.exists() or dest.read_bytes() != contents:
                dest.write_bytes(contents)
    from rajagiri_gate import gate_faces
    from math import sqrt
    for index, (points, uv) in enumerate(gate_faces()):
        data = bytearray(payload)
        a,b,c,_ = points
        u = [b[i]-a[i] for i in range(3)]
        v = [c[i]-a[i] for i in range(3)]
        normal = [u[2]*v[1]-u[1]*v[2], u[0]*v[2]-u[2]*v[0], u[1]*v[0]-u[0]*v[1]]
        length = sqrt(sum(x*x for x in normal)) or 1
        for start in buffers:
            for k,(x,y,z) in enumerate(points):
                struct.pack_into("<3f",data,start+12*k,100*x,100*y,100*(z-8))
                struct.pack_into("<2e",data,start+114+8*k,*uv[k])
                struct.pack_into("<3b",data,start+78+8*k,*(round(127*t/length) for t in normal))
        target = content / f"RajagiriVisual/Gate{index}/SM_Ap_Roof.uasset"
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(result)
        target.with_suffix(".uexp").write_bytes(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("content", type=Path)
    build(parser.parse_args().content)

