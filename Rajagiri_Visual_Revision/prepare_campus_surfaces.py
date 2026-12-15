"""Generate scene-local grass and paver packages from the CARLA 0.9.16 templates."""

from pathlib import Path
import argparse
import struct

import numpy as np

from prepare_tile_material import name_entry


def colors(surface, size):
    rng = np.random.default_rng(14)
    y, x = np.indices((size, size), dtype=float) * (1024 / size)
    if surface == "VisCurb":
        return np.where((x[...,None] < 512), [225,166,25], [43,43,39])
    if surface == "SodGras":
        tint = 5*np.sin(x/49)*np.cos(y/69) + 3*np.cos((x+y)/22)
        tint += rng.normal(0, 3, x.shape)
        return np.clip(np.array([68, 107, 38]) + tint[..., None], 0, 255)
    if surface == "BusGold":
        return np.broadcast_to([239,171,13], (size,size,3))
    # Offset every other row and notch the edges to resemble interlocking blocks.
    row = (y // 32).astype(int)
    u = (x + (row % 2)*32) % 64
    v = y % 32
    col = ((x + (row % 2)*32) // 64).astype(int)
    grey = ((row//4 + col//2) % 5 == 0) | ((row+3*col) % 11 == 0)
    bricks = np.where(grey[..., None], [109, 102, 87], [147, 94, 78])
    joint = (v < 2) | (u < np.where((v<8)|(v>24), 5, 2))
    tint = ((col*71 + row*59) % 17)-8 + rng.normal(0, 2, x.shape)
    return np.clip(np.where(joint[..., None], [82, 76, 70], bricks+tint[..., None]), 0, 255)


def bc1(image):
    size = len(image)
    if size < 4:
        image = np.pad(image, ((0,4-size),(0,4-size),(0,0)), mode="edge")
        size = 4
    blocks = image.reshape(size//4,4,size//4,4,3).transpose(0,2,1,3,4).reshape(-1,16,3)
    low, high = blocks.min(axis=1), blocks.max(axis=1)
    def pack(rgb):
        r,g,b = np.rint(rgb * [31/255,63/255,31/255]).astype(np.uint32).T
        return (r<<11)|(g<<5)|b
    a,b = pack(high),pack(low)
    palette = np.stack((high,low,(2*high+low)/3,(high+2*low)/3),axis=1)
    indices = ((blocks[:,:,None,:]-palette[:,None,:,:])**2).sum(axis=-1).argmin(axis=-1)
    bits = (indices.astype(np.uint32) << (2*np.arange(16,dtype=np.uint32))).sum(axis=1).astype(np.uint32)
    return np.stack((a|(b<<16),bits),axis=1).astype("<u4").tobytes()


def build(content):
    root = content / "Carla/Static/Building"
    stock = root / "Materials/House06"
    roof = root / "Apartment03/SM_Ap_Roof"
    house = (root / "SM_House06.uasset").read_bytes()
    material = "MI_House06Roof"
    diffuse = "T_House06Roof_d"
    source_path = "/Game/Carla/Static/Building/Materials/House06/"
    roof_header = roof.with_suffix(".uasset").read_bytes()
    for before, after, donor in (
        ("Material #41","PhysXPC",roof_header),
        ("/Game/Carla/Static/Building/Apartment03/Textures/MI_Ap_Body",source_path+material,house),
        ("MI_Ap_Body",material,house),
    ):
        roof_header = roof_header.replace(name_entry(roof_header,before),name_entry(donor,after))
    payload = bytearray(roof.with_suffix(".uexp").read_bytes())
    marker = struct.pack("<4I",12,4,12,4)
    for start in (i+16 for i in range(len(payload)) if payload.startswith(marker,i)):
        for corner,uv in enumerate(((0,1),(1,1),(1,0),(0,0))):
            struct.pack_into("<2e",payload,start+114+8*corner,*uv)

    for surface in ("VisPave","VisCurb"):
        target = root / "Materials" / surface
        target.mkdir(exist_ok=True)
        def package_path(data, name):
            return data.replace((source_path+name).encode(),
                                (source_path.replace("House06",surface)+name).encode())
        names = (diffuse,"T_House06Roof_n","T_House06Roof_orm")
        for name in (material,*names):
            header = (stock/(name+".uasset")).read_bytes()
            for ref in (material,*names):
                header = package_path(header,ref)
            (target/(name+".uasset")).write_bytes(header)
        (target/(material+".uexp")).write_bytes((stock/(material+".uexp")).read_bytes())
        for name, maximum, inline in zip(names,(1024,1024,512),(
                (358,2442,2990,3154,3222,3266,3310),
                (465,4597,5657,5949,6049,6101,6153),
                (322,2406,2954,3118,3186,3230,3274))):
            def mip(size):
                if name.endswith("_n"):
                    return bytes((128,128,0,0,0,0,0,0))*2*max(1,size//4)**2
                image = colors(surface,size) if name==diffuse else np.broadcast_to(
                    [255,230,0],(size,size,3))
                return bc1(image)
            texture = bytearray((stock/(name+".uexp")).read_bytes())
            bulk = b"".join(mip(2**exponent) for exponent in range(maximum.bit_length()-1,6,-1))
            if len(bulk) != (stock/(name+".ubulk")).stat().st_size:
                raise ValueError("Unexpected CARLA texture bulk size")
            for size,offset in zip((64,32,16,8,4,2,1),inline):
                data = mip(size)
                if struct.unpack_from("<i",texture,offset-16)[0] != len(data):
                    raise ValueError(f"Unexpected CARLA texture mip layout for {size}")
                texture[offset:offset+len(data)] = data
            (target/(name+".uexp")).write_bytes(texture)
            (target/(name+".ubulk")).write_bytes(bulk)
        tile = content / "RajagiriVisual" / surface
        tile.mkdir(parents=True,exist_ok=True)
        (tile/"SM_Ap_Roof.uasset").write_bytes(package_path(roof_header,material))
        surface_mesh = bytearray(payload)
        if surface == "VisCurb":
            for start in (i+16 for i in range(len(payload)) if payload.startswith(marker,i)):
                for corner in range(4):
                    idx=start+12*corner+4
                    value,=struct.unpack_from("<f",payload,idx)
                    struct.pack_into("<f",surface_mesh,idx,value*.10)
        (tile/"SM_Ap_Roof.uexp").write_bytes(surface_mesh)
        if surface == "BusGold":
            # Cosmetic livery fits the stock Fuso Rosa while leaving its glass,
            # wheels, lighting and physics intact. Positions are bus-local metres.
            panels = (
                ((-5.12,1.20,4.27),(3.40,1.20,4.27),(3.40,-1.20,4.27),(-5.12,-1.20,4.27)),
                ((-5.19,-1.624,2.30),(4.36,-1.624,2.30),(4.36,-1.624,1.66),(-5.19,-1.624,1.66)),
                ((4.36,1.624,2.30),(-5.19,1.624,2.30),(-5.19,1.624,1.66),(4.36,1.624,1.66)),
            )
            for index,points in enumerate(panels):
                panel = bytearray(payload)
                normal = ((0,0,127),(0,-127,0),(0,127,0))[index]
                for start in (i+16 for i in range(len(panel)) if panel.startswith(marker,i)):
                    for k,point in enumerate(points):
                        struct.pack_into("<3f",panel,start+12*k,*(100*p for p in point))
                        struct.pack_into("<3b",panel,start+78+8*k,*normal)
                dest = tile / f"Panel{index}"
                dest.mkdir(exist_ok=True)
                (dest/"SM_Ap_Roof.uasset").write_bytes(package_path(roof_header,material))
                (dest/"SM_Ap_Roof.uexp").write_bytes(panel)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("content",type=Path)
    build(parser.parse_args().content)


