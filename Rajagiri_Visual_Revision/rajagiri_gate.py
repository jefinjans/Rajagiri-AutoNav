"""Exterior geometry for the Rajagiri entrance, in gate-local metres."""

from math import cos, pi, sin


def gate_faces():
    faces = []
    # Sample the installed roof atlas for clay, sand-coloured plaster and timber.
    palette = {"cream": (.83,.14), "rose": (.25,.34), "wood": (.69,.04),
               "gold": (.72,.12), "stone": (.23,.57)}
    tile = ((.16,.84),(.69,.68),(.64,.55),(.12,.71))

    def quad(points, material):
        uv = tile if material == "tile" else (palette[material],)*4
        faces.append((tuple(points),uv))

    def ring(x,y,z,rx,ry):
        return [(x-rx,y-ry,z),(x+rx,y-ry,z),(x+rx,y+ry,z),(x-rx,y+ry,z)]

    def band(lower,upper,material):
        for k in range(len(lower)):
            n=(k+1)%len(lower)
            quad((lower[n],lower[k],upper[k],upper[n]),material)

    def box(x,y,z,w,d,h,material):
        base=ring(x,y,z,w/2,d/2)
        top=ring(x,y,z+h,w/2,d/2)
        band(base,top,material)
        quad(base,material)
        quad(top[::-1],material)

    def pavilion(x,z,w,d,rise):
        eave=ring(x,0,z,w/2,d/2)
        quad(eave,"wood")
        lip=ring(x,0,z+.10,w/2,d/2)
        band(eave,lip,"wood")
        shoulder=ring(x,0,z+.30*rise,.32*w,.34*d)
        ridge=ring(x,0,z+rise,max(.09,(w-d)*.36),.055)
        band(lip,shoulder,"tile")
        band(shoulder,ridge,"tile")
        quad(ridge[::-1],"wood")

    for sign in (-1,1):
        x=sign*4.6
        box(x,0,0,1.3,1.4,.22,"wood")
        box(x,0,.22,1.12,1.20,2.65,"rose")
        box(x,0,2.87,1.12,1.20,2.58,"cream")
        box(x,0,5.43,1.43,1.45,.37,"cream")
        for n in range(1,8):
            h=2.3-.13*n
            box(x+sign*(.55+.48*n),.024*n*n,0,.51,.42,h,"stone")
            box(x+sign*(.55+.48*n),.024*n*n,h,.54,.49,.12,"rose")
        # Open leaves fold back along the shoulders.
        for k in range(13):
            box(x,.65+.20*k,0.16,.048,.048,1.80+.22*cos(k*pi/6),"wood")
        for z in (.36,1.37):
            box(x,1.85,z,.065,2.52,.075,"wood")
    box(0,0,5.66,10.15,1.17,.43,"cream")
    box(0,0,6.09,10.75,1.39,.16,"wood")
    for n in range(-18,19):
        box(n*.285,-.47,6.25,.08,.18,.43,"wood")
    pavilion(0,6.65,11.4,1.85,.52)
    for x in (-4.6,4.6):
        pavilion(x,6.73,3.04,2.82,.98)
    # Two uprights frame the hanging bell above the shared centreline.
    for x in (-.78,.78):
        box(x,-.61,5.62,.22,.48,2.09,"cream")
    box(0,-.60,7.66,2.36,.76,.20,"wood")
    box(0,-.64,7.44,.085,.09,.32,"wood")
    profile=[(7.46,.07),(7.31,.21),(7.12,.24),(6.97,.28),(6.81,.40),(6.74,.43)]
    pavilion(0,7.85,3.42,2.92,1.05)
    # Double-height central pier with an open bell chamber and a terracotta base.
    box(0,0,0,.82,1.18,2.65,"rose")
    for x in (-.36,.36):
        box(x,0,2.65,.14,1.02,3.02,"cream")
    for z,r in ((1.82,.34),(1.83,.27)):
        rim=[(r*cos(i*pi/16),-.605-(z-1.82),1.83+r*sin(i*pi/16)) for i in range(32)]
        for i in range(32):
            quad((rim[i],rim[(i+1)%32],(0,rim[i][1],1.83),(0,rim[i][1],1.83)),"wood" if r>.3 else "rose")
    box(0,0,5.05,.065,.065,.62,"wood")
    for (za,ra),(zb,rb) in zip(profile,profile[1:]):
        lower=[(rb*cos(i*pi/8),rb*sin(i*pi/8),zb-2.42) for i in range(16)]
        upper=[(ra*cos(i*pi/8),ra*sin(i*pi/8),za-2.42) for i in range(16)]
        band(lower,upper,"wood")
    return faces


