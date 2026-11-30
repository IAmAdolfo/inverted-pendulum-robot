"""Course acceptance geometry, in metres; no controller or collision response.

World origin is the start, initial heading +X. After 5 m, right, 5 m,
right, cone centers are 3/4/5 m down that last straight.
"""
import math

CONE_CENTERS = ((2., -5.), (1., -5.), (0., -5.))
CONE_BASE_M = .25
ROVER_LENGTH_M = .45
ROVER_WIDTH_M = .40
MIN_CLEARANCE_M = .15
FINISH = (-.85, -5., -math.pi)


def rectangle(x, y, heading, length, width):
    c, s = math.cos(heading), math.sin(heading)
    return [(x+c*a-s*b, y+s*a+c*b) for a,b in
            ((-length/2,-width/2),(length/2,-width/2),
             (length/2,width/2),(-length/2,width/2))]


def polygon_gap(a, b):
    """Euclidean edge gap for two convex polygons; zero for overlap/contact."""
    separated = False
    for polygon in (a,b):
        for p,q in zip(polygon,polygon[1:]+polygon[:1]):
            nx,ny=-(q[1]-p[1]),q[0]-p[0]
            pa=[nx*x+ny*y for x,y in a];pb=[nx*x+ny*y for x,y in b]
            if max(pa)<min(pb) or max(pb)<min(pa):separated=True
    if not separated:return 0.
    def point_segment(p,q,r):
        dx,dy=r[0]-q[0],r[1]-q[1]
        t=max(0,min(1,((p[0]-q[0])*dx+(p[1]-q[1])*dy)/(dx*dx+dy*dy)))
        return math.hypot(p[0]-q[0]-t*dx,p[1]-q[1]-t*dy)
    return min(point_segment(p,q,r) for one,two in ((a,b),(b,a))
               for p in one for q,r in zip(two,two[1:]+two[:1]))


def cone_clearances(x,y,heading):
    rover=rectangle(x,y,heading,ROVER_LENGTH_M,ROVER_WIDTH_M)
    return [polygon_gap(rover,rectangle(cx,cy,0,CONE_BASE_M,CONE_BASE_M))
            for cx,cy in CONE_CENTERS]
