"""
Brick-compatible mounts (fit LEGO(R) bricks) - shared by every NAFSAN robot
===========================================================================
Every robot has the same 8-point (2 x 4) mount on its roof and under its body:

  roof   - 8 studs on the standard 8 mm grid. A 2 x 4 brick or plate (or anything bigger,
           built on top of it) clicks on.
  under  - 8 sockets, holes that take the studs of a 2 x 4 brick or plate from below.
           (Studs pointing down cannot print: the floor lies on the print bed.)

Roofs printed face-down (the roof lies on the print bed) get a SUNK mount: the 8 studs stand in a
pocket as deep as a stud, their tops flush with the roof, so the roof still prints flat. A 2 x 4
brick or plate clicks into the pocket; build anything bigger on top of it.

LEGO(R) is a trademark of the LEGO Group, which does not sponsor, authorise or endorse these robots.

Fit tuning for your printer:
  studs too tight -> make STUD_D 0.05 smaller, too loose -> 0.05 bigger
  sockets too tight -> SOCKET_D 0.1 bigger, too loose -> 0.1 smaller
"""
import math

from manifold3d import CrossSection, Manifold, OpType

PITCH = 8.0                      # LEGO grid
STUD_D, STUD_H = 4.85, 1.8       # brick stud 4.8 x 1.7; +0.05 for clutch on a printed stud
SOCKET_D, SOCKET_DEPTH = 5.0, 2.0  # holes for a brick's studs (prints ~0.2 smaller = snug)
NX, NY = 2, 4                    # 8 points: 2 x 4
BRICK_H = 9.6                    # a standard brick, for the clearance tests
PLATE_H = 3.2                    # a standard plate
LEAD_IN = 0.3
POCKET_FIT = 0.2                 # gap round the brick in a sunk mount
FLOOR_MIN = 1.2                  # plastic left under a sunk mount
PAD_GROW = 2.0                   # a sunk mount thickens the roof this far round the pocket (inside)


def points(cx, cy, rot=0.0, nx=NX, ny=NY):
    """Centres of the nx x ny grid around (cx, cy); rot (deg) turns the grid (0 = 4 studs along y)."""
    c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
    out = []
    for i in range(nx):
        for j in range(ny):
            u, v = (i - (nx - 1) / 2) * PITCH, (j - (ny - 1) / 2) * PITCH
            out.append((cx + u * c - v * s, cy + u * s + v * c))
    return out


def stud():
    """One stud standing on z = 0 (0.3 mm into the part), with a 0.3 mm lead-in on top."""
    r = STUD_D / 2
    body = Manifold.cylinder(STUD_H - LEAD_IN + 0.3, r, r, 48).translate((0, 0, -0.3))
    top = Manifold.cylinder(LEAD_IN, r, r - LEAD_IN, 48).translate((0, 0, STUD_H - LEAD_IN))
    return body + top


def studs(cx, cy, z, rot=0.0, nx=NX, ny=NY):
    """The studs of the mount, standing on the flat face at height z (add them to the part)."""
    s = stud()
    return Manifold.batch_boolean([s.translate((x, y, z)) for x, y in points(cx, cy, rot, nx, ny)],
                                  OpType.Add)


def sockets(cx, cy, z, rot=0.0, nx=NX, ny=NY, depth=SOCKET_DEPTH):
    """The socket holes of the mount, going up into the part from its underside at height z (cut them)."""
    r = SOCKET_D / 2
    h = Manifold.cylinder(depth + 1.0, r, r, 48).translate((0, 0, -1.0))
    return Manifold.batch_boolean([h.translate((x, y, z)) for x, y in points(cx, cy, rot, nx, ny)], OpType.Add)


def footprint(cx, cy, rot=0.0, grow=0.0, nx=NX, ny=NY):
    """Outline of the 2 x 4 brick that sits on the mount (+ grow), as a CrossSection (for keep-outs)."""
    w, l = nx * PITCH / 2 - 0.1 + grow, ny * PITCH / 2 - 0.1 + grow
    return CrossSection.square((2 * w, 2 * l), True).rotate(rot).translate((cx, cy))


def keep_circles(cx, cy, rot=0.0, grow=3.0, nx=NX, ny=NY):
    """Solid round every stud / socket (+ grow), for honeycomb keep-outs."""
    r = STUD_D / 2 + grow
    return [CrossSection.circle(r, 48).translate((x, y)) for x, y in points(cx, cy, rot, nx, ny)]


def brick_on_top(cx, cy, z, rot=0.0, h=BRICK_H, nx=NX, ny=NY):
    """A 2 x 4 brick clicked onto the studs (hollow underneath, so the studs fit): for clearance tests."""
    fp = footprint(cx, cy, rot, 0.0, nx, ny)
    solid = Manifold.extrude(fp, h).translate((0, 0, z))
    hollow = Manifold.extrude(footprint(cx, cy, rot, -1.5, nx, ny), STUD_H + 0.1).translate((0, 0, z - 0.01))
    return solid - hollow


def brick_below(cx, cy, z, rot=0.0, h=BRICK_H, nx=NX, ny=NY):
    """A 2 x 4 brick pushed into the sockets from below (its top face on z): for clearance tests."""
    return Manifold.extrude(footprint(cx, cy, rot, 0.0, nx, ny), h).translate((0, 0, z - h))


def seat(part, cx, cy, z, rot=0.0, up=True, depth=None):
    """How full the part is in the slab right under the roof mount (up) or right above the
    under mount (down): 1.0 = flat solid plastic all over the brick's footprint (no holes, text
    or honeycomb). depth defaults to stud/socket depth + 1 mm."""
    from manifold3d import Manifold as M
    if depth is None:
        depth = (SOCKET_DEPTH if not up else 0.0) + 1.0
    slab = M.extrude(footprint(cx, cy, rot, 0.3), depth).translate((0, 0, z - depth if up else z))
    return (part ^ slab).volume() / slab.volume()


def add_studs(part, cx, cy, z, rot=0.0):
    """Roof printed face-UP: 8 studs standing on the flat roof at height z."""
    return part + studs(cx, cy, z, rot)


def add_sunk_studs(part, cx, cy, z, rot=0.0):
    """Roof printed face-DOWN: 8 studs in a pocket STUD_H deep, tops flush with the roof at z.
    The roof is thickened from inside (pad) so FLOOR_MIN of plastic is left under the pocket."""
    d = STUD_H + FLOOR_MIN
    pad = Manifold.extrude(footprint(cx, cy, rot, PAD_GROW), d).translate((0, 0, z - d))
    pocket = Manifold.extrude(footprint(cx, cy, rot, POCKET_FIT), STUD_H + 1.0).translate((0, 0, z - STUD_H))
    return (part + pad) - pocket + studs(cx, cy, z - STUD_H, rot)


def cut_sockets(part, cx, cy, z, rot=0.0):
    """Floor: 8 blind socket holes going up from the underside at height z."""
    return part - sockets(cx, cy, z, rot)


def brick_seat_z(z, sunk=False):
    """Height the underside of a brick on the studs sits at."""
    return z - STUD_H if sunk else z


def mount_checks(report, roof_part, roof_mount, roof_z, floor_part, under_mount, floor_z=0.0, sunk=False,
                 others=(), tol=0.5):
    """The standard brick-mount tests (used by every check_fit.py).
    report(name, ok, detail) is the robot's own report function; roof_mount / under_mount = (x, y, turn);
    others = [(label, Manifold)] the bricks must not touch (bought parts, moving parts in their poses)."""
    rx, ry, rr = roof_mount
    ux, uy, ur = under_mount
    for name, (cx, cy, r) in (("roof studs", roof_mount), ("under sockets", under_mount)):
        p = points(cx, cy, r)
        d = sorted(math.dist(a, b) for a in p for b in p if a != b)
        report(f"{name}: 8 points (2 x 4) on the 8 mm brick grid", len(p) == 8 and abs(d[0] - PITCH) < 1e-6)
    seat_z = brick_seat_z(roof_z, sunk)
    f_top = seat(roof_part, rx, ry, seat_z, rr, up=True)
    f_low = seat(floor_part + sockets(ux, uy, floor_z, ur), ux, uy, floor_z, ur, up=False)
    report("roof under the 2 x 4 studs is flat and solid" + (" (studs sunk in a pocket, tops flush)" if sunk else ""),
           f_top > 0.999, f"{f_top * 100:.1f} %")
    report("floor over the 2 x 4 sockets is solid (blind holes)", f_low > 0.999, f"{f_low * 100:.1f} %")
    top_b = brick_on_top(rx, ry, seat_z, rr)
    low_b = brick_below(ux, uy, floor_z, ur)
    v1, v2 = (top_b ^ roof_part).volume(), (low_b ^ floor_part).volume()
    report("2 x 4 brick clicks onto the roof studs and sits flat", v1 < tol, f"{v1:.2f} mm3")
    report("2 x 4 brick in the under sockets sits flat on the floor", v2 < tol, f"{v2:.2f} mm3")
    for name, b in (("roof", top_b), ("under", low_b)):
        worst, what = 0.0, "-"
        for label, m in others:
            v = (b ^ m).volume()
            if v > worst:
                worst, what = v, label
        report(f"2 x 4 brick on the {name} mount is clear of the rest of the robot", worst < tol,
               f"worst {worst:.2f} mm3 ({what})" if worst >= tol else f"{len(others)} parts / poses tested")
    return top_b, low_b
