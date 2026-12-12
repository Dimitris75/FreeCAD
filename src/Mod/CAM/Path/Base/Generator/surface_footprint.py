# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2025 Dimitrios Pana <dimitriospana75@gmail.com>
# SPDX-FileNotice: Part of the FreeCAD project.

################################################################################
#                                                                              #
#   FreeCAD is free software: you can redistribute it and/or modify            #
#   it under the terms of the GNU Lesser General Public License as             #
#   published by the Free Software Foundation, either version 2.1              #
#   of the License, or (at your option) any later version.                     #
#                                                                              #
#   FreeCAD is distributed in the hope that it will be useful,                 #
#   but WITHOUT ANY WARRANTY; without even the implied warranty                #
#   of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.                    #
#   See the GNU Lesser General Public License for more details.                #
#                                                                              #
#   You should have received a copy of the GNU Lesser General Public           #
#   License along with FreeCAD. If not, see https://www.gnu.org/licenses       #
#                                                                              #
################################################################################


"""Flat footprints of faces for the Planar Surface strategies.

A face's footprint is the area it covers seen from above, laid flat at
Z = 0. It is built from the face's own B-rep data, not by Path.Area's
projection (hidden-line removal) and wire joining, which fail on seam
blends, multi-face selections and self-overlapping faces:

- A face whose normal never crosses horizontal (tops, floors, fillets,
  domes, cones, most B-splines) projects one-to-one: its boundary loops,
  laid flat, bound the footprint exactly. Seam and degenerated edges are
  left out, and each loop is chained into one polygon.
- A vertical face covers no area.
- A face that folds over (a lying round bar, a ball, a helix) is
  tessellated, split into its up- and down-facing patches, and each patch
  reduced to its boundary loops; a patch whose loops cross each other seen
  from above (a helix's coils) is split until they no longer do.

Path.Area then only unions and offsets flat polygon faces.

Pure geometry: no FreeCAD document access.
"""

import math

import FreeCAD
import Part
import Path

__title__ = "Surface Footprint Generator"
__url__ = "https://www.freecad.org"

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())

V = FreeCAD.Vector

# A normal whose Z is below this counts as horizontal (a vertical face).
NORMAL_Z_TOLERANCE = 1e-6

# Flat points closer than this are one point.
MERGE_TOLERANCE = 1e-4

# Loop ends this close are joined when chaining a face's edges.
CHAIN_TOLERANCE = 1e-3

# Most halvings of a folding patch before its crossing loops are given up on.
_MAX_SPLIT_DEPTH = 12


# ---------------------------------------------------------------------------
# Face classification
# ---------------------------------------------------------------------------


def facing(face, samples=6):
    """
    How a face covers the XY plane: "vertical" (no area), "monotone" (its
    normal never crosses horizontal, so it projects one-to-one) or "fold".

    Normals are sampled on a grid over the trimmed face and along its edges
    (face.normalAt, which follows the face's orientation).
    """
    surface = face.Surface
    if isinstance(surface, Part.Plane):
        u0, u1, v0, v1 = face.ParameterRange
        nz = face.normalAt((u0 + u1) / 2.0, (v0 + v1) / 2.0).z
        return "vertical" if abs(nz) < NORMAL_Z_TOLERANCE else "monotone"

    nzs = []
    u0, u1, v0, v1 = face.ParameterRange
    for i in range(samples):
        u = u0 + (u1 - u0) * (i + 0.5) / samples
        for j in range(samples):
            v = v0 + (v1 - v0) * (j + 0.5) / samples
            try:
                if face.isPartOfDomain(u, v):
                    nzs.append(face.normalAt(u, v).z)
            except Part.OCCError:
                pass
    for edge in face.Edges:
        if edge.Degenerated:
            continue
        for point in edge.discretize(5):
            try:
                nzs.append(face.normalAt(*surface.parameter(point)).z)
            except Part.OCCError:
                pass
    if not nzs:
        return "fold"
    lo, hi = min(nzs), max(nzs)
    if abs(lo) < NORMAL_Z_TOLERANCE and abs(hi) < NORMAL_Z_TOLERANCE:
        return "vertical"
    if lo >= -NORMAL_Z_TOLERANCE or hi <= NORMAL_Z_TOLERANCE:
        return "monotone"
    return "fold"


# ---------------------------------------------------------------------------
# Flat polygons
# ---------------------------------------------------------------------------


def _near(a, b, tolerance):
    return abs(a[0] - b[0]) <= tolerance and abs(a[1] - b[1]) <= tolerance


def _flat_points(edge, deflection):
    """An edge's points laid flat, (x, y), within deflection."""
    try:
        points = edge.discretize(Deflection=deflection)
    except Part.OCCError:
        points = edge.discretize(50)
    return [(p.x, p.y) for p in points]


def _chain_loops(pieces):
    """
    Chains flat point lists end to end (reversing them as needed) into closed
    loops. Returns (loops, closed): closed is False when a chain stays open.
    """
    pieces = [p for p in pieces if len(p) >= 2]
    loops = []
    while pieces:
        chain = list(pieces.pop(0))
        grown = True
        while grown and not _near(chain[0], chain[-1], CHAIN_TOLERANCE):
            grown = False
            for k, piece in enumerate(pieces):
                if _near(chain[-1], piece[0], CHAIN_TOLERANCE):
                    chain.extend(piece[1:])
                elif _near(chain[-1], piece[-1], CHAIN_TOLERANCE):
                    chain.extend(reversed(piece[:-1]))
                else:
                    continue
                pieces.pop(k)
                grown = True
                break
        if not _near(chain[0], chain[-1], CHAIN_TOLERANCE):
            return loops, False
        loops.append(chain[:-1])
    return loops, True


def _clean(loop, tolerance):
    """
    A loop without repeated points and without points within tolerance of
    the line through their neighbors: no slivers or zero-length segments for
    Path.Area's Clipper.
    """
    points = []
    for p in loop:
        if not points or not _near(p, points[-1], MERGE_TOLERANCE):
            points.append(p)
    while len(points) > 1 and _near(points[0], points[-1], MERGE_TOLERANCE):
        points.pop()
    changed = True
    while changed and len(points) > 3:
        changed = False
        kept = []
        n = len(points)
        for i in range(n):
            a, b, c = points[i - 1], points[i], points[(i + 1) % n]
            base = math.hypot(c[0] - a[0], c[1] - a[1])
            if base > 0.0:
                cross = (c[0] - a[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (c[1] - a[1])
                if abs(cross) / base < tolerance:
                    changed = True
                    continue
            kept.append(b)
        if len(kept) < 3:
            break
        points = kept
    return points


def _signed_area(points):
    return 0.5 * sum(
        points[i - 1][0] * points[i][1] - points[i][0] * points[i - 1][1]
        for i in range(len(points))
    )


def _polygon(points):
    return Part.makePolygon([V(x, y, 0.0) for x, y in points] + [V(points[0][0], points[0][1], 0.0)])


def _faces_from_loops(loops):
    """Flat faces from closed loops, nested loops becoming holes."""
    wires = [_polygon(l) for l in loops if len(l) >= 3 and abs(_signed_area(l)) > 1e-9]
    if not wires:
        return []
    try:
        return Part.makeFace(wires, "Part::FaceMakerBullseye").Faces
    except Part.OCCError as e:
        Path.Log.debug(f"surface_footprint: no face from {len(wires)} loop(s) ({e}).")
        return []


# ---------------------------------------------------------------------------
# Footprints
# ---------------------------------------------------------------------------


def _flat_edge(edge):
    """
    The edge laid flat at Z = 0, exactly: a line stays a line, a circle in a
    horizontal plane stays a circle, and any other curve becomes a B-spline
    whose control points are laid flat (projecting a NURBS curve onto a plane
    is exact). None when nothing is left in XY (a vertical edge).
    """
    curve = edge.Curve
    first, last = edge.FirstParameter, edge.LastParameter
    if isinstance(curve, Part.Line):
        a, b = edge.Vertexes[0].Point, edge.Vertexes[-1].Point
        if math.hypot(b.x - a.x, b.y - a.y) <= MERGE_TOLERANCE:
            return None
        return Part.makeLine(V(a.x, a.y, 0.0), V(b.x, b.y, 0.0))
    if isinstance(curve, Part.Circle) and abs(abs(curve.Axis.z) - 1.0) < 1e-9:
        flat = edge.copy()
        flat.translate(V(0.0, 0.0, -curve.Center.z))
        return flat
    spline = curve.toBSpline(first, last)
    for i, pole in enumerate(spline.getPoles(), start=1):
        spline.setPole(i, V(pole.x, pole.y, 0.0), spline.getWeight(i))
    flat = spline.toShape()
    if flat.BoundBox.XLength <= MERGE_TOLERANCE and flat.BoundBox.YLength <= MERGE_TOLERANCE:
        return None
    return flat


def _end_points(edge):
    a, b = edge.Vertexes[0].Point, edge.Vertexes[-1].Point
    return (a.x, a.y), (b.x, b.y)


def _chain_edges(edges):
    """
    Chains flat edges end to end within CHAIN_TOLERANCE into closed loops of
    (edge, reversed) pairs. None when a chain stays open.
    """
    pieces = [(e, *_end_points(e)) for e in edges]
    loops = []
    while pieces:
        edge, start, end = pieces.pop(0)
        if edge.isClosed():
            loops.append([(edge, False)])
            continue
        loop, head = [(edge, False)], end
        while not _near(head, start, CHAIN_TOLERANCE):
            for k, (e, a, b) in enumerate(pieces):
                if _near(head, a, CHAIN_TOLERANCE):
                    loop.append((e, False))
                    head = b
                elif _near(head, b, CHAIN_TOLERANCE):
                    loop.append((e, True))
                    head = a
                else:
                    continue
                pieces.pop(k)
                break
            else:
                return None
        loops.append(loop)
    return loops


def _snapped(edge, start, end):
    """The flat edge redrawn to run exactly from start to end (each within
    CHAIN_TOLERANCE of its own ends): lines and arcs keep their type."""
    p, q = V(start[0], start[1], 0.0), V(end[0], end[1], 0.0)
    curve = edge.Curve
    if isinstance(curve, Part.Line):
        return Part.makeLine(p, q)
    mid = edge.valueAt((edge.FirstParameter + edge.LastParameter) / 2.0)
    if isinstance(curve, Part.Circle):
        return Part.Arc(p, V(mid.x, mid.y, 0.0), q).toShape()
    spline = curve.toBSpline(edge.FirstParameter, edge.LastParameter)
    count = spline.NbPoles
    a, b = _end_points(edge)
    if _near(a, start, CHAIN_TOLERANCE) and _near(b, end, CHAIN_TOLERANCE):
        spline.setPole(1, p, spline.getWeight(1))
        spline.setPole(count, q, spline.getWeight(count))
    else:
        spline.setPole(1, q, spline.getWeight(1))
        spline.setPole(count, p, spline.getWeight(count))
    return spline.toShape()


def _loop_footprint(face, deflection):
    """
    A monotone face's footprint: its boundary loops laid flat. Seam and
    degenerated edges are left out; vertical edges collapse to a point and
    drop out of the chain. None when the loops do not close.
    """
    pieces = []
    for edge in face.Edges:
        if edge.Degenerated or edge.isSeam(face):
            continue
        points = _flat_points(edge, deflection)
        if all(_near(points[0], p, MERGE_TOLERANCE) for p in points):
            continue  # Vertical edge
        pieces.append(points)
    loops, closed = _chain_loops(pieces)
    if not closed:
        return None
    return _faces_from_loops([_clean(l, 0.1 * deflection) for l in loops])


def _patch_loops(triangles, points):
    """
    The boundary loops of consistently oriented triangles: the directed
    edges whose reverse is not in the set, chained head to tail, laid flat.
    """
    directed = set()
    for a, b, c in triangles:
        directed.update(((a, b), (b, c), (c, a)))
    following = {}
    for a, b in directed:
        if (b, a) not in directed:
            following.setdefault(a, []).append(b)
    loops = []
    while following:
        start = next(iter(following))
        loop, k = [start], start
        while True:
            outs = following.get(k)
            if not outs:
                break
            n = outs.pop()
            if not outs:
                del following[k]
            if n == start:
                break
            loop.append(n)
            k = n
        if len(loop) >= 3:
            loops.append([(points[i].x, points[i].y) for i in loop])
    return loops


def _loops_cross(loops):
    """True when two segments of the loops cross (neighboring ones excepted)."""
    import numpy as np

    starts, ends, loop_id, index, size = [], [], [], [], []
    for k, loop in enumerate(loops):
        a = np.asarray(loop, float)
        starts.append(a)
        ends.append(np.roll(a, -1, 0))
        loop_id.append(np.full(len(a), k))
        index.append(np.arange(len(a)))
        size.append(np.full(len(a), len(a)))
    A, B = np.concatenate(starts), np.concatenate(ends)
    loop_id, index, size = np.concatenate(loop_id), np.concatenate(index), np.concatenate(size)
    n = len(A)

    def orient(p, q, r):
        return (q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1]) - (q[..., 1] - p[..., 1]) * (
            r[..., 0] - p[..., 0]
        )

    block = 400
    for s in range(0, n, block):
        a, b = A[s : s + block, None, :], B[s : s + block, None, :]
        c, d = A[None, :, :], B[None, :, :]
        crossing = (orient(a, b, c) * orient(a, b, d) < -1e-18) & (
            orient(c, d, a) * orient(c, d, b) < -1e-18
        )
        i = np.arange(s, min(s + block, n))[:, None]
        j = np.arange(n)[None, :]
        gap = np.abs(index[i] - index[j])
        neighbors = (loop_id[i] == loop_id[j]) & ((gap <= 1) | (gap == size[i] - 1))
        if (crossing & ~neighbors & (j > i)).any():
            return True
    return False


def _simple_pieces(triangles, points, deflection, depth=0):
    """
    Flat faces covering a patch's footprint, never built from loops that
    cross each other (Path.Area fails on those): such a patch is halved at
    the median of its triangle centers, along its longest 3D extent.
    """
    loops = [l for l in (_clean(l, 0.1 * deflection) for l in _patch_loops(triangles, points)) if len(l) >= 3]
    if not loops:
        return []
    if not _loops_cross(loops):
        return _faces_from_loops(loops)
    if depth >= _MAX_SPLIT_DEPTH or len(triangles) < 4:
        Path.Log.debug("surface_footprint: crossing loops left out of the footprint.")
        return []
    centers = [
        ((points[a] + points[b] + points[c]) / 3.0) for a, b, c in triangles
    ]
    centers = [(c.x, c.y, c.z) for c in centers]
    extent = [max(c[k] for c in centers) - min(c[k] for c in centers) for k in range(3)]
    axis = extent.index(max(extent))
    order = sorted(range(len(triangles)), key=lambda t: centers[t][axis])
    half = len(order) // 2
    return _simple_pieces([triangles[t] for t in order[:half]], points, deflection, depth + 1) + (
        _simple_pieces([triangles[t] for t in order[half:]], points, deflection, depth + 1)
    )


def _fold_footprint(face, deflection):
    """A folding face's footprint: its up- and down-facing patches (see the
    module notes)."""
    points, triangles = face.tessellate(deflection)
    up, down = [], []
    for t in triangles:
        p, q, r = points[t[0]], points[t[1]], points[t[2]]
        nz = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)
        if nz > 1e-12:
            up.append(t)
        elif nz < -1e-12:
            down.append(t)
    return _simple_pieces(up, points, deflection) + _simple_pieces(down, points, deflection)


def face_footprint(face, deflection=0.01):
    """
    The face's footprint as flat faces at Z = 0 (empty for a vertical face).

    Args:
        face (Part.Face): The face.
        deflection (float): Largest deviation of the flat polygons from the
            face's curved edges (mm); points lie on the curves.

    Returns:
        list: Part.Face objects at Z = 0.
    """
    kind = facing(face)
    if kind == "vertical":
        return []
    if kind == "monotone":
        faces = _loop_footprint(face, deflection)
        if faces is not None:
            return faces
        Path.Log.debug("surface_footprint: boundary loops did not close; tessellating.")
    return _fold_footprint(face, deflection)


def _flat_face_edges(face):
    """A monotone face's boundary edges laid flat exactly (see _flat_edge)."""
    edges = []
    for edge in face.Edges:
        if edge.Degenerated or edge.isSeam(face):
            continue
        flat = _flat_edge(edge)
        if flat is not None:
            edges.append(flat)
    return edges


def _near_polyline(points, q, tolerance):
    """True when q is within tolerance of the polyline through points (numpy array)."""
    import numpy as np

    a, b = points[:-1], points[1:]
    ab = b - a
    t = np.clip(((q - a) * ab).sum(1) / np.maximum((ab**2).sum(1), 1e-18), 0.0, 1.0)
    return float(np.sqrt((((a + t[:, None] * ab) - q) ** 2).sum(1)).min()) <= tolerance


def _exact_loop(wire, flat_edges, tolerance):
    """
    The polygon loop rebuilt from the exact flat edges lying along it, or
    None when they do not close it.

    Edges of different faces can lie on the same curve seen from above (an
    upper and a lower face along one wall): only the longest of them is kept.
    """
    import numpy as np

    loop = [(v.Point.x, v.Point.y) for v in wire.OrderedVertexes]
    polygon = np.asarray(loop + loop[:1], float)
    along, kept = [], []
    for edge in sorted(flat_edges, key=lambda e: -e.Length):
        samples = [np.array((q.x, q.y)) for q in edge.discretize(7)]
        if not all(_near_polyline(polygon, q, tolerance) for q in samples):
            continue
        if any(all(_near_polyline(k, q, tolerance) for q in samples) for k in kept):
            continue  # Coincides with a longer edge
        along.append(edge)
        kept.append(np.asarray([(q.x, q.y) for q in edge.discretize(Deflection=tolerance / 4.0)]))
    chains = _chain_edges(along) if along else None
    if not chains or len(chains) != 1:
        return None
    chain = chains[0]
    if len(chain) == 1 and chain[0][0].isClosed():
        exact = Part.Wire(chain[0][0])
    else:
        # Junction k joins the end of edge k-1 to the start of edge k
        ends = [_end_points(e)[::-1] if rev else _end_points(e) for e, rev in chain]
        junctions = [
            ((ends[k - 1][1][0] + ends[k][0][0]) / 2.0, (ends[k - 1][1][1] + ends[k][0][1]) / 2.0)
            for k in range(len(chain))
        ]
        exact = Part.Wire(
            [_snapped(e, junctions[k], junctions[(k + 1) % len(chain)]) for k, (e, _r) in enumerate(chain)]
        )
    if not exact.isClosed() or abs(exact.Length - wire.Length) > 0.01 * wire.Length:
        return None
    return exact


def _exact_regions(union, flat_edges, outline, tolerance):
    """
    The union's faces with each loop rebuilt from the exact flat edges along
    it (_exact_loop); a loop that cannot be rebuilt stays a polygon. Holes are
    dropped when outline.
    """
    faces = []
    for face in union.Faces:
        wires = [face.OuterWire] if outline else face.Wires
        rebuilt = [(_exact_loop(w, flat_edges, tolerance) if flat_edges else None) or w for w in wires]
        try:
            faces.extend(Part.makeFace(rebuilt, "Part::FaceMakerBullseye").Faces)
        except Part.OCCError:
            faces.extend(Part.makeFace(wires, "Part::FaceMakerBullseye").Faces)
    return faces


def _union(regions, offset=0.0, fit_arcs=False):
    """
    The union of flat regions (Path.Area), offset by offset; None when empty.

    Intermediate unions stay plain polygons: Path.Area's arc recovery fails
    ("No parent edge found") on some arcs it fitted itself when they are fed
    back to it. The final pass fits arcs (fit_arcs): a polygon boundary would
    carry thousands of short edges into every pocket, offset and G-code made
    from it. If that pass fails, it is retried without arcs.
    """

    def run(fit):
        area = Path.Area()
        area.setPlane(Part.makeCircle(2))
        for region in regions:
            area.add(region)
        area.setParams(Offset=offset, Fill=2, Coplanar=0, FitArcs=fit)
        return area.getShape()

    try:
        shape = run(fit_arcs)
    except Exception as e:
        if not fit_arcs:
            raise
        Path.Log.debug(f"surface_footprint: arc fitting failed ({e}); plain polygons.")
        shape = run(False)
    return shape if shape and not shape.isNull() and shape.Faces else None


def footprint_boundary(faces, offset=0.0, outline=True, deflection=0.01):
    """
    The union of the faces' footprints, offset by offset.

    Args:
        faces (list): Part.Face objects.
        offset (float): Offset of the result (negative shrinks).
        outline (bool): Keep only the outer envelope (holes dropped).
        deflection (float): See face_footprint.

    The footprints are unioned as plain polygons (robust), then each loop of
    the union is rebuilt from the faces' edges laid flat exactly (lines,
    arcs, B-splines) that lie along it, and the offset is applied in one
    arc-fitting pass. Path.Area thus gets real curves, as it did from the
    projection, and the boundary carries arcs instead of thousands of short
    segments into every pocket, offset and G-code made from it.

    Returns:
        Part.Shape: Flat faces at Z = 0, or None when the faces cover no
            area (only vertical faces) or Path.Area fails (logged).
    """
    try:
        regions, flat_edges = [], []
        for face in faces:
            footprint = face_footprint(face, deflection)
            regions.extend(footprint)
            if footprint and facing(face) == "monotone":
                flat_edges.extend(_flat_face_edges(face))
        if not regions:
            return None
        union = _union(regions)
        if union is None:
            return None
        exact = _exact_regions(union, flat_edges, outline, 2.0 * deflection)
        return _union(exact, offset, fit_arcs=True)
    except Exception as e:
        Path.Log.debug(f"footprint_boundary: failed ({e}).")
        return None
