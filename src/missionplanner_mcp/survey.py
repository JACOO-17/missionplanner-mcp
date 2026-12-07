"""Survey grid: cover a polygon with parallel back-and-forth lines (lawnmower pattern), like Mission Planner's Survey (Grid)."""
import math

R = 6371008.8


class Frame:
    """Local flat projection around the polygon centre; good to a few cm over survey-sized areas."""

    def __init__(self, points):
        self.lat0 = sum(p[0] for p in points) / len(points)
        self.lon0 = sum(p[1] for p in points) / len(points)
        self.k = math.cos(math.radians(self.lat0))

    def xy(self, p):
        return (math.radians(p[1] - self.lon0) * R * self.k, math.radians(p[0] - self.lat0) * R)

    def latlon(self, q):
        return (self.lat0 + math.degrees(q[1] / R), self.lon0 + math.degrees(q[0] / (R * self.k)))


def area(xy):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(xy, xy[1:] + xy[:1]))) / 2


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def self_intersects(xy):
    edges = list(zip(xy, xy[1:] + xy[:1]))
    n = len(edges)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue  # neighbours share a vertex
            (a, b), (c, d) = edges[i], edges[j]
            if _cross(a, b, c) * _cross(a, b, d) < 0 and _cross(c, d, a) * _cross(c, d, b) < 0:
                return True
    return False


def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def grid(polygon, spacing, angle=None, margin=0.0, start=None):
    """polygon: [(lat, lon), ...] at least 3 vertices. spacing: metres between lines.
    angle: bearing of the lines in degrees (0 = north-south); default follows the longest edge.
    margin: metres trimmed from both ends of every line. start: (lat, lon) to begin near."""
    pts = [tuple(map(float, p)) for p in polygon]
    if len(pts) > 3 and pts[0] == pts[-1]:
        pts.pop()
    if len(pts) < 3:
        raise ValueError("测区多边形至少需要 3 个顶点。")
    for lat, lon in pts:
        if not (-90 <= lat <= 90 and -180 <= lon <= 180) or not math.isfinite(lat + lon):
            raise ValueError(f"顶点经纬度超出范围：{lat}, {lon}")
    if not spacing > 0:
        raise ValueError("航线间距必须大于 0。")
    frame = Frame(pts)
    xy = [frame.xy(p) for p in pts]
    if self_intersects(xy):
        raise ValueError("多边形的边相互交叉，请按顺时针或逆时针顺序给出顶点。")
    size = area(xy)
    if size < 1:
        raise ValueError("多边形面积小于 1 m²，请检查顶点顺序和坐标。")
    edges = list(zip(xy, xy[1:] + xy[:1]))
    if angle is None:
        a, b = max(edges, key=lambda e: math.dist(*e))
        angle = bearing(a, b) % 180
    rad = math.radians(angle)
    d = (math.sin(rad), math.cos(rad))      # along the lines
    n = (math.cos(rad), -math.sin(rad))     # across the lines
    along = lambda p: p[0] * d[0] + p[1] * d[1]
    across = lambda p: p[0] * n[0] + p[1] * n[1]
    vs = [across(p) for p in xy]
    low, high = min(vs), max(vs)
    width = high - low
    count = max(1, math.floor(width / spacing + 1e-9))
    first = low + (width - (count - 1) * spacing) / 2  # centre the set of lines in the polygon
    lines, concave = [], False
    for k in range(count):
        v = first + k * spacing
        hits = []
        for p, q in edges:
            vp, vq = across(p), across(q)
            if (vp <= v < vq) or (vq <= v < vp):
                t = (v - vp) / (vq - vp)
                hits.append(along((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))))
        hits.sort()
        segments = []
        for u1, u2 in zip(hits[::2], hits[1::2]):
            u1, u2 = u1 + margin, u2 - margin
            if u2 - u1 > 0.01:
                segments.append((u1, u2))
        if len(segments) > 1:
            concave = True
        if segments:
            lines.append((v, segments))
    if not lines:
        raise ValueError("按此间距和边距在多边形内放不下航线，请减小 spacing_m 或 margin_m。")

    def route(reverse_lines, flip):
        out = []
        ordered = lines[::-1] if reverse_lines else lines
        for i, (v, segments) in enumerate(ordered):
            forward = (i % 2 == 0) != flip
            pieces = segments if forward else [(b, a) for a, b in reversed(segments)]
            for u1, u2 in pieces:
                for u in (u1, u2):
                    out.append((u * d[0] + v * n[0], u * d[1] + v * n[1]))
        return out

    options = [route(r, f) for r in (False, True) for f in (False, True)]
    if start is not None:
        s = frame.xy(start)
        path = min(options, key=lambda o: math.dist(o[0], s))
    else:
        path = options[0]
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    warnings = []
    if concave:
        warnings.append("多边形是凹形，部分航线之间的连接段会穿出测区边界；如需避开请拆成几个凸多边形分别规划。")
    if width > 5000 or max(math.dist(*e) for e in edges) > 10000:
        warnings.append("测区超过 5–10 km，平面近似误差增大，建议分块规划。")
    return {"waypoints": [tuple(round(c, 8) for c in frame.latlon(q)) for q in path],
            "lines": len(lines), "angle_deg": round(angle, 1), "spacing_m": spacing,
            "area_m2": round(size, 1), "route_m": round(length, 1), "warnings": warnings}
