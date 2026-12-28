"""ROS-independent validation for an ordered simple field polygon."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PolygonValidation:
    points: tuple
    area: float
    perimeter: float
    minimum_edge: float
    signed_area: float
    first_edge_yaw: float


def _orient(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def _on_segment(a, b, p, eps=1e-9):
    return (min(a[0], b[0])-eps <= p[0] <= max(a[0], b[0])+eps and
            min(a[1], b[1])-eps <= p[1] <= max(a[1], b[1])+eps and
            abs(_orient(a, b, p)) <= eps)


def _intersects(a, b, c, d):
    ab_c, ab_d = _orient(a, b, c), _orient(a, b, d)
    cd_a, cd_b = _orient(c, d, a), _orient(c, d, b)
    if ((ab_c > 1e-9 and ab_d < -1e-9 or ab_c < -1e-9 and ab_d > 1e-9) and
            (cd_a > 1e-9 and cd_b < -1e-9 or cd_a < -1e-9 and cd_b > 1e-9)):
        return True
    return (_on_segment(a, b, c) or _on_segment(a, b, d) or
            _on_segment(c, d, a) or _on_segment(c, d, b))


def validate_polygon(points, *, minimum_edge=1.0, minimum_area=4.0,
                     minimum_point_distance=0.05, maximum_points=100,
                     max_angle_error_deg=None,max_fit_error=None):
    del max_angle_error_deg,max_fit_error  # rectangle-only compatibility arguments
    """Validate 3..N ordered XY points without reordering or deleting any."""
    if not isinstance(points, (list, tuple)) or not 3 <= len(points) <= maximum_points:
        raise ValueError(f'边界需要 3 至 {maximum_points} 个按边界顺序排列的点。')
    values = []
    for index, point in enumerate(points, 1):
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            raise ValueError(f'P{index} 需要有限 [x,y] 坐标。')
        try:
            x, y = float(point[0]), float(point[1])
        except (ValueError, TypeError, OverflowError) as exc:
            raise ValueError(f'P{index} 坐标无效。') from exc
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError(f'P{index} 坐标必须为有限数值。')
        values.append((x, y))
    n = len(values)
    edges = [(values[(i+1) % n][0]-values[i][0],
              values[(i+1) % n][1]-values[i][1]) for i in range(n)]
    lengths = [math.hypot(*edge) for edge in edges]
    if min(lengths) < minimum_point_distance:
        raise ValueError(f'有点位与相邻点或闭合端点距离小于 {minimum_point_distance:.3f} m；未自动删除。')
    if min(lengths) < minimum_edge:
        short = lengths.index(min(lengths)) + 1
        raise ValueError(f'边 P{short}→P{short % n + 1} 长度 {min(lengths):.3f} m，小于 {minimum_edge:.3f} m。')
    area2 = sum(values[i][0]*values[(i+1) % n][1] -
                values[(i+1) % n][0]*values[i][1] for i in range(n))
    signed = area2/2.0
    if abs(signed) < minimum_area:
        raise ValueError(f'多边形面积 {abs(signed):.3f} m²，小于 {minimum_area:.3f} m²。')
    for i in range(n):
        a, b = values[i], values[(i+1) % n]
        for j in range(i+1, n):
            if j == i or j == (i+1) % n or i == (j+1) % n:
                continue
            c, d = values[j], values[(j+1) % n]
            if _intersects(a, b, c, d):
                raise ValueError(f'边 P{i+1}→P{(i+1) % n + 1} 与 P{j+1}→P{(j+1) % n + 1} 相交；请按简单边界重新排序点位。')
    # Reject collinear consecutive triples: these commonly indicate redundant
    # near-duplicate points and make the recorded minimum-point boundary unclear.
    if all(abs(_orient(values[0], values[1], point)) <= 1e-8 for point in values[2:]):
        raise ValueError('所有点共线，不能围成有效地块。')
    perimeter = sum(lengths)
    return PolygonValidation(tuple(values), abs(signed), perimeter, min(lengths),
                             signed, math.atan2(edges[0][1], edges[0][0]))
