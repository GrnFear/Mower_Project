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


def _point_in_polygon(point, polygon):
    """Ray-casting check for optional lawn boundary containment without external dependencies."""
    x, y = point
    inside = False
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        if _on_segment((ax, ay), (bx, by), (x, y), eps=1e-7):
            return True
        if (ay > y) != (by > y):
            x_cross = ax + (y - ay) * (bx - ax) / (by - ay)
            if x < x_cross:
                inside = not inside
    return inside


def diagnose_polygon(points, *, minimum_edge=1.0, minimum_area=4.0,
                     minimum_point_distance=0.05, maximum_points=100, lawn=None):
    """Return structured polygon diagnostics with exact problem point/edge indices."""
    issues = []
    warnings = []
    problem_points = set()
    problem_edges = set()
    values = []

    raw = list(points) if isinstance(points, (list, tuple)) else []
    for index, point in enumerate(raw):
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            issues.append(dict(code='invalid_point', severity='error',
                message=f'P{index + 1} 缺少有效 [x, y] 坐标。', points=(index,), edges=()))
            problem_points.add(index)
            continue
        try:
            x, y = float(point[0]), float(point[1])
        except (ValueError, TypeError, OverflowError):
            issues.append(dict(code='invalid_point', severity='error',
                message=f'P{index + 1} 坐标无法解析为数字。', points=(index,), edges=()))
            problem_points.add(index)
            continue
        if not math.isfinite(x) or not math.isfinite(y):
            issues.append(dict(code='non_finite', severity='error',
                message=f'P{index + 1} 含非有限数值。', points=(index,), edges=()))
            problem_points.add(index)
            continue
        values.append((x, y))

    n = len(values)
    if n < 3:
        issues.append(dict(code='too_few_points', severity='error',
            message=f'当前仅有 {n} 个有效点；至少需要 3 个按边界顺序排列的点才能闭合。',
            points=tuple(range(n)), edges=()))
    if n > maximum_points:
        issues.append(dict(code='too_many_points', severity='error',
            message=f'点数 {n} 超过上限 {maximum_points}。', points=(), edges=()))

    # Duplicate / near-duplicate checks across all pairs
    for i in range(n):
        for j in range(i + 1, n):
            dist = math.hypot(values[j][0] - values[i][0], values[j][1] - values[i][1])
            if dist < minimum_point_distance:
                issues.append(dict(code='duplicate_point', severity='error',
                    message=f'P{i + 1} 与 P{j + 1} 距离仅 {dist:.3f} m（小于 {minimum_point_distance:.3f} m）。',
                    points=(i, j), edges=((i, j),)))
                problem_points.update((i, j))

    # Containment inside optional lawn polygon
    if lawn is not None and len(lawn) >= 3:
        lawn_xy = [(float(p[0]), float(p[1])) for p in lawn]
        out_points = [i for i, p in enumerate(values) if not _point_in_polygon(p, lawn_xy)]
        if out_points:
            names = '、'.join(f'P{i + 1}' for i in out_points)
            issues.append(dict(code='outside_lawn', severity='error',
                message=f'点位 {names} 超出中央绿色作业区边界。',
                points=tuple(out_points), edges=()))
            problem_points.update(out_points)

    area = 0.0
    signed_area = 0.0
    perimeter = 0.0
    min_edge = None

    if n >= 2:
        edge_count = n if n >= 3 else n - 1
        lengths = []
        for i in range(edge_count):
            j = (i + 1) % n
            length = math.hypot(values[j][0] - values[i][0], values[j][1] - values[i][1])
            lengths.append(length)
            if length < minimum_edge and length >= minimum_point_distance:
                issues.append(dict(code='short_edge', severity='error',
                    message=f'边 P{i + 1}→P{j + 1} 长度 {length:.3f} m，小于最小边长 {minimum_edge:.3f} m。',
                    points=(i, j), edges=((i, j),)))
                problem_edges.add((i, j))
        perimeter = sum(lengths)
        min_edge = min(lengths) if lengths else None

    if n >= 3:
        area2 = sum(values[i][0] * values[(i + 1) % n][1] -
                    values[(i + 1) % n][0] * values[i][1] for i in range(n))
        signed_area = area2 / 2.0
        area = abs(signed_area)
        if all(abs(_orient(values[0], values[1], point)) <= 1e-8 for point in values[2:]):
            issues.append(dict(code='collinear', severity='error',
                message='所有边界点共线，无法围成有效地块。',
                points=tuple(range(n)), edges=tuple((i, (i + 1) % n) for i in range(n))))
            problem_points.update(range(n))
        elif area < minimum_area:
            issues.append(dict(code='small_area', severity='error',
                message=f'多边形面积 {area:.3f} m²，小于最小面积 {minimum_area:.3f} m²。',
                points=(), edges=()))

        # Self-intersection check
        for i in range(n):
            a, b = values[i], values[(i + 1) % n]
            for j in range(i + 1, n):
                if j == i or j == (i + 1) % n or i == (j + 1) % n:
                    continue
                c, d = values[j], values[(j + 1) % n]
                if _intersects(a, b, c, d):
                    e1 = (i, (i + 1) % n)
                    e2 = (j, (j + 1) % n)
                    issues.append(dict(code='self_intersection', severity='error',
                        message=f'边 P{e1[0] + 1}→P{e1[1] + 1} 与 P{e2[0] + 1}→P{e2[1] + 1} 相交，请调整点序或坐标。',
                        points=(e1[0], e1[1], e2[0], e2[1]), edges=(e1, e2)))
                    problem_edges.update((e1, e2))

        # Check near-collinear redundant vertices (warning only)
        for i in range(n):
            prev_p = values[(i - 1) % n]
            curr_p = values[i]
            next_p = values[(i + 1) % n]
            l1 = math.hypot(curr_p[0] - prev_p[0], curr_p[1] - prev_p[1])
            l2 = math.hypot(next_p[0] - curr_p[0], next_p[1] - curr_p[1])
            if l1 > 1e-6 and l2 > 1e-6:
                cross = abs(_orient(prev_p, curr_p, next_p)) / (l1 * l2)
                if cross < 0.03:
                    warnings.append(dict(code='near_collinear', severity='warning',
                        message=f'P{i + 1} 接近相邻边直线，可能是冗余点。',
                        points=(i,), edges=()))

    # Verify lawn polygon edge intersections via lawn edge sampling if shapely not called
    if lawn is not None and len(lawn) >= 3 and n >= 3:
        lawn_xy = [(float(p[0]), float(p[1])) for p in lawn]
        for i in range(n):
            a, b = values[i], values[(i + 1) % n]
            mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
            if not _point_in_polygon(mid, lawn_xy):
                problem_edges.add((i, (i + 1) % n))

    return dict(
        valid=len(issues) == 0,
        issues=issues,
        warnings=warnings,
        problem_points=sorted(problem_points),
        problem_edges=sorted(problem_edges),
        area=area,
        signed_area=signed_area,
        perimeter=perimeter,
        minimum_edge=min_edge,
        point_count=n,
        closed=n >= 3,
    )

