"""Pure geometry checks and noisy four-corner rectangle fitting."""
from dataclasses import dataclass
import math

Point2 = tuple[float, float]


@dataclass(frozen=True)
class RectangleFit:
    corners: tuple[Point2, Point2, Point2, Point2]
    length_u: float
    length_v: float
    area: float
    max_residual: float
    max_corner_angle_error_deg: float
    signed_area: float


def _cross(a: Point2, b: Point2) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _sub(a: Point2, b: Point2) -> Point2:
    return (a[0] - b[0], a[1] - b[1])


def _dot(a: Point2, b: Point2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _norm(a: Point2) -> float:
    return math.hypot(a[0], a[1])


def signed_polygon_area(points: tuple[Point2, ...] | list[Point2]) -> float:
    return 0.5 * sum(
        points[i][0] * points[(i + 1) % len(points)][1]
        - points[(i + 1) % len(points)][0] * points[i][1]
        for i in range(len(points))
    )


def fit_rectangle(
    points: tuple[Point2, ...] | list[Point2],
    minimum_edge: float = 1.0,
    minimum_area: float = 4.0,
    max_angle_error_deg: float = 8.0,
    max_fit_error: float = 0.25,
    minimum_point_distance: float = 0.05,
) -> RectangleFit:
    """Fit an orthogonal rectangle to four cyclically ordered corner fixes.

    This operation does not infer a rectangle from arbitrary two points. The
    inputs must be the four corners in perimeter order. The rectangle center
    and two edge directions are averaged across opposite sides.
    """
    if len(points) != 4:
        raise ValueError('Exactly four corner points are required for this workflow.')
    p = [(float(x), float(y)) for x, y in points]
    if not all(math.isfinite(v) for point in p for v in point):
        raise ValueError('Corner coordinates must all be finite.')
    for i,a in enumerate(p):
        for j,b in enumerate(p):
            if i<j and math.dist(a,b)<minimum_point_distance:
                raise ValueError(f'Corner points P{i+1} and P{j+1} are closer than {minimum_point_distance:.3f} m.')

    edges = [_sub(p[(i + 1) % 4], p[i]) for i in range(4)]
    lengths = [_norm(edge) for edge in edges]
    if min(lengths) < minimum_edge:
        raise ValueError(f'Every edge must be at least {minimum_edge:.2f} m long.')

    cross_values = [_cross(edges[i], edges[(i + 1) % 4]) for i in range(4)]
    if min(cross_values) > 0.0:
        orientation = 1.0
    elif max(cross_values) < 0.0:
        orientation = -1.0
    else:
        raise ValueError('Corners must be in boundary order and form a convex quadrilateral.')

    signed_area = signed_polygon_area(p)
    if abs(signed_area) < minimum_area:
        raise ValueError(f'Field area must be at least {minimum_area:.2f} m^2.')

    adjacent_errors = []
    for i in range(4):
        cosine = _dot(edges[i], edges[(i + 1) % 4]) / (lengths[i] * lengths[(i + 1) % 4])
        adjacent_errors.append(abs(math.degrees(math.acos(max(-1.0, min(1.0, cosine)))) - 90.0))
    max_angle = max(adjacent_errors)
    if max_angle > max_angle_error_deg:
        raise ValueError(
            f'Largest corner-angle error is {max_angle:.2f} degrees; '
            f'limit is {max_angle_error_deg:.2f} degrees.'
        )

    # Average opposite edge vectors to reduce independent corner noise.
    edge_u = (edges[0][0] - edges[2][0], edges[0][1] - edges[2][1])
    edge_v = (edges[1][0] - edges[3][0], edges[1][1] - edges[3][1])
    u_length = _norm(edge_u)
    if u_length <= 1e-9:
        raise ValueError('The first and opposite edges do not establish an orientation.')
    u = (edge_u[0] / u_length, edge_u[1] / u_length)
    v = (-u[1], u[0])
    if _dot(v, edge_v) < 0.0:
        v = (-v[0], -v[1])

    # Estimate side lengths along the fitted orthogonal axes.
    length_u = 0.5 * (abs(_dot(edges[0], u)) + abs(_dot(edges[2], u)))
    length_v = 0.5 * (abs(_dot(edges[1], v)) + abs(_dot(edges[3], v)))
    if min(length_u, length_v) < minimum_edge:
        raise ValueError('The fitted rectangle has an edge below the minimum length.')
    area = length_u * length_v
    if area < minimum_area:
        raise ValueError(f'Fitted rectangle area must be at least {minimum_area:.2f} m^2.')

    center = (sum(x for x, _ in p) / 4.0, sum(y for _, y in p) / 4.0)
    hu, hv = length_u * 0.5, length_v * 0.5
    fitted = (
        (center[0] - hu * u[0] - hv * v[0], center[1] - hu * u[1] - hv * v[1]),
        (center[0] + hu * u[0] - hv * v[0], center[1] + hu * u[1] - hv * v[1]),
        (center[0] + hu * u[0] + hv * v[0], center[1] + hu * u[1] + hv * v[1]),
        (center[0] - hu * u[0] + hv * v[0], center[1] - hu * u[1] + hv * v[1]),
    )
    # The averaged basis preserves the input perimeter direction. Align its
    # first corner to recorded P1 without changing the order of P2..P4.
    start = min(range(4), key=lambda i: math.dist(p[0], fitted[i]))
    fitted = tuple(fitted[(start + i) % 4] for i in range(4))

    residual = max(math.dist(raw, rect) for raw, rect in zip(p, fitted))
    if residual > max_fit_error:
        raise ValueError(
            f'Maximum corner-to-rectangle residual is {residual:.3f} m; '
            f'limit is {max_fit_error:.3f} m.'
        )
    return RectangleFit(tuple(fitted), length_u, length_v, area, residual, max_angle, signed_area)
