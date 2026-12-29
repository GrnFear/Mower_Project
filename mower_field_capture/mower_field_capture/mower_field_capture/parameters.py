"""Parameter names shared only by the two nodes in this add-on."""

COMMON_DEFAULTS = {
    'field_frame': 'world',
    'minimum_edge_m': 1.0,
    'minimum_area_m2': 4.0,
    'minimum_boundary_point_distance_m': 0.05,
    'maximum_corner_angle_error_deg': 8.0,
    'maximum_fit_residual_m': 0.25,
}


def declare_common(node):
    for name, value in COMMON_DEFAULTS.items():
        node.declare_parameter(name, value)


def geometry_limits(node):
    values = {
        'minimum_edge': float(node.get_parameter('minimum_edge_m').value),
        'minimum_area': float(node.get_parameter('minimum_area_m2').value),
        'minimum_point_distance': float(node.get_parameter('minimum_boundary_point_distance_m').value),
        'max_angle_error_deg': float(node.get_parameter('maximum_corner_angle_error_deg').value),
        'max_fit_error': float(node.get_parameter('maximum_fit_residual_m').value),
    }
    return values
