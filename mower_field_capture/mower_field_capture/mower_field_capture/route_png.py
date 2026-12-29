"""Small dependency-free top-down route PNG renderer for saved planner previews."""
import json
import math
import struct
import tempfile
import zlib
from pathlib import Path


def _chunk(tag, payload):
    body = tag + payload
    return struct.pack('!I', len(payload)) + body + struct.pack('!I', zlib.crc32(body) & 0xffffffff)


def write_route_png(path, bounds, routes, width=1000, height=700, margin=32):
    """Render an equal-scale green field and brown routes to an RGB PNG."""
    xmin, ymin, xmax, ymax = map(float, bounds)
    if not all(math.isfinite(v) for v in (xmin, ymin, xmax, ymax)) or xmax <= xmin or ymax <= ymin:
        raise ValueError('地图边界无效。')
    pixels = bytearray([30, 35, 31] * width * height)
    scale = min((width - 2 * margin) / (xmax - xmin),
                (height - 2 * margin) / (ymax - ymin))
    ox = (width - scale * (xmax - xmin)) * 0.5
    oy = (height - scale * (ymax - ymin)) * 0.5

    def pixel(x, y, color):
        if 0 <= x < width and 0 <= y < height:
            index = (y * width + x) * 3
            pixels[index:index + 3] = bytes(color)

    def xy(point):
        return round(ox + (float(point[0]) - xmin) * scale), round(height - oy - (float(point[1]) - ymin) * scale)

    corners = [xy((xmin, ymin)), xy((xmax, ymax))]
    x0, y1 = corners[0]; x1, y0 = corners[1]
    for y in range(max(0, y0), min(height, y1 + 1)):
        for x in range(max(0, x0), min(width, x1 + 1)):
            pixel(x, y, (72, 119, 68))

    for route in routes:
        points = route.get('points', route) if isinstance(route, dict) else route
        if len(points) < 2:
            continue
        color = route.get('color', (126, 77, 47)) if isinstance(route, dict) else (126, 77, 47)
        for a, b in zip(points, points[1:]):
            ax, ay = xy(a); bx, by = xy(b)
            dx, dy = abs(bx - ax), abs(by - ay)
            sx = 1 if ax < bx else -1; sy = 1 if ay < by else -1
            err = dx - dy
            while True:
                for oy2 in range(-2, 3):
                    for ox2 in range(-2, 3):
                        if ox2 * ox2 + oy2 * oy2 <= 5:
                            pixel(ax + ox2, ay + oy2, color)
                if ax == bx and ay == by:
                    break
                twice = 2 * err
                if twice > -dy:
                    err -= dy; ax += sx
                if twice < dx:
                    err += dx; ay += sy
    raw = b''.join(b'\x00' + bytes(pixels[y * width * 3:(y + 1) * width * 3])
                   for y in range(height))
    data = (b'\x89PNG\r\n\x1a\n'
            + _chunk(b'IHDR', struct.pack('!2I5B', width, height, 8, 2, 0, 0, 0))
            + _chunk(b'IDAT', zlib.compress(raw, 6)) + _chunk(b'IEND', b''))
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=target.parent, prefix=target.name + '.',
                                     suffix='.tmp', delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(data)
        stream.flush()
    temporary.replace(target)
    return target


def save_route_experiment(directory, generation, bounds, routes, metadata=None):
    """Write one PNG per candidate plus a machine-readable experiment manifest."""
    root = Path(directory).expanduser()
    output = root / f'generation_{int(generation)}'
    output.mkdir(parents=True, exist_ok=True)
    manifest = {'generation': int(generation), 'bounds_world_m': list(bounds),
                'metadata': metadata or {}, 'candidates': []}
    for index, route in enumerate(routes, 1):
        route_id = str(route.get('id', f'candidate_{index}'))
        safe_id = ''.join(c if c.isalnum() or c in '-_' else '_' for c in route_id)
        filename = f'{index:02d}_{safe_id}.png'
        write_route_png(output / filename, bounds, [route])
        manifest['candidates'].append({'index': index, 'id': route_id,
            'png': filename, 'point_count': len(route.get('points', [])),
            'points_world_m': [[float(x), float(y)] for x, y in route.get('points', [])]})
    temporary = output / 'index.json.tmp'
    temporary.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(output / 'index.json')
    return output / 'index.json'
