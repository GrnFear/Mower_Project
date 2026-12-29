"""Stable world-to-canvas transform with resize, wheel zoom and drag pan."""
import math


class MapViewport:
    def __init__(self, margin=24.0, minimum_zoom=0.15, maximum_zoom=30.0):
        self.margin = float(margin)
        self.minimum_zoom, self.maximum_zoom = float(minimum_zoom), float(maximum_zoom)
        self.width = self.height = 0.0
        self.bounds = None
        self.center = (0.0, 0.0)
        self.zoom = 1.0
        self.fit_scale = 1.0
        self.initialized = False

    def set_world_bounds(self, bounds, width=None, height=None, *, preserve_view=True):
        xmin, ymin, xmax, ymax = map(float, bounds)
        if not all(math.isfinite(v) for v in (xmin, ymin, xmax, ymax)) or xmax <= xmin or ymax <= ymin:
            raise ValueError('地图或地块视图范围无效。')
        old_bounds = self.bounds
        self.bounds = (xmin, ymin, xmax, ymax)
        if width is not None and height is not None:
            self.resize(width, height, preserve_view=preserve_view)
        if not self.initialized or not preserve_view:
            self.center = ((xmin+xmax)/2, (ymin+ymax)/2)
            self.zoom = 1.0
            self.initialized = True
            self._fit()
        elif old_bounds is None:
            self.reset()

    def resize(self, width, height, *, preserve_view=True):
        width, height = max(1.0, float(width)), max(1.0, float(height))
        changed = (width, height) != (self.width, self.height)
        self.width, self.height = width, height
        self._fit()
        if not self.initialized and self.bounds is not None:
            self.center = ((self.bounds[0]+self.bounds[2])/2,
                           (self.bounds[1]+self.bounds[3])/2)
            self.zoom = 1.0
            self.initialized = True
        elif changed and not preserve_view and self.bounds is not None:
            self.reset()

    def _fit(self):
        if self.bounds is None or self.width <= 0 or self.height <= 0:
            return
        xmin, ymin, xmax, ymax = self.bounds
        self.fit_scale = min(max(1.0, self.width-2*self.margin)/max(1e-9, xmax-xmin),
                             max(1.0, self.height-2*self.margin)/max(1e-9, ymax-ymin))

    @property
    def scale(self):
        return self.fit_scale*self.zoom

    def world_to_canvas(self, point):
        x, y = map(float, point[:2])
        return (self.width/2+(x-self.center[0])*self.scale,
                self.height/2-(y-self.center[1])*self.scale)

    def canvas_to_world(self, point):
        x, y = map(float, point[:2])
        return (self.center[0]+(x-self.width/2)/self.scale,
                self.center[1]-(y-self.height/2)/self.scale)

    def zoom_at(self, factor, canvas_point=None):
        factor = float(factor)
        if not math.isfinite(factor) or factor <= 0:
            return
        anchor = canvas_point or (self.width/2, self.height/2)
        world_before = self.canvas_to_world(anchor)
        self.zoom = min(self.maximum_zoom, max(self.minimum_zoom, self.zoom*factor))
        world_after = self.canvas_to_world(anchor)
        self.center = (self.center[0]+world_before[0]-world_after[0],
                       self.center[1]+world_before[1]-world_after[1])

    def pan_pixels(self, dx, dy):
        self.center = (self.center[0]-float(dx)/self.scale,
                       self.center[1]+float(dy)/self.scale)

    def locate(self, world_point):
        x, y = map(float, world_point[:2])
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('定位坐标无效。')
        self.center = (x, y)

    def reset(self):
        if self.bounds is None:
            return
        self.center = ((self.bounds[0]+self.bounds[2])/2,
                       (self.bounds[1]+self.bounds[3])/2)
        self.zoom = 1.0
