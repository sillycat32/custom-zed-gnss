import math
import numpy as np

class GridMap:
    def __init__(self, msg):
        self.resolution = msg.info.resolution
        self.width_cells = msg.info.width
        self.height_cells = msg.info.height

        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y

        self.grid = np.array(msg.data, dtype=np.int8).reshape(self.height_cells, self.width_cells)

        self.width = self.width_cells * self.resolution
        self.height = self.height_cells * self.resolution

    def world_to_grid(self, x, y):
        gx = int((x - self.origin_x) / self.resolution)
        gy = int((y - self.origin_y) / self.resolution)
        return gx, gy

    def in_bounds(self, gx, gy):
        return 0 <= gx < self.width_cells and 0 <= gy < self.height_cells

    def is_free(self, pos):
        gx, gy = self.world_to_grid(*pos)
        if not self.in_bounds(gx, gy):
            return False
        return self.grid[gy, gx] == 0

    def is_unknown(self, pos):
        gx, gy = self.world_to_grid(*pos)
        if not self.in_bounds(gx, gy):
            return True
        return self.grid[gy, gx] == -1

    def is_occupied(self, pos):
        gx, gy = self.world_to_grid(*pos)
        if not self.in_bounds(gx, gy):
            return True
        return self.grid[gy, gx] > 50

    def is_connection_valid(self, p1, p2, step=0.05):
        dist = math.dist(p1, p2)
        steps = max(1, int(dist / step))

        for i in range(steps + 1):
            t = i / steps
            x = p1[0] + t * (p2[0] - p1[0])
            y = p1[1] + t * (p2[1] - p1[1])

            if not self.is_free((x, y)):
                return False

        return True
