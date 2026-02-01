import math
import random

class Sampler:
    def __init__(self, map_width, map_height, start, goal):
        self.width = map_width
        self.height = map_height
        self.start = start
        self.goal = goal
        self.iteration = 0
        self.alpha = 0.1  
        self.best_cost = float('inf')
        self.start_cost = 0.0

    def _calc_best_cost(self):
        self.best_cost -= self.start_cost

    def update_best_cost(self, cost, goal, start = None):
        self.best_cost = cost
        self._calc_best_cost()
        self.goal = goal
        if start:
            self.start = start

    def update_start_pos(self, start, start_cost = 0.0):
        self.start = start
        self.start_cost = start_cost

    def uniform_sample(self):
        return (
            random.uniform(0, self.width),
            random.uniform(0, self.height)
        )
    
    def get_ellipse_geometry(self):
        c_min = math.dist(self.start, self.goal)
        if self.best_cost == float('inf') or self.best_cost < c_min:
            return None  # No valid ellipse yet

        smoothed_best = c_min + (self.best_cost - c_min) * (1 - math.exp(-self.alpha * self.iteration))

        r1 = smoothed_best / 2
        r2 = math.sqrt(smoothed_best**2 - c_min**2) / 2
        center = ((self.start[0] + self.goal[0]) / 2, (self.start[1] + self.goal[1]) / 2)
        theta = math.atan2(self.goal[1] - self.start[1], self.goal[0] - self.start[0])

        return center, r1, r2, theta
    
    def heuristic_sample(self, bias_center, k=5, explore_prob=0.1, radius_scale=0.2, goal_bias = 0.2):
        if not bias_center or not self.goal or random.random() < explore_prob:
            return [self.sample()]
        if random.random() < goal_bias:
            return [self.goal]
        samples = []
        while len(samples) < k:
            angle = random.uniform(0, 2 * math.pi)
            radius = random.uniform(0.1, self.width * radius_scale)
            dx = radius * math.cos(angle)
            dy = radius * math.sin(angle)

            x = bias_center[0] + dx
            y = bias_center[1] + dy

            x = max(0, min(self.width - 1, x))
            y = max(0, min(self.height - 1, y))
            for sample in samples:
                if math.hypot(x - sample[0], y - sample[1]) < 0.1:
                    continue
            samples.append((x, y)) 
        return samples       

    def informed_sample(self):
        self.iteration += 1
        c_min = math.dist(self.start, self.goal)

        # Progressive best cost
        target_best = self.best_cost
        # Smoothed cost grows slowly toward target_best
        smoothed_best = c_min + (target_best - c_min) * (1 - math.exp(-self.alpha * self.iteration))

        if smoothed_best < c_min + 1e-6:
            return self.uniform_sample()

        center = (
            (self.start[0] + self.goal[0]) / 2,
            (self.start[1] + self.goal[1]) / 2
        )
        dx = self.goal[0] - self.start[0]
        dy = self.goal[1] - self.start[1]
        theta = math.atan2(dy, dx)

        r1 = smoothed_best / 2
        r2 = math.sqrt(smoothed_best**2 - c_min**2) / 2

        # Sample inside unit circle and scale
        while True:
            x = random.uniform(-1, 1)
            y = random.uniform(-1, 1)
            if x**2 + y**2 <= 1:
                break

        x *= r1
        y *= r2

        # Rotate and translate
        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        x_rot = cos_theta * x - sin_theta * y + center[0]
        y_rot = sin_theta * x + cos_theta * y + center[1]

        x_rot = max(0, min(self.width - 1, x_rot))
        y_rot = max(0, min(self.height - 1, y_rot))

        return (x_rot, y_rot)
    
    def get_ellipse_outline(self, num_points=100):
        geo = self.get_ellipse_geometry()
        if geo is None:
            return []

        center, r1, r2, theta = geo
        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        points = []
        for i in range(num_points):
            angle = 2 * math.pi * i / num_points
            x = r1 * math.cos(angle)
            y = r2 * math.sin(angle)

            x_rot = cos_theta * x - sin_theta * y + center[0]
            y_rot = sin_theta * x + cos_theta * y + center[1]
            points.append((int(x_rot), int(y_rot)))

        return points
    
    def sample_around_pos(self, pos):
        angle = random.uniform(0, 2 * math.pi)
        radius = random.uniform(0.1, self.width * 0.3)
        dx = radius * math.cos(angle)
        dy = radius * math.sin(angle)

        x = pos[0] + dx
        y = pos[1] + dy

        x = max(0, min(self.width - 1, x))
        y = max(0, min(self.height - 1, y))
        sample = (x, y)
        return sample
    
    def sample(self, use_informed=True, goal_bias = 0.2):
        if random.random() < goal_bias:
            return self.goal
        if use_informed and self.best_cost < float('inf'):
            return self.informed_sample()
        else:
            return self.uniform_sample()
