from nav_core.planner_core.node import Node
from nav_core.planner_core.informed_sampler import Sampler
import random
import math
import heapq

import time

class Planner:
    def __init__(self, map=None, step_size=50, goal_threshold: float = 10.0):
        self.nodes = set()
        self.map = map
        self.bot_pos = None
        self.start_node = None
        self.goal_pos = None
        self.goal_node = None
        self.connection_radius = step_size
        self.angle_penalty_weight = 30
        self.goal_threshold = goal_threshold
        self.path = []
        self.sampler = None
        
        # Density control parameters
        self.density_radius = step_size * 0.8  # Radius to check for density
        self.max_density = 6  # Maximum nodes allowed within density_radius
        
        # Frontier-based navigation
        self.frontier_nodes = set()
        self.current_frontier_goal = None
        self.frontier_path = []
        self.final_goal_reached = False
        
        # Tree management
        self.traversed_nodes = set()
        self.pQueue = []
        self.closed_set = set()

        self.frontier_reselect_interval = 5.0  # seconds 
        self.last_frontier_select_time = 0.0

    def check_density(self, pos):
        """Check if the position is in a dense region"""
        nearby_nodes = 0
        for node in self.nodes:
            if self.distance(node.pos, pos) <= self.density_radius:
                nearby_nodes += 1
                if nearby_nodes >= self.max_density:
                    return False  # Too dense, reject
        return True  # Density is acceptable

    def sample(self):
        """Sample only in known free space using heuristic sampling with density control"""
        if not self.sampler:
            target_pos = self.current_frontier_goal.pos if self.current_frontier_goal else self.goal_pos
            self.sampler = Sampler(self.map.width, self.map.height, self.start_node.pos, target_pos)
        
        sample_pos = None
        
        # Try to sample using priority queue
        while self.pQueue:
            _, best = heapq.heappop(self.pQueue)
            if best not in self.closed_set:
                self.closed_set.add(best)
                sample_pos = self.sampler.heuristic_sample(best)
                break
        
        # Fallback to uniform sampling in known free space with density check
        if sample_pos is None:
            sample_pos = [self.sample_in_known_free_space()]
        
        return sample_pos

    def sample_in_known_free_space(self):
        """Sample only in regions that are known to be free with density control"""
        max_attempts = 100
        for _ in range(max_attempts):
            x = random.uniform(0, self.map.width)
            y = random.uniform(0, self.map.height)
            pos = (x, y)
            
            # Check if position is in known free space and not too dense
            if (self.map.is_free(pos) and 
                not self.map.is_unknown(pos) and 
                self.check_density(pos)):
                return pos
        
        # Fallback: sample near existing nodes in less dense areas
        if self.nodes:
            # Try multiple times to find a sparse region
            for _ in range(20):
                node = random.choice(list(self.nodes))
                angle = random.uniform(0, 2 * math.pi)
                dist = random.uniform(self.density_radius, self.connection_radius)
                sample_pos = (node.pos[0] + dist * math.cos(angle), 
                            node.pos[1] + dist * math.sin(angle))
                if self.check_density(sample_pos):
                    return sample_pos
        
        return self.start_node.pos

    def distance(self, pos1, pos2):
        """Euclidean distance between two positions"""
        return math.hypot(pos1[0] - pos2[0], pos1[1] - pos2[1])

    def find_neighbors_within_radius(self, pos, radius):
        """Find all nodes within given radius of position"""
        candidates = list(self.nodes)
        if self.start_node:
            candidates.append(self.start_node)
        
        neighbors = []
        for node in candidates:
            if node.pos == pos:
                continue
            dist = self.distance(pos, node.pos)
            if dist <= radius:
                neighbors.append((node, dist))
        return neighbors

    def set_start(self, pos):
        """Set the start position of the robot"""
        if self.start_node:
            self.start_node.is_start = False
        self.start_node = Node(pos, is_start=True)
        self.start_node.cost = 0
        self.nodes.discard(self.start_node)
        self.nodes.add(self.start_node)

    def update_start_node(self, new_start_node):
        """Update the start node and recalculate tree costs from new start"""
        if not new_start_node or new_start_node not in self.nodes:
            return
        
        # Mark old start as regular node
        if self.start_node:
            self.start_node.is_start = False
        
        # Set new start
        new_start_node.is_start = True
        new_start_node.cost = 0
        new_start_node.parent = None  # Start node has no parent
        self.start_node = new_start_node
        
        # Clear children of new start (it's now the root)
        if new_start_node.parent:
            new_start_node.parent.children.discard(new_start_node)
        new_start_node.children.clear()
        
        # Recalculate entire tree from new start
        self.recalculate_tree_from_new_start()
        
        # Update sampler with new start
        if self.sampler:
            target_pos = self.current_frontier_goal.pos if self.current_frontier_goal else self.goal_pos
            self.sampler.update_best_cost(float('inf'), target_pos, new_start_node.pos)

    def recalculate_tree_from_new_start(self):
        """Recalculate all costs and parent relationships from new start node"""
        # Use BFS to rebuild tree structure
        queue = [self.start_node]
        visited = {self.start_node}
        
        while queue:
            current = queue.pop(0)
            
            # Find all nodes within connection radius
            neighbors = self.find_neighbors_within_radius(
                current.pos, 
                self.connection_radius
            )
            
            for neighbor_node, dist in neighbors:
                if neighbor_node in visited:
                    continue
                
                # Check if this node should be connected to current
                if self.map.is_connection_valid(current.pos, neighbor_node.pos):
                    angle_penalty = self.compute_turn_angle_penalty(current, neighbor_node.pos)
                    new_cost = current.cost + dist + angle_penalty
                    
                    # If this is first visit or better path, update
                    if neighbor_node not in visited or new_cost < neighbor_node.cost:
                        # Remove from old parent's children
                        if neighbor_node.parent:
                            neighbor_node.parent.children.discard(neighbor_node)
                        
                        # Set new parent
                        neighbor_node.set_parent(current)
                        neighbor_node.cost = new_cost
                        
                        visited.add(neighbor_node)
                        queue.append(neighbor_node)
        
        # Propagate final cost updates
        self.propagate_cost_update(self.start_node)

    def update_bot_pos(self, pos):
        """Update current bot position (called externally)"""
        self.bot_pos = pos

    def update_occupancy(self, map):
        """Update the occupancy map with new SLAM data"""
        self.map = map
        # Recompute frontier nodes when map changes
        self.update_frontier_nodes()

    def set_goal(self, pos):
        """Set the final goal position and reset planner state"""
        self.goal_pos = pos
        self.final_goal_reached = False
        self.goal_node = None

        # ---- RESET TREE ----
        self.nodes.clear()
        self.traversed_nodes.clear()
        self.frontier_nodes.clear()

        # ---- UPDATE START NODE TO CURRENT BOT POSITION ----
        if self.bot_pos:
            # Use current bot position as new start
            if self.start_node:
                self.start_node.pos = self.bot_pos  # Update to current position
                self.start_node.parent = None
                self.start_node.children.clear()
                self.start_node.cost = 0
                self.start_node.is_start = True
            else:
                # Create new start node at current bot position
                self.start_node = Node(self.bot_pos, is_start=True)
                self.start_node.cost = 0
            
            self.nodes.add(self.start_node)
        elif self.start_node:
            # Fallback: use existing start node if bot_pos not set
            self.start_node.parent = None
            self.start_node.children.clear()
            self.start_node.cost = 0
            self.start_node.is_start = True
            self.nodes.add(self.start_node)

        # ---- RESET FRONTIER STATE ----
        self.current_frontier_goal = None
        self.frontier_path = []

        # ---- RESET SEARCH STRUCTURES ----
        self.pQueue.clear()
        self.closed_set.clear()

        # ---- RESET SAMPLER ----
        if self.start_node:
            self.sampler = Sampler(
                self.map.width,
                self.map.height,
                self.start_node.pos,
                self.goal_pos
            )

    def compute_turn_angle_penalty(self, parent, child_pos, power=5):
        """Compute penalty for sharp turns"""
        if not parent.parent:
            return 0.0
        
        v1 = (parent.pos[0] - parent.parent.pos[0], parent.pos[1] - parent.parent.pos[1])
        v2 = (child_pos[0] - parent.pos[0], child_pos[1] - parent.pos[1])
        
        def normalize(v):
            norm = math.hypot(*v)
            return (v[0] / norm, v[1] / norm) if norm != 0 else (0, 0)
        
        v1 = normalize(v1)
        v2 = normalize(v2)
        
        dot = max(-1.0, min(1.0, v1[0] * v2[0] + v1[1] * v2[1]))
        angle = math.acos(dot)
        
        non_linear_penalty = self.angle_penalty_weight * (1 - math.cos(angle)) ** power
        return non_linear_penalty

    def propagate_cost_update(self, node):
        """Recursively update costs of child nodes"""
        for child in node.children:
            new_cost = node.cost + self.distance(node.pos, child.pos)
            angle_penalty = self.compute_turn_angle_penalty(node, child.pos)
            new_cost += angle_penalty
            
            if new_cost < child.cost:
                child.cost = new_cost
                self.propagate_cost_update(child)

    def rewire_neighbors(self, new_node):
        """Rewire nearby nodes if new_node provides better path"""
        neighbors = self.find_neighbors_within_radius(new_node.pos, self.connection_radius)
        
        for neighbor_node, dist in neighbors:
            # Don't rewire traversed nodes or start node
            if neighbor_node in self.traversed_nodes or neighbor_node.is_start:
                continue
            
            angle_penalty = self.compute_turn_angle_penalty(new_node, neighbor_node.pos)
            new_cost = new_node.cost + dist + angle_penalty
            
            if new_cost < neighbor_node.cost:
                if self.map.is_connection_valid(new_node.pos, neighbor_node.pos):
                    neighbor_node.set_parent(new_node)
                    neighbor_node.cost = new_cost
                    self.propagate_cost_update(neighbor_node)

    def find_nearest_node(self, pos):
        """Find nearest node to given position"""
        if not self.nodes:
            return None
        return min(self.nodes, key=lambda node: self.distance(node.pos, pos))

    def add_node(self, pos, min_dist=30):
        """Add a new node to the RRT* tree with density control"""
        if not self.map.is_free(pos):
            return None
        
        # Don't sample in unknown space
        if self.map.is_unknown(pos):
            return None
        
        # Check density before adding
        if not self.check_density(pos):
            return None
        
        new_node = Node(pos)
        neighbors = self.find_neighbors_within_radius(pos, self.connection_radius)
        
        if not neighbors:
            # Try to connect to nearest node
            nearest_node = self.find_nearest_node(pos)
            if nearest_node and self.map.is_connection_valid(nearest_node.pos, pos):
                dist = self.distance(nearest_node.pos, pos)
                angle_penalty = self.compute_turn_angle_penalty(nearest_node, pos)
                new_node.set_parent(nearest_node)
                new_node.cost = nearest_node.cost + dist + angle_penalty
                self.nodes.add(new_node)
                return new_node
            return None
        
        # Find best parent
        candidates = []
        for parent, dist in neighbors:
            if not self.map.is_connection_valid(parent.pos, pos):
                continue
            angle_penalty = self.compute_turn_angle_penalty(parent, pos)
            total_cost = parent.cost + dist + angle_penalty
            candidates.append((parent, dist, angle_penalty, total_cost))
        
        if not candidates:
            return None
        
        # Avoid overcrowding
        avg_dist = sum(c[1] for c in candidates) / len(candidates)
        if len(neighbors) >= 3 and avg_dist < min_dist:
            return None
        
        # Choose best parent
        candidates.sort(key=lambda x: x[3])
        parent, dist, angle_penalty, _ = candidates[0]
        
        new_node.set_parent(parent)
        new_node.cost = parent.cost + dist + angle_penalty
        self.nodes.add(new_node)
        
        # Rewire neighbors
        self.rewire_neighbors(new_node)
        
        # Add to priority queue
        if self.current_frontier_goal:
            f = new_node.cost + self.distance(new_node.pos, self.current_frontier_goal.pos)
            heapq.heappush(self.pQueue, (f, new_node.pos))
        
        # Check if it's a frontier node
        if self.is_frontier_node(new_node):
            self.frontier_nodes.add(new_node)
        
        return new_node

    def is_frontier_node(self, node):
        """Check if a node is at the frontier (adjacent to unknown space)"""
        check_radius = self.connection_radius
        num_checks = 8
        
        for i in range(num_checks):
            angle = 2 * math.pi * i / num_checks
            check_pos = (
                node.pos[0] + check_radius * math.cos(angle),
                node.pos[1] + check_radius * math.sin(angle)
            )
            
            # If any direction leads to unknown space, it's a frontier
            if self.map.is_unknown(check_pos):
                return True
        
        return False

    def update_frontier_nodes(self):
        """Update the set of frontier nodes based on current map"""
        self.frontier_nodes.clear()
        
        for node in self.nodes:
            if node not in self.traversed_nodes and self.is_frontier_node(node):
                # Calculate heuristic: current cost + straight line to goal
                if self.goal_pos:
                    node.heuristic = self.distance(node.pos, self.goal_pos)
                else:
                    node.heuristic = 0
                self.frontier_nodes.add(node)

    def maybe_reselect_frontier(self, force=False):
        """
        Reselect frontier if enough time has passed or if forced.
        """
        current_time = time.time()

        if (force or 
            self.current_frontier_goal is None or
            current_time - self.last_frontier_select_time >= self.frontier_reselect_interval):

            new_frontier = self.select_best_frontier()
            self.current_frontier_goal = new_frontier

            if new_frontier:
                self.frontier_path = self.extract_path_to_node(new_frontier)
                print(self.bot_pos, self.current_frontier_goal.pos)
            else:
                self.frontier_path = []

            self.last_frontier_select_time = current_time

    def select_best_frontier(self):
        """Select frontier node with lowest cost function (cost + heuristic)"""
        if not self.frontier_nodes:
            return None
        
        # Remove frontier nodes that are not valid for reaching the goal
        self.frontier_nodes = {n for n in self.frontier_nodes 
                            if n not in self.traversed_nodes}
        
        if not self.frontier_nodes:
            return None
        
        # Sort frontiers by f-score (cost + heuristic)
        sorted_frontiers = sorted(self.frontier_nodes, 
                                key=lambda n: n.cost + n.heuristic)
        
        max_tries = min(10, len(sorted_frontiers))
        
        for i in range(max_tries):
            best_frontier = sorted_frontiers[i]
            
            # Check if straight line path from chosen frontier to goal 
            # traverses only known space. If it does, reject and check 
            # the next best frontier.
            if self.goal_pos and self.path_traverses_only_known_space(
                best_frontier.pos, self.goal_pos):
                # This frontier doesn't provide exploration value
                continue
            
            # This frontier is valuable for exploration
            return best_frontier
        
        # If all frontiers were rejected, return the best one anyway
        # (better than no frontier at all)
        return sorted_frontiers[0] if sorted_frontiers else None


    def path_traverses_only_known_space(self, start_pos, end_pos, num_checks=20):
        """
        Check if the straight line path from start to end goes through 
        only known space (no unknown regions).
        
        Returns True if path is entirely in known space (bad for exploration),
        False if path encounters unknown space (good for exploration).
        """
        for i in range(num_checks + 1):
            t = i / num_checks
            check_x = start_pos[0] + t * (end_pos[0] - start_pos[0])
            check_y = start_pos[1] + t * (end_pos[1] - start_pos[1])
            check_pos = (check_x, check_y)
            
            # If we encounter unknown space, this frontier is useful
            if self.map.is_unknown(check_pos):
                return False
            
            # If we hit an obstacle, the path isn't valid anyway
            if not self.map.is_free(check_pos):
                return False
        
        # Path is entirely in known free space - not useful for exploration
        return True

    def extract_path_to_node(self, target_node):
        """Extract path from start to target node"""
        if not target_node:
            return []
        
        path = []
        current = target_node
        while current:
            path.append(current)
            current = current.parent
        
        path.reverse()
        return path

    def mark_node_traversed(self, node):
        """Mark a node as traversed and recalculate tree"""
        if node in self.nodes:
            self.traversed_nodes.add(node)
            node.is_traversed = True
            
            # Update frontier nodes
            self.frontier_nodes.discard(node)

    def recalculate_tree_from_node(self, node):
        """Recalculate tree structure when bot reaches an internal node"""
        # Set this node as new start
        if node not in self.nodes:
            return
        
        # Update start node to reached node
        self.update_start_node(node)
        
        # Update frontier nodes
        self.update_frontier_nodes()
        
        # Select new best frontier
        self.current_frontier_goal = self.select_best_frontier()
        
        if self.current_frontier_goal:
            self.frontier_path = self.extract_path_to_node(self.current_frontier_goal)

    def check_goal_reached(self):
        """Check if final goal is reached within threshold"""
        if not self.goal_pos or not self.bot_pos:
            return False
        
        dist = self.distance(self.bot_pos, self.goal_pos)
        if dist <= self.goal_threshold:
            self.final_goal_reached = True
            # Try to find or create goal node
            if not self.goal_node:
                # Find nearest node
                nearest = self.find_nearest_node(self.goal_pos)
                if nearest and self.distance(nearest.pos, self.goal_pos) <= self.connection_radius:
                    if self.map.is_connection_valid(nearest.pos, self.goal_pos):
                        # Create and connect goal node
                        self.goal_node = Node(self.goal_pos)
                        self.goal_node.set_parent(nearest)
                        dist_to_goal = self.distance(nearest.pos, self.goal_pos)
                        angle_penalty = self.compute_turn_angle_penalty(nearest, self.goal_pos)
                        self.goal_node.cost = nearest.cost + dist_to_goal + angle_penalty
                        self.nodes.add(self.goal_node)
            return True
        
        return False

    def get_current_path(self):
        """Get the current path to follow (to frontier or final goal)"""
        # Priority 1: If goal is connected to tree, use that path
        if self.goal_node:
            path = self.extract_path_to_node(self.goal_node)
            return path
        
        # Priority 2: If we detected final goal is reachable, use that
        if self.final_goal_reached and self.goal_node:
            path = self.extract_path_to_node(self.goal_node)
            return path
        
        # Priority 3: Check if we can directly reach the goal from current tree
        # This is the critical part - even if goal_node isn't set, we should
        # try to navigate towards the goal if it's close enough
        if self.goal_pos:
            # Find closest node to goal
            closest_to_goal = None
            min_dist = float('inf')
            
            for node in self.nodes:
                dist = self.distance(node.pos, self.goal_pos)
                if dist < min_dist and dist <= self.connection_radius:
                    if self.map.is_connection_valid(node.pos, self.goal_pos):
                        min_dist = dist
                        closest_to_goal = node
            
            # If we found a node close to goal, create path including goal
            if closest_to_goal:
                path = self.extract_path_to_node(closest_to_goal)
                # Add a virtual goal node to the path
                goal_node_virtual = Node(self.goal_pos)
                goal_node_virtual.parent = closest_to_goal
                path.append(goal_node_virtual)
                return path
        
        # Priority 4: Follow frontier exploration path
        if self.current_frontier_goal:
            return self.frontier_path
        
        return []

    def check_goal_reachable(self):
        """Check if any node in the tree can connect to the goal"""
        if not self.goal_pos:
            return None
        
        # Check if goal is in known free space
        if not self.map.is_free(self.goal_pos) or self.map.is_unknown(self.goal_pos):
            return None
        
        # Find nodes that can connect to goal
        candidates = []
        for node in self.nodes:
            dist = self.distance(node.pos, self.goal_pos)
            if dist <= self.connection_radius:
                if self.map.is_connection_valid(node.pos, self.goal_pos):
                    candidates.append((node, dist))
        
        if not candidates:
            return None
        
        # Return the node with lowest cost to goal
        best_node = min(candidates, key=lambda x: x[0].cost + x[1])
        return best_node[0]

    def connect_goal_to_tree(self, parent_node):
        """Connect the goal position to the tree"""
        if self.goal_node:
            return self.goal_node
        
        # Create goal node
        goal_node = Node(self.goal_pos)
        dist = self.distance(parent_node.pos, self.goal_pos)
        angle_penalty = self.compute_turn_angle_penalty(parent_node, self.goal_pos)
        
        goal_node.set_parent(parent_node)
        goal_node.cost = parent_node.cost + dist + angle_penalty
        
        self.nodes.add(goal_node)
        self.goal_node = goal_node
        
        print(f"Goal connected to tree via node at {parent_node.pos}")
        
        return goal_node

    def plan_step(self):
        """Execute one planning iteration"""
        if not self.goal_pos:
            return False
        
        # Check if final goal is reached
        if self.check_goal_reached():
            return True
        
        # CRITICAL: Check if goal is reachable from the tree
        reachable_node = self.check_goal_reachable()
        if reachable_node:
            # Goal is reachable! Connect it to the tree
            if not self.goal_node:
                self.connect_goal_to_tree(reachable_node)
            
            # Switch to goal-seeking mode
            self.current_frontier_goal = None
            self.frontier_path = self.extract_path_to_node(self.goal_node)
            
            # Continue sampling to improve path
            if self.goal_node:
                # Sample around the goal path to optimize it
                for _ in range(3):
                    sample_pos = self.sample_near_goal()
                    self.add_node(sample_pos)
            
            return self.final_goal_reached
        
        # Goal not reachable yet - continue exploration
        # Update frontier nodes based on current map
        self.update_frontier_nodes()
        
        # Select best frontier if we don't have one
        recalc_frontier_path = False
        if not self.current_frontier_goal or self.current_frontier_goal in self.traversed_nodes:
            self.maybe_reselect_frontier(force=True)
            recalc_frontier_path = True
        else: 
            self.maybe_reselect_frontier(force=False)
            recalc_frontier_path = True
        if recalc_frontier_path:
            self.frontier_path = self.extract_path_to_node(self.current_frontier_goal)
        
        # Sample and add new nodes
        if self.current_frontier_goal:
            samples = self.sample()
            for sample in samples:
                self.add_node(sample)
        
        return self.final_goal_reached

    def sample_near_goal(self):
        """Sample near the goal to optimize the path"""
        if not self.goal_pos:
            return self.start_node.pos
        
        # Sample in a circle around the goal
        angle = random.uniform(0, 2 * math.pi)
        dist = random.uniform(0, self.connection_radius)
        
        sample_x = self.goal_pos[0] + dist * math.cos(angle)
        sample_y = self.goal_pos[1] + dist * math.sin(angle)
        
        return (sample_x, sample_y)

    def get_path(self):
        """Get the current path (for external use)"""
        return self.get_current_path()

    def notify_node_reached(self, node):
        """Called externally when bot reaches a node"""
        self.mark_node_traversed(node)
        self.recalculate_tree_from_node(node)