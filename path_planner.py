"""
In this file, you should implement your own path planning class or function.
Within your implementation, you may call `env.is_collide()` and `env.is_outside()`
to verify whether candidate path points collide with obstacles or exceed the
environment boundaries.

You are required to write the path planning algorithm by yourself. Copying or calling 
any existing path planning algorithms from others is strictly
prohibited. Please avoid using external packages beyond common Python libraries
such as `numpy`, `math`, or `scipy`. If you must use additional packages, you
must clearly explain the reason in your report.
"""

import numpy as np
import heapq
from math import sqrt


class PathPlanner:
    """
    3D A* path planner for flight environment with cylindrical obstacles.
    """
    
    def __init__(self, env, resolution=0.5):
        """
        Initialize the path planner.
        
        Parameters:
            env: FlightEnvironment object containing obstacle information
            resolution: Grid resolution for discretization (meters)
        """
        self.env = env
        self.resolution = resolution
        
        # Define 26-connectivity for 3D space (including diagonals)
        self.motions = self._get_motion_model()
        
    def _get_motion_model(self):
        """
        Generate 26-connected motion model for 3D grid.
        Returns a list of (dx, dy, dz, cost) tuples.
        """
        motions = []
        
        # Generate all combinations of -1, 0, 1 for x, y, z
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                for dz in [-1, 0, 1]:
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    
                    # Calculate cost based on Euclidean distance
                    cost = sqrt(dx**2 + dy**2 + dz**2)
                    motions.append((dx, dy, dz, cost))
        
        return motions
    
    def _world_to_grid(self, pos):
        """Convert world coordinates to grid indices."""
        return (
            int(round(pos[0] / self.resolution)),
            int(round(pos[1] / self.resolution)),
            int(round(pos[2] / self.resolution))
        )
    
    def _grid_to_world(self, grid_pos):
        """Convert grid indices to world coordinates."""
        return (
            grid_pos[0] * self.resolution,
            grid_pos[1] * self.resolution,
            grid_pos[2] * self.resolution
        )
    
    def _heuristic(self, pos1, pos2):
        """
        Heuristic function for A*: Euclidean distance.
        """
        return sqrt((pos1[0] - pos2[0])**2 + 
                   (pos1[1] - pos2[1])**2 + 
                   (pos1[2] - pos2[2])**2)
    
    def _is_valid(self, pos):
        """
        Check if a position is valid (not outside bounds and not colliding).
        """
        world_pos = self._grid_to_world(pos)
        
        # Check if outside environment
        if self.env.is_outside(world_pos):
            return False
        
        # Check collision with obstacles
        if self.env.is_collide(world_pos):
            return False
        
        return True
    
    def _reconstruct_path(self, came_from, current):
        """
        Reconstruct path from start to goal using the came_from dictionary.
        """
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        
        # Convert grid coordinates to world coordinates
        world_path = [self._grid_to_world(p) for p in path]
        return np.array(world_path)
    
    def plan(self, start, goal):
        """
        Plan a collision-free path from start to goal using A* algorithm.
        
        Parameters:
            start: tuple (x, y, z) - start position in world coordinates
            goal: tuple (x, y, z) - goal position in world coordinates
            
        Returns:
            path: N×3 numpy array of waypoints in world coordinates
                  Returns None if no path is found
        """
        # Convert to grid coordinates
        start_grid = self._world_to_grid(start)
        goal_grid = self._world_to_grid(goal)
        
        # Check if start and goal are valid
        if not self._is_valid(start_grid):
            print("Error: Start position is invalid (collision or outside bounds)")
            return None
        
        if not self._is_valid(goal_grid):
            print("Error: Goal position is invalid (collision or outside bounds)")
            return None
        
        # Initialize A* data structures
        # Priority queue: (f_score, counter, grid_pos)
        counter = 0
        open_set = []
        heapq.heappush(open_set, (0, counter, start_grid))
        
        came_from = {}
        
        # g_score: cost from start to node
        g_score = {start_grid: 0}
        
        # f_score: estimated total cost from start to goal through node
        f_score = {start_grid: self._heuristic(start_grid, goal_grid)}
        
        # Set of nodes in open_set for fast lookup
        open_set_hash = {start_grid}
        
        # Main A* loop
        while open_set:
            # Get node with lowest f_score
            current_f, _, current = heapq.heappop(open_set)
            open_set_hash.remove(current)
            
            # Check if goal is reached
            if current == goal_grid:
                print("Path found!")
                return self._reconstruct_path(came_from, current)
            
            # Explore neighbors
            for dx, dy, dz, cost in self.motions:
                neighbor = (
                    current[0] + dx,
                    current[1] + dy,
                    current[2] + dz
                )
                
                # Check if neighbor is valid
                if not self._is_valid(neighbor):
                    continue
                
                # Calculate tentative g_score
                tentative_g = g_score[current] + cost * self.resolution
                
                # Update if this path to neighbor is better
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + self._heuristic(neighbor, goal_grid) * self.resolution
                    f_score[neighbor] = f
                    
                    if neighbor not in open_set_hash:
                        counter += 1
                        heapq.heappush(open_set, (f, counter, neighbor))
                        open_set_hash.add(neighbor)
        
        print("Error: No path found!")
        return None
    
    def smooth_path(self, path, iterations=50):
        """
        Smooth the path by shortcutting when possible.
        
        Parameters:
            path: N×3 numpy array of waypoints
            iterations: number of smoothing iterations
            
        Returns:
            smoothed_path: N×3 numpy array of smoothed waypoints
        """
        if path is None or len(path) < 3:
            return path
        
        smoothed = path.copy()
        
        for _ in range(iterations):
            if len(smoothed) < 3:
                break
            
            # Try to connect random non-adjacent points
            i = np.random.randint(0, len(smoothed) - 2)
            j = np.random.randint(i + 2, len(smoothed))
            
            # Check if direct connection is collision-free
            if self._line_collision_free(smoothed[i], smoothed[j]):
                # Remove intermediate points
                smoothed = np.vstack([
                    smoothed[:i+1],
                    smoothed[j:]
                ])
        
        return smoothed
    
    def _line_collision_free(self, p1, p2, num_checks=20):
        """
        Check if a straight line between two points is collision-free.
        
        Parameters:
            p1, p2: 3D points (x, y, z)
            num_checks: number of points to check along the line
            
        Returns:
            True if line is collision-free, False otherwise
        """
        for i in range(num_checks + 1):
            alpha = i / num_checks
            point = (
                p1[0] + alpha * (p2[0] - p1[0]),
                p1[1] + alpha * (p2[1] - p1[1]),
                p1[2] + alpha * (p2[2] - p1[2])
            )
            
            if self.env.is_outside(point) or self.env.is_collide(point):
                return False
        
        return True


def plan_path(env, start, goal, resolution=0.5, smooth=True):
    """
    Convenience function to plan a path.
    
    Parameters:
        env: FlightEnvironment object
        start: tuple (x, y, z) - start position
        goal: tuple (x, y, z) - goal position
        resolution: grid resolution for A* (meters)
        smooth: whether to apply path smoothing
        
    Returns:
        path: N×3 numpy array of waypoints
    """
    planner = PathPlanner(env, resolution)
    path = planner.plan(start, goal)
    
    if path is not None and smooth:
        path = planner.smooth_path(path)
    
    return path
            











