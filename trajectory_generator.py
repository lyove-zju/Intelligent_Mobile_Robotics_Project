"""
In this file, you should implement your trajectory generation class or function.
Your method must generate a smooth 3-axis trajectory (x(t), y(t), z(t)) that 
passes through all the previously computed path points. A positional deviation 
up to 0.1 m from each path point is allowed.

You should output the generated trajectory and visualize it. The figure must
contain three subplots showing x, y, and z, respectively, with time t (in seconds)
as the horizontal axis. Additionally, you must plot the original discrete path 
points on the same figure for comparison.

You are expected to write the implementation yourself. Do NOT copy or reuse any 
existing trajectory generation code from others. Avoid using external packages 
beyond general scientific libraries such as numpy, math, or scipy. If you decide 
to use additional packages, you must clearly explain the reason in your report.
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline

# Use a clean plotting style for nicer figures, but ensure style exists
preferred_styles = ['seaborn-whitegrid', 'seaborn', 'ggplot', 'default']
for s in preferred_styles:
    if s in plt.style.available:
        plt.style.use(s)
        break


class TrajectoryGenerator:
    """
    Trajectory generator that creates smooth time-parameterized trajectories
    through a sequence of waypoints using cubic spline interpolation.
    """
    
    def __init__(self, path, velocity=2.0):
        """
        Initialize the trajectory generator.
        
        Parameters:
            path: N×3 numpy array of waypoints (x, y, z)
            velocity: average velocity in m/s for trajectory planning
        """
        self.path = np.array(path)
        self.velocity = velocity
        
        self.t_waypoints = None  # Time at each waypoint
        self.spline_x = None
        self.spline_y = None
        self.spline_z = None
        
        self.t_trajectory = None  # Time samples for trajectory
        self.trajectory = None    # N×3 array of (x, y, z) positions
        
    def _compute_path_length(self):
        """
        Compute cumulative path length at each waypoint.
        
        Returns:
            distances: array of cumulative distances from start
        """
        distances = [0.0]
        
        for i in range(1, len(self.path)):
            segment_length = np.linalg.norm(self.path[i] - self.path[i-1])
            distances.append(distances[-1] + segment_length)
        
        return np.array(distances)
    
    def generate(self, dt=0.01):
        """
        Generate a smooth trajectory through the waypoints.
        
        Parameters:
            dt: time step for trajectory sampling (seconds)
            
        Returns:
            t: array of time values
            trajectory: N×3 array of (x, y, z) positions at each time step
        """
        if len(self.path) < 2:
            print("Error: Path must contain at least 2 waypoints")
            return None, None
        
        # Compute time at each waypoint based on path length and velocity
        distances = self._compute_path_length()
        self.t_waypoints = distances / self.velocity
        
        # Create cubic splines for each axis
        self.spline_x = CubicSpline(self.t_waypoints, self.path[:, 0], bc_type='clamped')
        self.spline_y = CubicSpline(self.t_waypoints, self.path[:, 1], bc_type='clamped')
        self.spline_z = CubicSpline(self.t_waypoints, self.path[:, 2], bc_type='clamped')
        
        # Generate trajectory at regular time intervals
        total_time = self.t_waypoints[-1]
        self.t_trajectory = np.arange(0, total_time + dt, dt)
        
        x_traj = self.spline_x(self.t_trajectory)
        y_traj = self.spline_y(self.t_trajectory)
        z_traj = self.spline_z(self.t_trajectory)
        
        self.trajectory = np.column_stack([x_traj, y_traj, z_traj])
        
        return self.t_trajectory, self.trajectory
    
    def plot(self, show=True):
        """
        Plot the trajectory with three subplots for x, y, z vs time.
        Also plots the original waypoints for comparison.
        
        Parameters:
            show: whether to call plt.show() at the end
        """
        if self.trajectory is None:
            print("Error: Generate trajectory first using generate() method")
            return

        fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
        fig.suptitle('Trajectory: Position vs Time', fontsize=14, y=0.95)

        labels = ['X Position (m)', 'Y Position (m)', 'Z Position (m)']
        colors = ['#D9534F', '#5CB85C', '#5DA5FF']

        for i, (ax, label, color) in enumerate(zip(axes, labels, colors)):
            # Plot continuous trajectory
            ax.plot(self.t_trajectory, self.trajectory[:, i], 
                   color=color, linewidth=2.5, label='Trajectory')

            # Plot discrete waypoints with slightly larger markers and black edge
            ax.scatter(self.t_waypoints, self.path[:, i], 
                      color=color, s=70, marker='o', 
                      edgecolors='black', linewidths=1.2,
                      label='Waypoints', zorder=6)

            ax.set_ylabel(label, fontsize=10)
            ax.grid(True, linestyle=':', alpha=0.5)
            ax.legend(loc='upper right', fontsize=9)

        axes[-1].set_xlabel('Time (s)', fontsize=10)
        plt.tight_layout(rect=[0, 0, 1, 0.96])

        # Small 3D inset to show spatial trajectory (if mpl_toolkits available)
        try:
            from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
            ax3d = fig.add_axes([0.66, 0.62, 0.28, 0.28], projection='3d')
            ax3d.plot(self.trajectory[:, 0], self.trajectory[:, 1], self.trajectory[:, 2],
                      color='tomato', linewidth=2)
            ax3d.scatter(self.path[:, 0], self.path[:, 1], self.path[:, 2],
                         color='tomato', s=30, edgecolors='k')
            ax3d.set_xticks([]); ax3d.set_yticks([]); ax3d.set_zticks([])
            ax3d.set_title('Spatial Trajectory', fontsize=9)
        except Exception:
            pass

        if show:
            plt.show()

        return fig
    
    def get_velocity_profile(self):
        """
        Compute velocity profile along the trajectory.
        
        Returns:
            t: time array
            velocities: array of velocity magnitudes at each time step
        """
        if self.trajectory is None:
            print("Error: Generate trajectory first")
            return None, None
        
        # Compute velocities using spline derivatives
        vx = self.spline_x(self.t_trajectory, 1)
        vy = self.spline_y(self.t_trajectory, 1)
        vz = self.spline_z(self.t_trajectory, 1)
        
        velocities = np.sqrt(vx**2 + vy**2 + vz**2)
        
        return self.t_trajectory, velocities
    
    def get_acceleration_profile(self):
        """
        Compute acceleration profile along the trajectory.
        
        Returns:
            t: time array
            accelerations: array of acceleration magnitudes at each time step
        """
        if self.trajectory is None:
            print("Error: Generate trajectory first")
            return None, None
        
        # Compute accelerations using spline second derivatives
        ax = self.spline_x(self.t_trajectory, 2)
        ay = self.spline_y(self.t_trajectory, 2)
        az = self.spline_z(self.t_trajectory, 2)
        
        accelerations = np.sqrt(ax**2 + ay**2 + az**2)
        
        return self.t_trajectory, accelerations


def generate_trajectory(path, velocity=2.0, dt=0.01, plot=True):
    """
    Convenience function to generate and plot a trajectory.
    
    Parameters:
        path: N×3 numpy array of waypoints (x, y, z)
        velocity: average velocity in m/s
        dt: time step for trajectory sampling (seconds)
        plot: whether to plot the trajectory
        
    Returns:
        t: array of time values
        trajectory: N×3 array of (x, y, z) positions
        generator: TrajectoryGenerator object for further analysis
    """
    generator = TrajectoryGenerator(path, velocity)
    t, trajectory = generator.generate(dt)
    
    if plot and trajectory is not None:
        generator.plot(show=True)
    
    return t, trajectory, generator

