from flight_environment import FlightEnvironment
from path_planner import plan_path
from trajectory_generator import generate_trajectory

env = FlightEnvironment(50)
start = (19,1,4)
goal = (2,18,1)

# --------------------------------------------------------------------------------------------------- #
# Call your path planning algorithm here. 
# The planner should return a collision-free path and store it in the variable `path`. 
# `path` must be an N×3 numpy array, where:
#   - column 1 contains the x-coordinates of all path points
#   - column 2 contains the y-coordinates of all path points
#   - column 3 contains the z-coordinates of all path points
# This `path` array will be provided to the `env` object for visualization.

print("Starting path planning...")
print(f"Start: {start}, Goal: {goal}")

# Use A* algorithm with 0.5m resolution and path smoothing
path = plan_path(env, start, goal, resolution=0.5, smooth=True)

if path is None:
    print("Failed to find a path!")
    exit(1)

print(f"Path found with {len(path)} waypoints")

# --------------------------------------------------------------------------------------------------- #


env.plot_cylinders(path)


# --------------------------------------------------------------------------------------------------- #
#   Call your trajectory planning algorithm here. The algorithm should
#   generate a smooth trajectory that passes through all the previously
#   planned path points.
#
#   After generating the trajectory, plot it in a new figure.
#   The figure should contain three subplots showing the time histories of
#   x, y, and z respectively, where the horizontal axis represents time (in seconds).
#
#   Additionally, you must also plot the previously planned discrete path
#   points on the same figure to clearly show how the continuous trajectory
#   follows these path points.

print("\nGenerating smooth trajectory...")

# Generate trajectory with 2.0 m/s average velocity
# The function automatically plots the trajectory
t, trajectory, traj_gen = generate_trajectory(path, velocity=2.0, dt=0.01, plot=True)

if trajectory is not None:
    print(f"Trajectory generated with {len(trajectory)} points")
    print(f"Total trajectory time: {t[-1]:.2f} seconds")
    
    # Optional: display velocity and acceleration profiles
    t_vel, velocities = traj_gen.get_velocity_profile()
    t_acc, accelerations = traj_gen.get_acceleration_profile()
    
    print(f"Max velocity: {velocities.max():.2f} m/s")
    print(f"Max acceleration: {accelerations.max():.2f} m/s²")
else:
    print("Failed to generate trajectory!")


# --------------------------------------------------------------------------------------------------- #



# You must manage this entire project using Git. 
# When submitting your assignment, upload the project to a code-hosting platform 
# such as GitHub or GitLab. The repository must be accessible and directly cloneable. 
#
# After cloning, running `python3 main.py` in the project root directory 
# should successfully execute your program and display:
#   1) the 3D path visualization, and
#   2) the trajectory plot.
#
# You must also include the link to your GitHub/GitLab repository in your written report.
