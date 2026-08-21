import math
import matplotlib.pyplot as plt

# Variables
FINAL_X = 6.0452 # Meters
FINAL_Y = 0.0 # Meters
ANGLE = math.radians(20) # Converts angle to radians

# Measurable variables
GROUND_TO_GEAR = 0.0825 # Meters
GEAR_TO_BARREL = 0.1675 # Meters
GROUND_TO_TARGET = 0.20 # Meters
BASE_FRONT_TO_LAUNCH_POINT = 0.0675 # Meters

# Constants
MASS = 0.0027 # Kilograms
BALL_RADIUS = 0.02 # Meters
WHEEL_RADIUS = 0.036 # Meters
AIR_DENSITY = 1.1762 # kg/m^3
DRAG_COEF = 0.48
GRAVITY = 9.8054 # m/s^2
TIME_DIFF = 0.005 # Difference in points
DELTA_GOAL = 0.01
DIFF_FACTOR = 0.75
MAX_ITER = 1_000

area = math.pi * BALL_RADIUS**2
drag_factor = (0.5 * AIR_DENSITY * DRAG_COEF * area) / MASS
init_vel = (FINAL_X / math.cos(ANGLE)) * math.sqrt(GRAVITY / (2 * (FINAL_X * math.tan(ANGLE) - FINAL_Y)))


# Get the path and distance of the object to the goal
def get_drag_path_info(vel, plot=False, color="blue", label=None):
    # Set initial point as the origin
    pos_x = 0
    pos_y = 0
    label_drawn = False
    
    # Calculate directional velocities
    vel_x = vel * math.cos(ANGLE)
    vel_y = vel * math.sin(ANGLE)
    
    while ((pos_y >= FINAL_Y or vel_y >= 0) and pos_x < FINAL_X):
        # Update speed
        speed = math.sqrt(vel_x**2 + vel_y**2)

        # Calculate accelerations
        acc_x = -drag_factor * speed * vel_x
        acc_y = -GRAVITY - drag_factor * speed * vel_y

        # Update velocities
        vel_x =  vel_x + (acc_x * TIME_DIFF)
        vel_y =  vel_y + (acc_y * TIME_DIFF)

        # Update positions
        pos_x = pos_x + (vel_x * TIME_DIFF)
        pos_y = pos_y + (vel_y * TIME_DIFF)

        # Plot if needed
        if plot:
            if label and not label_drawn:
                plt.scatter(pos_x, pos_y, color=color, label=label)
                label_drawn = True
            else:
                plt.scatter(pos_x, pos_y, color=color)

    # Return the final distance
    if pos_x < FINAL_X:
        dist = pos_x - FINAL_X
    else:
        dist = pos_y - FINAL_Y
    return dist


# Get the path of the object to the goal
def get_reg_path_info(vel, plot=False, color="lime", label=None):
    # Set initial point as the origin
    pos_x = 0
    pos_y = 0
    label_drawn = False

    # Calculate directional velocities
    vel_x = vel * math.cos(ANGLE)
    vel_y = vel * math.sin(ANGLE)

    while pos_x < FINAL_X and pos_y >= 0:
        # Calculate accelerations without air drag
        acc_x = 0
        acc_y = -GRAVITY

        # Update velocities
        vel_x = vel_x + (acc_x * TIME_DIFF)
        vel_y = vel_y + (acc_y * TIME_DIFF)

        # Update positions
        pos_x = pos_x + (vel_x * TIME_DIFF)
        pos_y = pos_y + (vel_y * TIME_DIFF)

        # Plot if needed
        if plot:
            if label and not label_drawn:
                plt.scatter(pos_x, pos_y, color=color, label=label)
                label_drawn = True
            else:
                plt.scatter(pos_x, pos_y, color=color)
    
    return


# Update the velocity of the shot
def update_shot(vel, dist):
    vel = vel - (dist * DIFF_FACTOR)
    return vel  


def set_correct_position(pos, angles):
    """Adjust the shot launch position based on the provided launch angle."""
    theta = getattr(angles, "theta", None)
    if theta is None:
        theta = angles["theta"]

    if hasattr(pos, "delta_x") and hasattr(pos, "delta_y"):
        pos.delta_x += BASE_FRONT_TO_LAUNCH_POINT + ((GEAR_TO_BARREL + BALL_RADIUS) * math.sin(theta))
        pos.delta_y += GROUND_TO_TARGET - GROUND_TO_GEAR - ((GEAR_TO_BARREL + BALL_RADIUS) * math.cos(theta))
    else:
        pos["delta_x"] += BASE_FRONT_TO_LAUNCH_POINT + ((GEAR_TO_BARREL + BALL_RADIUS) * math.sin(theta))
        pos["delta_y"] += GROUND_TO_TARGET - GROUND_TO_GEAR - ((GEAR_TO_BARREL + BALL_RADIUS) * math.cos(theta))


# Use functions
def main():  
    # Initialize graph first
    plt.figure(figsize=(10, 6))

    # Set launch position using the current shot angle
    pos = {"delta_x": 0.0, "delta_y": 0.0}
    angles = {"theta": ANGLE}
    set_correct_position(pos, angles)

    # Plot the ideal scenario path
    get_reg_path_info(init_vel, True, "lime", "No drag")

    # Loop variables
    vel = 2 * init_vel
    dist = math.inf

    for i in range(MAX_ITER):
        dist = get_drag_path_info(vel)
        if (abs(dist) > DELTA_GOAL):
            vel = update_shot(vel, dist)
        else:
            break

    # Plot the air resistance path
    get_drag_path_info(vel, True, "blue", "Quadratic drag")

    # Print the number of iterations
    print("Iterations: " + str(i))
    print()

    # Print final distances from the goal
    print("X Distance: " + str(pos["delta_x"] + FINAL_X))
    print("Y Distance: " + str(pos["delta_y"] + FINAL_Y))
    print("Theta: " + str(math.degrees(angles["theta"])))
    print()

    # Print launch info
    print("Launch Velocity: " + str(vel))
    print("Launch RPM: " + str(vel/WHEEL_RADIUS * 30 / math.pi))

    # Plot the goal
    plt.scatter(FINAL_X, FINAL_Y, color="red", label="Target")

    # Show the graph
    plt.title("Path Traveled", fontsize=16)
    plt.xlabel("X Distance (m)", fontsize=12)
    plt.ylabel("Y Distance (m)", fontsize=12)
    plt.axis("equal")
    plt.grid(True, alpha=0.3)
    plt.margins(0.10)
    plt.legend(fontsize="small", loc="upper left", bbox_to_anchor=(1, 1))
    plt.tight_layout()
    plt.show()


main()