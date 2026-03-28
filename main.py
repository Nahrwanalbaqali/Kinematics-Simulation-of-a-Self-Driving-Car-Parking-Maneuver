import numpy as np
import matplotlib.pyplot as plt
import math

# 1. DEFINE VEHICLE PARAMETERS
L = 2.7  # Wheelbase in meters (average sedan)
max_steer = 0.6  # Maximum steering angle in radians (approx 34.4 degrees)
v = -1.0  # Constant reverse speed (meters per second)

# 2. SIMULATION SETUP
dt = 0.1  # Time step in seconds
T_total = 10.0  # Total time for the parking maneuver in seconds
time_steps = np.arange(0, T_total, dt)

# Initialize arrays to store data for plotting
x_hist, y_hist, theta_hist = [], [], []
v_hist, delta_hist = [], []

# Initial state of the vehicle (Starting position alongside the spot)
x, y, theta = 0.0, 0.0, 0.0

# 3. RUN THE FORWARD KINEMATIC SIMULATION
for t in time_steps:
    # Trajectory Planning (Control Inputs)
    # Smooth cosine wave: starts steering hard right (-), smoothly transitions to hard left (+)
    delta = -max_steer * math.cos((math.pi * t) / T_total)

    # Save current state and inputs for plotting
    x_hist.append(x)
    y_hist.append(y)
    theta_hist.append(theta)
    v_hist.append(v)
    delta_hist.append(delta)

    # Kinematic Bicycle Model Equations (Euler Integration)
    # Calculate the vehicle's new position and heading for the NEXT time step
    x_new = x + v * math.cos(theta) * dt
    y_new = y + v * math.sin(theta) * dt
    theta_new = theta + (v / L) * math.tan(delta) * dt

    # Overwrite old state with new state
    x, y, theta = x_new, y_new, theta_new

# 4. GENERATE REQUIRED PLOTS
# Set up a 2x2 grid of plots to fit everything neatly
plt.figure(figsize=(12, 8))
plt.suptitle("Autonomous Parallel Parking: Kinematic Simulation Results", fontsize=16)

# Plot 1: The Vehicle's Path (X vs Y) - Overhead View
plt.subplot(2, 2, 1)
plt.plot(x_hist, y_hist, 'b-', linewidth=2, label="Center of Rear Axle")
plt.plot(x_hist[0], y_hist[0], 'go', label="Start")
plt.plot(x_hist[-1], y_hist[-1], 'ro', label="End")
plt.title("Vehicle Trajectory (Lateral Translation)")
plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.grid(True)
plt.legend()
plt.axis('equal')  # Crucial: ensures the X and Y axes share the same scale

# Plot 2: Steering Angle Input over Time
plt.subplot(2, 2, 2)
plt.plot(time_steps, delta_hist, 'r-', linewidth=2)
plt.title("Steering Input over Time")
plt.xlabel("Time (s)")
plt.ylabel("Steering Angle (rad)")
plt.axhline(0, color='black', linewidth=0.5, linestyle='--')
plt.grid(True)

# Plot 3: Vehicle Heading (Orientation) over Time
plt.subplot(2, 2, 3)
plt.plot(time_steps, theta_hist, 'g-', linewidth=2)
plt.title("Vehicle Heading over Time")
plt.xlabel("Time (s)")
plt.ylabel("Heading Angle (rad)")
plt.axhline(0, color='black', linewidth=0.5, linestyle='--')
plt.grid(True)

# Plot 4: Velocity Input over Time
plt.subplot(2, 2, 4)
plt.plot(time_steps, v_hist, 'm-', linewidth=2)
plt.title("Velocity Input over Time")
plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.ylim(-1.5, 0.5)  # Scale the Y-axis to clearly show the constant negative velocity
plt.grid(True)

# Adjust layout and display the plots
plt.tight_layout(rect=[0, 0.03, 1, 0.95])
plt.show()