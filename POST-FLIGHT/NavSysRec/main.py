import pandas as pd
import numpy as np
from pykalman import KalmanFilter
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"

data = pd.read_csv(filepath + ".data/cooked/final_data.csv")

data.dropna(inplace=True)

print("Columns:", data.columns)

data.columns = data.columns.str.strip()  # Rimuove eventuali spazi aggiuntivi prima e dopo il nome della colonna

accel_columns = ['A Value 1', 'A Value 2', 'A Value 3']

accel_data = data.loc[:, accel_columns].values
print(accel_data.shape)

initial_state = np.zeros(6)  # Assuming state is [x, y, z, vx, vy, vz]
initial_covariance = np.eye(6)  # Start with the identity matrix

# chatgpt here to bottom (it doesn't work)
# Convert timestamps to seconds
timestamps = data['Time (ms)'].values / 1000.0

# Compute time differences
dt_values = np.diff(timestamps)

# Compute mean dt
dt = np.mean(dt_values)

# Define the transition matrix
transition_matrix = np.array([
    [1, 0, 0, dt, 0, 0],
    [0, 1, 0, 0, dt, 0],
    [0, 0, 1, 0, 0, dt],
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1, 0],
    [0, 0, 0, 0, 0, 1],
])

# Define the process noise and measurement noise
process_noise = np.eye(6)  # Adjust as needed
measurement_noise = np.eye(3)  # Adjust as needed

# Define the observation matrix
observation_matrix = np.hstack([np.zeros((3, 3)), np.eye(3)])  # Adjust as needed

# Initialize the Kalman filter
kf = KalmanFilter(
    initial_state_mean=initial_state,
    initial_state_covariance=initial_covariance,
    transition_matrices=transition_matrix,
    transition_covariance=process_noise,
    observation_covariance=measurement_noise,
    observation_matrices=observation_matrix,
)

# Update the Kalman filter for each measurement
states, covariances = kf.filter(accel_data)
print(states)

# Extract Estimated Position
estimated_position = states[:, 3:]
print(estimated_position)

### chatgpt code ends here

# Plot the Trajectory
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.plot(estimated_position[:, 0], estimated_position[:, 1], estimated_position[:, 2], label='Estimated trajectory', color='b')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.legend()
plt.show()