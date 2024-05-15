import pandas as pd
import numpy as np
from pykalman import KalmanFilter
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"

data = pd.read_csv(filepath + ".data/cooked/final_data.csv")

# Rimuovi le righe con valori mancanti
data.dropna(inplace=True)

# Esaminiamo i nomi delle colonne lette
print("Columns:", data.columns)

# Se ci sono spazi aggiuntivi o altri caratteri non visibili, possiamo rimuoverli
data.columns = data.columns.str.strip()  # Rimuove eventuali spazi aggiuntivi prima e dopo il nome della colonna

# Ora possiamo estrarre i dati senza problemi
accel_columns = ['A Value 1', 'A Value 2', 'A Value 3']
gyro_columns = ['G Value 1', 'G Value 2', 'G Value 3']
mag_columns = ['M Value 1', 'M Value 2', 'M Value 3']

# Estrai i dati dell'accelerometro, giroscopio e magnetometro
accel_data = data.loc[:, accel_columns].values
print(accel_data.shape)
gyro_data = data.loc[:, gyro_columns].values
print(gyro_data.shape)
mag_data = data.loc[:, mag_columns].values
print(mag_data.shape)

# Define Kalman Filter
kf = KalmanFilter(n_dim_obs=9, n_dim_state=9)

# Initial State Estimate (for example, all zeros)
initial_state_mean = np.zeros(9)

# Initial State Covariance
initial_state_covariance = np.eye(9)

# Process Noise Covariance (tune according to noise characteristics)
kf.process_noise_cov = 0.01 * np.eye(9)

# Use Kalman Filter to Estimate Position
filtered_state_means, _ = kf.filter(np.concatenate((accel_data, gyro_data, mag_data), axis=1))

# Extract Estimated Position
estimated_position = filtered_state_means[:, :3]

# Plot the Trajectory
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.plot(estimated_position[:, 0], estimated_position[:, 1], estimated_position[:, 2], label='Estimated trajectory', color='b')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.legend()
plt.show()