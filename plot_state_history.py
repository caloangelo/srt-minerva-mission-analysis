
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

df = pd.read_csv('state_history_Rocket_FINAL.csv')

fig = plt.figure(figsize=(12, 8))
ax = fig.add_subplot(111, projection='3d')

extension_indices = df['extension_index'].unique()

colors = plt.cm.rainbow(np.linspace(0, 1, len(extension_indices)))

for idx, extension_idx in enumerate(extension_indices):
    data = df[df['extension_index'] == extension_idx]
    ax.scatter(data['x'], data['y'], data['z'], c=[colors[idx]], label=f'Extension {extension_idx}', s=1)

ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('3D Trajectory for Different Air Brake Extensions')

plt.show()