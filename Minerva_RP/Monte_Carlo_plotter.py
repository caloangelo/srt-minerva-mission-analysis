
from time import process_time, time
import datetime

from rocketpy import Environment, SolidMotor, Rocket, Flight
from Minerva_nominal import Env

import numpy as np
from numpy.random import normal, choice
from IPython.display import display

import matplotlib as mpl
import matplotlib.pyplot as plt

import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)
filename = filepath + "dispersion_analysis_outputs/minerva"

# Initialize variable to store all results
dispersion_general_results = []

dispersion_results = {
    "out_of_rail_time": [],
    "out_of_rail_velocity": [],
    "apogee_time": [],
    "apogee_altitude": [],
    "apogee_x": [],
    "apogee_y": [],
    "impact_time": [],
    "impact_x": [],
    "impact_y": [],
    "impact_velocity": [],
    "initial_static_margin": [],
    "out_of_rail_static_margin": [],
    "final_static_margin": [],
    "number_of_events": [],
    "max_velocity": [],
    "drogue_triggerTime": [],
    "drogue_inflated_time": [],
    "drogue_inflated_velocity": [],
    "main_triggerTime": [],
    "main_inflated_time": [],
    "main_inflated_velocity": [],
    "execution_time": [],
}

# Get all dispersion results
# Get file
dispersion_output_file = open(str(filename) + ".disp_outputs.txt", "r+")

# Read each line of the file and convert to dict
for line in dispersion_output_file:
    # Skip comments lines
    if line[0] != "{":
        continue
    # Eval results and store them
    flight_result = eval(line)
    dispersion_general_results.append(flight_result)
    for parameter_key, parameter_value in flight_result.items():
        dispersion_results[parameter_key].append(parameter_value)

# Close data file
dispersion_output_file.close()

# Print number of flights simulated
N = len(dispersion_general_results)
print("Number of simulations: ", N)

# # Out of Rail Time
# print(
#     f'Out of Rail Time -         Mean Value: {np.mean(dispersion_results["out_of_rail_time"]):0.3f} s'
# )
# print(
#     f'Out of Rail Time - Standard Deviation: {np.std(dispersion_results["out_of_rail_time"]):0.3f} s'
# )

# plt.figure()
# plt.hist(dispersion_results["out_of_rail_time"], bins=int(N**0.5))
# plt.title("Out of Rail Time")
# plt.xlabel("Time (s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Out of Raily Velocity
# print(
#     f'Out of Rail Velocity -         Mean Value: {np.mean(dispersion_results["out_of_rail_velocity"]):0.3f} m/s'
# )
# print(
#     f'Out of Rail Velocity - Standard Deviation: {np.std(dispersion_results["out_of_rail_velocity"]):0.3f} m/s'
# )

# plt.figure()
# plt.hist(dispersion_results["out_of_rail_velocity"], bins=int(N**0.5))
# plt.title("Out of Rail Velocity")
# plt.xlabel("Velocity (m/s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Apogee Time
# print(
#     f'Apogee Time -         Mean Value: {np.mean(dispersion_results["apogee_time"]):0.3f} s'
# )
# print(
#     f'Apogee Time - Standard Deviation: {np.std(dispersion_results["apogee_time"]):0.3f} s'
# )

# plt.figure()
# plt.hist(dispersion_results["apogee_time"], bins=int(N**0.5))
# plt.title("Apogee Time")
# plt.xlabel("Time (s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Apogee Altitude
# print(
#     f'Apogee Altitude -         Mean Value: {np.mean(dispersion_results["apogee_altitude"]):0.3f} m'
# )
# print(
#     f'Apogee Altitude - Standard Deviation: {np.std(dispersion_results["apogee_altitude"]):0.3f} m'
# )

# plt.figure()
# plt.hist(dispersion_results["apogee_altitude"], bins=int(N**0.5))
# plt.title("Apogee Altitude")
# plt.xlabel("Altitude (m)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Apogee X Position
# print(
#     f'Apogee X Position -         Mean Value: {np.mean(dispersion_results["apogee_x"]):0.3f} m'
# )
# print(
#     f'Apogee X Position - Standard Deviation: {np.std(dispersion_results["apogee_x"]):0.3f} m'
# )

# plt.figure()
# plt.hist(dispersion_results["apogee_x"], bins=int(N**0.5))
# plt.title("Apogee X Position")
# plt.xlabel("Apogee X Position (m)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Apogee Y Position
# print(
#     f'Apogee Y Position -         Mean Value: {np.mean(dispersion_results["apogee_y"]):0.3f} m'
# )
# print(
#     f'Apogee Y Position - Standard Deviation: {np.std(dispersion_results["apogee_y"]):0.3f} m'
# )

# plt.figure()
# plt.hist(dispersion_results["apogee_y"], bins=int(N**0.5))
# plt.title("Apogee Y Position")
# plt.xlabel("Apogee Y Position (m)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Impact Time
# print(
#     f'Impact Time -         Mean Value: {np.mean(dispersion_results["impact_time"]):0.3f} s'
# )
# print(
#     f'Impact Time - Standard Deviation: {np.std(dispersion_results["impact_time"]):0.3f} s'
# )

# plt.figure()
# plt.hist(dispersion_results["impact_time"], bins=int(N**0.5))
# plt.title("Impact Time")
# plt.xlabel("Time (s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Impact X Position
# print(
#     f'Impact X Position -         Mean Value: {np.mean(dispersion_results["impact_x"]):0.3f} m'
# )
# print(
#     f'Impact X Position - Standard Deviation: {np.std(dispersion_results["impact_x"]):0.3f} m'
# )

# plt.figure()
# plt.hist(dispersion_results["impact_x"], bins=int(N**0.5))
# plt.title("Impact X Position")
# plt.xlabel("Impact X Position (m)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Impact Y Position
# print(
#     f'Impact Y Position -         Mean Value: {np.mean(dispersion_results["impact_y"]):0.3f} m'
# )
# print(
#     f'Impact Y Position - Standard Deviation: {np.std(dispersion_results["impact_y"]):0.3f} m'
# )

# plt.figure()
# plt.hist(dispersion_results["impact_y"], bins=int(N**0.5))
# plt.title("Impact Y Position")
# plt.xlabel("Impact Y Position (m)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Impact Velocity
# print(
#     f'Impact Velocity -         Mean Value: {np.mean(dispersion_results["impact_velocity"]):0.3f} m/s'
# )
# print(
#     f'Impact Velocity - Standard Deviation: {np.std(dispersion_results["impact_velocity"]):0.3f} m/s'
# )

# plt.figure()
# plt.hist(dispersion_results["impact_velocity"], bins=int(N**0.5))
# plt.title("Impact Velocity")
# # plt.grid()
# plt.xlim(-35, 0)
# plt.xlabel("Velocity (m/s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Static Margin
# print(
#     f'Initial Static Margin -             Mean Value: {np.mean(dispersion_results["initial_static_margin"]):0.3f} c'
# )
# print(
#     f'Initial Static Margin -     Standard Deviation: {np.std(dispersion_results["initial_static_margin"]):0.3f} c'
# )

# print(
#     f'Out of Rail Static Margin -         Mean Value: {np.mean(dispersion_results["out_of_rail_static_margin"]):0.3f} c'
# )
# print(
#     f'Out of Rail Static Margin - Standard Deviation: {np.std(dispersion_results["out_of_rail_static_margin"]):0.3f} c'
# )

# print(
#     f'Final Static Margin -               Mean Value: {np.mean(dispersion_results["final_static_margin"]):0.3f} c'
# )
# print(
#     f'Final Static Margin -       Standard Deviation: {np.std(dispersion_results["final_static_margin"]):0.3f} c'
# )

# plt.figure()
# plt.hist(dispersion_results["initial_static_margin"], label="Initial", bins=int(N**0.5))
# plt.hist(
#     dispersion_results["out_of_rail_static_margin"],
#     label="Out of Rail",
#     bins=int(N**0.5),
# )
# plt.hist(dispersion_results["final_static_margin"], label="Final", bins=int(N**0.5))
# plt.legend()
# plt.title("Static Margin")
# plt.xlabel("Static Margin (c)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Maximum Velocity
# print(
#     f'Maximum Velocity -         Mean Value: {np.mean(dispersion_results["max_velocity"]):0.3f} m/s'
# )
# print(
#     f'Maximum Velocity - Standard Deviation: {np.std(dispersion_results["max_velocity"]):0.3f} m/s'
# )

# plt.figure()
# plt.hist(dispersion_results["max_velocity"], bins=int(N**0.5))
# plt.title("Maximum Velocity")
# plt.xlabel("Velocity (m/s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Number of Parachute Events
# plt.figure()
# plt.hist(dispersion_results["number_of_events"])
# plt.title("Parachute Events")
# plt.xlabel("Number of Parachute Events")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Drogue Parachute Trigger Time
# print(
#     f'Drogue Parachute Trigger Time -         Mean Value: {np.mean(dispersion_results["drogue_triggerTime"]):0.3f} s'
# )
# print(
#     f'Drogue Parachute Trigger Time - Standard Deviation: {np.std(dispersion_results["drogue_triggerTime"]):0.3f} s'
# )

# plt.figure()
# plt.hist(dispersion_results["drogue_triggerTime"], bins=int(N**0.5))
# plt.title("Drogue Parachute Trigger Time")
# plt.xlabel("Time (s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Drogue Parachute Fully Inflated Time
# print(
#     f'Drogue Parachute Fully Inflated Time -         Mean Value: {np.mean(dispersion_results["drogue_inflated_time"]):0.3f} s'
# )
# print(
#     f'Drogue Parachute Fully Inflated Time - Standard Deviation: {np.std(dispersion_results["drogue_inflated_time"]):0.3f} s'
# )

# plt.figure()
# plt.hist(dispersion_results["drogue_inflated_time"], bins=int(N**0.5))
# plt.title("Drogue Parachute Fully Inflated Time")
# plt.xlabel("Time (s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# # Drogue Parachute Fully Inflated Velocity
# print(
#     f'Drogue Parachute Fully Inflated Velocity -         Mean Value: {np.mean(dispersion_results["drogue_inflated_velocity"]):0.3f} m/s'
# )
# print(
#     f'Drogue Parachute Fully Inflated Velocity - Standard Deviation: {np.std(dispersion_results["drogue_inflated_velocity"]):0.3f} m/s'
# )

# plt.figure()
# plt.hist(dispersion_results["drogue_inflated_velocity"], bins=int(N**0.5))
# plt.title("Drogue Parachute Fully Inflated Velocity")
# plt.xlabel("Velocity m/s)")
# plt.ylabel("Number of Occurences")
# plt.show()

# Error Ellipses
# Import libraries
from imageio import imread
from matplotlib.patches import Ellipse

# Import background map
img = imread(filepath + "map/rampa_baita.jpg")

# Retrieve dispersion data por apogee and impact XY position
apogee_x = np.array(dispersion_results["apogee_x"])
apogee_y = np.array(dispersion_results["apogee_y"])
impact_x = np.array(dispersion_results["impact_x"])
impact_y = np.array(dispersion_results["impact_y"])


# Define function to calculate eigen values
def eigsorted(cov):
    vals, vecs = np.linalg.eigh(cov)
    order = vals.argsort()[::-1]
    return vals[order], vecs[:, order]


# Create plot figure
plt.figure(num=None, figsize=(8, 6), dpi=150, facecolor="w", edgecolor="k")
ax = plt.subplot(111)

# Calculate error ellipses for impact
impactCov = np.cov(impact_x, impact_y)
impactVals, impactVecs = eigsorted(impactCov)
impactTheta = np.degrees(np.arctan2(*impactVecs[:, 0][::-1]))
impactW, impactH = 2 * np.sqrt(impactVals)

# Draw error ellipses for impact
impact_ellipses = []
for j in [1, 2, 3]:
    impactEll = Ellipse(
        xy=(np.mean(impact_x), np.mean(impact_y)),
        width=impactW * j,
        height=impactH * j,
        angle=impactTheta,
        color="black",
    )
    impactEll.set_facecolor((0, 1, 0, 0.1)) # colore rgb, opacità
    impact_ellipses.append(impactEll)
    ax.add_artist(impactEll)

# Calculate error ellipses for apogee
apogeeCov = np.cov(apogee_x, apogee_y)
apogeeVals, apogeeVecs = eigsorted(apogeeCov)
apogeeTheta = np.degrees(np.arctan2(*apogeeVecs[:, 0][::-1]))
apogeeW, apogeeH = 2 * np.sqrt(apogeeVals)

# # Draw error ellipses for apogee
# for j in [1, 2, 3]:
#     apogeeEll = Ellipse(
#         xy=(np.mean(apogee_x), np.mean(apogee_y)),
#         width=apogeeW * j,
#         height=apogeeH * j,
#         angle=apogeeTheta,
#         color="black",
#     )
#     apogeeEll.set_facecolor((0, 1, 0, 0.2)) # colore rgb, opacità
#     ax.add_artist(apogeeEll)

# Draw launch point
plt.scatter(0, 0, s=30, marker="*", color="black", label="Launch Point")
# # Draw apogee points
# plt.scatter(
#     apogee_x, apogee_y, s=5, marker=".", color="green", label="Apogee"
# )
# Draw impact points
plt.scatter(
    impact_x, impact_y, s=1, marker=".", color="yellow", label="Landing points"
)
# # Draw real landing point
# plt.scatter(
#     411.89, -61.07, s=20, marker="X", color="red", label="Measured Landing Point"
# )

plt.legend()

# Add title and labels to plot
ax.set_title(
    "Apogee and Landing Points dispersion ellipses"
)
ax.set_ylabel("North (m)")
ax.set_xlabel("East (m)")

# Add background image to plot
# You can translate the basemap by changing dx and dy (in meters)
# dx = 0
# dy = 0
# plt.imshow(img, zorder=0, extent=[-1000 - dx, 1000 - dx, -1000 - dy, 1000 - dy])
# plt.axhline(0, color="black", linewidth=0.5)
# plt.axvline(0, color="black", linewidth=0.5)
# plt.xlim(-100, 700)
# plt.ylim(-300, 300)

dx = 0
dy = 0
zoom = 3.0
plt.imshow(img, zorder=0, extent=[-4096-dx,4096-dx,-2935-dy,2935-dy]) # in ordine inizio_x,fine_x,inizio_y,fine_y
plt.axhline(0, color="black", linewidth=0.5)
plt.axvline(0, color="black", linewidth=0.5)
plt.xlim(-4096/zoom, 4096/zoom) # qua e in imshow extent è la dimensione dell'immagine/2 in pixel
plt.ylim(-2935/zoom, 2935/zoom) # /2.5 per praticità

# Save plot and show result
plt.savefig(str(filename) + ".pdf", bbox_inches="tight", pad_inches=0)
plt.savefig(str(filename) + ".svg", bbox_inches="tight", pad_inches=0)

density_x = 10
density_y = 10
x = np.linspace(-4096/zoom, 4096/zoom, density_x)
y = np.linspace(-2935/zoom, 2935/zoom, density_y)
plt.xticks(x)
plt.yticks(y)

plt.show()
