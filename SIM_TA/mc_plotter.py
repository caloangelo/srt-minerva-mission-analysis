
from time import process_time, time
import datetime

from rocketpy import Environment, SolidMotor, Rocket, Flight
from nominal import Env

import numpy as np
from numpy.random import normal, choice
from IPython.display import display

import matplotlib as mpl
import matplotlib.pyplot as plt

import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)
filename = filepath + "dispersion_analysis_outputs/razzo"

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

def draw_ellipses(ramp, zoom):
        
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
        "Landing Points dispersion ellipses"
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

    # RAMPA NORD
    if ramp == 1:
        dx = 0
        dy = 0
    # RAMPA SUD
    if ramp == 2:
        dx = -220
        dy = -280
    #zoom = 2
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


if __name__ == "__main__":
    draw_ellipses(ramp=1, zoom=2)