
from rocketpy import SolidMotor
import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)

L1350 = SolidMotor(
    thrust_source=filepath + "Cesaroni_4263L1350-P.csv",
    dry_mass=1.546,
    dry_inertia=(0.125, 0.125, 0.002), #incognita 
    center_of_dry_mass_position=0.486/2 - 0.486/3,    #OR
    grains_center_of_mass_position=0.486/2,  #OR
    burn_time=3.2, #I
    grain_number=3,     #I
    grain_separation=0.005,      #Incognita
    grain_density=1815,   
    grain_outer_radius=0.0375,
    grain_initial_inner_radius=0.0075,
    grain_initial_height=0.163, #OR
    nozzle_radius=0.033, #incognita
    throat_radius=0.011,
    interpolation_method="linear",
    nozzle_position=0,  #OR
    coordinate_system_orientation="nozzle_to_combustion_chamber",
)

K1085 = SolidMotor(
    thrust_source=filepath + "Cesaroni_2412K1085-P.csv",
    dry_mass=1.231,
    dry_inertia=(0.125, 0.125, 0.002), #incognita 
    center_of_dry_mass_position=0.486/2 - 0.486/3,    #OR
    grains_center_of_mass_position=0.486/2,  #OR
    burn_time=2.3, #I
    grain_number=3,     #I
    grain_separation=0.005,      #Incognita
    grain_density=1815,   
    grain_outer_radius=0.0375,
    grain_initial_inner_radius=0.0075,
    grain_initial_height=0.163, #OR
    nozzle_radius=0.033, #incognita
    throat_radius=0.011,
    interpolation_method="linear",
    nozzle_position=0,  #OR
    coordinate_system_orientation="nozzle_to_combustion_chamber",
)

K735 = SolidMotor(
    thrust_source=filepath + "Cesaroni_1955K735-P.csv",
    dry_mass=1.287,
    dry_inertia=(0.125, 0.125, 0.002), #incognita 
    center_of_dry_mass_position=0.486/2 - 0.486/3,    #OR
    grains_center_of_mass_position=0.486/2,  #OR
    burn_time=2.831, #I
    grain_number=3,     #I
    grain_separation=0.005,      #Incognita
    grain_density=1815,   
    grain_outer_radius=0.0375,
    grain_initial_inner_radius=0.0075,
    grain_initial_height=0.163, #OR
    nozzle_radius=0.033, #incognita
    throat_radius=0.011,
    interpolation_method="linear",
    nozzle_position=0,  #OR
    coordinate_system_orientation="nozzle_to_combustion_chamber",
)
K735.total_impulse=1961.42