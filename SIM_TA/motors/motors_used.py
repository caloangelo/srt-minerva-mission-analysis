
from rocketpy import SolidMotor
import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)

D9 = SolidMotor(
    thrust_source=filepath + "x3Klima_D9.csv",
    dry_mass=0.0109,
    dry_inertia=(0.065, 0.065, 0.001),  
    center_of_dry_mass_position=0.035,    
    grains_center_of_mass_position=0.035,  
    burn_time=2.242, #I
    grain_number=1,     #I
    grain_separation=0.005,     
    grain_density=1815,   
    grain_outer_radius=0.018,
    grain_initial_inner_radius=0.0075,
    grain_initial_height=0.07, #OR
    nozzle_radius=0.018, 
    throat_radius=0.006,
    interpolation_method="linear",
    nozzle_position=0,  #OR
    coordinate_system_orientation="nozzle_to_combustion_chamber",
)
D9.total_impulse=59.886