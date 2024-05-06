
from time import process_time, time
from rocketpy import Environment, Rocket, SolidMotor, Flight
from rocketpy.plots.compare import CompareFlights
import datetime
from motors.motors_used import D9
import Funzionators.OrkDecoder as od
import os
import matplotlib.pyplot as plt
from colorama import Fore,Back,Style

### PROGRAMM START ###
    
initial_wall_time = time()
initial_cpu_time = process_time()


### MARK: PARAMETERS 

motor = D9

Rocket_mass = 0.421 #+ payload_mass # without motor
Rocket_inertia = (0.01, 0.1, 0.001)
Rail_length, Inclination, Heading = 5, 85, 200

cd_s_main_parachute = 0.4*0.6
cd_s_drogue_parachute = 0.4*0.6

# CAMBIARE QUA PER SIMULARE I FAILURE
drogue_trigger = 'apogee'
main_trigger = 0

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)
power_off_drag_rocket = filepath + "drag/cd_Rocket.csv"
power_on_drag_rocket = filepath + "drag/cd_Rocket.csv"


### MARK: ENVIRONMENT 

date=datetime.datetime.utcnow() #non cambiare

latitude_rampa=41.8100710357961 # baita
longitude_rampa=14.0538110826444

Env = Environment(
    latitude=latitude_rampa,
    longitude=longitude_rampa,
    date=date
    #datum="WGS84",
)
Env.set_atmospheric_model(
type="custom_atmosphere",
pressure=None, # None mette la International Standard Atmosphere
temperature=None,
# wind_u=[(1415+0, 2.28), (1415+1000, 3.43), (1415+1500, 5.73)], # u = EST
# wind_v=[(1415+0, 3.27), (1415+1000, 4.91), (1415+1500, 8.19)], # v = NORD
# wind_u=[(1415+0, -5), (1415+1000, -7), (1415+1500, -9)], # u = EST
# wind_v=[(1415+0, 5), (1415+1000, 7), (1415+1500, 9)], # v = NORD
)
Env.set_elevation(1415)
#print('CUSTOM ATMOSPHERE')

### MARK: ROCKET 
Rocket = Rocket(
    radius=od.Naso_aftradius, #OR
    mass=Rocket_mass,    #OR
    inertia=Rocket_inertia,  #OR
    power_off_drag=str(power_off_drag_rocket),
    power_on_drag=str(power_on_drag_rocket),
    center_of_mass_without_motor=0.25,  #OR
    coordinate_system_orientation="tail_to_nose",
)
nose_cone = Rocket.add_nose(
    length=od.Naso_length, kind="lvhaack", position=od.Naso_position
    ) 
main = Rocket.add_parachute( 
    name="main",
    cd_s=cd_s_main_parachute, # cd_s è cd*area 
    trigger=main_trigger,      # ejection altitude in meters  
    sampling_rate= 105,
    lag=0,
    noise=(0, 0, 0),
)
drogue = Rocket.add_parachute(
    name="drogue",
    cd_s=cd_s_drogue_parachute,
    trigger=drogue_trigger,  # ejection at apogee
    sampling_rate=105,
    lag=0,
    noise=(0, 0, 0),
)
fin_set = Rocket.add_trapezoidal_fins( 
    n=int(od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_fincount), 
    root_chord=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_rootchord,
    tip_chord=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_tipchord,    
    span=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_height,     
    position=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_rootchord+abs(od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_position),    
    cant_angle=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_cant, 
    sweep_length=od.Corpo_Pinne_trapezoidali_Pinne_trapezoidali_sweeplength, 
    ) 
Rocket.add_motor(motor, 0)

### MARK: FLIGHT SIMULATION 

def sim(Rail_length, Inclination, Heading):

    print('\033[92m'+"NOMINAL RUNNING..."+'\033[0m')

    test_flight = Flight(
        rocket=Rocket, 
        environment=Env, 
        rail_length=Rail_length, 
        inclination=Inclination, 
        heading=Heading,
        time_overshoot=600,
        terminate_on_apogee=False,
        name="TA flight test"
    )
            

    ### MARK: PLOTS AND DATA EXTRACTION 

    #test_flight.all_info()
    test_flight.info()
    #test_flight.plots.flight_path_angle_data()
    test_flight.plots.trajectory_3d()
        
    #Env.all_info()

    #D9.all_info()
        
    #Rocket.draw()

    print('\033[92m'+f"Total CPU time: {process_time() - initial_cpu_time} s. Total wall time: {time() - initial_wall_time} s"+'\033[0m')


if __name__ == "__main__":
    sim(Rail_length=5, Inclination=83, Heading=0)