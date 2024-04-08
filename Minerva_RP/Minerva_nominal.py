
from time import process_time, time
from rocketpy import Environment, Rocket, SolidMotor, Flight
import datetime
from motors.motors_used import L1350,K1085,K735
import Funzionators.OrkDecoder as od
import os
import matplotlib.pyplot as plt

def controller_function(
    time, sampling_rate, state, state_history, observed_variables, air_brakes
):
    # state = [x, y, z, vx, vy, vz, e0, e1, e2, e3, wx, wy, wz]
    altitude_ASL = state[2]
    altitude_AGL = altitude_ASL - Env.elevation
    vx, vy, vz = state[3], state[4], state[5]

    # Get winds in x and y directions
    wind_x, wind_y = Env.wind_velocity_x(altitude_ASL), Env.wind_velocity_y(altitude_ASL)

    # Calculate Mach number
    free_stream_speed = (
        (wind_x - vx) ** 2 + (wind_y - vy) ** 2 + (vz) ** 2
    ) ** 0.5
    mach_number = free_stream_speed / Env.speed_of_sound(altitude_ASL)

    # Get previous state from state_history
    previous_state = state_history[-1]
    previous_vz = previous_state[5]

    # If we wanted to we could get the returned values from observed_variables:
    # returned_time, deployment_level, drag_coefficient = observed_variables[-1]

    # Check if the rocket has reached burnout
    if time < motor.burn_out_time:
        return None
    if time >= motor.burn_out_time and total_airbrakes_deployment==0:
        air_brakes.deployment_level = 0
    elif time >= motor.burn_out_time and total_airbrakes_deployment==1:
        air_brakes.deployment_level = 1
    else:
        pass

motor = K735
total_airbrakes_deployment = None ### CONTROLLER FUNCTION ONGOING(not a necessity)
# None: simulate variable and controlled deployment
# 0: airbrakes totally retracted for the whole simulation 
# 1: airbrakes totally extracted for the whole simulation 

### PROGRAMM START ###

print('\033[92m'+"PROGRAMM RUNNING..."+'\033[0m')
initial_wall_time = time()
initial_cpu_time = process_time()

### ENVIRONMENT ###

date=datetime.datetime.utcnow() #non cambiare

Env = Environment(
    latitude=41.8100710357961,
    longitude=14.0538110826444,
    date=date
    #datum="WGS84",
)
Env.set_elevation(1197.2) # la calcola da lat,lon ma la metto per far girare offline

model_env = 1 
if model_env == 1:
    # Tomorrow's date in year, month, day, hour UTC format
    Env.set_atmospheric_model(type='Forecast', file='GFS') # richiede set_date sopra
elif model_env == 2:
    date = datetime.datetime(2024, 4, 5, 18)  #CAMBIARE QUESTA DATA 
    Env = Environment(
        latitude=41.8100710357961,
        longitude=14.0538110826444,
        date=date
        #datum="WGS84",
    )
    Env.set_atmospheric_model(type='Forecast',file='GFS',launchdate=date)
elif model_env == 3: 
    Env.set_atmospheric_model(
    type="custom_atmosphere",
    pressure=None, # None mette la International Standard Atmosphere
    temperature=None,
    wind_u=[(0, 5), (950, 5), (1000, 100), (1050, 5)], # Per aggiungere vento manuale (altezza,m/s), v è Nord e U è Est
    wind_v=[(0, -2), (500, 3), (1600, 2)],
    )
    print('CUSTOM ATMOSPHERE')
else:
    raise "modello vento non valito"

'''Per modificare l'atmopheric model bisogna cambiare la variabile model_env:
    1)GFS, vengono utilizzati gli ultimi dati atmosferci disponibili
    2)GFS, vengono utlizzati dati del giorno impostato nella variabile date, impostata nell' elif; non si 
    possono mettere date più lontane ai 10gg e l'ora deve essere0scelta tra 00, 6, 12, 18 UTC
    3)CUSTOM ATMOSPHERE, imposti i venti, temperatura, presisone come vuoi 
    4)ALTRE ATMOSFERE 
'''

### MINERVA ###

Minerva_mass = 7.430
Minerva_inertia = (4.078, 4.078, 0.015)
Rail_length, Inclination, Heading = 8, 85, 0
buttons_position_Minerva = (1.4, 0.5, 45) # upper, lower, angular
cd_s_main_parachute = 0.8*3.0643
cd_s_drogue_parachute = 0.8*0.2828
noise_drogue = (0, 8.3, 0.5)
noise_main = (0, 8.3, 0.5)

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)
power_off_drag_rocket = filepath + "drag/cd_minerva.csv"
power_on_drag_rocket = filepath + "drag/cd_minerva.csv"

Minerva = Rocket(
    radius=od.Naso_aftradius, #OR
    mass=Minerva_mass,    #OR
    inertia=Minerva_inertia,  #OR
    power_off_drag=str(power_off_drag_rocket),
    power_on_drag=str(power_on_drag_rocket),
    center_of_mass_without_motor=1.2,  #OR
    coordinate_system_orientation="tail_to_nose",
)
Minerva.add_motor(motor, position=0 )
#da chiedere 
rail_buttons = Minerva.set_rail_buttons(
    buttons_position_Minerva[0],
    buttons_position_Minerva[1],
    buttons_position_Minerva[2]
    )
nose_cone = Minerva.add_nose( 
    length=od.Naso_length, kind="lvhaack", position=od.Naso_position 
) 
fin_set = Minerva.add_trapezoidal_fins( 
    n=int(od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_fincount), 
    root_chord=od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_rootchord,  
    tip_chord=od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_tipchord,    
    span=od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_height,     
    position=od.Transizione_length+od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_rootchord+abs(od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_position),    
    cant_angle=od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_cant, 
    sweep_length=od.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_sweeplength, 
) 
tail = Minerva.add_tail( 
    top_radius=od.Transizione_foreradius,
    bottom_radius=od.Transizione_aftradius,
    length=od.Transizione_length,
    position=od.Transizione_position 
)  
air_brakes = Minerva.add_air_brakes(
    drag_coefficient_curve=filepath + "drag/cd_minerva+aerofreni.csv",
    controller_function=controller_function,
    sampling_rate=10,
    reference_area=None,
    clamp=True, # mette 0 o 1 se questi valori vengono superati
    initial_observed_variables=[0, 0, 0],
    override_rocket_drag=True, # se True il cd include razzo+aerofreni
    name="Minerva Air Brakes",
)
main = Minerva.add_parachute( # 8m/s
    name="main",
    cd_s=cd_s_main_parachute, # cd_s è cd*area    #OR
    trigger=400,      # ejection altitude in meters  
    sampling_rate= 105,
    lag=2,
    noise=noise_main,
)
drogue = Minerva.add_parachute( # 30m/s
    name="drogue",
    cd_s=cd_s_drogue_parachute,   #OR
    trigger='apogee',  # ejection at apogee
    sampling_rate=105,
    lag=2,
    noise=noise_drogue,
)


### FLIGHT SIMULATION ###

test_flight = Flight(
    rocket=Minerva, 
    environment=Env, 
    rail_length=Rail_length, 
    inclination=Inclination, 
    heading=Heading,
    time_overshoot=False,
    terminate_on_apogee=False,
    )


### PLOTS ###

test_flight.export_kml(file_name="test_flight.kml")
Env.all_info()
#air_brakes.all_info()
#K1085.all_info()
#L1350.all_info()
test_flight.all_info()
test_flight.info()
#Minerva.draw()

print('\033[92m'+f"Total CPU time: {process_time() - initial_cpu_time} s. Total wall time: {time() - initial_wall_time} s"+'\033[0m')

### DATA EXTRACTION ###

test_flight.export_data(filepath+'extracted_data/MachVsTempo.csv', 'mach_number', time_step=0.1)