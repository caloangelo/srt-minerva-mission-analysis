from time import process_time, time
from rocketpy import Environment, Rocket, SolidMotor, Flight
from rocketpy.plots.compare import CompareFlights
import datetime
from motors.motors_used import L1350, K1085, K735
from Funzionators.Interpolatorz import reader_lut
import Funzionators.OrkDecoder as od
import os
import matplotlib.pyplot as plt
import numpy as np

state_history_Rocket = []
def controller_function_lut(
    time, sampling_rate, state, state_history, observed_variables, air_brakes
    ):
    # state = [x, y, z, vx, vy, vz, e0, e1, e2, e3, wx, wy, wz]
    altitude_ASL = state[2]
    altitude_AGL = altitude_ASL - Env.elevation
    vx, vy, vz = state[3], state[4], state[5]
    previous_dep=0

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

    if time < motor.burn_out_time:
        return None
    if time >= motor.burn_out_time:    
        total_airbrakes_deployment= reader_lut(altitude_AGL,vz,path_lut)
        if total_airbrakes_deployment is not None:
            previous_dep = total_airbrakes_deployment
            air_brakes.deployment_level = total_airbrakes_deployment
        elif total_airbrakes_deployment == None:
            air_brakes.deployment_level = previous_dep

    # If we wanted to we could get the returned values from observed_variables:
    # returned_time, deployment_level, drag_coefficient = observed_variables[-1]

    state_history_Rocket.append(state_history)
 
def controller_function(
    time, sampling_rate, state, state_history, observed_variables, air_brakes
    ):
    # state = [x, y, z, vx, vy, vz, e0, e1, e2, e3, wx, wy, wz]
    altitude_ASL = state[2]
    altitude_AGL = altitude_ASL - Env.elevation
    vx, vy, vz = state[3], state[4], state[5]
    previous_dep=0

    # Get winds in x and y directions
    wind_x, wind_y = Env.wind_velocity_x(altitude_ASL), Env.wind_velocity_y(altitude_ASL)

    # Calculate Mach number
    free_stream_speed = (
        (wind_x - vx) * 2 + (wind_y - vy) * 2 + (vz) * 2
    ) * 0.5
    mach_number = free_stream_speed / Env.speed_of_sound(altitude_ASL)

    # Get previous state from state_history
    previous_state = state_history[-1]
    previous_vz = previous_state[5]

    if time < motor.burn_out_time:
        return None
    if time >= motor.burn_out_time:
        if total_airbrakes_deployment is not None:
            air_brakes.deployment_level = total_airbrakes_deployment
        elif total_airbrakes_deployment == None:
            air_brakes.deployment_level = 0

    # If we wanted to we could get the returned values from observed_variables:
    # returned_time, deployment_level, drag_coefficient = observed_variables[-1]

    state_history_Rocket.append(state_history)

### MARK: PARAMETERS 

Minerva_mass = 6.972 # without motor
Minerva_inertia = (4.078, 4.078, 0.015)
Rail_length, Inclination, Heading = 3, 87, 180
buttons_position_Minerva = (1.4, 0.5, 45) # upper, lower, angular

cd_s_main_parachute = 1.21*1.4741
cd_s_drogue_parachute = 0.8*0.28
noise_drogue = (0, 8.3, 0.5)
noise_main = (0, 8.3, 0.5)
drogue_trigger = 'apogee'
main_trigger = 450

save_state = True

motor = K735
model_environment = 3
'''Per modificare l'atmopheric model bisogna cambiare la variabile model_environment:
    1)GFS, vengono utilizzati gli ultimi dati atmosferci disponibili
    2)GFS, vengono utlizzati dati del giorno impostato nella variabile date, impostata nell' elif; non si 
    possono mettere date più lontane ai 10gg e l'ora deve essere0scelta tra 00, 6, 12, 18 UTC
    3)CUSTOM ATMOSPHERE, imposti i venti, temperatura, presisone come vuoi 
    4)ALTRE ATMOSFERE 
'''

# Simulation Settings
total_airbrakes_deployment = 0 # <-----------------------------------------------------------------------------------------------------

'''
    CONTROLLER FUNCTION ONGOING (not a necessity)
    None: simulate variable and controlled deployment
    0: airbrakes totally retracted for the whole simulation 
    1: airbrakes totally extracted for the whole simulation 
'''

payload_release  = False
payload_mass = 1.000 ; payload_inertia = (0.1, 0.1, 0.001)
payload_power_off_drag = 0.5 ; payload_power_on_drag = 0.5
'''
    True se vogliamo dividere razzo e payload
    False per simulazione classica senza espulsione payload
    se True, inserire le opportune variabili
'''

comparing_flights = False  
comparing_inclinations = [85, 75, 60]
comparing_headings = [90, 135]
'''
    True se si vogliono simulare più traiettorie al variare dei parametri qui sopra
    False per simulare singola traiettoria
    SE TRUE impostare payload realease su False
'''

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)
power_off_drag_rocket = filepath + "drag/cd_minerva.csv"
power_on_drag_rocket = filepath + "drag/cd_minerva.csv"
cd_minerva_plus_airbrakes = filepath + "drag/cd_minerva+aerofreni.csv"
path_lut= filepath + "lookuptable/lookuptable_finale.csv"


### MARK: PROGRAMM START 
    
print('\033[92m'+"NOMINAL RUNNING..."+'\033[0m')
initial_wall_time = time()
initial_cpu_time = process_time()


### MARK: ENVIRONMENT 

date=datetime.datetime.utcnow() #non cambiare

latitude_rampa=41.8100710357961 # rampa sulla baita
longitude_rampa=14.0538110826444

Env = Environment(
    latitude=latitude_rampa,
    longitude=longitude_rampa,
    date=date
    #datum="WGS84",
)
#Env.set_elevation(1415)


if model_environment == 1:
    # Tomorrow's date in year, month, day, hour UTC format
    Env.set_atmospheric_model(type='Forecast', file='GFS') # richiede set_date sopra
elif model_environment == 2:
    date = datetime.datetime(year=2024, month=4, day=5, hour=18)  #CAMBIARE QUESTA DATA 
    Env = Environment(
        latitude=latitude_rampa,
        longitude=longitude_rampa,
        date=date
        #datum="WGS84",
    )
    Env.set_atmospheric_model(type='Forecast',file='GFS',launchdate=date)
elif model_environment == 3: 
    Env.set_atmospheric_model(
    type="custom_atmosphere",
    pressure=None, # None mette la International Standard Atmosphere
    temperature=None,
    # wind_u=[(0, 5), (950, 5), (1000, 100), (1050, 5)], # Per aggiungere vento manuale (altezza,m/s), v è Nord e U è Est
    # wind_v=[(0, -2), (500, 3), (1600, 2)],
    )
    Env.set_elevation(1415)
    
else:
    raise "modello vento non valito"



### MARK: MINERVA 

if payload_release and comparing_flights: raise Exception("Non ancora implementata simulazione con rilascio payload e comparazione di diversi assetti di volo, impostare 'payload_release' su False")

if payload_release: Minerva_mass+=payload_mass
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
# rail_buttons = Minerva.set_rail_buttons(
#     buttons_position_Minerva[0],
#     buttons_position_Minerva[1],
#     buttons_position_Minerva[2]
#     )
nose_cone = Minerva.add_nose( 
    length=od.Naso_length, kind="lvhaack", position=od.Naso_position 
) 
fin_set = Minerva.add_trapezoidal_fins( 
    n=int(od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_fincount), 
    root_chord=od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_rootchord,  
    tip_chord=od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_tipchord,    
    span=od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_height,     
    position=od.Transizione_length+od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_rootchord+abs(od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_position),    
    cant_angle=od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_cant, 
    sweep_length=od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_sweeplength, 
) 
tail = Minerva.add_tail( 
    top_radius=od.Transizione_foreradius,
    bottom_radius=od.Transizione_aftradius,
    length=od.Transizione_length,
    position=od.Transizione_position 
)  
air_brakes = Minerva.add_air_brakes(
    drag_coefficient_curve=cd_minerva_plus_airbrakes,
    controller_function=controller_function,
    sampling_rate=10,
    reference_area=None,
    clamp=True, # mette 0 o 1 se questi valori vengono superati
    initial_observed_variables=[0, 0, 0],
    override_rocket_drag=True, # se True il cd include razzo+aerofreni
    name="Minerva Air Brakes",
)
main = Minerva.add_parachute( # 8.753 m/s sotto a 9 m/s
    name="main",
    cd_s=cd_s_main_parachute, # cd_s è cd*area    #OR
    trigger=main_trigger,      # ejection altitude in meters  
    sampling_rate= 105,
    lag=2,
    noise=noise_main,
)
drogue = Minerva.add_parachute( # 25.3 m/s sotto a 25 m/s
    name="drogue",
    cd_s=cd_s_drogue_parachute,   #OR
    trigger=drogue_trigger,  # ejection at apogee
    sampling_rate=105,
    lag=2,
    noise=noise_drogue,
)

### MARK: MINERVA NO PAYLOAD
Minerva_without_payload = Rocket(
    radius=od.Naso_aftradius, #OR
    mass=Minerva_mass-payload_mass,    #OR
    inertia=Minerva_inertia,  #OR
    power_off_drag=str(power_off_drag_rocket),
    power_on_drag=str(power_on_drag_rocket),
    center_of_mass_without_motor=1.2,  #OR
    coordinate_system_orientation="tail_to_nose",
)
main = Minerva_without_payload.add_parachute( # 8.753 m/s sotto a 9 m/s
    name="main",
    cd_s=cd_s_main_parachute, # cd_s è cd*area    #OR
    trigger=450,      # ejection altitude in meters  
    sampling_rate= 105,
    lag=2,
    noise=noise_main,
)
drogue = Minerva_without_payload.add_parachute( # 25.3 m/s sotto a 25 m/s
    name="drogue",
    cd_s=cd_s_drogue_parachute,   #OR
    trigger='apogee',  # ejection at apogee
    sampling_rate=105,
    lag=2,
    noise=noise_drogue,
)

payload = Rocket(
    radius=od.Naso_aftradius, #OR
    mass=payload_mass,    
    inertia=payload_inertia,  
    power_off_drag=payload_power_off_drag,
    power_on_drag=payload_power_on_drag,
    center_of_mass_without_motor=1.2,  #OR
    coordinate_system_orientation="tail_to_nose",
)
drogue = payload.add_parachute( # 25.3 m/s sotto a 25 m/s
    name="drogue",
    cd_s=cd_s_drogue_parachute,   #OR
    trigger='apogee',  # ejection at apogee
    sampling_rate=105,
    lag=2,
    noise=noise_drogue,
)


### MARK: FLIGHT SIMULATION 

if __name__ == "__main__":
        
    test_flight = Flight(
        rocket=Minerva, 
        environment=Env, 
        rail_length=Rail_length, 
        inclination=Inclination, 
        heading=Heading,
        time_overshoot=False,
        terminate_on_apogee=True, #payload_release,
        name="Minerva flight with payload"
    )

    if payload_release:
        descent_without_payload = Flight(
            rocket=Minerva_without_payload, 
            environment=Env, 
            rail_length=Rail_length, 
            inclination=Inclination, 
            heading=Heading,
            time_overshoot=False,
            name="Minerva descent without payload",
            initial_solution=test_flight
        )
        payload_descent = Flight(
            rocket=payload, 
            environment=Env, 
            rail_length=Rail_length, 
            inclination=Inclination, 
            heading=Heading,
            time_overshoot=False,
            name="Minerva descent without payload",
            initial_solution=test_flight
        )
        flights = [test_flight, descent_without_payload, payload_descent]
            

    if comparing_flights:
        flights=[]
        for heading in comparing_headings:
            for inclination in comparing_inclinations:
                flight = Flight(
                    environment=Env,
                    rocket=Minerva,
                    rail_length=Rail_length,
                    inclination=inclination,
                    heading=heading,
                    name=f"Incl {inclination} Head {heading}",
                )
                flights.append(flight)
    comparing_flights = True if payload_release else comparing_flights #riaggiorno per entrare nell'if dopo

    ### MARK: PLOTS AND DATA EXTRACTION 

    if not payload_release and not comparing_flights:
        
        #test_flight.export_kml(file_name="test_flight.kml")
        # test_flight.all_info()
        test_flight.info()
        #test_flight.export_data(filepath+'extracted_data/MachVsTempo.csv', 'mach_number', time_step=0.1)
        pass
    if comparing_flights:
        
        Hold_on_plot = CompareFlights(flights)
        Hold_on_plot.trajectories_3d(legend=True)
        Hold_on_plot.positions()
        Hold_on_plot.velocities()
        Hold_on_plot.accelerations()
        Hold_on_plot.aerodynamic_forces()
        # Hold_on_plot.aerodynamic_moments()
        # Hold_on_plot.angles_of_attack()
        pass
        if payload_release:
            # test_flight.info()
            # Minerva_without_payload.info()
            # payload.info()
            pass

        
    #Env.all_info()

    #air_brakes.all_info()

    #K1085.all_info()
    #L1350.all_info()
    #K735.all_info()
        
    #Minerva.draw()

    print('\033[92m'+f"Total CPU time: {process_time() - initial_cpu_time} s. Total wall time: {time() - initial_wall_time} s"+'\033[0m')

    ### MARK: DATA EXTRACTION 

    # test_flight.export_data(filepath+'extracted_data/AccVsTempo.csv', 'acceleration', time_step=0.1)

    state_history_Rocket = np.array(state_history_Rocket[-1])  # Usa solo l'ultimo stato
    state_history_Rocket = state_history_Rocket[:, [3, 6, 0]]  # Estrai colonne z e vz
    state_history_Rocket = np.insert(state_history_Rocket, state_history_Rocket.shape[1], total_airbrakes_deployment, axis=1)  # Aggiungi colonna di zeri

    for idx, row_value in enumerate(state_history_Rocket[:,0]):
            if state_history_Rocket[idx,2] > motor.burn_out_time+2:
                state_history_Rocket = state_history_Rocket[idx:,:]
                break

    ## Save state 
    if total_airbrakes_deployment == 1:
        np.savetxt('gamma_min.csv', state_history_Rocket, delimiter=',')
    elif total_airbrakes_deployment == 0:
        np.savetxt('gamma_max.csv', state_history_Rocket, delimiter=',')
