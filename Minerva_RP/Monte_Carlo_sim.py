
from time import process_time, time
import datetime
from rocketpy import Environment, SolidMotor, Rocket, Flight
import numpy as np
from numpy.random import normal, choice
from IPython.display import display
import matplotlib as mpl
import matplotlib.pyplot as plt
import os
import warnings 
from colorama import Fore,Back,Style

from motors.motors_used import L1350, K1085, K735
from Funzionators import OrkDecoder as od
from Minerva_nominal import Minerva as Min_nom
from Minerva_nominal import Env,cd_s_main_parachute,cd_s_drogue_parachute,main_trigger,drogue_trigger



def flight_settings(analysis_parameters, total_number):
    i = 0
    while i < total_number:
        # Generate a flight setting
        flight_setting = {}
        for parameter_key, parameter_value in analysis_parameters.items():
            if type(parameter_value) is tuple:
                flight_setting[parameter_key] = normal(*parameter_value)
            else:
                flight_setting[parameter_key] = choice(parameter_value)

        # Skip if certain values are negative, which happens due to the normal curve but isnt realistic
        if flight_setting["lag_rec"] < 0 or flight_setting["lag_se"] < 0:
            continue

        i += 1 # Update counter

        yield flight_setting # Yield a flight setting
def export_flight_data(flight_setting, flight_data, exec_time):
    # Generate flight results
    flight_result = {
        "out_of_rail_time": flight_data.out_of_rail_time,
        "out_of_rail_velocity": flight_data.out_of_rail_velocity,
        "max_velocity": flight_data.speed.max,
        "apogee_time": flight_data.apogee_time,
        "apogee_altitude": flight_data.apogee - Env.elevation,
        "apogee_x": flight_data.apogee_x,
        "apogee_y": flight_data.apogee_y,
        "impact_time": flight_data.t_final,
        "impact_x": flight_data.x_impact,
        "impact_y": flight_data.y_impact,
        "impact_velocity": flight_data.impact_velocity,
        "initial_static_margin": flight_data.rocket.static_margin(0),
        "out_of_rail_static_margin": flight_data.rocket.static_margin(
            flight_data.out_of_rail_time
        ),
        "final_static_margin": flight_data.rocket.static_margin(
            flight_data.rocket.motor.burn_out_time
        ),
        "number_of_events": len(flight_data.parachute_events),
        "execution_time": exec_time,
    }

    # Take care of parachute results

    if len(flight_data.parachute_events) > 0:
        flight_result["drogue_triggerTime"] = flight_data.parachute_events[0][0]
        flight_result["drogue_inflated_time"] = (
            flight_data.parachute_events[0][0] + flight_data.parachute_events[0][1].lag
        )
        flight_result["drogue_inflated_velocity"] = flight_data.speed(
            flight_data.parachute_events[0][0] + flight_data.parachute_events[0][1].lag
        )
        try:
            flight_result["main_triggerTime"] = flight_data.parachute_events[1][0]
            flight_result["main_inflated_time"] = (
                flight_data.parachute_events[1][0] + flight_data.parachute_events[1][1].lag
            )
            flight_result["main_inflated_velocity"] = flight_data.speed(
                flight_data.parachute_events[1][0] + flight_data.parachute_events[1][1].lag
            )
        except:
            flight_result["main_triggerTime"] = 0
            flight_result["main_inflated_time"] = 0
            flight_result["main_inflated_velocity"] = 0

    else:
        flight_result["drogue_triggerTime"] = 0
        flight_result["drogue_inflated_time"] = 0
        flight_result["drogue_inflated_velocity"] = 0

 


    # Write flight setting and results to file
    dispersion_input_file.write(str(flight_setting) + "\n")
    dispersion_output_file.write(str(flight_result) + "\n")

def export_flight_error(flight_setting):
    dispersion_error_file.write(str(flight_setting) + "\n")
# def drogue_trigger_fun(p, h, y):
#     # Check if rocket is going down, i.e. if it has passed the apogee
#     vertical_velocity = y[5]
#     # Return true to activate parachute once the vertical velocity is negative
#     return True if vertical_velocity < 0 and altitude_ejection_drogue=='apogee' else False
# def main_trigger_fun(p, h, y):
#     vertical_velocity = y[5]
#     altitude = y[2]
#     return True if vertical_velocity<0 and altitude<=altitude_ejection_main else False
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

    # IMPLEMENTARE LOOKUPTABLE??????
    # # Else calculate the deployment level
    # else:
    #     # Controller logic
    #     new_deployment_level = (
    #         air_brakes.deployment_level + 0.1 * vz + 0.01 * previous_vz**2
    #     )

    #     # Limiting the speed of the air_brakes to 0.2 per second
    #     # Since this function is called every 1/sampling_rate seconds
    #     # the max change in deployment level per call is 0.2/sampling_rate
    #     max_change = 0.2 / sampling_rate
    #     lower_bound = air_brakes.deployment_level - max_change
    #     upper_bound = air_brakes.deployment_level + max_change
    #     new_deployment_level = min(max(new_deployment_level, lower_bound), upper_bound)

    #     air_brakes.deployment_level = new_deployment_level


    # Return variables of interest to be saved in the observed_variables list
    return (
        time,
        air_brakes.deployment_level,
        air_brakes.drag_coefficient(air_brakes.deployment_level, mach_number),
    )

print('\033[92m'+"MONTE CARLO RUNNING..."+'\033[0m')

"""
cambiare il lag del main
update environment
Env.max_expected_height = 2500 ??? linea275
grains_centerofmassposition aggiusta

condizioni sul trigger, velocità verticale e altitudine del vettore di stato
state[2|5] oppure y[2|5]? teoricamente in controller function è state ma in libreria flight è
y, dipende da come il programma ci lavora runnando il codice (fare test in debug)

IMPOSTAZIONE AEROFRENI DEPLOYMENT LEVEL
"""

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)

number_of_simulations = 10 #range 5000-50000

motor = K735
Rail_length, Inclination, Heading = 3, 87, 180
power_off_drag_rocket = filepath + "drag/cd_minerva.csv"
power_on_drag_rocket = filepath + "drag/cd_minerva.csv"
if main_trigger == 0 or drogue_trigger == 0:
    print(Fore.RED+f"Drogue ejecting at: {drogue_trigger} m")
    print(Fore.RED+f"Main ejecting at: {main_trigger} m")
    print(Style.RESET_ALL)
buttons_position_Minerva = (1.4, 0.5, 45) # upper, lower, angular
fins_number = 4
noise_drogue = (0, 8.3, 0.5)
noise_main = (0, 8.3, 0.5)
total_airbrakes_deployment = None ### CONTROLLER FUNCTION DA PROGRAMMARE(ora non necessaria)
# None: simula il deployment variabile,
# 0: aerofreni totalmente retratti per tutta la simulazione
# 1: aerofreni totalmente estratti per tutta la simulazione

filename = filepath + "dispersion_analysis_outputs/minerva"

### PARAMETRI D'ANALISI ###
'''
valori SICURI: [valore]
valori diversi ma con equa distrubizione probabilistica: [valore1,...,valoreN]
valori soggetti ad errori: (valore,|errore|) 
'''

analysis_parameters = {
    # Mass Details
    # Rocket's dry mass without motor (kg) and its uncertainty (standard deviation)
    "rocket_mass": (Min_nom.mass, 0.001),
    # Rocket's inertia moment perpendicular to its axis (kg*m^2)
    "rocket_inertia_11": (Min_nom.I_11_without_motor, 0.03675),
    # Rocket's inertia moment relative to its axis (kg*m^2)
    "rocket_inertia_33": (Min_nom.I_33_without_motor, 0.00007),
    # Motors's dry mass without propellant (kg) and its uncertainty (standard deviation)
    "motor_dry_mass": (motor.dry_mass, 0.001),
    # Motor's dry inertia moment perpendicular to its axis (kg*m^2)
    "motor_inertia_11": (motor.dry_I_11, 0.01675),
    # Motors's dry inertia moment relative to its axis (kg*m^2)
    "motor_inertia_33": (motor.dry_I_33, 0.00003),
    # Distance between rocket's center of dry mass and motor's center of dry mass (m)
    "motor_dry_mass_position": (motor.center_of_dry_mass_position, 0.001),
    # Propulsion Details - run help(SolidMotor) for more information
    # Motor total impulse (N*s)
    "impulse": (motor.total_impulse, 35.3),
    # Motor burn out time (s)
    "burn_time": (motor.burn_out_time, 1),
    # Motor's nozzle radius (m)
    "nozzle_radius": (motor.nozzle_radius, 0.5 / 1000),
    # Motor's nozzle throat radius (m)
    "throat_radius": (motor.throat_radius, 0.5 / 1000),
    # Motor's grain separation (axial distance between two grains) (m)
    "grain_separation": (motor.grain_separation, 1 / 1000),
    # Motor's grain density (kg/m^3)
    "grain_density": (motor.grain_density, 50),
    # Motor's grain outer radius (m)
    "grain_outer_radius": (motor.grain_outer_radius, 0.375 / 1000),
    # Motor's grain inner radius (m)
    "grain_initial_inner_radius": (motor.grain_initial_inner_radius, 0.375 / 1000),
    # Motor's grain height (m)
    "grain_initial_height": (motor.grain_initial_height, 1 / 1000),
    # Aerodynamic Details - run help(Rocket) for more information
    # Rocket's radius (kg*m^2)
    "radius": (od.Naso_aftradius, 0.001),
    # Distance between rocket's center of dry mass and nozzle exit plane (m) (negative)
    "nozzle_position": (motor.nozzle_position, 0.001),
    # Distance between rocket's center of dry mass and and center of propellant mass (m) (negative)
    "grains_center_of_mass_position": (motor.grains_center_of_mass_position, 0.001),
    # # Multiplier for rocket's drag curve. Usually has a mean value of 1 and a uncertainty of 5% to 10%
    # "power_off_drag": (0.9081 / 1.05, 0.033),
    # # Multiplier for rocket's drag curve. Usually has a mean value of 1 and a uncertainty of 5% to 10%
    # "power_on_drag": (0.9081 / 1.05, 0.033),
    # Rocket's nose cone length (m)
    "nose_length": (od.Naso_length, 0.001),
    # Axial distance between rocket's center of dry mass and nearest point in its nose cone (m)
    "nose_distance_to_CM": (od.Naso_position, 0.001),
    # Fin span (m)
    "fin_span": (od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_height, 0.0005),
    # Fin root chord (m)
    "fin_root_chord": (od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_rootchord, 0.0005),
    # Fin tip chord (m)
    "fin_tip_chord": (od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_tipchord, 0.0005),
    # Axial distance between rocket's center of dry mass and nearest point in its fin (m)
    "fin_distance_to_CM": (od.Transizione_length+od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_rootchord+abs(od.Corpo2_Pinne_trapezoidali_Pinne_trapezoidali_position), 0.001),
    # Launch and Environment Details - run help(Environment) and help(Flight) for more information
    # Launch rail inclination angle relative to the horizontal plane (degrees)
    "inclination": (Inclination, 1),
    # Launch rail heading relative to north (degrees)
    "heading": (Heading, 3),
    # Launch rail length (m)
    "rail_length": (Rail_length, 0.0005),
    # Members of the ensemble forecast to be used
    "ensemble_member": list(range(10)),
    # Parachute Details - run help(Rocket) for more information
    # Drag coefficient times reference area for the drogue and main chute (m^2)
    "cd_s_drogue": (cd_s_drogue_parachute, 0.07),
    "cd_s_main": (cd_s_main_parachute, 0.07),
    # Time delay between parachute ejection signal is detected and parachute is inflated (s)
    "lag_rec": (2, 0.5),
    "lag_rec_main": (2, 0.5),

    # Electronic Systems Details - run help(Rocket) for more information
    # Time delay between sensor signal is received and ejection signal is fired (s)
    "lag_se": (0.73, 0.16),
    "lag_se_main": (0.73, 0.16),
    
}

### ENVIRONMENT ###
#Env.all_info()

"""
A better practice is openning the files in “append” mode,
this way we can acumulate our simulations. 
To do this, just change the 'w’ (write) to 'a' (append).
"""
# Create data files for inputs, outputs and error logging
dispersion_error_file = open(str(filename) + ".disp_errors.txt", "w")
dispersion_input_file = open(str(filename) + ".disp_inputs.txt", "w")
dispersion_output_file = open(str(filename) + ".disp_outputs.txt", "w")


### CONFIGURAZIONE PLOT ###
mpl.rcParams["figure.figsize"] = [8, 5]
mpl.rcParams["figure.dpi"] = 120
mpl.rcParams["font.size"] = 14
mpl.rcParams["legend.fontsize"] = 14
mpl.rcParams["figure.titlesize"] = 14

### INITIALIZATION COUNTER AND TIMER ###
i = 0
initial_wall_time = time()
initial_cpu_time = process_time()


### ITERATING OVER FLIGHT SETTINGS ###
#out = display("Starting", display_id=True)
    
for setting in flight_settings(analysis_parameters, number_of_simulations):
    start_time = process_time()
    i += 1

    # Update environment object
    #Env.select_ensemble_member(setting["ensemble_member"])

    ### BUILDING MOTOR AND ROCKET ###
    Motor = SolidMotor(
        thrust_source=motor.thrust_source,
        burn_time=motor.burn_out_time,
        reshape_thrust_curve=(setting["burn_time"], setting["impulse"]),
        nozzle_radius=setting["nozzle_radius"],
        throat_radius=setting["throat_radius"],
        grain_number=motor.grain_number,
        grain_separation=setting["grain_separation"],
        grain_density=setting["grain_density"],
        grain_outer_radius=setting["grain_outer_radius"],
        grain_initial_inner_radius=setting["grain_initial_inner_radius"],
        grain_initial_height=setting["grain_initial_height"],
        interpolation_method="linear",
        coordinate_system_orientation="nozzle_to_combustion_chamber",
        nozzle_position=setting["nozzle_position"],
        grains_center_of_mass_position=setting["grains_center_of_mass_position"],
        dry_mass=setting["motor_dry_mass"],
        dry_inertia=(
            setting["motor_inertia_11"],
            setting["motor_inertia_11"],
            setting["motor_inertia_33"],
        ),
        center_of_dry_mass_position=setting["motor_dry_mass_position"],
    ) 
    Minerva = Rocket(
        radius=setting["radius"],
        mass=setting["rocket_mass"],
        inertia=(
            setting["rocket_inertia_11"],
            setting["rocket_inertia_11"],
            setting["rocket_inertia_33"],
        ),
        power_off_drag=str(power_off_drag_rocket),
        power_on_drag=str(power_on_drag_rocket),
        center_of_mass_without_motor=Min_nom.center_of_mass_without_motor,
        coordinate_system_orientation="tail_to_nose",
    )
    # Minerva.set_rail_buttons(
    #     buttons_position_Minerva[0],
    #     buttons_position_Minerva[1],
    #     buttons_position_Minerva[2]
    #     )
    
    warnings.filterwarnings("ignore", category=RuntimeWarning)
    try:
        Minerva.add_motor(Motor, position=0)
    except ValueError:
        print("NaN trovato, scarto e continuo")
        continue
    warnings.filterwarnings("default", category=RuntimeWarning)

    # Minerva.power_off_drag *= setting["power_off_drag"]
    # Minerva.power_on_drag *= setting["power_on_drag"]
    NoseCone = Minerva.add_nose(
        length=setting["nose_length"],
        kind="lvhaack",
        position=setting["nose_distance_to_CM"] + setting["nose_length"],
    )
    FinSet = Minerva.add_trapezoidal_fins(
        n=fins_number,
        span=setting["fin_span"],
        root_chord=setting["fin_root_chord"],
        tip_chord=setting["fin_tip_chord"],
        position=setting["fin_distance_to_CM"],
        cant_angle=0,
        airfoil=None,
    )
    Drogue = Minerva.add_parachute(
        "Drogue",
        cd_s=setting["cd_s_drogue"],
        trigger=drogue_trigger,
        sampling_rate=105,
        lag=setting["lag_rec"] + setting["lag_se"],
        noise=noise_drogue,
    )
    Main = Minerva.add_parachute( 
        "Main",
        cd_s=setting["cd_s_main"],
        trigger=main_trigger,      
        sampling_rate= 105,
        lag=setting["lag_rec_main"] + setting["lag_se_main"], 
        noise=noise_main,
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


    ### RUN TRAJECTORY SIMULATION ###
    try:
        test_flight = Flight(
            rocket=Minerva,
            environment=Env,
            rail_length=setting["rail_length"],
            inclination=setting["inclination"],
            heading=setting["heading"],
            max_time=600,
        )
        export_flight_data(setting, test_flight, process_time() - start_time)
    except Exception as E:
        #print(E)
        export_flight_error(setting)
        continue

    # Register time
    # out.update(
    #     f"Curent iteration: {i:06d} | Average Time per Iteration: {(process_time() - initial_cpu_time)/i:2.6f} s"
    # )
    print(
        f"Curent iteration: {i:06d} | Average Time per Iteration: {(process_time() - initial_cpu_time)/i:2.6f} s"
    )


### PRINT, SAVE AND CLOSE ##
final_string = f"Completed {i} iterations successfully. Total CPU time: {process_time() - initial_cpu_time} s. Total wall time: {time() - initial_wall_time} s"
# out.update(final_string)
print(final_string)
dispersion_input_file.write(final_string + "\n")
dispersion_output_file.write(final_string + "\n")
dispersion_error_file.write(final_string + "\n")
dispersion_input_file.close()
dispersion_output_file.close()
dispersion_error_file.close()


### LANCIA IN AUTOMATICO Monte_Carlo_plotter.py
import Monte_Carlo_plotter