
from rocketpy import Environment, Rocket, SolidMotor, Flight
import datetime
from motors.motors_used import L1350, K1085, K735
import OrkDecoder

print("")
print('Simulazione nominale in corso...')
print("")

# airbrakes controller function
def controller_function(
    time, sampling_rate, state, state_history, observed_variables, air_brakes
):
    # state = [x, y, z, vx, vy, vz, e0, e1, e2, e3, wx, wy, wz]
    altitude_ASL = state[2]
    altitude_AGL = altitude_ASL - env.elevation
    vx, vy, vz = state[3], state[4], state[5]

    # Get winds in x and y directions
    wind_x, wind_y = env.wind_velocity_x(altitude_ASL), env.wind_velocity_y(altitude_ASL)

    # Calculate Mach number
    free_stream_speed = (
        (wind_x - vx) ** 2 + (wind_y - vy) ** 2 + (vz) ** 2
    ) ** 0.5
    mach_number = free_stream_speed / env.speed_of_sound(altitude_ASL)

    # Get previous state from state_history
    previous_state = state_history[-1]
    previous_vz = previous_state[5]

    # If we wanted to we could get the returned values from observed_variables:
    # returned_time, deployment_level, drag_coefficient = observed_variables[-1]

    # Check if the rocket has reached burnout
    if time < K735.burn_out_time:
        return None
    if time >= K735.burn_out_time:
        air_brakes.deployment_level = 1

    # Return variables of interest to be saved in the observed_variables list
    return (
        time,
        air_brakes.deployment_level,
        air_brakes.drag_coefficient(air_brakes.deployment_level, mach_number),
    )


### ENVIRONMENT ###

tomorrow = datetime.date.today() + datetime.timedelta(days=1)

env = Environment(
    latitude=41.8100710357961,
    longitude=14.0538110826444,
    #datum="WGS84",
)
env.set_elevation(1197.2) # la calcola da lat,lon ma la metto per far girare offline
# env.set_atmospheric_model(
#     type="custom_atmosphere",
#     pressure=None, # None mette la International Standard Atmosphere
#     temperature=None,
#     wind_u=[(0, 5), (950, 5), (1000, 100), (1050, 5)], # Per aggiungere vento manuale (altezza,m/s), v è Nord e U è Est
#     wind_v=[(0, -2), (500, 3), (1600, 2)],
# )
env.set_date(
  (tomorrow.year, tomorrow.month, tomorrow.day, 12), timezone="Europe/London"
) # Tomorrow's date in year, month, day, hour UTC format
env.set_atmospheric_model(type='Forecast', file='GFS') # richiede set_date sopra

### MINERVA ###

power_off_drag_rocket = "drag/cd_minerva.csv"
power_on_drag_rocket = "drag/cd_minerva.csv"

Minerva = Rocket(
    radius=OrkDecoder.Naso_aftradius,
    mass=7.430,    #OR
    inertia=(4.078, 4.078, 0.015),  #OR
    power_off_drag=str(power_off_drag_rocket),
    power_on_drag=str(power_on_drag_rocket),
    center_of_mass_without_motor=1.2,
    coordinate_system_orientation="tail_to_nose",
)

Minerva.add_motor(K735, position=0) # il motore sta sempre allo 0

#da chiedere 
rail_buttons = Minerva.set_rail_buttons(
    upper_button_position=1.4,
    lower_button_position=0.5,
    angular_position=45,
)

nose_cone = Minerva.add_nose(
    length=OrkDecoder.Naso_length, kind="lvhaack", position=OrkDecoder.Naso_position
)

fin_set = Minerva.add_trapezoidal_fins(
    n=int(OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_fincount),
    root_chord=OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_rootchord, 
    tip_chord=OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_tipchord,   
    span=OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_height,    
    position=OrkDecoder.Transizione_length+OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_rootchord+abs(OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_position),   
    cant_angle=OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_cant,
    sweep_length=OrkDecoder.Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_sweeplength,
)

tail = Minerva.add_tail(
    top_radius=OrkDecoder.Transizione_foreradius, bottom_radius=OrkDecoder.Transizione_aftradius, length=OrkDecoder.Transizione_length, position=OrkDecoder.Transizione_position
)       

air_brakes = Minerva.add_air_brakes(
    drag_coefficient_curve="drag/cd_minerva+aerofreni.csv",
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
    cd_s=0.8*3.0643, # cd_s è cd*area    #OR
    trigger=400,      # ejection altitude in meters  
    sampling_rate= 105,
    lag=2,
    noise=(0, 8.3, 0.5),
)

drogue = Minerva.add_parachute( # 30m/s
    name="drogue",
    cd_s=0.8*0.2828,   #OR
    trigger='apogee',  # ejection at apogee
    sampling_rate=105,
    lag=2,
    noise=(0, 8.3, 0.5),
)

Minerva.draw()

### PLOT ###

test_flight = Flight(
    rocket=Minerva, 
    environment=env, 
    rail_length=5, 
    inclination=87, 
    heading=0,
    time_overshoot=False,
    terminate_on_apogee=False,
    )

test_flight.export_kml(file_name="plots/test_flight.kml")

#env.all_info()
#air_brakes.all_info()

#K735.all_info()
#L1350.all_info()

test_flight.info()
#test_flight.all_info()
