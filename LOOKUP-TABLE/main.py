
###
### AI TRANSLATED FROM MATLAB !!!
###

import numpy as np
import pandas as pd
import scipy.io
from scipy.integrate import solve_ivp
import time

# Import data
Sim_data = scipy.io.loadmat('Simdata_Francesco.mat')['Sim_data']
t_data_sim = Sim_data[:, 0]
h_data = Sim_data[:, 1]
vz_data = Sim_data[:, 2]

Rocket_parameters = scipy.io.loadmat('rocket_parameters_Minerva.mat')['Rocket_parameters']
Drag_Minerva = scipy.io.loadmat('DRAG_MINERVA.mat')['Drag_Minerva']
Thrust_curve = scipy.io.loadmat('Cesaroni_1955K735-P.mat')['Thrust_curve']
T = Thrust_curve
t_burn = T[:, 0]
F = T[:, 1]
Isp = Rocket_parameters[0]
mp = Rocket_parameters[1]

def mass(F, t_burn, mp, Isp):
    # Calculate mass over time based on thrust curve
    g0 = 9.81
    mp_matrix = []
    for i in range(len(t_burn)):
        mass = mp - np.trapz(F[:i+1], t_burn[:i+1]) / (Isp * g0)
        mp_matrix.append([t_burn[i], mass])
    return np.array(mp_matrix)

mp_matrix = mass(F, t_burn, mp, Isp)
m_points = mp_matrix[:, 1]
t_OR_mass = mp_matrix[:, 0]

# Initial state
tspan = np.linspace(t_burn[1], 30, 6000)
x0 = [100, 100, 1451]
qv0 = [0, 0, 0]
q0 = [1] + qv0
v0 = [0, 0, 0]
w0 = [0, 0, 0]
X0 = x0 + q0 + v0 + w0
launchpad_angle = 84
launchpad_angle2 = 180
L_ramp = 2
h = x0[2]
z_ramp = L_ramp * np.cos(np.deg2rad(90 - launchpad_angle)) + h

# Rocket parameters
m_tot_0 = Rocket_parameters[2]
h_motor = Rocket_parameters[3]
r_motor = Rocket_parameters[4]
I_motor_const = 1 / 12 * (h_motor**2 + 3 * r_motor**2)
L_rocket = Rocket_parameters[5]
Db = Rocket_parameters[6]
Lb = Rocket_parameters[7]
Ln = Rocket_parameters[8]
NC_choice = Rocket_parameters[9]
Conical_T_numbers = Rocket_parameters[10]
d = Rocket_parameters[11]
df = Rocket_parameters[12]
dr = Rocket_parameters[13]
Lt = Rocket_parameters[14]
Xp = L_rocket - Lt
Cr = Rocket_parameters[15]
Ct = Rocket_parameters[16]
S = Rocket_parameters[17]
Lf = Rocket_parameters[18]
R = df / 2
Xr = Rocket_parameters[19]
Xb = Rocket_parameters[20]
N = Rocket_parameters[21]
Aref = Db**2 * np.pi / 4

# Parachute parameters
Cd1 = 0.75
A1 = 0.547125518829453
A2 = 1.160628493573542
Cd2 = 1.5

# Measured input
r_CoM_0 = Rocket_parameters[22]
x_motor = Rocket_parameters[23]
m0 = m_tot_0 - mp
sum_moments = r_CoM_0 * m_points[0] - x_motor * mp
I_long0 = Rocket_parameters[24]
I_roll0 = Rocket_parameters[25]
Ca_tot = Rocket_parameters[26]
Isum = I_long0 - mp * (x_motor - r_CoM_0)**2 - I_motor_const * mp

# Location parameters and wind settings
w_convective_vel_scale = 2
variance = 0.2
zi = 500
lat = 39.43
long = -8
day = 288
seconds = 39600
Gust_ramp = 0
Gust_ramp_int = 10
mod = 3
vx_wind = -3
vy_wind = -0.5
vz_wind = 0

# Monte Carlo iterations
MC = 20
u = np.linspace(0, 1, 101)
Vmax = np.zeros(MC)
Apogee = np.zeros(MC)
t_apogee = np.zeros(MC)
t_activation = t_burn[-1] + 1

a = launchpad_angle - 1
b = launchpad_angle + 1

# Nominal trajectory with u=0.5
def ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, u, t_activation, Drag_Minerva):
    # Define the ODE system here based on the provided parameters and rocket dynamics
    # This function should calculate the state derivatives
    pass

def apogee_detection(t, X):
    value = (X[9] == 0 and X[2] > 0) or (X[9] < 0 and X[2] > 0)
    isterminal = True
    direction = 0
    return value, isterminal, direction

def landing_detection(t, X):
    value = (X[2] - 1451) == 0 or (X[2] - 1451) < 0
    isterminal = True
    direction = 0
    return value, isterminal, direction

options = {'events': apogee_detection}
options_landing = {'events': landing_detection}

fcd = 1
f_motor = 1

sol = solve_ivp(lambda t, X: ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, 0.5, t_activation, Drag_Minerva), [tspan[0], tspan[-1]], X0, **options)
y = np.where(sol.t > t_activation)[0][0]
sol.y[9, -1] = 0
traiettoria_nom = np.column_stack((sol.y[2, y:], sol.y[9, y:]))

h_target = sol.y[2, -1]
h_target_sup = h_target + h_target * 0.02
h_target_inf = h_target - h_target * 0.02

sol = solve_ivp(lambda t, X: ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, 0, t_activation, Drag_Minerva), [tspan[0], tspan[-1]], X0, **options)
diff_h0 = abs(h_target_inf - sol.y[2, -1])

sol = solve_ivp(lambda t, X: ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, 1, t_activation, Drag_Minerva), [tspan[0], tspan[-1]], X0, **options)
diff_h1 = abs(h_target_sup - sol.y[2, -1])

start_time = time.time()
traiettoria_inf = []
traiettoria_sup = []

for j in range(MC):
    fcd = np.random.uniform(0.85, 1.15)
    launchpad_angle = np.random.uniform(a, b)
    f_motor = np.random.uniform(0.85, 1.15)
    
    sol = solve_ivp(lambda t, X: ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, 0, t_activation, Drag_Minerva), [tspan[0], tspan[-1]], X0, **options)
    sol.y[9, -1] = 0
    h_max0 = sol.y[2, -1]
    diff_h = abs(h_max0 - h_target_inf)
    y = np.where(sol.t > t_activation)[0][0]
    if diff_h < diff_h0:
        traiettoria_inf = np.column_stack((sol.y[2, y:], sol.y[9, y:]))
        diff_h0 = diff_h
    
    sol = solve_ivp(lambda t, X: ode_x_dot_lut(t, X, h, F, t_burn, t_OR_mass, m_points, m_tot_0, m0, f_motor, Isp, launchpad_angle, launchpad_angle2, L_ramp, Isum, I_motor_const, I_roll0, sum_moments, x_motor, Aref, Ca_tot, zi, w_convective_vel_scale, fcd, lat, long, day, seconds, variance, Gust_ramp, Gust_ramp_int, NC_choice, Conical_T_numbers, Ln, d, Lb, Db, df, dr, Lt, Xp, Cr, Ct, S, Lf, Xr, Xb, N, mod, vx_wind, vy_wind, vz_wind, 1, t_activation, Drag_Minerva), [tspan[0], tspan[-1]], X0, **options)
    sol.y[9, -1] = 0
    h_max1 = sol.y[2, -1]
    diff_h = abs(h_max1 - h_target_sup)
    y = np.where(sol.t > t_activation)[0][0]
    if diff_h < diff_h1:
        traiettoria_sup = np.column_stack((sol.y[2, y:], sol.y[9, y:]))
        diff_h1 = diff_h

traiettoria_sup[:, 0] -= 1451
traiettoria_inf[:, 0] -= 1451
traiettoria_nom[:, 0] -= 1451

np.savetxt('traiettoria_sup.csv', traiettoria_sup, delimiter=',')
np.savetxt('traiettoria_inf.csv', traiettoria_inf, delimiter=',')
np.savetxt('traiettoria_nom.csv', traiettoria_nom, delimiter=',')

import matplotlib.pyplot as plt

plt.figure()
plt.plot(traiettoria_sup[:, 1], traiettoria_sup[:, 0], 'r', label='Upper Trajectory')
plt.plot(traiettoria_inf[:, 1], traiettoria_inf[:, 0], 'b', label='Lower Trajectory')
plt.plot(traiettoria_nom[:, 1], traiettoria_nom[:, 0], 'g', label='Nominal Trajectory')
plt.legend()
plt.show()

elapsed_time = time.time() - start_time
print(f'Time elapsed: {elapsed_time} s')
