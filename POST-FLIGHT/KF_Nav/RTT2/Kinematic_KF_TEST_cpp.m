% FILEPATH: /SRT - SAPIENZA ROCKET TEAM/SRT 2023 24/Control Systems/KF su RTT2/Kinematic_KF.m
% This script implements a kinematic Kalman filter for estimating the position and velocity of a rocket using accelerometer, gyroscope, and barometer data.
% It performs sensor data import, data preprocessing, state estimation, and plots the results.
% The Kalman filter is used to fuse the accelerometer and barometer measurements to improve the estimation accuracy.
% The script also includes functions for converting between Modified Rodrigues Parameters (MRP) and rotation matrices.
% The code is organized into sections and includes comments to explain the purpose and functionality of each part.
% Note: The code assumes that the necessary data files (accel.csv, gyro.csv, baro.csv) are present in the same directory as the script.

% Author: Adriano Ceccotti
% Date: 21 Apr 2024

% aggiungere calibrazione barometro come accelerometro e giroscopio
clc, clear,
close all

%% import accelerometer data
% t_liftoff = 430822; 
t_0 = 430000; % just before liftoff

accel_struct = importdata("accel.csv");
accel = accel_struct.data;
tspanACC = accel(:,1);
y_a = 2*accel(:,2:4); % accelerometer raw data, scaled to m/s^2 

t_0_id = t2id(t_0,tspanACC); % index of the time t_0 in the accelerometer data timespan, same for gyroscope

%% import gyroscope data
Import_gyro % import gyro data from gyro.csv. Angular velocity in rad/s

gyroX_init_bias =  mean(gyroX(1:2000)); % estimate bias
gyroX_drift = (mean(gyroX(t_0_id-2000: t_0_id)) - gyroX_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000)); % estimate drift
gyroX_without_drift = gyroX - gyroX_init_bias - gyroX_drift.*(tspanGYRO-tspanGYRO(1)); % remove bias and drift

gyroY_init_bias =  mean(gyroY(1:2000));
gyroY_drift = (mean(gyroY(t_0_id-2000: t_0_id)) - gyroY_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroY_without_drift = gyroY - gyroY_init_bias - gyroY_drift.*(tspanGYRO-tspanGYRO(1));

gyroZ_init_bias =  mean(gyroZ(1:2000));
gyroZ_drift = (mean(gyroZ(t_0_id-2000: t_0_id)) - gyroZ_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroZ_without_drift = gyroZ - gyroZ_init_bias - gyroZ_drift.*(tspanGYRO-tspanGYRO(1));

y_omega = [gyroX_without_drift, gyroY_without_drift, gyroZ_without_drift]; % gyroscope somewhat calibrated data. This should be achieved with values obtained from calibration and reported in values delta_omega, delta_S_omega, b_omega below. NOT HERE!

%% import barometer data
baro_struct = importdata("baro.csv");
baro = baro_struct.data;
tspanPOS = (baro(:,1)); % timespan of barometer in ms
POS(tspanPOS) = baro(:,4); % height in meters evaluated by barometer, horrible
POS_var = var(baro(1:5000,4));

y_baro(tspanPOS) = baro(:,2); % barometer pressure data in Pa

% t_0_id_baro = t2id(t_0+20,tspanPOS);
% baro_init_bias = mean(POS(tspanPOS(1:100)));
% baro_bias = (mean(POS(tspanPOS(t_0_id_baro-100: t_0_id_baro))) - baro_init_bias)/(tspanPOS(t_0_id_baro-50) - tspanPOS(50));
% POS_without_drift = POS(tspanPOS)' - baro_bias.*(tspanPOS - tspanPOS(1));
% y_baro(tspanPOS) = POS_without_drift; % barometer data, somewhat calibrated. This should be achieved with values obtained from calibration. NOT HERE!

% Conversion from barometric pressure to height using standard atmosphere
P0 = 101325; % standard atmospheric pressure at sea level in Pa
T0 = 288.15; % standard temperature at sea level in K
L = 0.0065; % temperature lapse rate in K/m
g = 9.80665; % acceleration due to gravity in m/s^2
R = 8.31447; % ideal gas constant in J/(mol*K)
M = 0.0289644; % molar mass of Earth's air in kg/mol

% Conversion from barometric pressure to height using standard atmosphere
h_standard = (T0/L) * (1 - (baro(:,2)/P0).^((R*L)/(g*M)));
POS_var = var(h_standard(1:5000));

% Conversion from barometric pressure to height using isotherm atmosphere model
h_isotherm = (R*T0/(g*M))*log(P0./baro(:,2));
POS_var = var(h_isotherm(1:5000));

POS_var = 2;

% Plot altitude
figure;
plot(tspanPOS, h_standard, '.', "DisplayName","standard atmo"), hold on
plot(tspanPOS, h_isotherm, '.', "DisplayName","isotherm atmo")
plot(tspanPOS, POS(tspanPOS), '.', 'displayname', 'baro output')
xlabel('Time');
ylabel('Altitude (m)');
title('Altitude above sea level');
legend();

% interessante che i valori dati dal barometro in metri sono molto diversi
% da quelli che si possono ricostruire con i due modelli atmosferici. Ѐ
% sicuramente da approfondire. Il lancio dovrebbe essere stato 1431 m ASL
% quindi è meglio non usare i valori dati in m del barometro

%% accelerometer calibration values
% nonorthogonality error of the accelerometer
delta_a = zeros(3,3);
% scale factor error of the accelerometer
delta_S_a = diag([-0.003680976480037, -0.003680976480037, -0.003680976480037]); % easy to find from still acccelerometer data, but it is just an hypothesis that it is the same for all axis
% accelerometer scale and nonorthogonality matrix
S_a = eye(3) + delta_a + delta_S_a;
% accelerometer bias
b_a = zeros(3,1);

%% gyroscope calibration values
% gyroscope nonorthogonality error
delta_omega = zeros(3,3);
% gyroscope scale factor error
delta_S_omega = diag(zeros(3,1));
% gyroscope scale and nonorthogonality matrix
S_omega = eye(3) + delta_omega + delta_S_omega;
% gyroscope bias
b_omega = zeros(3,1);

%% useful quantities and initialization
t_id_minus_1 = t_0_id; 
tspan_id = t_0_id+1:t2id(t_0+30000,tspanACC); % time span for the Kalman filter. Begins close to the liftoff time and ends after 30 seconds

% Determine the initial MRP from the accelerometer data assuming the rocket is in the East-Up plane at the beginning angled ramp_angle_0 with respect to the horizontal plane
gravity_acc = mean(y_a(1:t_0_id, :));
gravity_acc = [1,1,8];
ramp_angle_0 = pi/2 - asin(norm([gravity_acc(3),gravity_acc(2)])/norm(gravity_acc));
MRP_0 = R2MRP(R_321(0, ramp_angle_0, 0)');

% Initialize state and covariance matrix
x_hat = zeros(tspan_id(end),9); % (r_ENU, v_ENU, MRP) 9 components state vector
x_without_KF = zeros(tspan_id(end),9); % state evaluated without Kalman filtering, not needed for actual flight

h_0 = (T0/L) * (1 - (y_baro(430020)/P0)^((R*L)/(g*M))); % initial height from barometer using its output in Pa and standard atmo model
% h_0 = (R*T0/(g*M))*log(P0./y_baro(430020)); % initial height from barometer using its output in Pa and isotherm atmo model
x_hat(t2id(t_0,tspanACC), 3) = h_0;  % initial height from barometer data 
x_hat(t_0_id,7:9) = MRP_0'; % initial MRP from accelerometer data 

x_without_KF(t_0_id,:) = x_hat(t_0_id,:); % 

P_hat = zeros(tspan_id(end),81);
P_hat(t_0_id,1:81) = reshape(diag([1, 1, 1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1]), 1, 81); %initial covariance matrix, diagonal matrix with arbitrary values

% state transition matrix constant part
F = eye(9);

% ramp angle initialization
ramp_angle = zeros(tspan_id(end), 1);
ramp_angle(t_0_id) = ramp_angle_0;

% Online state estimation
for t_id = tspan_id % in actual flight this loop should run at constant sample rate equal to the IMU
    % time interval between 2 consecutive IMU measurements. Should be constant in actual flight
    delta_t = (tspanACC(t_id) - tspanACC(t_id_minus_1))/1000;
    
    % test data
    delta_t = 30/1000;
    y_a(t_id_minus_1,:) = [1,1,1];
    y_omega(t_id_minus_1,:) = [1,1,1];
    fprintf('\n--- Init conditions and test DATA --- \n')
    fprintf('delta_t %f\n', delta_t)
    fprintf('y_a [%f, %f, %f]\n', y_a(t_id_minus_1,:))
    fprintf('y_omega [%f, %f, %f]\n', y_omega(t_id_minus_1,:))
    fprintf('x_hat [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', x_hat(t_id_minus_1,:))
    fprintf('----------------------------------------------------------\n')


    % specific force
    f = S_a*y_a(t_id_minus_1,:)' - b_a; % y_a is the accelerometer raw data
    fprintf('f [%f, %f, %f]\n', f)
    
    
    % angular velocity
    omega = S_omega*y_omega(t_id_minus_1,:)' - b_omega; % y_omega is the gyroscope raw data
    fprintf('omega [%f, %f, %f]\n', omega)
    % MRP
    sigma_k_minus_1 = x_hat(t_id_minus_1,7:9)'; % previous estimate of MRP
    fprintf('sigma_k-1 [%f, %f, %f]\n', sigma_k_minus_1)
    MRP_dot_k = 0.25*(1-sigma_k_minus_1'*sigma_k_minus_1)*omega - 0.5*skew(sigma_k_minus_1)*omega + 0.5*(sigma_k_minus_1*sigma_k_minus_1')*omega; % MRP derivative
    fprintf('MRP_dot_k [%f, %f, %f]\n', MRP_dot_k)
    % rotation matrix from body frame B to inertial I (ENU) frame
    R_I_B_k = MRP2C(sigma_k_minus_1)';
    fprintf('R_I_B_k \t[%f, %f, %f]\n\t\t\t|%f, %f, %f|\n\t\t\t[%f, %f, %f]\n', R_I_B_k)


    % update state transition matrix
    F(1:3,4:6) = delta_t*eye(3); % again, since delta_t in actual flight is constant this is not needed each loop

    % acceleration
    a = R_I_B_k*f + [0; 0; -9.80665];
    fprintf('a [%f, %f, %f]\n', a)

    IMU = [0.5*a*delta_t^2; a*delta_t; MRP_dot_k*delta_t]; % update on state vecrtor given by IMU values
    fprintf('IMU [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', IMU)
    % process noise covariance matrix, diagonal matrix with values from
    % Stratos thesis
    Q_MRP = omega'*omega*1e-6;
    Q = diag([0, 0, 0, 1e-2, 1e-2, 1e-2, Q_MRP, Q_MRP, Q_MRP])*delta_t;
    
    % state and covariance propagation
    x_k_plus_1_bar = (F*x_hat(t_id_minus_1,:)' + IMU)';
    fprintf('x_k_+1_bar [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', x_k_plus_1_bar)

    x_without_KF(t_id,:) = (F*x_without_KF(t_id_minus_1,:)' + IMU)'; % again, not needed for actual flight

    P_kk = reshape(P_hat(t_id_minus_1,:), 9,9); % covariance matrix reshaped for matrix multiplication
    P_k_plus_1_bar = F*P_kk*F' + Q;
    fprintf('P_k_+1_bar \t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', P_k_plus_1_bar)
    y_baro(tspanACC(t_id))  = 85000;
    POS_t = (T0/L) * (1 - (y_baro(tspanACC(t_id))/P0)^((R*L)/(g*M))); % height from barometer using its output in Pa and standard atmo model
    % POS_t = (R*T0/(g*M))*log(P0./y_baro(tspanACC(t_id))); % height from barometer using its output in Pa and isotherm atmo model
    fprintf('POS_t %f\n', POS_t)

    % check barometer values and discard unreasonable measurements
    if abs(POS_t - x_k_plus_1_bar(3))>200
        POS_t = 0;
    end
    
    if POS_t ~= 0
    % if barometer data is available integrate in state estimation through Kalman
        % fprintf('t %d x_3 %.3f m, baro %.3f m ramp_angle %.3f° Δz = %.3fm\n', tspanACC(t_id), x_k_plus_1_bar(3), POS_t, ramp_angle(t_id_minus_1), POS_t-x_k_plus_1_bar(3))
    
        % measurement function state derivative
        H_k = [0, 0, 1, 0, 0, 0, 0, 0, 0];
        % Kalman gain 
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + POS_var);
        fprintf('K_k [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', K_k)

        % update state and covariance matrix best estimates
        % P_k_plus_1 = (eye(9) - K_k*H_k)*P_k_plus_1_bar; % faster, but numerically risky
        P_k_plus_1 = (eye(9) - K_k*H_k)*P_k_plus_1_bar*(eye(9) - K_k*H_k)' + K_k*POS_var*K_k'; % slower, but numerically stable
        P_hat(t_id,:) = reshape(P_k_plus_1, 1,81);
        x_hat(t_id,:) = x_k_plus_1_bar + (K_k*(POS_t - H_k*x_k_plus_1_bar'))';
        fprintf('\n--- Kalman Filter! ---\n\n')
        fprintf('P_k_+1 \t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', P_k_plus_1)
        fprintf('x_k_+1 [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', x_hat(t_id,:))
    else
    % if barometer data is not available, only propagate state estimation
        x_hat(t_id, :) = x_k_plus_1_bar;
        P_hat(t_id,:) = reshape(P_k_plus_1_bar, 1, 81);
        fprintf('\n\n--- NO Kalman Filter ---\n\n')
        fprintf('x_k_+1 [%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', x_k_plus_1_bar)
        fprintf('P_k_+1 \t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n\t\t[%f, %f, %f, %f, %f, %f, %f, %f, %f]\n', P_k_plus_1_bar)
        
    end

    % Calculate angle of x-axis with respect to horizontal plane, not needed for actual flight
    rocket_roll_axis = R_I_B_k'*[1; 0; 0];
    ramp_angle(t_id) = asind(rocket_roll_axis(3));

    t_id_minus_1 = t_id;
end

%% plots
% Extract the relevant data
t = tspanACC(t_0_id+1:t_id);
a = vecnorm(y_a(t_0_id+1:t_id, :)');
x_E_KF = x_hat(t_0_id+1:t_id, 1);
y_N_KF = x_hat(t_0_id+1:t_id, 2);
z_U_KF = x_hat(t_0_id+1:t_id, 3);
z_without_KF = x_without_KF(t_0_id+1:t_id, 3);
height_baro(tspanPOS) = h_standard;
z_baro = height_baro(t);

v_z_KF = x_hat(t_0_id+1:t_id, 6);
v_x_KF = x_hat(t_0_id+1:t_id, 4);
v_z_without_KF = x_without_KF(t_0_id+1:t_id, 6);

ramp_angle_plt = ramp_angle(t_0_id+1:t_id);

% Plot the vertical acceleration
figure;
plot(t, a);
title('Acceleration, norm');
xlabel('Time');
ylabel('Acceleration (m/s^2)');

% Plot the vertical position
figure;
yyaxis left
plot(t, z_U_KF,'r-', 'LineWidth', 2, 'DisplayName','z_{IMU + BARO} KF'), hold on;
% z_KF_uncertainty = sqrt(P_hat(t_0_id+1:t_id,21));
% plot(t, z_U_KF + z_KF_uncertainty, 'r--', 'LineWidth', 1, 'DisplayName', 'z_{KF} + Uncertainty');
% plot(t, z_U_KF - z_KF_uncertainty, 'r--', 'LineWidth', 1, 'DisplayName', 'z_{KF} - Uncertainty');
plot(t, z_without_KF,'g-', 'LineWidth', 2, 'DisplayName','z_{IMU}');
plot(t(z_baro~=0), z_baro(z_baro~=0), 'b.', 'DisplayName','z_{BARO}');
ylabel('Height ASL (m)');
ylim([1400, 3500])
yyaxis right
plot(t, a, 'DisplayName','acc norm');
plot(t, v_z_KF, 'DisplayName','vertical velocity KF'); 
title('Vertical Position');
xlabel('Time');
ylabel('vel, acc (m)');
grid on
ylim([-50, 350])
legend()

% Plot the track position
% figure;
% plot(x_KF, y_KF,'r', 'LineWidth', 2, 'DisplayName','z_{KF}'), hold on;
% title('track Position');
% xlabel('X (m)');
% ylabel('Y (m)');
% grid on
% legend()

% Plot the 3d trajectory
figure;
plot3(x_E_KF, y_N_KF,z_U_KF,'r', 'LineWidth', 2), hold on;
title('track Position');
xlabel('E (m)');
ylabel('N (m)');
zlabel('U (m)');
grid on
axis equal

% Plot the vertical velocity
figure;
plot(t, v_z_KF, 'DisplayName','v_z'); 
hold on;
plot(t, v_x_KF, 'DisplayName','v_x'); 
% plot(t, v_z_without_KF);
title('Vertical Velocity');
xlabel('Time');
ylabel('Velocity (m/s)');
legend()

tspan_id_from_0 = [1:tspan_id(1), tspan_id(2:end)];
% Plot the angle of the rocket roll axis with horizontal plane
figure;
plot(tspan_id, ramp_angle_plt);
title('Angle of Rocket Roll Axis with Horizontal Plane');
xlabel('Time');
ylabel('Angle (degrees)');

function Rotation = MRP2C(MRP)
% MRP2C converts Modified Rodrigues Parameters (MRP) to a rotation matrix.
%   MRP: 3x1 vector representing the Modified Rodrigues Parameters.
%   Rotation: 3x3 rotation matrix.
    
    P = 1 - sum(MRP.^2);
    Q = (1 + sum(MRP.^2))^2;
    R = [4*(MRP(1)^2 - MRP(2)^2 - MRP(3)^2) + P^2, 8*MRP(1)*MRP(2) + 4*MRP(3)*P, 8*MRP(1)*MRP(3) - 4*MRP(2)*P;
         8*MRP(2)*MRP(1) - 4*MRP(3)*P, 4*(-MRP(1)^2 + MRP(2)^2 - MRP(3)^2) + P^2, 8*MRP(2)*MRP(3) + 4*MRP(1)*P;
         8*MRP(3)*MRP(1) + 4*MRP(2)*P, 8*MRP(3)*MRP(2) - 4*MRP(1)*P, 4*(-MRP(1)^2 - MRP(2)^2 + MRP(3)^2) + P^2];
    Rotation = R / Q;
end

function S = skew(v)
% skew - Returns the skew-symmetric matrix of a vector v
%
%   S = skew(v) returns the skew-symmetric matrix S of a 3-dimensional
%   vector v. The skew-symmetric matrix is defined as:
%
%       S = [0 -v(3) v(2);
%            v(3) 0 -v(1);
%           -v(2) v(1) 0]
%
%   Inputs:
%       - v: A 3-dimensional vector
%
%   Output:
%       - S: The skew-symmetric matrix of vector v
%
%   Example:
%       v = [1; 2; 3];
%       S = skew(v);
%
%   Reference:
%       [1] https://en.wikipedia.org/wiki/Skew-symmetric_matrix
%
%   See also: cross, dot
    
    S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end

function MRP = R2MRP(R)
% R2MRP - Converts a rotation matrix to Modified Rodrigues Parameters (MRP)
%
%   MRP = R2MRP(R) converts a rotation matrix R to Modified Rodrigues Parameters (MRP).
%   The input R is a 3x3 rotation matrix.
%   The output MRP is a 3x1 vector representing the Modified Rodrigues Parameters.
%
%   Example:
%   R = [0.7071 -0.7071 0; 0.7071 0.7071 0; 0 0 1];
%   MRP = R2MRP(R);
%
%   Reference:
%   - Markley, F. Landis, and John L. Crassidis. "Fundamentals of spacecraft attitude determination and control." Springer Science & Business Media, 2014.
%
%   See also MRP2R, DCM2MRP, MRP2DCM
    q = zeros(4,1);
    q(1) = sqrt(1 + R(1,1) + R(2,2) + R(3,3)) / 2;
    q(2) = (R(3,2) - R(2,3)) / (4 * q(1));
    q(3) = (R(1,3) - R(3,1)) / (4 * q(1));
    q(4) = (R(2,1) - R(1,2)) / (4 * q(1));
    q = q/norm(q); % normalize quaternion
    if q(1) < 0
        q = -q; % ensure scalar part is non-negative
    end
    MRP = q(2:4)/(1+q(1)); % convert quaternion to MRP
end

function R = R_321(yaw, pitch, roll)
% R_321 calculates the rotation matrix R for a given set of yaw, pitch, and roll angles.
% The rotation matrix R represents the transformation from the body-fixed frame to the
% inertial frame using the 3-2-1 Euler angles convention.
%
% Inputs:
%   - yaw: the yaw angle in radians
%   - pitch: the pitch angle in radians
%   - roll: the roll angle in radians
%
% Output:
%   - R: the rotation matrix R
%
% Example usage:
%   R = R_321(pi/4, pi/6, pi/3);
    
    R = [                             cos(pitch)*cos(yaw),                              cos(pitch)*sin(yaw),          -sin(pitch);
         sin(roll)*sin(pitch)*cos(yaw)-cos(roll)*sin(yaw), sin(roll)*sin(pitch)*sin(yaw)+cos(roll)*cos(yaw), sin(roll)*cos(pitch);
         cos(roll)*sin(pitch)*cos(yaw)+sin(roll)*sin(yaw), cos(roll)*sin(pitch)*sin(yaw)-sin(roll)*cos(yaw), cos(roll)*cos(pitch)];
end