% devo solo capire com'è il verso delle rotazioni R_I_B_k e perchè solo
% così funziona
clc, clear,
close all

% t_liftoff = 430822; 
t_0 = 430000; 

%% import accelerometer data
accel_struct = importdata("accel.csv");
accel = accel_struct.data;
tspanACC = accel(:,1);
y_a = 2*accel(:,2:4);

t_0_id = t2id(t_0,tspanACC);

%% import gyroscope data
Import_gyro

gyroX_init_bias =  mean(gyroX(1:2000));
gyroX_bias = (mean(gyroX(t_0_id-2000: t_0_id)) - gyroX_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroX_without_drift = gyroX - gyroX_init_bias - gyroX_bias.*(tspanGYRO-tspanGYRO(1));

gyroY_init_bias =  mean(gyroY(1:2000));
gyroY_bias = (mean(gyroY(t_0_id-2000: t_0_id)) - gyroY_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroY_without_drift = gyroY - gyroY_init_bias - gyroY_bias.*(tspanGYRO-tspanGYRO(1));

gyroZ_init_bias =  mean(gyroZ(1:2000));
gyroZ_bias = (mean(gyroZ(t_0_id-2000: t_0_id)) - gyroZ_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroZ_without_drift = gyroZ - gyroZ_init_bias - gyroZ_bias.*(tspanGYRO-tspanGYRO(1));

y_omega = [gyroX_without_drift, gyroY_without_drift, gyroZ_without_drift];

%% import barometer data
baro_struct = importdata("baro.csv");
% t_liftoff_POS = 430822; % sempre circa eh
% t_offset = t_liftoff_POS - t_liftoff_ACC;
baro = baro_struct.data;
tspanPOS = (baro(:,1));
POS(tspanPOS) = baro(:,4);
POS_var = var(baro(1:5000,4));

%% calibration values

% nonorthogonality error of the accelerometer
delta_a = zeros(3,3);
% scale factor error of the accelerometer
delta_S_a = diag(zeros(3,1));
% accelerometer scale factor
S_a = eye(3) + delta_a + delta_S_a;
% accelerometer bias
b_a = zeros(3,1);

% gyroscope nonorthogonality error
delta_omega = zeros(3,3);
% gyroscope scale factor error
delta_S_omega = diag(zeros(3,1));
% gyroscope scale factor
S_omega = eye(3) + delta_omega + delta_S_omega;
% gyroscope bias
b_omega = zeros(3,1);

%% integration
t_id_minus_1 = t_0_id;
x(t2id(t_0,tspanACC),1:9) = zeros(1,9);   % (r,v,sigma)
x(t2id(t_0,tspanACC), 3) = POS(t2id(t_0+79,tspanPOS));

% Set initial MRP to MRP of the attitude given by the accelerometer initial measurement
gravity_acc = mean(y_a(1:t_0_id, :));
% gravity_acc = gravity_acc / norm(gravity_acc);

theta = pi/2 - asin(norm([gravity_acc(3),gravity_acc(2)])/norm(gravity_acc));
% theta = pi/2 - asin(norm([accZ,accY])/norm([accX,accY,accZ]))
% rad2deg(theta)
% Calculate the rotation matrix using Rodrigues' rotation formula

% Convert the rotation matrix to MRP
sigma_k = R2MRP(R_321(0, theta, 0)');
x(t_0_id,7:9) = sigma_k';
tspan_id = t_0_id+1:t2id(t_0+30000,tspanACC);

x(t2id(t_0,tspanACC), :)

F = eye(9);
angle_x = zeros(size(tspan_id, 1), 1);
for t_id = tspan_id
    delta_t = (tspanACC(t_id) - tspanACC(t_id_minus_1))/1000;
    % specific force
    f = S_a*y_a(t_id_minus_1,:)' - b_a;
    % angular velocity
    omega = S_omega*y_omega(t_id_minus_1,:)' - b_omega;
    % MRP
    sigma_k_minus_1 = x(t_id_minus_1,7:9)';
    % MRP_dot_k = 0.25*[1-sigma_k_minus_1'*sigma_k_minus_1, -sigma_k_minus_1(3), sigma_k_minus_1(2);
    %                 sigma_k_minus_1(3), 1-sigma_k_minus_1'*sigma_k_minus_1, -sigma_k_minus_1(1);
    %                 -sigma_k_minus_1(2), sigma_k_minus_1(1), 1-sigma_k_minus_1'*sigma_k_minus_1]*omega;
    MRP_dot_k = 0.25*(1-sigma_k_minus_1'*sigma_k_minus_1)*omega - 0.5*skew(sigma_k_minus_1)*omega + 0.5*(sigma_k_minus_1*sigma_k_minus_1')*omega;
    % rotation matrix
    R_I_B_k = MRP2C(sigma_k_minus_1)';

    % update state transition matrix
    F(1:3,4:6) = delta_t*eye(3);

    % acceleration
    a = R_I_B_k*f + [0; 0; -9.80655];
    % fprintf('t %d a [%.3f, %.3f, %.3f]\n', t_id, a)

    x(t_id,:) = (F*x(t_id_minus_1,:)' + [0.5*a*delta_t^2; a*delta_t; MRP_dot_k*delta_t])';
    
    % Calculate angle of x-axis with respect to horizontal plane
    rocket_roll_axis = R_I_B_k'*[1; 0; 0];
    angle_x(t_id) = asind(rocket_roll_axis(3));

    t_id_minus_1 = t_id;
end

%% plot
close all
% Extract the relevant dataigure;
t = tspanACC(t_0_id+1:t_id);
a = vecnorm(y_a(t_0_id+1:t_id, :)');
z = x(t_0_id+1:t_id, 3);
v_z = x(t_0_id+1:t_id, 6);
ramp_angle = angle_x(t_0_id+1:t_id);

% Plot the vertical acceleration
figure;
plot(t, a);
title('Acceleration, norm');
xlabel('Time');
ylabel('Acceleration (m/s^2)');

% Plot the vertical position
figure;
plot(t, z);
title('Vertical Position');
xlabel('Time');
ylabel('Position (m)');

% Plot the vertical velocity
figure;
plot(t, v_z);
title('Vertical Velocity');
xlabel('Time');
ylabel('Velocity (m/s)');

tspan_id_from_0 = [1:tspan_id(1), tspan_id(2:end)];
% Plot the angle of the rocket x axis with horizontal plane
figure;
plot(tspan_id, ramp_angle);
title('Angle of Rocket X Axis with Horizontal Plane');
xlabel('Time');
ylabel('Angle (degrees)');

function Rotation = MRP2C(MRP)
    P = 1-sum(MRP.^2);
    Q = (1+sum(MRP.^2))^2;
    R = [4*(MRP(1)^2-MRP(2)^2-MRP(3)^2)+P^2,          8*MRP(1)*MRP(2)+4*MRP(3)*P,           8*MRP(1)*MRP(3)-4*MRP(2)*P;
                 8*MRP(2)*MRP(1)-4*MRP(3)*P,  4*(-MRP(1)^2+MRP(2)^2-MRP(3)^2)+P^2,           8*MRP(2)*MRP(3)+4*MRP(1)*P;
                 8*MRP(3)*MRP(1)+4*MRP(2)*P,          8*MRP(3)*MRP(2)-4*MRP(1)*P,   4*(-MRP(1)^2-MRP(2)^2+MRP(3)^2)+P^2];
    Rotation = R/Q;
end

function S = skew(v)
    % This function returns the skew-symmetric matrix of a vector v
    S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end

function MRP = R2MRP(R)
    % This function converts a rotation matrix R to Modified Rodrigues Parameters (MRP)
    q = zeros(4,1);
    q(1) = sqrt(1 + R(1,1) + R(2,2) + R(3,3)) / 2;
    q(2) = (R(3,2) - R(2,3)) / (4 * q(1));
    q(3) = (R(1,3) - R(3,1)) / (4 * q(1));
    q(4) = (R(2,1) - R(1,2)) / (4 * q(1));
    % q = [sqrt(trace(R)+1); R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)]/2;
    % q = q/norm(q); % normalize quaternion
    if q(1) < 0
        q = -q; % ensure scalar part is non-negative
    end
    MRP = q(2:4)/(1+q(1)); % convert quaternion to MRP
end

function R = R_321(yaw, pitch, roll)
    R = [                             cos(pitch)*cos(yaw),                              cos(pitch)*sin(yaw),          -sin(pitch);
         sin(roll)*sin(pitch)*cos(yaw)-cos(roll)*sin(yaw), sin(roll)*sin(pitch)*sin(yaw)+cos(roll)*cos(yaw), sin(roll)*cos(pitch);
         cos(roll)*sin(pitch)*cos(yaw)+sin(roll)*sin(yaw), cos(roll)*sin(pitch)*sin(yaw)-sin(roll)*cos(yaw), cos(roll)*cos(pitch)];
end