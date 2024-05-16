load out.mat

%% plots
close all
% Extract the relevant data
t = tspanACC(t_0_id+1:t_id);
a = vecnorm(y_a(t_0_id+1:t_id, :)');
z_KF = x_hat(t_0_id+1:t_id, 3);
z_without_KF = x_without_KF(t_0_id+1:t_id, 3);
z_baro = POS(t);

v_z_KF = x_hat(t_0_id+1:t_id, 6);
v_z_without_KF = x_without_KF(t_0_id+1:t_id, 6);

ramp_angle = angle_x(t_0_id+1:t_id);

% Plot the vertical acceleration
figure;
plot(t, a);
title('Acceleration, norm');
xlabel('Time');
ylabel('Acceleration (m/s^2)');

% Plot the vertical position
figure;
plot(t, z_KF,'r', 'LineWidth', 2, 'DisplayName','z_{KF}');
hold on;
plot(t, z_without_KF,'g', 'LineWidth', 2, 'DisplayName','z_{without KF}');
plot(t(z_baro~=0), z_baro(z_baro~=0), 'b.', 'DisplayName','z_{baro}');
title('Vertical Position');
xlabel('Time');
ylabel('Position (m)');
grid on
legend()

% Plot the vertical velocity
figure;
plot(t, v_z_KF); 
hold on;
% plot(t, v_z_without_KF);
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
stop