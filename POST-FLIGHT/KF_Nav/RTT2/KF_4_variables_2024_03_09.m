% verificare che i tempi in cui non ci sono misurazioni non diano problemi
% verificare barometro che drifta in alto la quota
% provare l'integrazione del giroscopio con un mio giroscopio e verificare
%   il drift e come si comporta
% integrare il calcolo del ramp angle nel filtro di Kalman
% cercare come hanno implementato il filtro di kalman usando giroscopio e
%   barometro e accelerometro
% leggere il libro

clc, clear all
close all

%% import accelerometer data
% t_liftoff = 430822; 
t_0 = 430000; 

accel_struct = importdata("accel.csv");
accel = accel_struct.data;
tspanACC = accel(:,1);
accelX = accel(:,2);
accelY = accel(:,3);
accelZ = accel(:,4);

ACC_raw = 2*vecnorm([accelX,accelY,accelZ]');
t_0_id = t2id(t_0,tspanACC);
ACC_mean = mean(ACC_raw(1:t_0_id))
scale_ACC = ACC_mean/9.80655

ACC_variance = var(ACC_raw(1:t_0_id))
% ACC(tspanACC) = -2*vecnorm([accelX';accelY';accelZ']).*sign(accelX') - ACC_mean;
ACC(tspanACC) = (-2*vecnorm([accelX';accelY';accelZ']).*sign(accelX'))/scale_ACC - 9.80655;

%% import gyroscope data
Import_gyro

gyroX_init_bias =  mean(gyroX(1:2000));
gyroX_bias = (mean(gyroX(t_0_id-2000: t_0_id)) - gyroX_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroX_without_drift = gyroX - gyroX_init_bias - gyroX_bias.*(tspanGYRO-tspanGYRO(1));
% gyroX_without_drift = gyroX - gyroX_init_bias;
% gyroX_without_drift = gyroX;

%%
% figure(1)
% plot(gyroX_init_bias*ones(length(gyroX),1),'k'), hold on
% plot(gyroX_without_drift,'b')
% plot(gyroX,'r' )
%%
gyroY_init_bias =  mean(gyroY(1:2000));
gyroY_bias = (mean(gyroY(t_0_id-2000: t_0_id)) - gyroY_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroY_without_drift = gyroY - gyroY_init_bias - gyroY_bias.*(tspanGYRO-tspanGYRO(1));
% gyroY_without_drift = gyroY - gyroY_init_bias;
% gyroY_without_drift = gyroY;

gyroZ_init_bias =  mean(gyroZ(1:2000));
gyroZ_bias = (mean(gyroZ(t_0_id-2000: t_0_id)) - gyroZ_init_bias)/(tspanGYRO(t_0_id-1000) - tspanGYRO(1000));
gyroZ_without_drift = gyroZ - gyroZ_init_bias - gyroZ_bias.*(tspanGYRO-tspanGYRO(1));
% gyroZ_without_drift = gyroZ - gyroZ_init_bias;
% gyroZ_without_drift = gyroZ;

% figure(1)
% plot(gyroX_without_drift,'r'), hold on
% plot(gyroX,'b')
% title('X')
% 
% figure(2)
% plot(gyroY_without_drift,'r'), hold on
% plot(gyroY,'b')
% title('Y')
% 
% figure(3)
% plot(gyroZ_without_drift,'r'), hold on
% plot(gyroZ,'b')
% title('Z')


accX = mean(accelX(1:t_0_id));
accY = mean(accelY(1:t_0_id));
accZ = mean(accelZ(1:t_0_id));

ramp_angle(1) = pi/2 - asin(norm([accZ,accY])/norm([accX,accY,accZ]))
rad2deg(ramp_angle(1))

% sequence angles 3-2-1 Bryant angles

yaw(1) = 0; 
pitch(1)= ramp_angle(1); % launch assumed towards north, we can correct it once we include magnetometer
roll(1)  = 0;
rocket_roll_axis(1:3,1) = R_321(yaw(1), pitch(1), roll(1))*[1;0;0] 
% [cos(pitch(1))*cos(yaw(1)); sin(roll(1))*sin(pitch(1))*cos(yaw(1))-cos(roll(1))*sin(yaw(1)); cos(roll(1))*sin(pitch(1))*cos(yaw(1))+sin(roll(1))*sin(yaw(1))]
%%
k=1;
misure=1; % time step
t_1=tspanGYRO(t_0_id); 
ramp_angle = [];

for t = tspanGYRO(t_0_id:misure:end-misure)'
    yaw(k+1) = yaw(k) + gyroZ_without_drift(t_0_id+k*misure) * (t-t_1)/1000;
    pitch(k+1)= pitch(k)+ gyroY_without_drift(t_0_id+k*misure) * (t-t_1)/1000;
    roll(k+1)  = roll(k)  + gyroX_without_drift(t_0_id+k*misure) * (t-t_1)/1000;
    rocket_roll_axis(1:3,k+1) = [cos(pitch(k+1))*cos(yaw(k+1)); sin(roll(k+1))*sin(pitch(k+1))*cos(yaw(k+1))-cos(roll(k+1))*sin(yaw(k+1)); cos(roll(k+1))*sin(pitch(k+1))*cos(yaw(k+1))+sin(roll(k+1))*sin(yaw(k+1))];
    % rocket_pitch_axis(1:3,k+1) = [cos(pitch(k+1))*sin(yaw(k+1)); sin(roll(k+1))*sin(pitch(k+1))*sin(yaw(k+1))+cos(roll(k+1))*cos(yaw(k+1)); cos(roll(k+1))*sin(pitch(k+1))*sin(yaw(k+1))-sin(roll(k+1))*cos(yaw(k+1))];
    % rocket_yaw_axis(1:3,k+1) = [-sin(pitch(k+1)); sin(roll(k+1))*cos(pitch(k+1)); cos(roll(k+1))*cos(pitch(k+1))];
    % fprintf('%.1f\n',norm(rocket_roll_axis(1:3,k+1))) % non c'è bisogno
    % di dividere per la norma tanto fa sempre 1

    ramp_angle(t) = asin(rocket_roll_axis(3,k+1));
    t_1=t;
    k=k+1;
end

ramp_angle_var = 1e-2;
%%
figure(2), clf
plot(tspanACC, ACC(ACC~=0)), hold on
plot(tspanACC(t_0_id:misure:end-(misure>2)*misure), rad2deg(ramp_angle(ramp_angle~=0)), 'LineWidth',2)
% plot([t_0, t_0], [-120,120], 'k', 'LineWidth',2)
ylim([-120,120])
xlim([t_0, 6e5])
legend('ACC', 'ramp angle [degrees]')

%%
figure(3), clf
plot(t_0_id:t_0_id+k-1, rad2deg(yaw), 'LineWidth',2), hold on
plot(t_0_id:t_0_id+k-1, rad2deg(pitch), 'LineWidth',2)
plot(t_0_id:t_0_id+k-1, rad2deg(roll), 'LineWidth',2)
plot(ACC_raw)
ylim([-120,120])
xlim([t_0_id, 6e5])

legend({'yaw', 'pitch', 'roll', 'acc'})
%%
baro_struct = importdata("baro.csv");
t_liftoff_POS = 430822; % sempre circa eh
% t_offset = t_liftoff_POS - t_liftoff_ACC;
baro = baro_struct.data;
tspanPOS = (baro(:,1));
POS(tspanPOS) = baro(:,4);
POS_var = var(baro(1:5000,4))  

x_k=zeros(tspanACC(end), 4);   % (POS_z, VEL_z, ACC, θ)
P_k=zeros(tspanACC(end), 16);

R = diag([POS_var, ACC_variance, ramp_angle_var]);
Q = diag(1e-7*[1 1 1 1]);    % process noise

dt = 1; % timestep in 10 ms

times = 4.3e5:dt:4.6e5;
k=times(1);
x_k(k,:) = [POS(t2id(t_0+79,tspanPOS)),0,ACC(tspanACC(t_0_id)), ramp_angle(1)];
P_k(k,1:16) = reshape(diag([POS_var, 0, ACC_variance, ramp_angle_var  ]), 1, 16); %initial cov matrix
for t = times

    PHI = [1, dt*1e-3,  sin(x_k(t-1,4))*((dt*1e-3)^2)/2,  0;
           0,       1,          dt*1e-3*sin(x_k(t-1,4)),  0 ;
           0,       0,                                1,  0;
           0,       0,                                0,  1];
    x_k_plus_1_bar = PHI*x_k(k,:)';
    P_kk = reshape(P_k(k,:), 4,4);
    P_k_plus_1_bar = PHI*P_kk*PHI' + Q;


    if abs(POS(t)-x_k_plus_1_bar(1))>300
        POS(t)=0;
    end

    if ACC(t) > 100
        ACC(t) = 0;
    end
    
    if POS(t) ~= 0 && ACC(t)~= 0 
        % fprintf('%d\n',k)
        % POS_z, ACC, θ disponibili
        H_k = [1, 0, 0, 0;
                0, 0, 1, 0;
                0, 0, 0, 1];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R);

        P_k_plus_1 = (eye(4) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,16);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*([POS(t);ACC(t); ramp_angle(t)] - H_k*x_k_plus_1_bar);
    elseif ACC(t) ~= 0
        % fprintf('%d\n',k)
        H_k = [0, 0, 1, 0;
               0, 0, 0, 1];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R(2:3,2:3));

        P_k_plus_1 = (eye(4) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,16);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*([ACC(t);ramp_angle(t)] - H_k*x_k_plus_1_bar);

    elseif POS(t)~=0
        % fprintf('%d\n',k)
        H_k = [1, 0, 0, 0];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R(1,1));

        P_k_plus_1 = (eye(4) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,16);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*(POS(t) - H_k*x_k_plus_1_bar);
    else
        % fprintf('%d\n',k)
        x_k(k+1, :) = x_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1_bar, 1,16);
    end

    % detP_k(k+1)=det(P_k_plus_1);
    k=k+dt;
end
%%


times_plt = 1:times(end);
figure('Name','VEL')
hold on
grid on
plot(times_plt, x_k(1:times(end),2))
plot(times_plt, x_k(1:times(end),2)+sqrt(P_k(1:times(end),5)),'--')
plot(times_plt, x_k(1:times(end),2)-sqrt(P_k(1:times(end),5)),'--')
xlim([times(1), times(end)])

figure('Name','ACC')
hold on
grid on
pl1 = plot(times_plt, x_k(1:times(end),3));
plot(times_plt, x_k(1:times(end),3)+sqrt(P_k(1:times(end),9)),'--')
plot(times_plt, x_k(1:times(end),3)-sqrt(P_k(1:times(end),9)),'--')
%pl2 = plot(tspanACC, ACC_raw);
%plot(tspanACC, accelX);
%legend([pl1 pl2], 'KF result', 'measured')
xlim([times(1), times(end)])

figure('Name','POS', 'WindowState','maximized')
hold on
grid on
pl1 = plot(times_plt(x_k(1:times(end),1)>0), x_k(x_k(1:times(end),1)>0,1));
% plot(times_plt,x_k(1:times(end),1)+sqrt(P_k(1:times(end),1)),'--')
% plot(times_plt,x_k(1:times(end),1)-sqrt(P_k(1:times(end),1)),'--')
pl2 = plot(tspanPOS, baro(:,4));
legend([pl1 pl2], 'KF result', 'measured')
xlim([times(1), times(end)])
ylim([1400 3400])

% function R = R_313(psi, theta, phi)
%     R = [ cos(phi)*cos(psi) - sin(phi)*cos(theta)*sin(psi), sin(phi)*cos(theta)*cos(psi) + cos(phi)*sin(psi), sin(phi)*sin(theta);
%          -cos(phi)*cos(theta)*sin(psi) - sin(phi)*cos(psi), cos(phi)*cos(theta)*cos(psi) - sin(phi)*sin(psi), cos(phi)*sin(theta);
%                                        sin(theta)*sin(psi),                             -sin(theta)*cos(psi),          cos(theta)];
% end
function R = R_321(yaw, pitch, roll)
    R = [                             cos(pitch)*cos(yaw),                              cos(pitch)*sin(yaw),          -sin(pitch);
         sin(roll)*sin(pitch)*cos(yaw)-cos(roll)*sin(yaw), sin(roll)*sin(pitch)*sin(yaw)+cos(roll)*cos(yaw), sin(roll)*cos(pitch);
         cos(roll)*sin(pitch)*cos(yaw)+sin(roll)*sin(yaw), cos(roll)*sin(pitch)*sin(yaw)-sin(roll)*cos(yaw), cos(roll)*cos(pitch)];
end