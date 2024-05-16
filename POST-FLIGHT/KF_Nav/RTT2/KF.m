% I dati sull'accelerometro presi così non ci danno info sul verso\\
% si può continuare a lavorare un pochino sul capire come ottenere dati dall'accelerometro sull'asse z 

clc, clear all
close all
time_scale = 1;

Import_gyro
gyroX_wd = gyroX - mean(gyroX(1:10000));
gyroY_wd = gyroY - mean(gyroY(1:10000));
gyroZ_wd = gyroZ - mean(gyroZ(1:10000));

t0=3.3e5;
roll = 0;
pitch = 0;
yaw = 0;
roll_axis(1:3,1) = [1;0;0];
theta(1) = asin(roll_axis(1,1));
k=1;
t_1 = tspanGYRO(1);
gyroX_wd(1:t0) = 0;
gyroY_wd(1:t0) = 0;
gyroZ_wd(1:t0) = 0;

for t = tspanGYRO(1:end-2)'
    roll(k+1) = roll(k) + gyroX_wd(k)*(t-t_1)/1000;
    pitch(k+1) = pitch(k) + gyroY_wd(k)*(t-t_1)/1000;
    yaw(k+1) = yaw(k) + gyroZ_wd(k)*(t-t_1)/1000;
    roll_axis(1:3,k+1) = [cos(pitch(k+1))*cos(yaw(k+1)); cos(pitch(k+1))*sin(yaw(k+1)); -sin(pitch(k+1))];
    
    theta(k+1) = asin(roll_axis(1,k+1));
    t_1=t;
    k=k+1;
end


%%
accel_struct = importdata("accel.csv");
% t_liftoff_ACC = 430662; % circa, preso dai dati ma chiaramente è difficile capire dove avvenga il liftoff 
t_liftoff_ACC = 430822; 
accel = accel_struct.data;
tspanACC = accel(:,1)*time_scale;
accelX = accel(:,2);
accelY = accel(:,3);
accelZ = accel(:,4);

% ACC_raw = -2*accelX;  % se si vogliono prendere solo dati lungo x

ACC_raw = 2*vecnorm([accelX,accelY,accelZ]');
ACC_mean = mean(ACC_raw(1:10000))
% ACC_raw = ACC_raw.*sign(-accelX)'; % il segno dell'accelerazione è brutalmente preso da accelX


ACC_var = var(ACC_raw(1:10000))
ACC(tspanACC) = ACC_raw.*sin(theta) - ACC_mean;
% ACC(tspanACC) = (ACC_raw - ACC_mean);

%%
plot(1:k, roll), hold on
plot(1:k, pitch)
plot(1:k, yaw)
plot(ACC_raw)
legend({'roll', 'pitch', 'yaw'})

figure
plot(1:k, theta), hold on
plot(ACC_raw/50)
%%
baro_struct = importdata("baro.csv");
t_liftoff_POS = 430822; % sempre circa eh
t_offset = t_liftoff_POS - t_liftoff_ACC;
baro = baro_struct.data;
tspanPOS = (baro(:,1)-t_offset)*time_scale;
POS(tspanPOS) = baro(:,4);
POS_var = var(baro(1:5000,4))

t_cutoff = 200+abs(t_offset);    
x_k=zeros(tspanACC(end)-t_cutoff, 3);   % (POS_z, VEL_z, ACC_z)
P_k=zeros(tspanACC(end)-t_cutoff, 9);

R = diag([POS_var, ACC_var]);
Q = diag(1e-4*[1 1 1]);    % process noise

timestep_ms = 1; % timestep in 1 ms

PHI = [1,timestep_ms*1e-3,((timestep_ms*1e-3)^2)/2;
           0,1,timestep_ms*1e-3;
           0,0,1];

times = 4.2e5*time_scale:timestep_ms:6e5*time_scale;
k=times(1);
x_k(k,:) = [POS(tspanPOS(1)),0,ACC(tspanACC(1))];
P_k(k,1:9) = reshape(diag([POS_var, 0, ACC_var]), 1, 9); %initial cov matrix
for t = times

    x_k_plus_1_bar = PHI*x_k(k,:)';
    P_k_plus_1_bar = PHI*P_k(k)*PHI' + Q;

    if POS(t)>4000 || POS(t)<0
        POS(t)=0;
    end
    if ACC(t) > 100
        ACC(t) = 0;
    end
    if POS(t) ~= 0 && ACC(t)~= 0 
        % fprintf('%d\n',k)
        % entrambe le meas disponibili
        H_k = [1, 0, 0;
                0, 0, 1];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R);

        P_k_plus_1 = (eye(3) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,9);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*([POS(t);ACC(t)] - H_k*x_k_plus_1_bar);
    elseif ACC(t) ~= 0
        H_k = [0, 0, 1];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R(2,2));

        P_k_plus_1 = (eye(3) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,9);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*(ACC(t) - H_k*x_k_plus_1_bar);

    elseif POS(t)~=0
        H_k = [1, 0, 0];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R(1,1));

        P_k_plus_1 = (eye(3) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,9);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*(POS(t) - H_k*x_k_plus_1_bar);
    else
        x_k(k+1, :) = x_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1_bar, 1,9);
    end

    % detP_k(k+1)=det(P_k_plus_1);
    k=k+timestep_ms;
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
pl2 = plot(tspanACC, ACC_raw);
plot(tspanACC, accelX);
legend([pl1 pl2], 'KF result', 'measured')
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