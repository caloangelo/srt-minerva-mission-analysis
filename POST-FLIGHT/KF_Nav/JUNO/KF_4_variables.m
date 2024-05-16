% I dati sull'accelerometro presi così non ci danno info sul verso\\
% si può continuare a lavorare un pochino sul capire come ottenere dati dall'accelerometro sull'asse z 

clc, clear all
close all
time_scale = 1;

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
ACC_mean = mean(ACC_raw(1:10000));
% ACC_raw = ACC_raw.*sign(-accelX)'; % il segno dell'accelerazione è brutalmente preso da accelX


ACC_var = var(ACC_raw(1:10000));
% ACC(tspanACC) = ACC_raw.*sin(THETA) - ACC_mean;
ACC(tspanACC) = -2*vecnorm([accelX';accelY';accelZ']).*sign(accelX') - ACC_mean;

%%
Import_gyro

gyroX_init_bias =  mean(gyroX(1:2000));
gyroX_bias = (mean(gyroX(298000:300000)) - gyroX_init_bias)/(tspanGYRO(299000) - tspanGYRO(1000));
gyroX_without_drift1 = gyroX - gyroX_init_bias - gyroX_bias.*(tspanGYRO-tspanGYRO(1));

gyroX_without_drift=gyroX-mean(gyroX(1:300000));



figure
hold on
plot(gyroX_init_bias*ones(length(gyroX),1),'k')
plot(gyroX_without_drift,'b')
% plot(gyroX,'r' )
plot(gyroX_without_drift1,'g')
%%
gyroY_init_bias =  mean(gyroY(1:2000));
gyroY_bias = (mean(gyroY(298000:300000)) - gyroY_init_bias)/(tspanGYRO(299000) - tspanGYRO(1000));
gyroY_without_drift = gyroY - gyroY_init_bias - gyroY_bias.*(tspanGYRO-tspanGYRO(1));

gyroZ_init_bias =  mean(gyroZ(1:2000));
gyroZ_bias = (mean(gyroZ(298000:300000)) - gyroZ_init_bias)/(tspanGYRO(299000) - tspanGYRO(1000));
gyroZ_without_drift = gyroZ - gyroZ_init_bias - gyroZ_bias.*(tspanGYRO-tspanGYRO(1));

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


accX=mean(accelX(1:100000));
accY=mean(accelY(1:100000));
accZ=mean(accelZ(1:100000));

angolo=pi/2-asin(norm([accZ,accY])/norm([accX,accY,accZ]))
% THETA(1) = asin(rocket_roll_axis(1,1))
THETA(1) = angolo;

roll = 0;
pitch = pi/2-angolo;
yaw = 0;
rocket_roll_axis(1:3,1) = [1;0;0];
k=1;
misure=10; % time step
t_1=tspanGYRO(1); 

for t = tspanGYRO(1:misure:end-20)'
    roll(k+1) = roll(k) +   gyroX_without_drift(k*misure) * (t-t_1)/1000;
    pitch(k+1) = pitch(k) + gyroY_without_drift(k*misure) * (t-t_1)/1000;
    yaw(k+1) = yaw(k) +     gyroZ_without_drift(k*misure) * (t-t_1)/1000;
    rocket_roll_axis(1:3,k+1) = [cos(pitch(k+1))*cos(yaw(k+1)); cos(pitch(k+1))*sin(yaw(k+1)); -sin(pitch(k+1))];
    
    THETA(t) = asin(rocket_roll_axis(1,k+1));
    t_1=t;
    k=k+1;
end
THETA_var = 1e-2;



%%
figure
plot(1:k, roll), hold on
plot(1:k, pitch)
plot(1:k, yaw)
plot(ACC_raw)
legend({'roll', 'pitch', 'yaw'})
%%
figure
plot(THETA,'o'), hold on
plot(ACC/50)
%%
baro_struct = importdata("baro.csv");
t_liftoff_POS = 430822; % sempre circa eh
t_offset = t_liftoff_POS - t_liftoff_ACC;
baro = baro_struct.data;
tspanPOS = (baro(:,1)-t_offset)*time_scale;
POS(tspanPOS) = baro(:,4);
POS_var = var(baro(1:5000,4))

t_cutoff = 200+abs(t_offset);    

x_k=zeros(tspanACC(end)-t_cutoff, 4);   % (POS_z, VEL_z, ACC, θ)
P_k=zeros(tspanACC(end)-t_cutoff, 16);

R = diag([POS_var, ACC_var, THETA_var]);
Q = diag(1e-4*[1 1 1 1]);    % process noise

timestep_ms = 1; % timestep in 10 ms



times = 4.2e5*time_scale:timestep_ms:4.6e5*time_scale;
k=times(1);
x_k(k,:) = [POS(tspanPOS(1)),0,ACC(tspanACC(1)), THETA(tspanACC(1))];
P_k(k,1:16) = reshape(diag([POS_var, 0, ACC_var, THETA_var  ]), 1, 16); %initial cov matrix
for t = times

    PHI = [1,timestep_ms*1e-3/2,sin(x_k(t-1,4))*((timestep_ms*1e-3)^2)/2, x_k(t-1,3)*cos(x_k(t-1,4))*((timestep_ms*1e-3)^2)/2;
           0,1,timestep_ms*1e-3*sin(x_k(t-1,4)), timestep_ms*1e-3*x_k(t-1,3)*cos(x_k(t-1,4)) ;
           0,0,1,0;
           0,0,0,1];
    x_k_plus_1_bar = PHI*x_k(k,:)';
    P_k_plus_1_bar = PHI*P_k(k)*PHI' + Q;


    if abs(POS(t)-x_k_plus_1_bar(1))>300
    
    POS(t)=0;
    end


%     if POS(t)>4000 || POS(t)<0
%         POS(t)=0;
%     end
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
        x_k(k+1,:) = x_k_plus_1_bar + K_k*([POS(t);ACC(t); THETA(t)] - H_k*x_k_plus_1_bar);
    elseif ACC(t) ~= 0
        % fprintf('%d\n',k)
        H_k = [0, 0, 1, 0;
               0, 0, 0, 1];
        K_k = P_k_plus_1_bar*H_k'/(H_k*P_k_plus_1_bar*H_k' + R(2:3,2:3));

        P_k_plus_1 = (eye(4) - K_k*H_k)*P_k_plus_1_bar;
        P_k(k+1,:) = reshape(P_k_plus_1, 1,16);
        x_k(k+1,:) = x_k_plus_1_bar + K_k*([ACC(t);THETA(t)] - H_k*x_k_plus_1_bar);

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