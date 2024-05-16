clc, close all, clear all
% ridurre timestep accelerometro
% trovare angolo di rampoa
accel_struct = importdata("accel.csv");
accel = accel_struct.data;
tspanACC = accel(:,1);
accelX = accel(:,2);
accelY = accel(:,3);
accelZ = accel(:,4);

accX=mean(accelX(1:100000))
accY=mean(accelY(1:100000))
accZ=mean(accelZ(1:100000))

angolo=90-180/pi*asin(norm([accZ,accY])/norm([accX,accY,accZ]))

ACC_raw = 2*vecnorm([accelX,accelY,accelZ]');
ACC_mean = mean(ACC_raw(1:1000));
ACC(tspanACC) = -2*vecnorm([accelX';accelY';accelZ']).*sign(accelX') - ACC_mean;
ACC(1:40000)=0;
mean(ACC(1:1000))
% plot(tspan, ACC)

baro_struct = importdata("baro.csv");
baro = baro_struct.data;
tspanPOS = baro(:,1);
POS(tspanPOS) = baro(:,4);

x_k(1,:) = [POS(tspanPOS(1)),0,ACC(tspanACC(1))];
P_k(1,1:9) = reshape(diag([0.0018, 0, 0.5206]), 1, 9); %initial cov matrix
R = diag([0.0018, 0.5206]);
Q = diag([1e-4,0,1e-4]);
k=1;
time_step = 1;
PHI = [1,time_step*1e-3,((time_step*1e-3)^2)/2;
           0,1,time_step*1e-3;
           0,0,1];


for t = 420000:time_step:500000-10
    
    if POS(t)>4000 || POS(t)<0
        POS(t)=0;
    end
    if ACC(t) > 100
        ACC(t) = 0;
    end

    x_k_plus_1_bar = PHI*x_k(k,:)';
    P_k_plus_1_bar = PHI*P_k(k)*PHI' + Q;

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
        P_k_plus_1=P_k_plus_1_bar;
    end

    detP_k(k+1)=det(P_k_plus_1);
    k=k+1;
end
%%
figure('Name','POS')
hold on
plot(1:length(x_k(:,1)), x_k(:,1))
plot(1:length(x_k(:,1)),x_k(:,1)+sqrt(P_k(:,1)),'--')
plot(1:length(x_k(:,1)),x_k(:,1)-sqrt(P_k(:,1)),'--')

figure('Name','VEL')
hold on
plot(1:length(x_k(:,2)), x_k(:,2))
plot(1:length(x_k(:,2)), x_k(:,2)+sqrt(P_k(:,5)),'--')
plot(1:length(x_k(:,2)), x_k(:,2)-sqrt(P_k(:,5)),'--')
figure('Name','ACC')
hold on
plot(1:length(x_k(:,3)), x_k(:,3))
plot(1:length(x_k(:,3)), x_k(:,3)+sqrt(P_k(:,9)),'--')
plot(1:length(x_k(:,3)), x_k(:,3)-sqrt(P_k(:,9)),'--')