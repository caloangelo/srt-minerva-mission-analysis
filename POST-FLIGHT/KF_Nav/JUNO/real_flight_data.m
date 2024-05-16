
close all

accel_struct = importdata("accel.csv");
accel = accel_struct.data;
tspan = accel(:,1);

accel_mean = smoothdata(accel, 'movmean', 10);

figure(1) % time vs acceleration X from accelerometer
hold on
plot(accel(:,1),accel(:,2))
plot(accel_mean(:,1),accel_mean(:,2),':r')
hold off;

figure(2) % time vs acceleration Y from accelerometer
hold on
plot(accel(:,1),accel(:,3))
plot(accel_mean(:,1),accel_mean(:,3),':r')
hold off;

figure(3) % time vs acceleration Z from accelerometer
hold on
plot(accel(:,1),accel(:,4))
plot(accel_mean(:,1),accel_mean(:,4),':r')
hold off;

% dAccZ = gradient(accel(:,2:4));
% dAccZ_mean = gradient(accel_mean(:,2:4));
% dt = tspan(2)-tspan(1);
% Vz = dAccZ*dt;
% Vz_mean = dAccZ_mean*dt;
% 
% dPosZ = gradient(Vz);
% dPosZ_mean = gradient(Vz_mean);
% PosZ = dPosZ*dt;
% PosZ_mean = dPosZ_mean*dt;
% 
% figure(4)
% hold on
% plot(tspan,PosZ);
% hold off






