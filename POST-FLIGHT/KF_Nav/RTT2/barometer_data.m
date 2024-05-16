
close all
baro_struct = importdata("baro.csv");
baro = baro_struct.data;

baro_mean = rmoutliers(baro,"movmean",15);

figure(1) % time vs altitude from barometer
hold on
plot(baro(:,1),baro(:,4))
plot(baro_mean(:,1),baro_mean(:,4))
hold off;