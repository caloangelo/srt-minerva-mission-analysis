import math
import matplotlib.pyplot as plt
import time

starting_altitude = 1190

acc_data  = []
acc_mod_data = []

gyro_data = []
gyro_mod_data = []

baro_data = []
temp_data = []

mag_data_x = []
mag_data_y = []
mag_data_z = []

state_data = []

def man_acc(line):
    frac= line.split(":")
    if (len(frac) > 1):
        data = frac[1].split(",")
        acc_data.append((frac[0][1::],data[0], data[1], data[2]))
        acc_mod_data.append(math.sqrt(float(data[0])**2 + float(data[1])**2 + float(data[2])**2) - 9.81)

def man_gyro(line):
    frac= line.split(":")
    if (len(frac) > 1):
        data = frac[1].split(",")
        gyro_mod_data.append( math.sqrt(float(data[0])**2 + float(data[1])**2 + float(data[2])**2) )

def man_baro(line):
    frac= line.split(":")
    if (len(frac) > 1):
        data = frac[1].split(",")
        baro_data.append(float(data[2]) - starting_altitude)
        temp_data.append(float(data[1]))

def man_mag(line):
    frac= line.split(":")
    if (len(frac) > 1):
        data = frac[1].split(",")
        mag_data_x.append(float(data[0]))
        mag_data_y.append(float(data[1]))
        mag_data_z.append(float(data[2]))

def man_state(line):
    frac= line.split(":")
    if (len(frac) > 1):
        data = frac[1].split(",")





f_name = "log.txt"
f = open(f_name)
lines = f.readlines()

for line in lines:
    match line[0]:
        case "A":
            man_acc(line)
        case "G":
            man_gyro(line)
        case "B":
            man_baro(line)
        case "M":
            man_mag(line)
        case "S":
            man_state(line)

#plt.plot(baro_data[358000::])
#plt.plot(acc_mod_data[358000::])
#plt.plot(temp_data[358000::])
#plt.plot(gyro_mod_data[358000::])

plt.plot(mag_data_x[358000::])
#plt.plot(mag_data_y[358000::])
#plt.plot(mag_data_z[358000::])

plt.savefig("juno.png")
plt.show()
