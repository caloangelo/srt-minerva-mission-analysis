
import csv
import os

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"

with open(filepath + ".data/raw/logginx54", "r") as file:
    lines = file.readlines()
    #print(lines)

data = []
for line in lines:

    line = line.strip()
    if not line or line.startswith("S"): # tolgo le righe della state machine
        continue
    
    # id sensore a sx del :, a dx numeretti
    sensor_id, values = line.split(":")

    """
        A è l"accelerometro
        B il barometro
        G il giroscopio
        M il magnetometro
        S la state machine (ignorala)
    """
    
    sensor_type = sensor_id[0]
    #print(sensor_type)
    time = sensor_id[1:]
    #print(time)
    
    values = [float(v) for v in values.split(",")]
    #print(values)
    
    data.append([time, sensor_type] + values)
    #print(data)


with open(filepath+".data/cooked/logginx54.csv", "w", newline="") as csvfile:
    
    writer = csv.writer(csvfile)
    
    writer.writerow(["Time (ms)", "Sensor Type", "Value 1", "Value 2", "Value 3"])
    
    writer.writerows(data)

print("Done.")
