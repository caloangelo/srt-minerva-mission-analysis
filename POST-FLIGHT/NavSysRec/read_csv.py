import csv
import os
from collections import defaultdict

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"

data = defaultdict(list)

"""
    A è l"accelerometro
    B il barometro
    G il giroscopio
    M il magnetometro
    S la state machine (ignorabile)
"""

with open(filepath+".data/cooked/logginx54.csv", "r") as csvfile:

    reader = csv.reader(csvfile)
    next(reader)  # salta intestazione
    for row in reader:
        time = row[0]
        sensor_type = row[1]
        values = list(map(float, row[2:]))
        data[sensor_type].append((time, values))

for sensor_type, sensor_data in data.items():
    with open(filepath + f".data/cooked/{sensor_type}_data.csv", "w", newline="") as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow(["Time (ms)", "Value 1", "Value 2", "Value 3"])
        for time, values in sensor_data:
            writer.writerow([time] + values)

print("Done.")
