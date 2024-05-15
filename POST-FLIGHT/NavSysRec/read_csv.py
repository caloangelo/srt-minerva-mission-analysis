
import csv
import os
from collections import defaultdict

filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"

data = defaultdict(lambda: {"B": [0, 0, 0], "G": [0, 0, 0], "A": [0, 0, 0], "M": [0, 0, 0]})

"""
    A è l"accelerometro
    B il barometro
    G il giroscopio
    M il magnetometro
    S la state machine (ignorala)
"""

with open(filepath+".data/cooked/logginx54.csv", "r") as csvfile:

    reader = csv.reader(csvfile)
    next(reader)  # salta intestazione
    for row in reader:
        time = row[0]
        sensor_type = row[1]
        values = list(map(float, row[2:]))
        data[time][sensor_type] = values

with open(filepath+".data/cooked/final_data.csv", "w", newline="") as csvfile:

    writer = csv.writer(csvfile)
    
    header = ["Time (ms)"]

    for sensor in ["B", "G", "A", "M"]:

        header += [f"{sensor} Value 1", f"{sensor} Value 2", f"{sensor} Value 3"]
    writer.writerow(header)
    
    for time, sensors in sorted(data.items()):

        row = [time]
        for sensor in ["B", "G", "A", "M"]:
            row += sensors[sensor]
        writer.writerow(row)

print("Done.")