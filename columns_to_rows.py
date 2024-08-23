
import pandas as pd
import numpy as np
import os

input_folder = "Dati_lut/raw"
output_folder = "Dati_lut/raw_but_in_rows"

def process_file(file_path, output_path):
    df = pd.read_csv(file_path)

    num_simulations = df.shape[1] // 3

    simulations = []

    for i in range(num_simulations):
        sim = df.iloc[:, i*3:(i+1)*3]
        sim.columns = ['Col1', 'Col2', 'Col3']
        # Aggiungiamo la colonna Simulation, ma la rimuoveremo dopo
        sim['Simulation'] = i+1
        simulations.append(sim)

    result = pd.concat(simulations, ignore_index=True)

    # Rimuoviamo la colonna Simulation
    result = result[['Col1', 'Col2', 'Col3']]

    result.to_csv(output_path, index=False)

# Elabora tutti i file nella cartella di input
for filename in os.listdir(input_folder):
    if filename.endswith(".csv"):
        input_path = os.path.join(input_folder, filename)
        output_path = os.path.join(output_folder, f"{os.path.splitext(filename)[0]}_rows.csv")
        process_file(input_path, output_path)
        print(f"Elaborato: {filename}")

print("Elaborazione completata per tutti i file.")