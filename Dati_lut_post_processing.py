
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import UnivariateSpline
import os
from tqdm import tqdm

def load_data(airbrakes_sims_csv):
    
    palle_df = pd.read_csv(airbrakes_sims_csv)
    
    gamma_min_path = 'gamma_min.csv'
    gamma_max_path = 'gamma_max.csv'
    
    gamma_min_df = pd.read_csv(gamma_min_path, header=None)
    gamma_max_df = pd.read_csv(gamma_max_path, header=None)
    
    return palle_df, gamma_min_df, gamma_max_df

def plot_gamma(gamma_min, gamma_max):

    plt.figure(figsize=(10, 5))
    
    plt.plot(gamma_min[1], gamma_min[0], label='Gamma Min', color='blue')
    plt.plot(gamma_max[1], gamma_max[0], label='Gamma Max', color='red')
    
    plt.xlabel('Index')
    plt.ylabel('Value')
    plt.grid(True)
    plt.show()

def plot_postprocessed(csv_file):
    
    postprocessed_df = pd.read_csv(csv_file)
    gamma_min_df = pd.read_csv('gamma_min.csv', header=None)
    gamma_max_df = pd.read_csv('gamma_max.csv', header=None)
    
    num_simulations = postprocessed_df.shape[1] // 3

    plt.figure(figsize=(12, 8))
    
    plt.plot(gamma_min_df[1], gamma_min_df[0], label='Gamma Min', color='blue', linestyle='--')
    plt.plot(gamma_max_df[1], gamma_max_df[0], label='Gamma Max', color='red', linestyle='--')
    

    for i in range(num_simulations):

        quota_col = 3 * i
        velocita_col = 3 * i + 1
        
        quota = postprocessed_df.iloc[:, quota_col]
        velocita = postprocessed_df.iloc[:, velocita_col]
        
        plt.plot(velocita, quota, label=f'Simulation {i + 1}')
    
    plt.xlabel('Speed')
    plt.ylabel('Altitude')
    plt.grid(True)
    plt.show()

def sim_filter(palle_df, gamma_min_df, gamma_max_df):

    # without this it doesnt work for some reason
    gamma_min_df = gamma_min_df.sort_values(by=1)
    gamma_max_df = gamma_max_df.sort_values(by=1)
    
    gamma_min_x = gamma_min_df[1].values
    gamma_min_y = gamma_min_df[0].values
    gamma_max_x = gamma_max_df[1].values
    gamma_max_y = gamma_max_df[0].values
    
    spline_min = UnivariateSpline(gamma_min_x, gamma_min_y, k=3, s=0)
    spline_max = UnivariateSpline(gamma_max_x, gamma_max_y, k=3, s=0)

    filtered_data = []

    num_simulations = palle_df.shape[1] // 3
    
    for i in range(num_simulations):
        quota_col = 3 * i
        velocita_col = 3 * i + 1
        estensione_col = 3 * i + 2
        
        quota = palle_df.iloc[:, quota_col]
        velocita = palle_df.iloc[:, velocita_col]
        estensione = palle_df.iloc[:, estensione_col]
        
        interpolated_min = spline_min(velocita)
        interpolated_max = spline_max(velocita)
        
        ### MARK: MASK
        mask = (quota >= interpolated_min) & (quota <= interpolated_max)
        
        filtered_data.append(pd.DataFrame({
            'Quota': quota[mask],
            'Velocità': velocita[mask],
            'Estensione': estensione[mask]
        }))

    filtered_df = pd.concat(filtered_data, axis=1)
    
    return filtered_df

def process_all_csv_in_raw():
    raw_folder_path = os.path.join('Dati_lut', 'raw_but_in_rows')
    
    csv_files = [file for file in os.listdir(raw_folder_path) if file.endswith('.csv')]
    
    for file in tqdm(csv_files, desc="Processing CSV"):
        file_path = os.path.join(raw_folder_path, file)
        main(file_path)

def main(lut_csv):
    palle, gamma_min, gamma_max = load_data(lut_csv)
    # plot_gamma(gamma_min, gamma_max)
    
    palle_postprocessed = sim_filter(palle, gamma_min, gamma_max)
    
    base_dir = os.path.dirname(lut_csv)
    postprocessed_dir = os.path.join(base_dir, '../postprocessed')
    
    base_name = os.path.splitext(os.path.basename(lut_csv))[0]
    output_csv = os.path.join(postprocessed_dir, f"{base_name}_postprocessed.csv")
    
    palle_postprocessed.to_csv(output_csv, index=False)
    
    # plot_postprocessed(lut_csv)
    plot_postprocessed(output_csv)

if __name__ == "__main__":
    process_all_csv_in_raw()
    print('Done.')