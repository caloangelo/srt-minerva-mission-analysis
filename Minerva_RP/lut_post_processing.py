import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

def load_data():

    palle_df = pd.read_csv('palle.csv')
    gamma_min_df = pd.read_csv('gamma_min.csv', header=None)
    gamma_max_df = pd.read_csv('gamma_max.csv', header=None)
    
    return palle_df, gamma_min_df, gamma_max_df

def plot_gamma(gamma_min, gamma_max):

    plt.figure(figsize=(10, 5))
    
    plt.plot(gamma_min[1], gamma_min[0], label='Gamma Min', color='blue')
    
    plt.plot(gamma_max[1], gamma_max[0], label='Gamma Max', color='red')
    
    plt.xlabel('Indice')
    plt.ylabel('Valore')
    plt.title('Gamma Min e Gamma Max')
    plt.legend()
    plt.grid(True)
    plt.show()

def sim_filter(palle, gamma_min, gamma_max):
    num_simulazioni = palle.shape[1] // 3
    palle_postprocessed = pd.DataFrame()
    
    # Interpoliamo gamma_min e gamma_max per avere la stessa lunghezza delle simulazioni in palle
    x_interp = np.linspace(0, 1, len(palle))
    gamma_min_quota_interp = np.interp(x_interp, np.linspace(0, 1, len(gamma_min)), gamma_min.iloc[:, 0])
    gamma_min_velocita_interp = np.interp(x_interp, np.linspace(0, 1, len(gamma_min)), gamma_min.iloc[:, 1])
    gamma_max_quota_interp = np.interp(x_interp, np.linspace(0, 1, len(gamma_max)), gamma_max.iloc[:, 0])
    gamma_max_velocita_interp = np.interp(x_interp, np.linspace(0, 1, len(gamma_max)), gamma_max.iloc[:, 1])

    for i in range(num_simulazioni):
        quota_col = 3 * i
        velocita_col = 3 * i + 1
        estensione_col = 3 * i + 2
        
        quota = palle.iloc[:, quota_col]
        velocita = palle.iloc[:, velocita_col]
        estensione = palle.iloc[:, estensione_col]

        quota_filtrata = []
        velocita_filtrata = []
        estensione_filtrata = []

        for j in range(len(quota)):
            if (quota[j] <= gamma_max_quota_interp[j] and 
                velocita[j] <= gamma_max_velocita_interp[j] and
                quota[j] >= gamma_min_quota_interp[j] and 
                velocita[j] >= gamma_min_velocita_interp[j]):
                
                quota_filtrata.append(quota[j])
                velocita_filtrata.append(velocita[j])
                estensione_filtrata.append(estensione[j])

        simulazione_filtrata = pd.DataFrame({
            f'Quota_{i}': quota_filtrata,
            f'Velocità_{i}': velocita_filtrata,
            f'Estensione_{i}': estensione_filtrata
        })
        
        palle_postprocessed = pd.concat([palle_postprocessed, simulazione_filtrata], axis=1)
    
    return palle_postprocessed

def plot_postprocessed(csv_file):

    postprocessed_df = pd.read_csv(csv_file)
    gamma_min_df, gamma_max_df = pd.read_csv('gamma_min.csv', header=None), pd.read_csv('gamma_max.csv', header=None)
    
    num_simulazioni = postprocessed_df.shape[1] // 3

    plt.figure(figsize=(12, 8))
    
    plt.plot(gamma_min_df[1], gamma_min_df[0], label='Gamma Min', color='blue', linestyle='--')
    plt.plot(gamma_max_df[1], gamma_max_df[0], label='Gamma Max', color='red', linestyle='--')
    
    for i in range(num_simulazioni):
        quota_col = 3 * i
        velocita_col = 3 * i + 1
        
        quota = postprocessed_df.iloc[:, quota_col]
        velocita = postprocessed_df.iloc[:, velocita_col]
        
        plt.plot(velocita, quota, label=f'Simulazione {i + 1}')
    
    plt.xlabel('Velocità')
    plt.ylabel('Quota')
    plt.grid(True)
    plt.show()


palle, gamma_min, gamma_max = load_data()
plot_gamma(gamma_min, gamma_max)
palle_postprocessed = sim_filter(palle, gamma_min, gamma_max)

palle_postprocessed.to_csv('palle_postprocessed.csv', index=False)

plot_postprocessed('palle.csv')
plot_postprocessed('palle_postprocessed.csv')
