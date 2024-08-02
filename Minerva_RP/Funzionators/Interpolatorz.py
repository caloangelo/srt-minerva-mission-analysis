import numpy as np
import csv
from scipy.interpolate import interp2d
import os
import pandas as pd
import matplotlib.pyplot as plt
from scipy.interpolate import griddata

'''Funzione che serve a interpolare i dati dei Cd per una simulazione più precisa. 
la funzione ha 5 input: 
Cd_path= percorso del file csv contenente nella prima colonna l'apertura degli aerofreni (da 0 a 1), nella seconda il numero di Mach, nella terza il relativo Cd
grid= in quanti valori vengono divisi Mach e l'apertura su cui si baserà l'interpolazione (più è alto più è piana la funzione ma dati piu pesanti)
boolean_plot= Se 1 fa vedere i grafici dei dati interpolati altrimenti no
exportation = percorso in cui viene salvato il file con i nuovi dati (nel percorso deve essere presente anche il file stesso)
'''

def cd_interpolation(Cd_path, grid, method_int, boolean_plot, exportation):
    # Carica i dati dal CSV
    df = pd.read_csv(Cd_path, header=None,names=["apertura","mach","cd"] )

    #Creazione di spazi lineari 
    mach_grid = np.linspace(df['mach'].min(),df['mach'].max(),grid)
    apertura_grid = np.linspace(df['apertura'].min(),df['apertura'].max(),grid)
    #Creazione di griglia per interpolazione
    apertura_mesh, mach_mesh = np.meshgrid(apertura_grid,mach_grid)

    cd_interpolated = griddata((df['apertura'], df['mach']), df['cd'], (apertura_mesh, mach_mesh), method=method_int)
    
    #Creazione DataFrame con dati interpolati 
    new_cd = pd.DataFrame({
        'apertura' : apertura_mesh.flatten(),
        'mach' : mach_mesh.flatten(),
        'cd' : cd_interpolated.flatten()
    })
    #Esportazione dei dati interpolati 
    new_cd.to_csv(exportation,index=False)

    if boolean_plot == 1:
        # Creazione del grafico
        fig = plt.figure(figsize=(12, 8))
        ax = fig.add_subplot(111, projection='3d')
        ax.plot_surface(apertura_mesh, mach_mesh, cd_interpolated, cmap='viridis', edgecolor='none')

        ax.set_xlabel('Apertura aerofreni')
        ax.set_ylabel('Numero di Mach')
        ax.set_zlabel('Cd')
        ax.set_title('Interpolazione del Coefficiente di Resistenza Aerodinamica (Cd)')

        plt.show()



filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"


# Cd_file = filepath + "../drag/cd_minerva+aerofreni.csv"
# grid_grade=300
# file_esportato= filepath + '../drag/interpolated_cd.csv'
# bool= 1 
# inte_method= "cubic"

# cd_interpolation(Cd_file,300,inte_method,bool,file_esportato)

def reader_lut(quota,vz,filepath):

    # Verifica se il file esiste
    if not os.path.isfile(filepath):
        raise FileNotFoundError(f"Il file {filepath} non esiste.")
    
    #Lettura del CSV in DataFrame
    df= pd.read_csv(filepath, header= None)

    #Verifica se il DataFrame è vuoto e ci sono stati errori di caricamento 
    if df.empty:
        raise ValueError("FILE CSV CARICATO NON CORRETTAMENTE")

    #Filtro per vedere se le condizioni nello stato sono presenti nella lookup table
    filtered_df = df[(df.iloc[:,0]==quota) & (df.iloc[:,1]==vz)]
    if not filtered_df.empty:
        return filtered_df.iloc[0,2]
    else: 
        return None

