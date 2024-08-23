import numpy as np
import matplotlib.pyplot as plt
import time
from scipy import interpolate
from tqdm import tqdm
import pandas as pd

start_time = time.time()

# Lettura dei file CSV
lookuptbl = pd.read_csv("combined_data_LUT.csv", header=None)
traiettoria_nom = pd.read_csv("traiettoria_nom.csv", header=None)

print("lookuptable shape:", lookuptbl.shape)
print("traiettoria_nom shape:", traiettoria_nom.shape)

print(lookuptbl)

x = lookuptbl.copy()
print(x)

h_target = traiettoria_nom[-1, 0]
print(h_target)

# Calcolo hmin e hmax
hmin = np.min(x[0, ::4])
hmax = np.max(x[0, 3::4])

# Calcolo v_min e v_max
v_min = 0
v_max = np.max(lookuptbl[0, 1::4])

# Creazione degli span per h e v
h_span = np.linspace(hmin, hmax, 2000)
passo = h_span[1] - h_span[0]
v_span = np.linspace(v_min, v_max, 600)
passo_vel = v_span[1] - v_span[0]

x_ott = []

print("Initiating LUT post processing...")
for h in tqdm(h_span, desc="Spanning h"):
    print(f"Processing h: {h}")
    x_int = []
    
    for m in range(0, lookuptbl.shape[1], 4):
        indice = np.where((x[:, m] > (h - passo/2)) & (x[:, m] < (h + passo/2)))[0]
        for j in indice:
            x_int.append(x[j, m:m+4])
    
    x_int = np.array(x_int)
    
    if x_int.size == 0:
        continue
    
    v_min_int = np.min(x_int[:, 1])
    v_max_int = np.max(x_int[:, 1])
    
    for v in v_span:
        if v_min_int < v < v_max_int:
            indice_vel = np.where((x_int[:, 1] > (v - passo_vel/2)) & (x_int[:, 1] < (v + passo_vel/2)))[0]
            x_int2 = x_int[indice_vel]
            
            if x_int2.size == 0:
                continue
            
            h_controllo = np.abs(h_target - x_int2[:, 3])
            h_controllo_min = np.min(h_controllo)
            indice_ott = np.where(h_controllo == h_controllo_min)[0][0]
            
            x_ott.append([h, v, x_int2[indice_ott, 2], x_int2[indice_ott, 3]])

x_ott = np.array(x_ott)

# Salvataggio del risultato
np.savetxt('lookuptable_finale.csv', x_ott, delimiter=',')

end_time = time.time()
print(f"Execution time: {end_time - start_time} seconds")

# Plotting
plt.figure()
for i in range(0, lookuptbl.shape[1], 4):
    plt.plot(lookuptbl[:, i+1], lookuptbl[:, i])
plt.show()