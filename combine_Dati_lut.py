
import os
import pandas as pd
from tqdm import tqdm
from Dati_lut_post_processing import plot_postprocessed, sim_filter

"""
[0.         0.06666667 0.13333333 0.2        0.26666667 0.33333333
 0.4        0.46666667 0.53333333 0.6        0.66666667 0.73333333
 0.8        0.86666667 0.93333333 1.        ]
"""

if True:
    folder_path = 'Dati_lut/postprocessed'
    csv_files = [file for file in os.listdir(folder_path) if file.endswith('.csv')]

    max_rows = 0
    for file in tqdm(csv_files, desc="CSV loading"):
        file_path = os.path.join(folder_path, file)
        df = pd.read_csv(file_path)
        max_rows = max(max_rows, len(df))

    output_file = 'combined_data_LUT.csv'

    if os.path.exists(output_file):
        os.remove(output_file)

    for idx, file in enumerate(tqdm(csv_files, desc="Building LUT")):
        file_path = os.path.join(folder_path, file)
        df = pd.read_csv(file_path)
        
        if len(df) < max_rows:
            missing_rows = max_rows - len(df)
            padding_df = pd.DataFrame(0, index=range(missing_rows), columns=df.columns)
            df = pd.concat([df, padding_df], ignore_index=True)
        
        if idx == 0:
            df.to_csv(output_file, mode='w', index=False)
        else:
            df.to_csv(output_file, mode='a', index=False, header=False)

    print('Done.')

plot_postprocessed("combined_data_LUT.csv")