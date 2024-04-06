
from rocketpy import EnvironmentAnalysis
from datetime import datetime
import matplotlib.pyplot as plt
import numpy as np

from Minerva_nominal import env 

# Capire come scaricare e usare i dati da:
# https://cds.climate.copernicus.eu/cdsapp#!/dataset/reanalysis-era5-single-levels?tab=form
# https://cds.climate.copernicus.eu/cdsapp#!/dataset/reanalysis-era5-pressure-levels?tab=overview
# rispettivamente per surface_data_file e pressure_data_file
# poi rimettere i plot commentati sotto

# env_analysis = EnvironmentAnalysis(
#     start_date=env.date,  # (Year, Month, Day)
#     end_date=datetime(2021, 6, 30),  # (Year, Month, Day)
#     start_hour=6,
#     end_hour=18,
#     latitude=env.latitude,
#     longitude=env.longitude,
#     surface_data_file="../../../data/weather/spaceport_america_single_level_reanalysis_2002_2021.nc",
#     pressure_level_data_file="../../../data/weather/spaceport_america_pressure_levels_reanalysis_2002_2021.nc",
#     timezone="Europe/London",
#     unit_system="SI",
# )

env_analysis = env

# env_analysis.prints.all()
# env_analysis.plots.average_surface_temperature_evolution()
# env_analysis.plots.average_surface10m_wind_speed_evolution()
# env_analysis.plots.average_surface100m_wind_speed_evolution()
# env_analysis.plots.animate_wind_gust_distribution()
# env_analysis.plots.wind_gust_distribution_grid()
# env_analysis.plots.wind_gust_distribution()

# Wind roses
#env_analysis.plots.animate_average_wind_rose(filename="wind_rose.gif")
env_analysis.plots.average_wind_rose_grid()
#

# env_analysis.plots.animate_wind_speed_profile()
# env_analysis.plots.wind_speed_profile_grid()
# env_analysis.plots.average_wind_speed_profile()
# env_analysis.plots.average_pressure_profile()
