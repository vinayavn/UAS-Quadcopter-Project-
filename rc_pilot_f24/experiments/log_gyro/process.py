#!/usr/bin/env python3
# ---
# jupyter:
#   jupytext:
#     cell_metadata_filter: -all
#     custom_cell_magics: kql
#     text_representation:
#       extension: .py
#       format_name: percent
#       format_version: '1.3'
#       jupytext_version: 1.11.2
#   kernelspec:
#     language: python
#     name: python3
# ---

# %%
import numpy as np
import pandas as pd
from matplotlib import pyplot as plt
from scipy.signal import find_peaks_cwt

# %%
df = pd.read_csv('axis_z.csv')
time = (df.iloc[:, 0] - df.iloc[0, 0]) / 1e9
z_value = df.iloc[:, 3]
peak_ids = find_peaks_cwt(z_value, np.arange(50, 100))
peak_time = time[peak_ids]
plt.plot(time, z_value)
plt.plot(peak_time, z_value[peak_ids], 'ro')
plt.show()

# find period
T_z1 = np.mean(np.diff(peak_time))
print("T_z1", T_z1)

# %%
df = pd.read_csv('axis_z2.csv')
time = (df.iloc[:, 0] - df.iloc[0, 0]) / 1e9
z_value = df.iloc[:, 3]
peak_ids = find_peaks_cwt(z_value, np.arange(50, 100))
peak_time = time[peak_ids]
plt.plot(time, z_value)
plt.plot(peak_time, z_value[peak_ids], 'ro')
plt.show()

# find period
T_z = np.mean(np.diff(peak_time))
print("T_z", T_z)

# %%
df = pd.read_csv('axis_x.csv')
time = (df.iloc[:, 0] - df.iloc[0, 0]) / 1e9
z_value = df.iloc[:, 1]
peak_ids = find_peaks_cwt(z_value, np.arange(50, 100))
peak_time = time[peak_ids]
plt.plot(time, z_value)
plt.plot(peak_time, z_value[peak_ids], 'ro')
plt.show()

# find period
T_x = np.mean(np.diff(peak_time))
print("T_x", T_x)

# %%
df = pd.read_csv('axis_y.csv')
time = (df.iloc[:, 0] - df.iloc[0, 0]) / 1e9
z_value = df.iloc[:, 2]
peak_ids = find_peaks_cwt(z_value, np.arange(50, 100))
peak_time = time[peak_ids]
plt.plot(time, z_value)
plt.plot(peak_time, z_value[peak_ids], 'ro')
plt.show()

# find period
T_y = np.mean(np.diff(peak_time))
print("T_y", T_y)

# %%
def calc_inertia(d, T):
    m = 1.13
    L = 2.04
    g = 9.81
    return m * g * d * d / 16 / np.pi / np.pi / L * T * T

print(f"I_x: {calc_inertia(0.33, T_x)}")
print(f"I_y: {calc_inertia(0.33, T_y)}")
print(f"I_z: {calc_inertia(0.32, T_z)}")
print(f"I_z1: {calc_inertia(0.44, T_z1)}")
