import os
import pandas as pd
import numpy as np

for run_id, wind in [(7, 5.0), (8, 10.0), (9, 15.0)]:
    path = f'output/run_{run_id}'
    df_own = pd.read_csv(os.path.join(path, 'Own.csv')).sort_values('t')
    df_t4 = pd.read_csv(os.path.join(path, 'Other4.csv')).sort_values('t')
    
    df_own = df_own[df_own['t'] > 0].reset_index(drop=True)
    df_t4 = df_t4[df_t4['t'] > 0].reset_index(drop=True)
    
    # Align strictly by time 't'
    merged = pd.merge_asof(df_t4, df_own, on='t', suffixes=('_t4', '_own'), direction='nearest')
    merged['dist'] = np.hypot(merged['x_true_own'] - merged['x_true_t4'],
                              merged['y_true_own'] - merged['y_true_t4'])
    
    row = merged.loc[merged['dist'].idxmin()]
    print(f"Run {run_id} ({wind} m/s): CPA = {row['dist']:.2f} m at t = {row['t']:.1f} s | "
          f"Own(x={row['x_true_own']:.1f}, y={row['y_true_own']:.1f}) | "
          f"T4(x={row['x_true_t4']:.1f}, y={row['y_true_t4']:.1f}) | "
          f"dy = {row['y_true_own'] - row['y_true_t4']:.2f} m")