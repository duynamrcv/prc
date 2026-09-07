from mpl_toolkits import mplot3d
import matplotlib.pyplot as plt
import numpy as np
import json
from config import * 

## Load comparison files
scen    = 1
methods = ['afc', 'pfc', 'prc']
colors  = ['#1f77b4', '#2ca02c', '#d62728']
styles  = ['-', '--', '-.']

fig, ax = plt.subplots(figsize=(5,2.5), constrained_layout=True)

for idx in range(len(methods)):
    with open(f'data/{methods[idx]}_scen{scen}_tries0.json', 'rb') as file:
        data = json.load(file)
    speeds = []
    for i in range(NUM_UAV):
        path = np.array(data[f'{i}']['path'])
        speeds.append(np.linalg.norm(path[:,4:7], axis=1))
    speeds = np.array(speeds).T
    ax.fill_between(path[:,0], np.min(speeds,axis=1), np.max(speeds,axis=1), 
                     color=colors[idx], alpha=0.3,
                     label='{} - Max/Min'.format(methods[idx].upper()))
    ax.plot(path[:,0], np.mean(speeds,axis=1), styles[idx], color=colors[idx],
             label='{} - Average'.format(methods[idx].upper()))

ax.set_xlabel('Time (s)')
ax.set_ylabel('Speed (m/s)')
ax.set_xlim([0, path[-1,0]])
handles, labels = ax.get_legend_handles_labels()
ncol = 2
order = [0, 2, 4, 1, 3, 5]

ax.legend([handles[i] for i in order],
          [labels[i] for i in order],
          ncol=ncol, fancybox=True
)
ax.grid(True)

plt.savefig(f'results/velocity_scen{scen}.pdf', format='pdf', bbox_inches='tight')
plt.show()