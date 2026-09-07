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
    errors = []
    for i in range(NUM_UAV):
        error = data[f'{i}']['error']
        errors.append(error)

    errors = np.array(errors)
    time = np.array(data[f'{i}']['path'])[1:,0]
    ax.fill_between(time, np.min(errors,axis=0), np.max(errors,axis=0),
                    color=colors[idx], label=f'{methods[idx].upper()} - Max/Min', alpha=0.3)
    ax.plot(time, np.mean(errors,axis=0), styles[idx], color=colors[idx],
            label=f'{methods[idx].upper()} - Average')

ax.set_xlabel('Time (s)')
ax.set_ylabel('Formation error')
ax.set_xlim([0, time[-1]])
handles, labels = ax.get_legend_handles_labels()

ncol = 2
order = [0, 2, 4, 1, 3, 5]

ax.legend([handles[i] for i in order],
          [labels[i] for i in order],
          ncol=ncol, fancybox=True
)
ax.grid(True)

plt.savefig(f'results/error_scen{scen}.pdf', format='pdf', bbox_inches='tight')
plt.show()