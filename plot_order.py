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

fig, ax = plt.subplots(figsize=(5.5,2.5), constrained_layout=True)

for idx in range(len(methods)):
    with open(f'data/{methods[idx]}_scen{scen}_tries0.json', 'rb') as file:
        data = json.load(file)
    headings = []
    time = np.array(data['0']['path'])[1:,0]
    length = time.shape[0]
    for i in range(length):
        heading = 0
        for j in range(NUM_UAV):
            path = np.array(data[f'{j}']['path'])
            heading += path[i+1,4:6]/np.linalg.norm(path[i+1,4:6])
        headings.append(np.linalg.norm(heading)/NUM_UAV)
    ax.plot(time, headings, styles[idx], color=colors[idx], label=methods[idx].upper())

ax.set_xlabel('Time (s)')
ax.set_ylabel('Order $\Phi$')
ax.set_xlim([0, time[-1]])
ax.set_ylim([0.6, 1.1])
ax.legend()
ax.grid(True)

plt.savefig(f'results/order_scen{scen}.pdf', format='pdf', bbox_inches='tight')
plt.show()