from mpl_toolkits import mplot3d
import matplotlib.pyplot as plt
import numpy as np
import json
from config import *
from generate_environment import getCoords

method = 'prc'
scen   = 1
tries  = 0
save_file = f'data/{method}_scen{scen}_tries{tries}.json'

with open(save_file, 'r') as file:
    data = json.load(file)

coords = getCoords(scen)

# Get data
paths = []; errors = []
for i in range(NUM_UAV):
    path = np.array(data[f'{i}']['path'])
    error = np.array(data[f'{i}']['error'])
    paths.append(path)
    errors.append(error)

# Plot number of correlation
fig = plt.figure(figsize=(5,2.5), constrained_layout=True)
ax = fig.add_subplot(111, label='1')
ax2 = fig.add_subplot(111, label='2', frame_on=False)
size = 10
x = np.arange(0,path.shape[0],size)
num_state = 0
for i in range(NUM_UAV):
    num_state += paths[i][:,10]
num_state = num_state[x]

scales = []
for i in range(NUM_UAV):
    path = paths[i]
    scale = path[:,11]
    scale[scale==-1]=0
    scales.append(scale)
scales = np.array(scales).T

ax.bar(path[:,0][x], num_state, label='Tailgating')
ax.bar(path[:,0][x], NUM_UAV-num_state, bottom=num_state, label='Formation')
ax2.fill_between(path[:,0][x], np.min(scales,axis=1)[x], np.max(scales,axis=1)[x], color='k', label='Max/Min', alpha=0.3)
ax2.plot(path[:,0][x], np.mean(scales,axis=1)[x], 'k-', label='Average')
ax.set_xlabel('Time (s)')
ax2.set_ylabel('Scaling factor $\kappa$')
ax.set_ylabel('Number of robots')
ax2.yaxis.tick_right()
ax2.yaxis.set_label_position('right') 
ax2.tick_params(bottom=False, labelbottom=False)
plt.xlim([0, path[-1,0]])
ax.set_ylim([0, NUM_UAV])
ax2.set_ylim(-0.1, 1.1)
ax.legend()
ax2.legend()
plt.savefig(f'results/correlation_scen{scen}.pdf', format='pdf', bbox_inches='tight')

plt.show()