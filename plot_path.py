import matplotlib.pyplot as plt
import numpy as np
import json
from config import *
from generate_environment import getCoords

def getCircle(x,y,r):
    theta = np.linspace( 0 , 2 * np.pi , 150 )   
    a = x + r * np.cos( theta )
    b = y + r * np.sin( theta )
    return a, b

method = 'prc'
scen   = 2
coords = getCoords(scen)

with open(f'data/{method}_scen{scen}_tries0.json', 'rb') as file:
    data = json.load(file)

## Plot
## time_stamp, x, y, z, vx, vy, vz, ax, ay, az, mode, scaling_factor, gx, gy, gz, gvx, gvy, gvz
# Plot motion path
plt.figure(figsize=(5,2.5), constrained_layout=True)
# Plot solid environment
kwargs = {'color': 'k', 'linewidth': 2, 'linestyle': '-'}
for coord in coords:
    coord = np.array(coord)
    plt.plot(coord[:,0], coord[:,1], **kwargs)
plt.plot([], [], label='Obstacles', **kwargs)

# Plot path
for i in range(NUM_UAV):
    path = np.array(data[f'{i}']['path'])
    plt.plot(path[:,1], path[:,2], label='Drone {}'.format(i))

# Plot
n_plot = 5
length = path.shape[0]
for id in range(n_plot+1):
    iter = int(round(length/n_plot)*id)
    if iter >= length:
        iter = length-1

    # Plot robots
    for i in range(NUM_UAV):
        path = np.array(data[f'{i}']['path'])
        a, b = getCircle(path[iter,1], path[iter,2], ROBOT_RADIUS)
        plt.plot(a, b, '-b')

    positions = []
    for i in range(NUM_UAV):
        path = np.array(data[f'{i}']['path'])
        positions.append(path[iter,1:4])

    # Plot current formation
    positions.append(positions[0])
    formation = np.array(positions)
    plt.plot(formation[:,0], formation[:,1], '-k')

plt.xlabel('x (m)')
plt.ylabel('y (m)')
plt.grid(True)
plt.axis('scaled')
plt.legend(loc='upper center', bbox_to_anchor=(0.5,1.4), ncol=3, fancybox=True, shadow=True)
plt.savefig(f'results/path_scen{scen}.pdf', format='pdf', bbox_inches='tight')
plt.show()