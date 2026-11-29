import json
import glob
import numpy as np
from config import *

scen = 2
methods = ['afc', 'pfc', 'prc']
OBSTACLES = np.load(f'data/environment{scen}.npy')

## Load comparison files
def observerObstacles(state):
    observed_obstacles = []
    for j in range(OBSTACLES.shape[0]):
        obs = OBSTACLES[j,:]
        if np.linalg.norm(state[:2]-obs[:2]) <= SENSING_RADIUS:
            observed_obstacles.append(obs)
    return np.array(observed_obstacles)

# Data to print: Success rate, mean order, mean speed, Mean formation error, accaleration cost

# Success rate
print('Success rate:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    nums = 0
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        
        path = np.array(data['0']['path'])
        if path.shape[0] > 300: # 30 s
            nums += 1
    print(f'\t{methods[idx]}: {nums}/{len(files)}')
print('-----')

    # f = f'data/{methods[idx]}_scen{scen}_tries0.json'
# Mean order
print('Mean order:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    order = []
    for f in files:
        with open(f, 'rb') as file:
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
        order.append(np.mean(headings))
    print(f'\t{methods[idx]}: {np.mean(order):.4f} - {np.std(order):.4f}')
print('-----')

# Mean speed
print('Mean speed:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    speed = []
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        speeds = []
        for i in range(NUM_UAV):
            path = np.array(data[f'{i}']['path'])
            speeds.append(np.linalg.norm(path[:,4:7], axis=1))
        speeds = np.array(speeds).T
        speed.append(np.mean(speeds))
    print(f'\t{methods[idx]}: {np.mean(speed):.4f} - {np.std(speed):.4f}')
print('-----')

# Mean formation error
print('Mean error:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    er = []
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        errors = []
        for i in range(NUM_UAV):
            error = data[f'{i}']['error']
            errors.append(error)
    
        errors = np.array(errors)
        er.append(np.mean(errors))
    print(f'\t{methods[idx]}: {np.mean(er):.4f} - {np.std(er):.4f}')
print('-----')

# Energy consumption
print('Energy consumption')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    acc = []
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        control = []
        num_iters = data['num_iters']
        for i in range(NUM_UAV):
            path = np.array(data[f'{i}']['path'])
            u = path[:, 7:10]
            control.append(np.sum(u**2, axis=1))
            
        control = np.array(control)
        acc.append(np.sum(control)*TIMESTEP/num_iters)
    print(f'\t{methods[idx]}: {np.mean(acc):.4f} - {np.std(acc):.4f}')
print('-----')

# Completion time
print('Completion time')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    times = []
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        time_ = data['num_iters']*TIMESTEP
        if time_ > 30:
            times.append(time_)
            
    print(f'\t{methods[idx]}: {np.mean(times):.4f} - {np.std(times):.4f}')
print('-----')
