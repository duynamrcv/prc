import json
import glob
import numpy as np
from config import *

scen = 1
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
    order = 0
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
        order += np.mean(headings)
    print(f'\t{methods[idx]}: {order/len(files):4f}')
print('-----')

# Mean speed
print('Mean speed:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    speed = 0
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        speeds = []
        for i in range(NUM_UAV):
            path = np.array(data[f'{i}']['path'])
            speeds.append(np.linalg.norm(path[:,4:7], axis=1))
        speeds = np.array(speeds).T
        speed += np.mean(speeds)
    print(f'\t{methods[idx]}: {speed/len(files):4f}')
print('-----')

# Mean formation error
print('Mean error:')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    er = 0
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        errors = []
        for i in range(NUM_UAV):
            error = data[f'{i}']['error']
            errors.append(error)
    
        errors = np.array(errors)
        er += np.mean(errors)
    print(f'\t{methods[idx]}: {er/len(files):4f}')
print('-----')

# Accaleration cost
print('Acceleration cost')
for idx in range(len(methods)):
    files = glob.glob(f'data/{methods[idx]}_scen{scen}_tries*.json')
    acc = 0
    for f in files:
        with open(f, 'rb') as file:
            data = json.load(file)
        control = []
        for i in range(NUM_UAV):
            path = np.array(data[f'{i}']['path'])
            control.append(np.linalg.norm(path[:,7:10]**2, axis=1))
        control = np.array(control).T
        acc += np.mean(control)
    print(f'\t{methods[idx]}: {acc/len(files):4f}')
print('-----')