import numpy as np
import time
import json

method = "pfc"  # prc, erc
scen   = 1
tries  = 2
if method == "prc":
    from robot_prc import Drone
elif method == "erc":
    from robot_erc import Drone
elif method == "pfc":
    from robot_pfc import Drone

if scen == 1:
    from config1 import *

if __name__ == "__main__":
    drones = []
    # Initialize Drone
    for i in range(NUM_UAV):
        drone = Drone(i, STARTS[i,:], np.array([0,0,0]),
                      ROBOT_RADIUS, SENSING_RADIUS, 
                      TOPOLOGY, DREF, VREF, UREF)
        if method == 'erc':
            drone.setupController(dt=TIMESTEP)
        else:
            drone.setupController(horizon_length=10, dt=TIMESTEP)
        drones.append(drone)
    
    compute_times = []
    iter = 0
    try:
        print("[INFO] Start")
        run = True
        while run:
            times = []
            for i in range(NUM_UAV):
                # compute velocity using nmpc
                start = time.time()
                control = drones[i].computeControlSignal(drones, OBSTACLES)
                times.append(time.time()-start)
                drones[i].updateState(control, TIMESTEP)

            compute_times.append(times)
            iter += 1
            if iter % 10 == 0:
                print("Iteration {}".format(iter))

            # Collision
            for i in range(NUM_UAV):
                if drones[i].is_collision:
                    run = False
                    print("Collision")
                    break

            # Reach terminal condition
            count = 0
            for i in range(NUM_UAV):
                if drones[i].state[0] > X_GOAL:
                    count += 1
            run = run & (count < NUM_UAV)
    finally:
        compute_times = np.array(compute_times)
        print("Average time: {:.6}s".format(compute_times.mean()))
        print("Max time: {:.6}s".format(compute_times.max()))
        print("Min time: {:.6}s".format(compute_times.min()))

        data = {
            'num_iters': iter
        }
        for i in range(NUM_UAV):
            log = {}
            log['path'] = np.array(drones[i].path).tolist()     # convert to list
            log['error'] = np.array(drones[i].errors).tolist()  # convert to list
            data[i] = log

            data['time'] = compute_times.tolist()

        save_file = f"data/{method}_scen{scen}_tries{tries}.json"
        with open(save_file, 'w') as file:
            json.dump(data, file, indent=4)