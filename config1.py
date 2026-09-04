import numpy as np

# Robot parameters
TIMESTEP        = 0.1
ROBOT_RADIUS    = 0.2
SENSING_RADIUS  = 3.0

# Topology and environment setup
TOPOLOGY = np.array([[np.sin(2*np.pi/5*0), np.cos(2*np.pi/5*0), 0.0],
                     [np.sin(2*np.pi/5*1), np.cos(2*np.pi/5*1), 0.0],
                     [np.sin(2*np.pi/5*2), np.cos(2*np.pi/5*2), 0.0],
                     [np.sin(2*np.pi/5*3), np.cos(2*np.pi/5*3), 0.0],
                     [np.sin(2*np.pi/5*4), np.cos(2*np.pi/5*4), 0.0]])*1.2

noise = np.concatenate([0.5*np.random.rand(5,2), np.zeros((5,4))], axis=1)
STARTS = np.array([
    [-8., 5., 5., 0, 0, 0],
    [-8., 3., 5., 0, 0, 0],
    [-8., 1., 5., 0, 0, 0],
    [-8., 0., 5., 0, 0, 0],
    [-8., 2., 5., 0, 0, 0],
]) + noise

X_GOAL    = 25.
OBSTACLES = np.load("data/environment1.npy")
NUM_UAV   = TOPOLOGY.shape[0]

VREF = 1.0
UREF = np.array([1,0,0])
DREF = 3*ROBOT_RADIUS
