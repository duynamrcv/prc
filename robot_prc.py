import numpy as np
import math

from enum import Enum
from scipy.optimize import minimize, Bounds
from sklearn.cluster import DBSCAN

# Controller parameters
W_sep = 2.0
W_nav = 1.0
W_dir = 1.0
W_u   = 1e-3
W_obs = 5.0
W_col = 5.0

ALPHA = 4
BETA  = 3
LAMDA = 12 # >= 4

class Mode(Enum):
    FORMATION = 0
    TAILGATING = 1

class Drone:
    def __init__(self, index:int, state:np.array, control:np.array,
                 radius, sensing_radius, topology, dref, vref, uref):
        self.index = index
        self.mode = Mode.FORMATION
        self.scaling_factor = 1
        
        # Drone state and control
        self.time_stamp = 0.0
        self.state = state
        self.control = control

        self.n_state = 6
        self.n_control = 3

        # Drone config
        self.radius = radius
        self.sensing_radius = sensing_radius
        self.topology = topology
        self.dref = dref
        self.vref = vref
        self.uref = uref
        self.first_time = 0

        # Drone control bounds
        self.control_max = [ 1.5, 1.5, 0.0]
        self.control_min = [-1.5,-1.5, 0.0]

        self.neighbors = []
        self.is_collision = False
        
        # Store drone path
        self.path = [np.concatenate([[self.time_stamp], self.state, self.control, [self.mode.value, self.scaling_factor]])]
        self.errors = []

    @staticmethod
    def dynamicModel(state, control, dt):
        '''Dynamical model of the robot'''
        position = state[:3]
        velocity = state[3:]

        next_position = position + velocity * dt
        next_velocity = velocity + control * dt

        return np.concatenate([next_position, next_velocity])

    def updateState(self, control: np.array, dt: float):
        self.state = self.dynamicModel(self.state, control, dt)
        self.control = control
        self.time_stamp += dt

        self.path.append(np.concatenate([
            [self.time_stamp], self.state, self.control,
            [self.mode.value, self.scaling_factor]
        ]))

    def setupController(self, horizon_length=20, dt=0.1):
        '''Initialize the controller'''
        self.upper_bound = np.tile(self.control_max, horizon_length)
        self.lower_bound = np.tile(self.control_min, horizon_length)

        self.nmpc_timestep = dt
        self.horizon_length = horizon_length

        self.states_prediction = np.tile(self.state, horizon_length+1)
        self.controls_prediction = np.random.rand(self.n_control * self.horizon_length)
    
    def computeControlSignal(self, drones, obstacles):
        '''Computes control signal'''
        state = self.state.copy()
        self.collectNeighbors(drones)
        observed_obstacles = self.observerObstacles(obstacles)

        self.modeChanging(observed_obstacles)

        if self.mode == Mode.FORMATION:
            traj_ref = self.getTrajectoryFormation(drones)
        else:
            leader_idx = self.selectLeader(drones)
            traj_ref = self.getTrajectoryFollow(leader_idx, drones)
        # self.mode = Mode.TAILGATING
        
        # u0 = np.random.rand(self.control.shape[0]*self.horizon_length)
        u0 = self.controls_prediction
        def cost_fn(u): return self.costFunction(u, state, traj_ref, drones, observed_obstacles)

        bounds = Bounds(self.lower_bound, self.upper_bound)

        res = minimize(cost_fn, u0, method='SLSQP', bounds=bounds, tol=1e-4)
        control = res.x[:3]
        self.states_prediction = self.predictTrajectory(state, res.x)
        self.controls_prediction = res.x

        # For save error
        if traj_ref is None:
            self.errors.append(0.)
        else:
            state = self.dynamicModel(self.state, control, self.nmpc_timestep)
            self.errors.append(np.linalg.norm(state[:3]-traj_ref[6:9]))
            # self.errors.append(np.linalg.norm(self.states_prediction[:3]-traj_ref[:3]))

        return control

    def costFunction(self, u, state, traj_ref, drones, obstacles):
        '''Construct the cost function'''
        traj = self.predictTrajectory(state, u)

        c_u = self.costControl(u)
        
        c_sep = 0
        if traj_ref is not None:
            c_sep = self.costTracking(traj, traj_ref)
        
        c_dir = self.costDirection(traj)
        c_nav = self.costNavigation(traj)
        c_col = self.costInterAgent(traj, drones)
        c_obs = self.costObstacle(traj, obstacles)
        total = c_sep + c_dir + c_nav + c_u + c_col + c_obs

        return total

    def costControl(self, u):
        return W_u*np.sum(u**2)
    
    def costTracking(self, traj, pref):
        cost_tra = 0
        for i in range(self.horizon_length+1):
            pos_rel = traj[self.n_state*i:self.n_state*i+3] - pref[self.n_state*i:self.n_state*i+3]
            cost_tra += np.sum(pos_rel**2)
        return W_sep*cost_tra

    def costDirection(self, traj):
        cost_dir = 0
        for i in range(self.horizon_length):
            vel = traj[self.n_state*i+3:self.n_state*(i+1)]
            norm_vel = np.linalg.norm(vel)
            cost_dir += norm_vel - np.dot(vel, self.uref)
        return W_dir * cost_dir
    
    def costNavigation(self, traj):
        cost_nav = 0
        for i in range(self.horizon_length+1):
            vel = traj[self.n_state*i+3:self.n_state*i+6]
            cost_nav += (np.dot(vel, vel) - self.vref**2)**2
        return W_nav*cost_nav
    
    def costInterAgent(self, traj, drones):
        cost_igt = 0
        for j in self.neighbors:
            for i in range(self.horizon_length+1):
                pos_rel = drones[j].states_prediction[self.n_state*i:self.n_state*i+3] - traj[self.n_state*i:self.n_state*i+3]
                pos_dis = np.linalg.norm(pos_rel)
                if pos_dis < BETA*self.radius:
                    # cost_igt += (BETA*self.radius-pos_dis)/(2*self.radius)
                    cost_igt += 1/(1 + np.exp(ALPHA*(pos_dis - 2*self.radius)))
        return W_col*cost_igt
    
    def costObstacle(self, traj, obstacles):
        cost_obs = 0
        if obstacles.shape[0] == 0:
            return cost_obs
        retraj = traj.reshape(self.horizon_length+1, self.n_state)
        dx = retraj[:,0]-obstacles[:,0,None]
        dy = retraj[:,1]-obstacles[:,1,None]
        r = np.hypot(dx, dy)
        rs = np.min(r,axis=0)
        if rs[0] < self.radius:
            self.is_collision = True
        for i in range(self.horizon_length+1):
            cost_obs += 1/(1 + np.exp(ALPHA*(rs[i] - self.radius)))

        return W_obs*cost_obs
    
    def observerObstacles(self, obstacles):
        observed_obstacles = []
        for j in range(obstacles.shape[0]):
            obs = obstacles[j,:]
            if np.linalg.norm(self.state[:2]-obs[:2]) <= self.sensing_radius:
                observed_obstacles.append(obs)
        return np.array(observed_obstacles)

    def predictTrajectory(self, state, controls):
        '''Computes the states of the system after applying a sequence of control 
        signals u on initial state x0 '''
        trajectory = [state]
        for i in range(self.horizon_length):
            # Update
            control = controls[self.n_control*i:self.n_control*(i+1)]
            state = self.dynamicModel(state, control, self.nmpc_timestep)
            trajectory.append(state)
        return np.array(trajectory).reshape((self.n_state*(self.horizon_length+1)))

    def getTrajectoryFormation(self, drones):
        '''Obtain the formation trajectory based on neighbors - formation'''
        traj_ref = np.zeros(self.n_state * (self.horizon_length+1))
        pos_ref = np.zeros(3)

        for i in self.neighbors:
            desired_offset = (self.topology[i] - self.topology[self.index]) * self.scaling_factor
            pos_ref += drones[i].state[:3] - desired_offset

        pos_ref /= len(self.neighbors)
        vel_ref = self.vref * self.uref
        traj_ref[:self.n_state] = np.concatenate([pos_ref, vel_ref])
        for i in range(self.horizon_length):
            pos_ref += vel_ref * self.nmpc_timestep
            traj_ref[self.n_state*(i+1):self.n_state*(i+2)] = np.concatenate([pos_ref, vel_ref])

        return traj_ref

    def getTrajectoryFollow(self, leader_idx, drones):
        '''Obtain the formation trajectory based on neighbors - tailgating'''
        if leader_idx == -1: # leader
            return None
        leader_prediction = drones[leader_idx].states_prediction
        traj_ref = np.zeros(self.n_state*(self.horizon_length+1))
        for i in range(self.horizon_length+1):
            traj_ref[self.n_state*i:self.n_state*(i+1)] = leader_prediction[self.n_state*i:self.n_state*(i+1)] \
                                                        - np.concatenate([self.dref*self.uref, [0,0,0]])
        return traj_ref
    
    def selectLeader(self, drones):
        '''Choose the leader to follow'''
        position = self.state[:2]
        positions = []
        for i in self.neighbors:
            positions.append(drones[i].state[:2])
        if positions == []: # no neighbors
            return -1
        positions = np.array(positions)
            
        vec = (positions[:,0]-position[0])*self.uref[0] + (positions[:,1]-position[1])*self.uref[1]
        vec[np.where(vec<=0)] = np.inf
        if np.all(np.isinf(vec)): # is leader
            return -1
        leader_index = self.neighbors[np.argmin(vec)]
        return leader_index

    def collectNeighbors(self, drones):
        '''Update the neighbors set'''
        neighbors = []
        for i in range(len(drones)):
            if self.index == i:
                continue
            
            if np.linalg.norm(self.state[:3] - drones[i].state[:3]) < self.sensing_radius:
                neighbors.append(i)
        self.neighbors = neighbors

    def modeChanging(self, obstacles:np.array):
        '''Mode changing based on the environment'''
        # Check obstacles
        if obstacles.shape[0] == 0:
            self.mode = Mode.FORMATION
            self.scaling_factor = 1.0
            return
        
        # Estimate width of environment
        we = self.estimateEnvironmentWidth(obstacles)
        if we is None:
            self.mode = Mode.FORMATION
            self.scaling_factor = 1.0
            return

        # Mode selection
        if we <= LAMDA*self.radius:
            self.mode = Mode.TAILGATING
            self.scaling_factor = -1
        else:
            # Estimate width of formation
            wf = self.estimateFormationWidth()
            scaling_factor = 1.0
            if we - 2*self.radius < wf:
                scaling_factor = (we - 2*self.radius)/wf
            self.mode = Mode.FORMATION
            self.scaling_factor = scaling_factor

    def estimateFormationWidth(self):
        y_left = np.min(self.topology[:,1])
        y_right = np.max(self.topology[:,1])
        return y_right - y_left
    
    def estimateEnvironmentWidth(self, obstacles):
        # Get obstacles in front of robot in motion direction
        vec = self.state[:2] - obstacles
        obstacles = obstacles[np.where(vec*self.uref[:2]<0),:][0]

        # DBSCAN clustering
        try:
            clusters = DBSCAN(eps = 2*self.radius, min_samples = 3).fit(obstacles)
        except:
            return None
        label = np.unique(clusters.labels_)
        if label.shape[0] != 2:
            return None
        
        x = []
        for i in label:
            xi = obstacles[np.where(clusters.labels_==i),:][0]
            # Find the environment's width
            distance = abs( (xi[:,0]-self.state[0])*self.uref[1] +\
                            (xi[:,1]-self.state[1])*self.uref[0])
            index = np.argmin(distance)
            x.append(xi[index,:])
        
        theta = math.atan2(self.uref[1], self.uref[0])
        width = abs((x[0][0]-x[1][0])*np.sin(theta) + (x[0][1]-x[1][1])*np.cos(theta))
        return width