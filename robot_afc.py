import numpy as np
import math
import time

from enum import Enum
from sklearn.cluster import DBSCAN
from scipy.optimize import minimize

# Controller parameters
W_sep = 0.2
W_dir = 0.2
W_nav = 1.0
W_u = 4e-1
# W_obs = 0.5
W_col = 10.0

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

        self.gt = self.state

        self.vmax = 1.5
        self.umax = 1.5

        # Drone radius
        self.radius = radius
        self.sensing_radius = sensing_radius
        self.topology = topology
        self.dref = dref
        self.vref = vref
        self.uref = uref
        self.first_time = 0
        
        # Store drone path
        self.path = [np.concatenate([[self.time_stamp], self.state, self.control, [self.mode.value, self.scaling_factor]])]
        self.errors = []
        self.is_collision = False
        self.neighbors = []

    def updateState(self, control:np.array, dt:float):
        '''
        Computes the states of drone after applying control signals
        '''
        # Update
        position = self.state[:3]
        velocity = self.state[3:]
        
        next_velocity = velocity + control*dt

        # Control signal alignment
        norm_vel = np.linalg.norm(next_velocity)
        if norm_vel > self.vmax:
            next_velocity = next_velocity/norm_vel*self.vmax

        next_position = position + velocity*dt

        self.state = np.concatenate([next_position, next_velocity])
        self.control = control
        self.time_stamp = self.time_stamp + dt

        # Store
        if self.gt is None:
            self.gt = self.state
        self.path.append(np.concatenate([[self.time_stamp], self.state, self.control, [self.mode.value, self.scaling_factor]]))

    def setupController(self, dt=0.1):
        # nmpc timestep
        self.timestep = dt

    def computeControlSignal(self, drones, obstacles):
        '''
        Computes control velocity of the copter
        '''
        # state = self.state.copy()
        self.collectNeighbors(drones)
        observed_obstacles = self.observerObstacles(obstacles)

        self.modeChanging(observed_obstacles)
        if self.mode == Mode.FORMATION:
            # Behaviors for formation
            v_m = self.behaviorMigration()
            v_f = self.behaviorFormation(drones)
            # v_o = self.behaviorObstacle(observed_obstacles)
            v_c = self.behaviorCollision(drones)
            vel = W_nav*v_m + W_sep*v_f + W_col*v_c #+ W_obs*v_o
        else:
            leader_idx = self.selectLeader(drones)
            # Behaviors for tailgating
            v_m = self.behaviorMigration()
            v_t = self.behaviorTailgating(drones,leader_idx)
            # v_o = self.behaviorObstacle(observed_obstacles)
            v_c = self.behaviorCollision(drones)
            vel = W_nav*v_m + W_sep*v_t + W_col*v_c #+ W_obs*v_o 

        def cost(u):
            return np.sum((u - vel)**2)

        constraints = []
        alpha = 0.95
        # Obstacles
        rel_obs = self.getRealativeObstacle(obstacles)
        if len(rel_obs) != 0:
            for obs in rel_obs:
                def cbf_constraint(u, obs=obs):
                    h = obs[0]**2 + obs[1]**2 - self.radius**2
                    h_dot = (2.0 * obs[0] * u[0] + 2.0 * obs[1] * u[1])
                    return h_dot + alpha*h
                constraints.append({
                    'type': 'ineq',
                    'fun': cbf_constraint
                })
                
        # # Inter-agent
        # for i in self.neighbors:
        #     def cbf_constraint(u, i=i):
        #         h = (self.state[0] - drones[i].state[0])**2 + \
        #             (self.state[1] - drones[i].state[1])**2 - 4*self.radius**2
        #         h_dot = (2.0 * (self.state[0] - drones[i].state[0]) * u[0] + \
        #                  2.0 * (self.state[1] - drones[i].state[1]) * u[1])
        #         return h_dot + alpha*h
        #     constraints.append({
        #         'type': 'ineq',
        #         'fun': cbf_constraint
        #     })

        bounds = [(-self.vmax, self.vmax),
                  (-self.vmax, self.vmax),
                  (0, 0)]
            
        result = minimize(cost, vel, method='SLSQP',
                          bounds=bounds,
                        constraints=constraints)
        cbf_vel = result.x

        control = (cbf_vel - self.state[3:])/self.timestep

        # Control signal alignment
        norm_control = np.linalg.norm(control)
        if norm_control > self.umax:
            control = control/norm_control*self.umax
        # print(control)
        return control

    def behaviorMigration(self):
        return self.vref*self.uref
    
    def behaviorFormation(self, drones):
        v_f = np.zeros(self.n_control)
        gt = 0
        for i in self.neighbors:
            gt += drones[i].state[:3] - (self.topology[i,:] - self.topology[self.index,:])*self.scaling_factor
            v_f += (drones[i].state[:3]-self.state[:3]) -\
                   (self.topology[i,:] - self.topology[self.index,:])*self.scaling_factor

        self.errors.append(np.linalg.norm(self.state[:3]-gt/len(self.neighbors)))
        return v_f
    
    def behaviorTailgating(self, drones, leader_idx):
        if leader_idx == -1:
            self.errors.append(0.)
            return self.state[3:]
        v_t = drones[leader_idx].state[:3] - self.state[:3] - self.dref*self.uref + drones[leader_idx].state[3:]
        self.errors.append(np.linalg.norm(self.state[:3]-(drones[leader_idx].state[:3]-self.dref*self.uref)))
        return v_t

    def getRealativeObstacle(self, obstacles):
        if obstacles.shape[0] == 0:
            return np.zeros(self.n_control)
        
         # Get obstacles in front of robot in motion direction
        vec = self.state[:2] - obstacles
        obstacles = obstacles[np.where(vec*self.uref[:2]<0),:][0]

        # DBSCAN clustering
        try:
            clusters = DBSCAN(eps = 2*self.radius, min_samples = 3).fit(obstacles)
        except:
            # return np.zeros(self.n_control)
            return []
        label = np.unique(clusters.labels_)
        # vel_obs = np.zeros(self.n_control)

        rel_obs = []
        for i in label:
            xi = obstacles[np.where(clusters.labels_==i),:][0]
            dx = self.state[0]-xi[:,0]
            dy = self.state[1]-xi[:,1]
            r = np.hypot(dx, dy)
            rs = np.min(r)
            if rs <= self.radius:
                self.is_collision = True
            rsidx = np.argmin(r)
            rel_obs.append(np.array([dx[rsidx],dy[rsidx]]))
            # vel_obs += dir*np.exp(-BETA*(rs-self.radius))/(rs-self.radius)
            # vel_obs += dir*(BETA*ROBOT_RADIUS-rs)/((BETA-2)*ROBOT_RADIUS)
        return rel_obs
    
    def behaviorCollision(self, drones):
        vel_col = np.zeros(self.n_control)
        if len(self.neighbors) == 0:
            return vel_col
        for j in self.neighbors:
            pos_rel = drones[j].state[:3] - self.state[:3]
            rs = np.linalg.norm(pos_rel)
            if rs >= self.dref:
                continue
            dir = -pos_rel/rs
            vel_col += (3*self.radius-rs)/self.radius*dir
        vel_col /= len(self.neighbors)
        return vel_col

    def observerObstacles(self, obstacles):
        observed_obstacles = []
        for j in range(obstacles.shape[0]):
            obs = obstacles[j,:]
            if np.linalg.norm(self.state[:2]-obs[:2]) <= self.sensing_radius:
                observed_obstacles.append(obs)
        return np.array(observed_obstacles)

    def selectLeader(self, drones):
        position = self.state[:2]
        positions = []
        for i in self.neighbors:
            positions.append(drones[i].state[:2])
        if positions == []: # no neighbors
            return -1
        positions = np.array(positions)
        vec = (positions[:,0]-position[0])*self.uref[0] + (positions[:,1]-position[1])*self.uref[1]
        vec[np.where(vec<=0)]=np.inf
        if np.all(np.isinf(vec)): # is leader
            return -1
        leader_index = self.neighbors[np.argmin(vec)]
        return leader_index

    def modeChanging(self, obstacles:np.array):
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

    def collectNeighbors(self, drones):
        '''Update the neighbors set'''
        neighbors = []
        for i in range(len(drones)):
            if self.index == i:
                continue
            
            if np.linalg.norm(self.state[:3] - drones[i].state[:3]) < self.sensing_radius:
                neighbors.append(i)
        self.neighbors = neighbors