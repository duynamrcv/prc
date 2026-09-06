import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import minimize, Bounds

init = np.array([0,0])
goal = np.array([10,10])

obss = [[5,5.1,0.5],
        [8, 7, 0.8]]   # x,y,r
dt = 0.1

pose = init
path = [pose]

def compute_control_signal(pose, goal, obss):
    vel = goal - pose

    def cost(u):
        return np.sum((u - vel)**2)
    
    alpha = 0.96
    
    constraints = []
    for obs in obss:
        def cbf_constraint(u, obs=obs):
            h = (pose[0] - obs[0])**2 + (pose[1] - obs[1])**2 - obs[2]**2
            h_dot = (2.0 * (pose[0] - obs[0]) * u[0] + 2.0 * (pose[1] - obs[1]) * u[1])
            return h_dot + alpha * h
        constraints.append({
            "type": "ineq",
            "fun": cbf_constraint
        })

    bounds = [(-1, 1), (-1, 1)]
    result = minimize(cost, vel, method="SLSQP", 
                        bounds=bounds,
                        constraints=constraints)
    cbf_vel = result.x
    return cbf_vel

iter = 0
while(np.linalg.norm(goal-pose) > 0.1 and iter < 200):
    vel = compute_control_signal(pose, goal, obss)

    pose = pose + vel*dt
    path.append(pose)
    iter = iter + 1
    print(iter)

path = np.array(path)
def getCircle(x,y,r):
    theta = np.linspace( 0 , 2 * np.pi , 50 )   
    a = x + r * np.cos( theta )
    b = y + r * np.sin( theta )
    return a, b

plt.figure(figsize=(6,6), constrained_layout=True)
plt.scatter(init[0], init[1], s=50)
plt.scatter(goal[0], goal[1], s=50)
for obs in obss:
    a,b = getCircle(obs[0], obs[1], obs[2])
    plt.plot(a,b,'-k')
plt.plot(path[:,0], path[:,1])
plt.show()