"""Pontryagin boundary-value solution and finite-horizon feedback."""
import numpy as np
from scipy.integrate import solve_bvp, solve_ivp

RESISTANCE = .3
WEIGHT = 2.
TIME = np.linspace(0, 10, 1001)


def current(z):
    return np.clip(-(10*z[1]+z[3])/(2*RESISTANCE), -2, 2)


def dynamics(t, z):
    _, v, p, s = z
    u = current(z)
    return np.array([v, u-.5*v-.1*v*v, 0*p, -10*u-p+(.5+.2*v)*s])


def boundary(a, b):
    return np.array([a[0], a[1], b[2]-2000*(b[0]-10), b[3]-2000*b[1]])


def design():
    solution = solve_bvp(dynamics, boundary, TIME, np.zeros((4,len(TIME))),
                         tol=1e-6, max_nodes=50000)
    if not solution.success:
        raise RuntimeError(solution.message)
    nominal = solution.sol

    def riccati(t, flat):
        p = flat.reshape(2, 2)
        a = np.array([[0, 1], [0, -.5-.2*nominal(t)[1]]])
        return (-a.T@p-p@a-4*np.eye(2)+np.outer(p[:,1],p[1])/WEIGHT).ravel()

    gain = solve_ivp(riccati, (10,0), (40*np.eye(2)).ravel(),
                     dense_output=True, rtol=1e-9, atol=1e-10)
    if not gain.success:
        raise RuntimeError(gain.message)
    return nominal, lambda t: gain.sol(t)[2:]/WEIGHT


def replay(controller, start=-1., feedback=True):
    nominal, gain = controller

    def command(t, x):
        z = nominal(t)
        correction = gain(t)@(x-z[:2]) if feedback else 0
        return np.clip(current(z)-correction, -2, 2)

    def plant(t, x):
        v = x[1]
        return [v, command(t,x)-.5*v-.1*v*v]

    result = solve_ivp(plant, (0,10), [start,0], t_eval=TIME,
                       rtol=1e-9, atol=1e-11, max_step=.02)
    if not result.success:
        raise RuntimeError(result.message)
    return np.vstack([result.y, [command(t,x) for t,x in zip(TIME,result.y.T)]])
