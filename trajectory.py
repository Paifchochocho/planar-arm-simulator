import numpy as np


def linear_trajectory(theta_0, theta_f, T, N):

    if T <= 0 or N < 2:
        raise ValueError("T must be positive and N must be at least 2.")

    t = np.linspace(0, T, N)

    theta = theta_0 + ((theta_f - theta_0) * t )/T  
    omega = np.full_like(t,(theta_f - theta_0)/T)
    alpha = np.zeros_like(t)

    return t, theta, omega, alpha

def cubic_trajectory(theta_0, theta_f, T, N):

    if T <= 0 or N < 2:
        raise ValueError("T must be positive and N must be at least 2.")
   
    delta_theta = theta_f - theta_0
    t = np.linspace(0,T,N)
    u = t / T
    
    theta = theta_0 + delta_theta * (3 * u**2 - 2 * u**3)
    omega = 6 * delta_theta * (-t ** 2 + T * t) / (T ** 3)
    alpha = 6 * delta_theta * (T -2 * t) / (T ** 3)

    return t, theta, omega, alpha






if __name__ == "__main__":
    t, theta, omega, alpha = cubic_trajectory(30,90,3,31)
    print(theta)
    print(omega)
    print(alpha)