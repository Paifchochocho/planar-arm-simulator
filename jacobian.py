import math
import numpy as np

EPS = 1e-12

def jacobian(L1, L2, theta1, theta2):

    s1 = math.sin(math.radians(theta1))
    s12 = math.sin(math.radians(theta1) + math.radians(theta2))
    c1 = math.cos(math.radians(theta1))
    c12 = math.cos(math.radians(theta1) + math.radians(theta2))

    j = np.array([[-L1 * s1 -L2 * s12, -L2 * s12],
                  [L1 * c1 + L2 * c12 , L2 * c12]])
    
    return j

def is_singular(L1, L2, theta1, theta2):
    return math.isclose(np.linalg.det(jacobian(L1, L2, theta1, theta2)), 0 , abs_tol = EPS)
    
if __name__ == "__main__" :
    print(is_singular(3, 2, 0, 0))
    print(is_singular(3, 2, 0, 90))
    print(is_singular(3, 2, 30, 60))
    print(is_singular(3, 2, 45, 180))