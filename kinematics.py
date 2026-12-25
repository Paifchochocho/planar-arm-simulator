#기구학 계산
import math

EPS = 1e-12

#순기구학 계산(FK)
def forward_kinematics(L1, L2, theta1, theta2):

    x = L1 * math.cos(math.radians(theta1)) + L2 * math.cos(math.radians(theta1) + math.radians(theta2))
    y = L1 * math.sin(math.radians(theta1)) + L2 * math.sin(math.radians(theta1) + math.radians(theta2))

    return x,y

#도달 가능 조건
def condition(L1, L2, x, y):
    r = math.hypot(x, y)
    return abs(L1 - L2) - EPS <= r <= L1 + L2 + EPS


#역기구학 계산(IK)
def inverse_kinematics(L1, L2, x, y, s) :
   
    if (L1 <= 0 or L2 <= 0 or not condition(L1, L2, x, y) or s not in (1, -1)) :
        return None

    cos_theta2 = ((x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2))
    cos_theta2 = max(-1,min(1,cos_theta2))
    theta2 = s * math.acos(cos_theta2)
    A = L1 + L2 * cos_theta2
    B = L2 * math.sin(theta2)

    if (not math.isclose(A**2 + B**2, 0, abs_tol = EPS)):
        theta1 = math.atan2(A * y - B * x, A * x + B * y)
    else : 
        theta1 = 0
    return math.degrees(theta1), math.degrees(theta2)

if __name__ == "__main__" :
    print(inverse_kinematics(3, 2, 3, 2, 2))
    print(inverse_kinematics(3, 3, 0, 0, 1))
    print(inverse_kinematics(0.3, 0.2, 0.5, 0, 1))
    print(inverse_kinematics(3, 2, 3, 2, 1))
    print(inverse_kinematics(3, 2, 3, 2, -1))
