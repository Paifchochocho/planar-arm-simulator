import math
import numpy as np
import random
from kinematics import condition, forward_kinematics, inverse_kinematics


L1 = 3
L2 = 2
p = np.zeros((100,2))
count = 0
errors = []
e_mean = 0
e_square = 0
count_1 = 0


for i in range(100):
    x = random.uniform(-5,5)
    y = random.uniform(-5,5)
    p[i,0] = x
    p[i,1] = y
    if (condition(L1, L2, p[i,0], p[i,1])):
        count += 1
        for s in (1, -1):
            count_1 += 1
            theta1, theta2 = inverse_kinematics(L1, L2, p[i,0], p[i,1], s)
            x_new, y_new = forward_kinematics(L1, L2, theta1, theta2)
            e = math.sqrt((p[i,0] - x_new) ** 2 + (p[i,1] - y_new) ** 2)
            errors.append(e)



e_mean = np.mean(errors)
e_square = np.square(errors)
rmse = math.sqrt(np.mean(e_square))

if __name__ == "__main__":
    print("전체 좌표: %d" %(len(p)))
    print("도달 가능: %d" %(count))
    print("도달 불가능: %d" %(len(p) -count))
    print("도달 가능 비율: %.2f%%" %((count / (len(p))) * 100))
    print("평균 오차: %.2e" %(e_mean))
    print("최대 오차: %.2e" %(np.max(errors)))
    print("RMSE: %.2e" %(rmse))
    print("검증 횟수: %d" %(count_1))