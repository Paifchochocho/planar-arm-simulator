import math
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from kinematics import forward_kinematics, inverse_kinematics, condition
from trajectory import linear_trajectory, cubic_trajectory

#초기 변수 선언
L1 = 3 
L2 = 2

current_theta1 = 0 #첫번째 관절 초기 각도
current_theta2 = 90 #두번째 관절 초기 각도

theta_t1 = None  # 첫 번째 관절의 시간별 각도 배열
theta_t2 = None  # 두 번째 관절의 시간별 각도 배열

path_x = []
path_y = []

T = 3
N = 151

is_moving = False
ani = None

fig, ax = plt.subplots()

#타겟과 인포설정
line, = ax.plot(
    [],
    [],
    marker='o',
    linewidth=5,
    markersize=10
)

path_line, = ax.plot(
    [], [],
    color='red',
    linestyle='--',
    linewidth=1.5
)

target = ax.scatter([], [], color='blue', marker='x', s=150, zorder=5)
info = ax.text(
                0.05, 0.96,
                "",
                transform=ax.transAxes,
                va='top',
                fontsize=12
)


#온클릭 구현
def on_click(event):
    global theta_t1, theta_t2, is_moving, ani

    if is_moving:
        return

    x_click = event.xdata
    y_click = event.ydata

    if event.inaxes is None:
        return

    if not condition(L1, L2, x_click, y_click):
        print("도달 불가능 (%.2f, %.2f)" % (x_click, y_click))
    else:
        print("도달 가능 (%.2f, %.2f)" % (x_click, y_click))

        s = event.button
                
        if s == 3:
            s = -1
            mode = "Elbow-up" 
        elif s != 1:
            return
        else:
            mode = "Elbow-down"
        
        theta1, theta2 = inverse_kinematics(L1, L2, x_click, y_click, s)

        x2 , y2 = forward_kinematics(L1, L2, theta1, theta2)

        error = math.sqrt((x_click - x2) ** 2 + (y_click - y2) ** 2)
        target.set_offsets([x_click, y_click])

        message = (
            f"Theta 1 = {theta1:.2f}°\n"
            f"Theta 2 = {theta2:.2f}°\n"
            f"Target = ({x_click:.2f}, {y_click:.2f})\n"
            f"Actual = ({x2:.2f}, {y2:.2f})\n"
            f"Error = ({error:.2e})\n"
            f"Mode = {mode}"
        )
        info.set_text(message)

        t1, theta_t1, omega_t1, alpha_t1 = cubic_trajectory(current_theta1, theta1, T, N)
        t2, theta_t2, omega_t2, alpha_t2 = cubic_trajectory(current_theta2, theta2, T, N)

        path_x.clear()
        path_y.clear()
        path_line.set_data([], [])

        is_moving = True

        ani = FuncAnimation(
            fig,
            update,
            frames=N,
            interval=T * 1000 / (N - 1),
            repeat=False
        )

        fig.canvas.draw_idle()

def update(frame):
    global current_theta1, current_theta2, is_moving

    theta_i1 = theta_t1[frame]
    theta_i2 = theta_t2[frame]

    x1 = L1 * math.cos(math.radians(theta_i1))
    y1 = L1 * math.sin(math.radians(theta_i1))

    x2, y2 = forward_kinematics(
        L1, L2, theta_i1, theta_i2
    )

    path_x.append(x2)
    path_y.append(y2)
    path_line.set_data(path_x, path_y)

    line.set_data([0, x1, x2], [0, y1, y2])

    if frame == N - 1:
        current_theta1 = theta_i1
        current_theta2 = theta_i2
        is_moving = False

#좌표평면 설정
ax.set_xlim(-6,6)
ax.set_ylim(-6,6)
ax.set_aspect('equal')
ax.grid(True)

 #도달 가능 시각적 범위 표시
circle1 = plt.Circle((0,0), L1 + L2, color='green', alpha=0.7, fill=False, linestyle='--')
circle2 = plt.Circle((0,0), abs(L1 - L2), color='red', alpha=0.7, fill=False, linestyle='--')
plt.gca().add_patch(circle1)
plt.gca().add_patch(circle2)

fig.canvas.mpl_connect('button_press_event', on_click)
plt.show()