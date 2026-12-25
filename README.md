# 2-DOF Planar Arm Simulator

Python을 활용한 2자유도 평면 로봇팔의 기구학 및 궤적 생성 시뮬레이터입니다.

로봇 매니퓰레이터의 제어 원리를 이해하기 위해 순기구학과 역기구학 수식을 직접 유도하고, 이를 바탕으로 관절 공간에서의 궤적 생성 및 시각화를 구현했습니다.

## 1. Simulation

![Simulation](assets/simulation.gif)

| Parameter | Value |
|---|---|
| DOF | 2 |
| Link 1 | 3 |
| Link 2 | 2 |
| Initial Joint Angles | (0°, 90°) |
| Motion Duration | 3 s |
| Trajectory Samples | 151 |
| Interpolation | Cubic Polynomial |

### 조작 방법

- 마우스 좌클릭 : Elbow-down
- 마우스 우클릭 : Elbow-up
- 초록색 원 : 최대 도달 범위
- 빨간색 원 : 최소 도달 범위
- 빨간색 점선 경로 : End-effector 이동 궤적

## 2. Kinematics

### Forward Kinematics

두 관절의 각도를 이용하여 말단의 위치를 계산합니다.

$$
x=L_1\cos\theta_1+L_2\cos(\theta_1+\theta_2)
$$

$$
y=L_1\sin\theta_1+L_2\sin(\theta_1+\theta_2)
$$

### Inverse Kinematics

목표 좌표로부터 각 관절의 각도를 계산합니다.

$$
\cos\theta_2 =
\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2}
$$

$$
\theta_2=\pm\arccos(\cos\theta_2)
$$

$$
A=L_1+L_2\cos\theta_2
$$

$$
B=L_2\sin\theta_2
$$

$$
\theta_1=\operatorname{atan2}(Ay-Bx,Ax+By)
$$

두 번째 관절각의 부호를 이용하여 Elbow-up과 Elbow-down의 두 가지 해를 구현했습니다.

### Workspace

목표 좌표의 도달 가능 여부를 다음 조건으로 판별합니다.

$$
|L_1-L_2|\leq\sqrt{x^2+y^2}\leq L_1+L_2
$$

부동소수점 연산에 따른 경계값 오차를 고려하여 허용 오차와 코사인 값의 범위 보정을 적용했습니다.

## 3. Jacobian & Singularity

관절 각속도와 말단의 선속도 사이의 관계를 자코비안 행렬로 표현했습니다.

$$
\dot{\mathbf{x}}=J(\theta)\dot{\mathbf{\theta}}
$$

$$
J=
\begin{bmatrix}
-L_1\sin\theta_1-L_2\sin(\theta_1+\theta_2) & -L_2\sin(\theta_1+\theta_2) \\
L_1\cos\theta_1+L_2\cos(\theta_1+\theta_2) & L_2\cos(\theta_1+\theta_2)
\end{bmatrix}
$$

$$
\det(J)=L_1L_2\sin\theta_2
$$

행렬식이 0에 가까운 경우를 특이점으로 판별합니다.

| θ₁ | θ₂ | Singularity |
|---|---|---|
| 0° | 0° | True |
| 0° | 90° | False |
| 30° | 60° | False |
| 45° | 180° | True |

## 4. Trajectory Generation

선형 보간과 3차 다항식 보간을 구현하고 관절각, 각속도, 각가속도를 비교했습니다.

### Linear Interpolation

$$
\theta(t)=\theta_0+(\theta_f-\theta_0)\frac{t}{T}
$$

### Cubic Polynomial Interpolation

$$
u=\frac{t}{T}
$$

$$
\theta(t)=\theta_0+(\theta_f-\theta_0)(3u^2-2u^3)
$$

초기 및 최종 각속도가 0이 되도록 경계조건을 설정했습니다.

$$
\dot{\theta}(0)=\dot{\theta}(T)=0
$$

![Trajectory Comparison](results/trajectory_comparison.png)

시뮬레이터에는 출발과 도착 시 각속도가 0이 되는 3차 다항식 보간을 적용했습니다.

## 5. Numerical Validation

무작위로 생성한 100개의 좌표 중 도달 가능한 좌표에 대해 역기구학을 수행하고, 계산된 관절각을 다시 순기구학에 대입하여 위치 오차를 검증했습니다.

각 좌표에 대해 Elbow-up과 Elbow-down을 모두 검증했습니다.

$$
e=\sqrt{(x-x_{FK})^2+(y-y_{FK})^2}
$$

### 검증 결과

| Metric | Result |
|---|---:|
| Random Points | 100 |
| Reachable Points | 79 |
| Unreachable Points | 21 |
| Total Validations | 158 |
| Mean Error | 5.41e-16 |
| Maximum Error | 3.02e-15 |
| RMSE | 7.14e-16 |

위 결과는 무작위 표본을 이용한 1회 실행 결과이며, 실행마다 표본과 결과가 달라질 수 있습니다.

## 6. Project Structure

| File | Description |
|---|---|
| kinematics.py | 순기구학, 역기구학 및 도달 가능 여부 판별 |
| jacobian.py | 자코비안 행렬 계산 및 특이점 판별 |
| trajectory.py | 선형 및 3차 다항식 궤적 생성 |
| plot_trajectory.py | 궤적 비교 그래프 생성 |
| test_kinematics.py | 기구학 수치 오차 검증 |
| simulator.py | 인터랙티브 로봇팔 시뮬레이션 |

## 7. Getting Started

### Development Environment

- Ubuntu 24.04 LTS (WSL2)
- Python 3.12
- NumPy
- Matplotlib

### Installation

```bash
pip install -r requirements.txt
```

### Run Simulation

```bash
python3 simulator.py
```

### Run Validation

```bash
python3 test_kinematics.py
python3 jacobian.py
```

### Plot Trajectories

```bash
python3 plot_trajectory.py
```

## 8. Limitations & Future Work

현재 시뮬레이터는 2차원 평면에서의 기구학 및 관절 공간 보간을 기반으로 동작합니다.

- 관절의 물리적 회전 범위 및 속도 제한 미적용
- 관성, 중력, 마찰 등 동역학적 요소 미반영
- 작업 공간에서의 직선 경로 계획 미구현

향후 동역학 및 피드백 제어를 학습하고 실제 로봇 매니퓰레이터 제어로 확장하는 것을 목표로 합니다.
