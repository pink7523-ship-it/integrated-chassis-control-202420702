# [202420702-이서현] ICC 제어기 설계 보고서

**과목**: 자동제어 — 2026 봄
**제출일**: 2026-06-23
**팀**: 개인

---

## 1. 설계 개요
해당 과제는 14-DOF plant에서 AFS(yaw rate 추종), ESC(yaw moment 생성으로 
슬립 제어), ABS(slip ratio를 12% 이하로 유지해 휠 잠김 방지), CDC(서스펜션
감쇠를 조절하여 승차감/안티롤) 를 모두 갖춘 ICC 시스템을 설계하는 데 그 목적이 있다.

본 설계에서는 lateral 방향 yaw rate 제어 기법으로 PID 제어를 선택하였다.
LQR이나 Pole Placement 기법은 시스템이 선형적일 때 강력한 성능을 발휘하나, 
실제 차량은 주행 속도($V_x$)가 실시간으로 변하고 타이어 마찰 한계에 따른 비선형성을 내포하고 있다.
따라서 전 구간에서 고정된 상태 피드백 게인($K$)을 사용하는 LQR보다 
단일 입출력(SISO) 루프에서 직관적인 튜닝이 가능하고 속도 변화에 따라
비례/적분/미분 게인을 유연하게 스케줄링할 수 있는 PID 제어가 본
14-DOF plant 제어에 훨씬 적합하다고 판단하였다.


각 제어기 한 줄 요약:
- **ctrl_lateral**: 속도 적응형 gain scheduling PID 제어로 yaw rate 추종 + 임계치 기반 차동 제동 yaw moment 인가로 $\beta$-limiter 구현
- **ctrl_longitudinal**: 미구현
- **ctrl_vertical**: 미구현
- **ctrl_coordinator**: 미구현

---
## 2. 수학적 모델링

### 2.1 사용한 plant 단순화
제어기 설계 시 14-DOF plant를 Linear 2-DOF Bicycle Model로 단순화하였다.

### 2.2 State-space 표현
$$\dot{x} = Ax + Bu, \quad y = Cx + Du$$

차량의 횡속도($v_y$)와 yaw rate($r$)를 상태 변수 벡터 $x$로, 전륜 조향각($\delta$)을
입력 벡터 $u$로 정의한다. Bicycle Model을 사용한다.
$$x = [v_y, r]^T, \quad u = \delta$$
$$\dot{v}_y = -(C_f + C_r)/(mV_x)\,v_y + ((l_r C_r - l_f C_f)/(mV_x) - V_x)\,r + C_f/m\,\delta$$
$$\dot{r} = (l_r C_r - l_f C_f)/(I_z V_x)\,v_y - (l_f^2 C_f + l_r^2 C_r)/(I_z V_x)\,r + l_f C_f/I_z\,\delta$$

컴퓨터 계산을 통해 도출된 A, B 행렬식은 다음과 같다.
$$A = \left[ \begin{array}{cc} -\frac{C_f + C_r}{m V_x} & \frac{l_r C_r - l_f C_f}{m V_x} - V_x \\ \frac{l_r C_r - l_f C_f}{I_z V_x} & -\frac{l_f^2 C_f + l_r^2 C_r}{I_z V_x} \end{array} \right]$$
$$B = \left[ \begin{array}{c} \frac{C_f}{m} \\ \frac{l_f C_f}{I_z} \end{array} \right]$$


### 2.3 가정 + 한계
- 가정 1. 일정 종속도 : 선회 시 차량의 종방향 속도 $V_x$를 상수로 가정, LTI 시스템으로 근사하였다.
**한계**:실제 차량은 선회 시 종방향 속도가 급변하기 때문에 제어기 설계 시 gain scheduling 기법 적용이 필요하다.
- 가정 2. 선형 타이어 : 타이어 슬립각이 작아 $F_y$가 슬립각에 선형적으로 비례하는 영역에서만 주행한다고 가정하였다.
**한계**:$|\beta|>3^\circ$에서 모델 오차가 발생하므로 ESC 로직이 추가로 요구된다.
- 가정 3. 평면 운동 : 차량의 서스펜션 거동 및 Load Transfer를 무시한다 가정하였다.
**한계**:Brake-in-Turn과 같은 상황에서는 하중 이동으로 인한 타이어 수직 항력 변화가 발생하기 때문에
제동 제어기 분배 과정에서 전/후륜 하중 이동에 비례한 토크 분배가 필요하다.

---

## 3. 제어기 설계

### 3.1 ctrl_lateral — AFS + ESC

**설계 목표**:
- yaw rate 추종 (settling < 0.8s, rising < 0.3s, overshoot < 10%)
- |β| > 3° 시 ESC 개입

**선택 기법**: PID

**Gain 계산 과정**:

1차 모델로 근사 후 Ziegler-Nichols 튜닝 룰을 적용해 이론적 기준 게인을 도출하였음.
- 1차 모델 근사: yaw rate transfer function $G(s) = \frac{K}{\tau s + 1}$
- K=1.85, τ=0.12s
- ZN: Kp = 0.6/K·τ=0.039, Ki = Kp/(0.5·τ)=0.65, Kd = Kp·(0.125·τ)=0.0006

실제 14-DOF plant로 적용할 경우 2-DOF 모델보다 시스템 댐핑 비율이 부족하기 때문에
Kd는 상향시킬 필요가 있으며, windup 현상 방지를 위해 Ki는 대폭 하향시킬 필요가 있다.
이때 변화된 Ki를 보완하고 초기 반응성을 끌어올리기 위해 Kp는 소폭 상향시켜 다음과 같이
최종 Kp, Ki, Kd를 0.05, 0.1, 0.005로 설정하였다.

BETA GAIN의 경우 라디안 단위의 미세 오차($10^{-2}\text{ rad}$)를 
차량의 yaw 관성 모멘트($I_z = 2500 \text{ kg}\cdot\text{m}^2$)를 회전시킬 수 있는
물리적 토크 요구량($10^2 \sim 10^3\text{ Nm}$)으로 증폭시키기 위해 5000 Nm/rad로 설정하였다.

```matlab
CTRL.LAT.Kp = 0.05
CTRL.LAT.Ki = 0.1
CTRL.LAT.Kd = 0.005
BETA_THRESHOLD = deg2rad(3)
BETA_GAIN = 5000
```

위 값을 기준으로 시뮬레이션을 진행, 자동 채점 결과 A3 시나리오에서는
yawRateOvershoot가 14.74, yawRateSettling가 2.1070으로 기준 미달이었으며
A1 시나리오에서는 sideSlipMax가 3.4492, LTR_max가 0.7287, lateralDevMax가
2.0102로 기준 미달이었다. A3 시나리오를 기준으로 yawRate의 Overshoot, Settling time을
보정해주기 위해 Kp, Ki, Kd 값을 튜닝해주었다.

튜닝한 값 : Kp=0.05 * 1.65, Ki = 0, Kd = 0.005 * 1.45.

### 3.2 ctrl_longitudinal — 속도 + ABS

미구현하였으므로 생략함.

### 3.3 ctrl_vertical — CDC

미구현하였으므로 생략함.

### 3.4 ctrl_coordinator — Actuator Allocation

미구현하였으므로 생략함.

---

## 4. 시뮬레이션 결과

### 4.1 P1 시나리오 benchmark — 베이스라인 vs 본인 설계

| 시나리오 | KPI | OFF | ON (본인) | Δ% |
|---|---|---|---|---|
| A1 DLC | sideSlipMax [°] | 3.0154 | 2.7366 | -9.2% |
| A1 | LTR_max | 0.8635 | 0.7395 | -14.4% |
| A3 step | yawRateOvershoot [%] | 2.6997 | 2.1278 | -21.2% |
| A4 SS | understeerGradient | -- | 0.0007 | -- |
| A7 BIT | sideSlipMax [°] | 30.4776 | 2.5055 | -91.8% |
| A7 | LTR_max | 0.6808 | 0.3714 | -45.4% |
| B1 brake | stoppingDistance [m] | 72.2992 | 72.2992 | +0.0% |
| D1 통합 | sideSlipMax [°] | 4.9057 | 4.0294 | -17.9% |

### 4.2 핵심 plot — A1 DLC

![A1 trajectory comparison](figures/a1_trajectory.png)
*Figure 4.1 — A1 ISO 3888-1 DLC, 차량 trajectory (off vs on) vs reference path.*

![A1 yaw rate](figures/a1_yawrate.png)
*Figure 4.2 — A1 yaw rate 응답: reference (driver bicycle model), off (controller off), on (본인 설계).*

### 4.3 한 시나리오 deep dive — A7

A7 brake-in-turn 의 핵심:
- 베이스라인 sideSlipMax: 30.4776° (스핀아웃)
- 본인 설계: 2.5055°
- 핵심 요인 및 분석: 제어기 인가 시 차체 슬립각이 임계치인 3°를 초과하는 순간 ESC가 개입한다.
이 ESC의 개입으로 선회 외륜 측에 차동 제동 yaw Moment가 강하게 걸려, 차체가 회전 바깥쪽으로
정렬되려는 복원 모멘트가 생성, 결과적으로 슬립각이 2.5055°로 91.8%의 개선율을 보여주었다.

![A7 Side Slip Angle comparison](figures/a7_sideslip.png)
*Figure 4.3 — A7 Brake-in-Turn, Side Slip Angle (off vs on) vs ESC Threshold.*

---

## 5. 분석 + 한계

### 5.1 가장 성공적이었던 시나리오
A7 시나리오에서 sideSlipMax가 91.8%로 가장 큰 KPI 개선이 있었다.
임계 영역 돌입 시 임계각 3도를 기준으로 ESC 시스템이 차량 스핀아웃을 성공적으로 억제하였음을
시나리오 테스트를 통해 정량적으로 확인할 수 있었다.

### 5.2 가장 부족했던 시나리오
제어기 설계의 영향을 받은 시나리오 중 가장 부족했던 시나리오는 A1 시나리오이다.
특히 lateralDevMax가 제어기 설계 전보다 15.8% 악화하였다.
- 가설 1: 제어 루프 한계
ctrl_lateral 제어기는 차량의 실제 횡방향 범위 오차(차선 중심과의 거리)를
직접 피드백받지 않고 yaw Rate만을 추종하는 단일 루프 제어기이다. 따라서 차량이
목표 yaw Rate를 완벽하게 추종하고 있다 하여도 Lateral Drift 오차를 인지할 수 없으며,
오차 보정 또한 불가능한 것으로 보인다.
- 가설 2: 높은 Damping의 한계
차량 전복 위험 및 차체 슬립각 억제를 위해 차량 회전이 억제되는 정도가 강해지면서
lateralDevMax가 커지는 Trade off가 발생한 것으로 추정된다.

### 5.3 만약 더 시간이 있었다면
- longitudinal 제어기 설계 및 코디네이터 설계를 통해 B1, D1 검증을 통한 추가 득점에 도전했을 것이다.
- 제어기 소프트웨어 작성 시 바이브 코딩 대신 스스로 직접 고민해가며 코드를 짜봤을 것이다.
- PID 제어 외 다른 방식을 통한 제어기 설계를 시도해봤을 것이다.

---

## 6. 참고문헌

[1] ISO 3888-1:2018 — Passenger cars — Test track for a severe lane-change manoeuvre.

[2] ISO 4138:2021 — Steady-state circular driving behaviour.

[3] R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer 2012. §2.5 (yaw rate response), §8 (ESC).

[4] J. Y. Wong, *Theory of Ground Vehicles*, 4th ed., Wiley 2008.

---

## 부록 A — 사용한 AI 도구

- Gemini 3.5 사고 모델, Flash 모델 및 Gemini 3.1 Pro를 이용, ctrl_lateral.m 작성에 바이브 코딩 방식을 사용하였다.
- 위와 동일한 LLM 모델을 이용해 report.md 작성에 도움을 받았다.

---

## 부록 B — 본인 sim_params.m 변경사항

```matlab
% 변경 전:
%   CTRL.LAT.Kp = 1.0
%   CTRL.LAT.Kd = 0.05
% 변경 후:
CTRL.LAT.Kp = 0.05
CTRL.LAT.Kd = 0.005
```
