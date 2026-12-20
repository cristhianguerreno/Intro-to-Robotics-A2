# Chapter 6 – Localization: knowing where the box is
Goal of this chapter: make sure the AGV knows its own pose well enough for the arm to grasp the box.
Ch. 6 Code: [`11_agv_localization.py`](../11_agv_localization.py)
![localization](../figures/11_agv_localization.png)

## 1. Why it matters for the arm

The docking controller drives the AGV's estimated pose to the dock. So the real box position is off by exactly the localization error.
The gripper opens 0.36 m for a 0.30 m box, so it tolerates ±30 mm.
Requirement R12: 3σ position ≤ 30 mm and 3σ heading ≤ 3°.
(3σ is a margin that covers 99.7 % of the cases.)

## 2. Dead reckoning (odometry only)

Every step, the wheel odometry gives a forward increment δd and a turn increment δθ, with noise that grows with the distance travelled.

$$
\hat x(k+1) = \hat x(k) + [\ \delta d \cdot \cos(\hat\theta)\ ,\ \ \delta d \cdot \sin(\hat\theta)\ ,\ \ \delta\theta\ ]
$$

$$
P(k+1) = F_x \cdot P(k) \cdot F_x^T + F_v \cdot V \cdot F_v^T
$$

P is the covariance, which measures the uncertainty of the estimate.
On the 31.6 s mission from shelf B the uncertainty only grows:
3σ at the dock: 328 mm
Actual error: 158 mm
Odometry alone fails R12.

## 3. EKF with a landmark map

There are 8 reflectors on pillars at known positions. A range–bearing sensor measures every visible landmark:

| Sensor parameter | Value |
|---|---|
| Range noise σ | 2 cm |
| Bearing noise σ | 0.5° |
| Max range | 6 m |
| Rate | 5 Hz |

The Extended Kalman Filter (EKF) compares what was measured with what it should measure from the current estimate, and corrects the pose:

$$
z = [\ \sqrt{\Delta x^2 + \Delta y^2}\ ,\ \ \operatorname{atan2}(\Delta y, \Delta x) - \theta\ ]
$$

$$
K = P \cdot H^T \cdot (H \cdot P \cdot H^T + W)^{-1}
$$

$$
\hat x \leftarrow \hat x + K \cdot \nu
$$

$$
P \leftarrow (I - K \cdot H) \cdot P
$$

Each measurement reduces the uncertainty, the opposite of odometry.

### Results

| Method | Error at the dock | 3σ (x / y / heading) | R12 |
|---|---|---|---|
| Dead reckoning | 158 mm, 1.5° | 80 / 328 mm, 2.5° | Fails |
| EKF + landmarks | 2.4 mm, 0.01° | 4.1 / 5.3 mm, 0.17° | Passes |

### Consistency check
We ran 40 Monte-Carlo simulations with different noise:
-RMS dock error: 2.3 mm
-100 % of the final errors were inside the filter's own 3σ ellipsoid

The covariance appears realistic, indicating that the filter is not overconfident.

## 4. The arm uses the estimate

The arm computes the box pose from the estimated AGV pose, with the frame chain from Chapter 2, and then solves the inverse kinematics (Chapter 7):

$$
{}^B\hat T_{box} = ({}^W T_B)^{-1} \cdot {}^W\hat T_{AGV}
$$

$$
q = \mathrm{IK}(\ {}^B\hat p_{box}\ ,\ \hat\psi_{box}\ )
$$

The gripper ends 2.4 mm from the true box center, far inside the ±30 mm capture range. This closes the loop between the mobile part (Ch. 4–6) and the arm (Ch. 2 and 7).

*Simplification.* The mission is simulated with the true pose inside the controller, and the estimation is evaluated along that trajectory. 
This is valid because the controller drives the estimate to the goal, so the final real error equals the final estimation error.

## Summary
-The arm can only grasp the box if the AGV knows where it is (±30 mm).
-Odometry alone drifts: 3σ = 328 mm at the dock. 
-An EKF with 8 known landmarks brings it to about 5 mm. 
-The filter is consistent: 100 % of the errors are inside its 3σ bound.
-The final gripper error is 2.4 mm, well inside the capture range.
