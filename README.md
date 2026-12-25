# Cart-Pole Stabilisation with LQR (ROS 2)

An inverted pendulum on a moving cart, balanced by a Linear Quadratic Regulator running as a ROS 2 node. The controller keeps the pole upright and the cart near its reference while respecting a force limit.

## Result

| Metric | Value |
|--------|-------|
| Settling time | about 2.5 s |
| Overshoot | none |
| Average control force | 10 N or less, clipped at 15 N |

<img width="783" height="223" alt="Cart position and velocity" src="https://github.com/user-attachments/assets/05aba592-4430-41fe-b2b6-a6138926eb0f" />

<img width="787" height="220" alt="Pole angle and velocity" src="https://github.com/user-attachments/assets/a4ad789a-4523-48fa-a00c-c03b8acc87d9" />

<img width="787" height="218" alt="Control force" src="https://github.com/user-attachments/assets/99c93412-1cf8-45f1-832a-0d0628789238" />

[Simulation video](https://drive.google.com/file/d/15NFFquUA6RoZW3iBdSnGAeDoxM7-QIuO/view?usp=sharing)

## Model

The state is cart position, cart velocity, pole angle and pole angular velocity. The plant is linearised around the upright position, giving `x' = Ax + Bu`.

The controller minimises `J = ∫ (xᵀQx + uᵀRu) dt`. The gain `K = R⁻¹BᵀP` comes from solving the continuous Riccati equation with SciPy's `solve_continuous_are`, and the control law is `u = -K(x - x_ref)`.

## Tuning

| Matrix | Value | Why |
|--------|-------|-----|
| Q | diag(100, 50, 100, 10) | Penalise cart position and pole angle most |
| R | 0.01 | Cheap control, so the controller can act hard |

Heavy weights on position and angle give fast correction. The low R lets the force rise as far as the actuator limit allows, and a moving-average filter keeps sensor noise out of the loop.

## Next step

Q and R were tuned by hand. Bayesian optimisation over settling time and control effort would automate it.

## Run it

```bash
cd ~/ros2_ws && colcon build && source install/setup.bash
ros2 launch cart_pole_optimal_control cart_pole_rviz.launch.py
```

Needs ROS 2, NumPy and SciPy.

## Author

Vamshikrishna Gadde, Arizona State University. [GitHub](https://github.com/GVK-Engine)
