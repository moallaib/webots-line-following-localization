# Algorithms

## Ground-sensor line following

For a sensor reading `r`:

```text
s = clamp((light - r) / (light - dark), 0, 1)
```

Sensor weights are `[-1, 0, +1]` for `gs0`, `gs1`, and `gs2`. The lateral
error is:

```text
e = (-s0 + s2) / (s0 + s1 + s2)
```

Wheel commands are:

```text
v_left  = clamp(base_speed - proportional_gain * max_speed * e)
v_right = clamp(base_speed + proportional_gain * max_speed * e)
```

This proportional-only design provides gradual steering around the line.
Integral and derivative terms are not introduced without measured overshoot or
steady-state evidence.

## Line-loss recovery

If all normalized sensor strengths are below the detection threshold, the
controller rotates toward the last non-zero detected side for
`recovery_timeout_seconds`. It then stops to avoid indefinite motion.

## Differential-drive odometry

For wheel radius `r` and wheel-to-wheel distance `b`:

```text
dL = r * delta_phi_left
dR = r * delta_phi_right
ds = (dL + dR) / 2
dtheta = (dR - dL) / b
```

For a sufficiently small `dtheta`, the pose change is approximately:

```text
dx = ds * cos(theta)
dy = ds * sin(theta)
```

Otherwise the implementation uses the exact circular-arc update:

```text
rho = ds / dtheta
dx = rho * (sin(theta + dtheta) - sin(theta))
dy = rho * (cos(theta) - cos(theta + dtheta))
theta_new = normalize(theta + dtheta)
```

## LiDAR projection

For range `rho`, beam angle `alpha`, compass heading `theta`, and GPS position
`(x_g, y_g)`:

```text
x_local = rho * cos(alpha)
y_local = rho * sin(alpha)
x_world = x_g + cos(theta) * x_local - sin(theta) * y_local
y_world = y_g + sin(theta) * x_local + cos(theta) * y_local
```
