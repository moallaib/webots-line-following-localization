# Manual Webots validation

The repository does not claim Webots runtime success because Webots is not
available in the current development environment.

## Startup

- Open `worlds/range finders.wbt`.
- Confirm the e-puck controller is `line_following_Localization`.
- Confirm no missing-device runtime messages appear.
- Confirm the duplicate-LDS-01 warning is understood.
- Confirm both wheels stop if the controller exits normally.

## Line following

- Record `gs0`, `gs1`, and `gs2` over black line and white floor.
- Replace the 350/500 starting calibration only with measured values.
- Tune the proportional gain and base speed conservatively.
- Verify straight tracking, corners, line recovery, and timeout stopping.
- Record any steering asymmetry and test left/right mirror behavior.

## Odometry

- Run straight, clockwise turn, counter-clockwise turn, and return-to-start
  maneuvers.
- Record encoder odometry and GPS/compass position errors.
- Check the corrected GPS center offset.
- Do not treat the reference reading as measured odometry error until GPS,
  compass, and the world axes are confirmed.

## LiDAR

- Confirm the range-image length equals 360.
- Confirm the beam left/right convention matches the Webots display.
- Verify the first and last angle against known arena walls.
- Confirm finite, minimum-range, maximum-range, and obstacle returns.
- Verify that all returned display points remain in floor bounds.
- Add a LiDAR screenshot only after these checks.
