# System architecture

## Runtime layers

```mermaid
flowchart TB
    subgraph World
        EP[E-puck v1]
        TX[Track texture]
        OBJ[Arena walls and obstacles]
    end
    subgraph Controller
        LF[Line follower]
        OD[Encoder odometry]
        LM[LiDAR mapping]
        WV[Device validation]
    end
    GS[Ground sensors] --> LF
    EN[Wheel encoders] --> OD
    GPS[GPS] --> OD
    CP[Compass] --> OD
    LD[LDS-01] --> LM
    GPS --> LM
    CP --> LM
    LF --> EP
    WV --> Controller
    LM --> DP[Webots Display]
```

## Coordinate frames

- Webots world coordinates are ENU by default: X east, Y north, Z up.
- GPS X/Y and compass heading use the world cartesian frame.
- The maintained planar LiDAR transform rotates LiDAR samples by compass
  heading and translates them by GPS X/Y.
- Display Y grows downward. World Y grows upward, so `pixel_y` is inverted
  with respect to the configured map bounds.
- The map bounds intentionally cover the configured world-floor region.

## Initialization

The controller creates the Robot object, validates required devices, enables
the sensors, loads JSON configuration, and initializes odometry on the first
simulation step using corrected GPS/compass values. It then runs line following,
odometry integration, LiDAR projection, display drawing, and motor actuation
for each Webots step.
