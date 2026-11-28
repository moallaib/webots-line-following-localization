"""line_following_Localization controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot
import numpy as np
# create the Robot ifrom controller import Robot

# Create the Robot instance
robot = Robot()

# Time step of the simulation
timestep = int(robot.getBasicTimeStep())

# Constants specific to e-puck
wheel_radius = 0.021  # Radius of e-puck wheels in meters
wheel_base = 0.053    # Distance between e-puck wheels in meters

# Initialize variables
MAX_SPEED=6.28
xw = 0.0
yw = 0.028
omegaz = 0.0
# Initialize motors
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
 
lidar = robot.getDevice('LDS-01')
lidar.enable(timestep)
lidar.enablePointCloud()
angles=np.linspace(-3.1415,3.1414,360)
display=robot.getDevice('display')
# Initialize ground sensors
gs = []
gs_names = ['gs0', 'gs1', 'gs2']
for i in range(3):
    gs.append(robot.getDevice(gs_names[i]))
    gs[i].enable(timestep)
ranges=lidar.getRangeImage()

# Function to update position and orientation
def update_position(wheel_speed_left, wheel_speed_right, dt):
    global xw, yw, omegaz
    # Calculate linear and angular velocities
    v = wheel_radius * (wheel_speed_left + wheel_speed_right) / 2
    omega = wheel_radius * (wheel_speed_right - wheel_speed_left) / wheel_base
    # Update position and orientation
    xw += v * np.cos(omegaz) * dt
    yw += v * np.sin(omegaz) * dt
    omegaz += omega * dt
# Main loop
while robot.step(timestep) != -1:
    # Read ground sensor values
    g = [gs[i].getValue() for i in range(3)]
    
    if (g[0] > 500 and g[1]<350 and g[2]>500): # drive straight
        wheel_speed_left , wheel_speed_right  = MAX_SPEED, MAX_SPEED
    elif(g[2]<550): # turn right
        wheel_speed_left, wheel_speed_right = 0.25 * MAX_SPEED, -0.109*MAX_SPEED
    elif(g[0]<550):  # turn left
        wheel_speed_left, wheel_speed_right = -0.109 * MAX_SPEED, 0.25*MAX_SPEED
    else:
        wheel_speed_left, wheel_speed_right = 0,0
    dt = timestep / 1000.0  # Convert timestep to seconds
    update_position(wheel_speed_left, wheel_speed_right, dt)
    x_r,y_r=[],[]
    for i,angles in umumerate(angles):
        x_i=ranges[i]*np.cos(angle[i])
        x_i=ranges[i]*np.sin(angle[i])
        x_r.append(x_i)
        y_r.append(y_i)
    # Set motor speeds
    plt.plot(x_r,y_r,'-')
    plt.show()
    left_motor.setVelocity(wheel_speed_left)
    right_motor.setVelocity(wheel_speed_right)
    # Printing results
    print(f"xw: {xw}, yw: {yw}, omegaz: {omegaz}")
    print(f"Error: {np.sqrt(xw**2 + yw**2)}")
    
    
