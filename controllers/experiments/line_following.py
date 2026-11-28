from controller import Robot

# Create the Robot instance
robot = Robot()

# Time step of the simulation
TIME_STEP = 64
MAX_SPEED=6.28
WHEEL_RADIUS = 0.02  # Radius of the wheel in meters
WHEEL_BASE = 0.052  # Distance between the two wheels in meters

# Initialize variables
previous_left_position = 0.0
previous_right_position = 0.0
x = 0.0  # X position
y = 0.0  # Y position
theta = 0.0  # Orientation
# Initialize motors
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_encoder = robot.getDevice('left wheel sensor')
right_encoder = robot.getDevice('right wheel sensor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
left_encoder.enable(TIME_STEP)
right_encoder.enable(TIME_STEP)

# Initialize ground sensors
gs = []
gs_names = ['gs0', 'gs1', 'gs2']
for i in range(3):
    gs.append(robot.getDevice(gs_names[i]))
    gs[i].enable(TIME_STEP)

# Main loop
while robot.step(TIME_STEP) != -1:
    # Read ground sensor values
    g = [gs[i].getValue() for i in range(3)]
    
    if (g[0] > 500 and g[1]<350 and g[2]>500): # drive straight
        phildot, phirdot = MAX_SPEED, MAX_SPEED
    elif(g[2]<550): # turn right
        phildot, phirdot = 0.25 * MAX_SPEED, -0.1*MAX_SPEED
    elif(g[0]<550):
        phildot, phirdot = -0.1 * MAX_SPEED, 0.25*MAX_SPEED
    else:
        phildot, phirdot = 0,0
    

    # Set motor speeds
    left_motor.setVelocity(phildot)
    right_motor.setVelocity(phirdot)
    current_left_position = left_encoder.getValue()
    current_right_position = right_encoder.getValue()
    
    # Calculate angular displacements
    delta_left = current_left_position - previous_left_position
    delta_right = current_right_position - previous_right_position
    
    # Update previous positions
    previous_left_position = current_left_position
    previous_right_position = current_right_position
    
    # Calculate linear and angular displacement
    delta_s = WHEEL_RADIUS * (delta_left + delta_right) / 2.0
    delta_theta = WHEEL_RADIUS * (delta_right - delta_left) / WHEEL_BASE
    
    # Update robot's position and orientation

    theta += delta_theta
    
    # Print the displacement
    print(f"X: {delta_s:.2f} m, Theta: {theta:.2f} rad")
