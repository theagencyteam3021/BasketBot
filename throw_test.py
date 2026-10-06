from modules.URrobotRTDE import UniversalRobot

UR_IP="10.30.21.101"

home_joint_position = [-4.677,-3.695,0.244,4.081,-1.567,3.140]

ACC = 1.8            # Acceleration (m/s^2)
VEL = 2000            # Velocity (m/
COMMAND_WAIT = 0.5             # Time to wait between commands (s)

tcp = [0.00381, -0.00531, 0.16898, -1.3403, -2.8233, 0.0033]#[-0.00368,-0.00381,0.209,1.774,2.5831,0.038]  # Tool center position offset
plane = [-0.29,-0.14,-0.092,0.0,0,-4.651] 

ur = UniversalRobot(UR_IP)

ur.connect()

ur.set_tcp(tcp)  # Set tool center if needed
ur.set_plane(plane)

ur.movej(home_joint_position,a = 1.4, v = 1.05)

#ur.movej([-3.1415,-1.7,0,4.712,-1.57,0],a = 40, v = 3.14)

ur.movej([-4.677,-1.39,0.497,3.761,-1.518,3.14],a = 40, v = 3.14)

ur.movej(home_joint_position,a = 1.4, v = 1.05)