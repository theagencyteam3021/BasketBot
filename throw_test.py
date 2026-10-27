from modules.URrobotRTDE import UniversalRobot

UR_IP="10.30.21.100"

home_joint_position = [-4.677,-3.7,0.2,4.1,-1.567,3.140]
#release_joint_position =[-4.677,-1.39,0.497,3.761,-1.518,3.14]
release_joint_position =[-4.677,-3,1.2,5.1,-1.567,3.140]

ACC = 40         # Acceleration (m/s^2)
VEL = 3.14           # Velocity (m/
COMMAND_WAIT = 0.5             # Time to wait between commands (s)

#tcp = [0.00381, -0.00531, 0.16898, -1.3403, -2.8233, 0.0033]#[-0.00368,-0.00381,0.209,1.774,2.5831,0.038]  # Tool center position offset
plane = [-0.29,-0.14,-0.092,0.0,0,-4.651] 

ur = UniversalRobot(UR_IP)

ur.connect()

#qur.set_tcp(tcp)  # Set tool center if needed
#ur.set_plane(plane)

ur.movej(home_joint_position,a = 1.4, v = 1.05)

#ur.movej([-3.1415,-1.7,0,4.712,-1.57,0],a = 40, v = 3.14)

ur.movej(release_joint_position,a = ACC, v = VEL)

#ur.movej(home_joint_position,a = 1.4, v = 1.05)