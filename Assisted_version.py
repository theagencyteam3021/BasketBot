from modules.URrobotRTDE import UniversalRobot
import time

UR_IP = "10.30.21.101"

# FIX: Inverting the shoulder (Joint 1) angles so it swings UP and AWAY from the table
# Starting tucked back, safe from the table
#home_joint_position_1 = [-3.1415,-3.49,0,4.712,-1.57,0]
#home_joint_position = [-3.1415,-2.7,-1.66,5.5,-1.66,2.44] #dog toy working test
home_joint_position = [-3.1415,-2.7,-1.66,5.5,-1.66,3.14] # DIY launcher

# Swinging upward and forward to the release point
#release_joint_position = [-3.1415, -2, 1.17, 4.0, -1.57, 0]

#release_joint_position = [-3.1415,-2,-.8,6,-1.57,2.44] #dog toy working test
release_joint_position = [-3.1415,-0.8,-1,6,-1.57,3.14] #DIY Launcher
#release_joint_position = [-3.1415,-2,0,4.0,-1.57,2.44]

ur = UniversalRobot(UR_IP)
ur.connect()

ur.set_tcp([0.00381, -0.00531, 0.16898, -1.3403, -2.8233, 0.0033])  
ur.set_plane([-0.29, -0.14, -0.092, 0.0, 0, -4.651])

# --- SAFETY TEST ---
# Test this at low speed first to verify direction! 
# Change TEST_SPEED to 1.0 and TEST_ACC to 1.0 to watch the path safely.
TEST_SPEED = 3.14  # Set to 3.14 only after verifying it clears the table
TEST_ACC = 40.0    # Set to 15.0 only after verifying it clears the table

print("Moving to safe starting position...")
ur.movej(home_joint_position, a=1.4, v=1.05)
time.sleep(1.5) 

print("Executing swing path...")
ur.movej(release_joint_position, a=TEST_ACC, v=TEST_SPEED)

print("Pausing...")
time.sleep(0.8) 

print("Returning to start...")
ur.movej(home_joint_position, a=1.4, v=1.05)