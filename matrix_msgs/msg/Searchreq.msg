geometry_msgs/Pose start        # position and orientation
geometry_msgs/Pose target       # target may be moving to a new location,
                                # should be included for later
bool effector                   # boolean whether or not the blaster is pointed at the end effector or not
matrix_msgs/Dartlist dartlist   # dart positions, velocitys and accelerations
