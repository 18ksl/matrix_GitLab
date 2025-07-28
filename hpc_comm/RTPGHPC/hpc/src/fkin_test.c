// /**
//  * @file fkin_test.c
//  * @author 
//  * @brief Test for the forward kinematics checker
//  * @version 1.0
//  * @date 2024-07-01
//  *
//  * @copyright Copyright (c) 2024
//  *
//  */

// #include <stdio.h>
// #include <stdlib.h>
// #include <math.h>
// #include "kinematics.h"
// #include "pseudojacobian.h"

// int main() {
//     printf("======= Forward Kinematics Checker Test =======\n");
    
//     // Test case 1: All joints at zero (home position)
//     double joints_home[N_JOINTS] = {0, 0, 0, 0, 0, 0, 0};
//     vector_t position;
//     double rotation[3][3];
    
//     fkin_check(joints_home, &position, rotation);
    
//     printf("\nTest Case 1: Home Position (all joints zero)\n");
//     printf("End-effector position: [%.3f, %.3f, %.3f]\n", 
//            position.x, position.y, position.z);
//     printf("Rotation matrix:\n");
//     for (int i = 0; i < 3; i++) {
//         printf("[");
//         for (int j = 0; j < 3; j++) {
//             printf(" %8.4f", rotation[i][j]);
//         }
//         printf(" ]\n");
//     }
    
//     // Test case 2: Random joint angles
//     double joints_random[N_JOINTS] = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
    
//     fkin_check(joints_random, &position, rotation);
    
//     printf("\nTest Case 2: Random Joint Angles\n");
//     printf("Joint angles: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n",
//            joints_random[0], joints_random[1], joints_random[2], 
//            joints_random[3], joints_random[4], joints_random[5], 
//            joints_random[6]);
//     printf("End-effector position: [%.3f, %.3f, %.3f]\n", 
//            position.x, position.y, position.z);
//     printf("Rotation matrix:\n");
//     for (int i = 0; i < 3; i++) {
//         printf("[");
//         for (int j = 0; j < 3; j++) {
//             printf(" %8.4f", rotation[i][j]);
//         }
//         printf(" ]\n");
//     }
    
//     // Test case 3: Compare with the existing forward kinematics
//     struct kinsolution soln = {0};
//     double J[6][N_JOINTS] = {0};
//     Matrix4d T = {0};
    
//     // Copy the random joint angles to the solution structure
//     for (int i = 0; i < N_JOINTS; i++) {
//         soln.q[i] = joints_random[i];
//     }
    
//     // Call forward kinematics function from pseudojacobian.c
//     fkin(&T, joints_random, J, &soln);
    
//     printf("\nTest Case 3: Comparison with Existing Forward Kinematics\n");
//     printf("Position from fkin_check: [%.3f, %.3f, %.3f]\n", 
//            position.x, position.y, position.z);
//     printf("Position from existing fkin: [%.3f, %.3f, %.3f]\n", 
//            T.data[0][3], T.data[1][3], T.data[2][3]);
    
//     // Calculate position error
//     double pos_error = sqrt(
//         pow(position.x - T.data[0][3], 2) +
//         pow(position.y - T.data[1][3], 2) +
//         pow(position.z - T.data[2][3], 2)
//     );
    
//     printf("Position error between methods: %.4f mm\n", pos_error);
    
//     // Test case 4: Default joint position for robot (aligned with world frame)
//     double joints_default[N_JOINTS] = {0, -M_PI_4, 0, -3*M_PI_4, 0, M_PI_2, M_PI_4};
    
//     fkin_check(joints_default, &position, rotation);
    
//     printf("\nTest Case 4: Default Robot Position\n");
//     printf("Joint angles: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n",
//            joints_default[0], joints_default[1], joints_default[2], 
//            joints_default[3], joints_default[4], joints_default[5], 
//            joints_default[6]);
//     printf("End-effector position: [%.3f, %.3f, %.3f]\n", 
//            position.x, position.y, position.z);
    
//     return 0;
// } 