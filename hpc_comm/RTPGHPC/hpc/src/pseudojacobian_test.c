// /**
//  * @file pseudojacobian_test.c
//  * @author 
//  * @brief Test for the inverse kinematics solver
//  * @version 1.0
//  * @date 2024-07-01
//  *
//  * @copyright Copyright (c) 2024
//  *
//  */

// #include <stdio.h>
// #include <stdlib.h>
// #include <math.h>
// #include <stdbool.h>
// #include <string.h>
// #include "kinematics.h"
// #include "pseudojacobian.h"
// #include "libcomm/util/linalg.h"

// // Number of test cases
// #define NUM_TEST_CASES 10
// // Error threshold for position (in mm)
// #define POSITION_ERROR_THRESHOLD 1.0
// // Error threshold for orientation (in radians)
// #define ORIENTATION_ERROR_THRESHOLD 0.05

// // Forward declaration to avoid the static qualifier issue
// extern void fkin(Matrix4d *T, const double q[N_JOINTS], double J[6][N_JOINTS], struct kinsolution *soln);

// /**
//  * @brief Calculate quaternion from rotation matrix
//  * 
//  * @param R The rotation matrix (3x3 portion of the 4x4 transform)
//  * @param q The resulting quaternion
//  */
// void rotation_matrix_to_quaternion(const Matrix4d *T, quaternion_t *q) {
//     // Extract the 3x3 rotation matrix from the transform
//     double R[3][3];
//     for (int i = 0; i < 3; i++) {
//         for (int j = 0; j < 3; j++) {
//             R[i][j] = T->data[i][j];
//         }
//     }
    
//     double trace = R[0][0] + R[1][1] + R[2][2];
    
//     if (trace > 0) {
//         double S = sqrt(trace + 1.0) * 2;
//         q->w = 0.25 * S;
//         q->x = (R[2][1] - R[1][2]) / S;
//         q->y = (R[0][2] - R[2][0]) / S;
//         q->z = (R[1][0] - R[0][1]) / S;
//     } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
//         double S = sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
//         q->w = (R[2][1] - R[1][2]) / S;
//         q->x = 0.25 * S;
//         q->y = (R[0][1] + R[1][0]) / S;
//         q->z = (R[0][2] + R[2][0]) / S;
//     } else if (R[1][1] > R[2][2]) {
//         double S = sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
//         q->w = (R[0][2] - R[2][0]) / S;
//         q->x = (R[0][1] + R[1][0]) / S;
//         q->y = 0.25 * S;
//         q->z = (R[1][2] + R[2][1]) / S;
//     } else {
//         double S = sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
//         q->w = (R[1][0] - R[0][1]) / S;
//         q->x = (R[0][2] + R[2][0]) / S;
//         q->y = (R[1][2] + R[2][1]) / S;
//         q->z = 0.25 * S;
//     }
    
//     // Normalize quaternion
//     double norm = sqrt(q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z);
//     q->w /= norm;
//     q->x /= norm;
//     q->y /= norm;
//     q->z /= norm;
// }

// /**
//  * @brief Calculate quaternion distance (error)
//  * 
//  * @param q1 First quaternion
//  * @param q2 Second quaternion
//  * @return double Angular distance in radians
//  */
// double quaternion_distance(quaternion_t q1, quaternion_t q2) {
//     // Calculate dot product
//     double dot = q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;
    
//     // Handle numerical errors (dot should be in [-1, 1])
//     if (dot < -1.0) dot = -1.0;
//     if (dot > 1.0) dot = 1.0;
    
//     // Return the angle between the quaternions
//     return 2.0 * acos(fabs(dot));
// }

// /**
//  * @brief Forward kinematics function that returns the end effector transform
//  * 
//  * @param T Output transform
//  * @param q Joint angles
//  * @return true if successful 
//  * @return false if error
//  */
// bool forward_kinematics(Matrix4d *T, const double q[N_JOINTS]) {
//     struct kinsolution soln = {0};
//     double J[6][N_JOINTS] = {0};
    
//     // Call the forward kinematics function from pseudojacobian.c
//     fkin(T, q, J, &soln);
    
//     return true;
// }

// /**
//  * @brief Generate a random position within the robot's workspace
//  * 
//  * @param pos Output position vector
//  */
// void generate_random_position(vector_t *pos) {
//     // Generate a position within a reasonable workspace
//     // Adjust these values based on your robot's workspace
//     pos->x = (double)rand() / RAND_MAX * 60.0 - 30.0;  // -30 to 30
//     pos->y = (double)rand() / RAND_MAX * 60.0 - 30.0;  // -30 to 30
//     pos->z = (double)rand() / RAND_MAX * 40.0 + 30.0;  // 30 to 70 (above the base)
// }

// /**
//  * @brief Generate a random valid quaternion
//  * 
//  * @param q Output quaternion
//  */
// void generate_random_quaternion(quaternion_t *q) {
//     // Generate a random quaternion (unit vector in 4D)
//     q->x = (double)rand() / RAND_MAX * 2.0 - 1.0;
//     q->y = (double)rand() / RAND_MAX * 2.0 - 1.0;
//     q->z = (double)rand() / RAND_MAX * 2.0 - 1.0;
//     q->w = (double)rand() / RAND_MAX * 2.0 - 1.0;
    
//     // Normalize
//     double norm = sqrt(q->x*q->x + q->y*q->y + q->z*q->z + q->w*q->w);
//     q->x /= norm;
//     q->y /= norm;
//     q->z /= norm;
//     q->w /= norm;
// }

// /**
//  * @brief Test the inverse kinematics solver with a random pose
//  * 
//  * @param test_num Test number for reporting
//  * @return true if the test passed
//  * @return false if the test failed
//  */
// bool test_random_pose(int test_num) {
//     printf("\n===== Test Case %d =====\n", test_num);
    
//     // Generate a random target pose
//     vector_t target_pos;
//     quaternion_t target_quat;
    
//     generate_random_position(&target_pos);
//     generate_random_quaternion(&target_quat);
    
//     printf("Target Position: [%.3f, %.3f, %.3f]\n", 
//            target_pos.x, target_pos.y, target_pos.z);
//     printf("Target Quaternion: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", 
//            target_quat.w, target_quat.x, target_quat.y, target_quat.z);
    
//     // Set up solution structure and initial values
//     struct kinsolution soln = {0};
//     double q_init[N_JOINTS] = {0}; // Initial joint configuration
    
//     // Try different elbow variants for the solver
//     int n_variations = 8;
//     bool found_solution = false;
    
//     for (int i = 0; i < n_variations && !found_solution; i++) {
//         printf("Trying elbow variant %d of %d...\n", i+1, n_variations);
        
//         // Call the inverse kinematics solver
//         if (pseudo_ikin(&soln, target_pos, target_quat, q_init, n_variations, i)) {
//             found_solution = true;
            
//             printf("Found solution with joint angles:\n");
//             for (int j = 0; j < N_JOINTS; j++) {
//                 printf("q[%d] = %.4f rad (%.2f deg)\n", 
//                        j, soln.q[j], soln.q[j] * 180.0 / M_PI);
//             }
            
//             // Verify the solution using forward kinematics
//             Matrix4d T_result = {0};
//             forward_kinematics(&T_result, soln.q);
            
//             // Extract the resulting position and orientation
//             vector_t result_pos = {
//                 T_result.data[0][3],
//                 T_result.data[1][3],
//                 T_result.data[2][3]
//             };
            
//             quaternion_t result_quat;
//             rotation_matrix_to_quaternion(&T_result, &result_quat);
            
//             printf("Result Position: [%.3f, %.3f, %.3f]\n", 
//                    result_pos.x, result_pos.y, result_pos.z);
//             printf("Result Quaternion: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", 
//                    result_quat.w, result_quat.x, result_quat.y, result_quat.z);
            
//             // Calculate errors
//             double pos_error = sqrt(
//                 pow(result_pos.x - target_pos.x, 2) +
//                 pow(result_pos.y - target_pos.y, 2) +
//                 pow(result_pos.z - target_pos.z, 2)
//             );
            
//             double orient_error = quaternion_distance(target_quat, result_quat);
            
//             printf("Position Error: %.4f mm\n", pos_error);
//             printf("Orientation Error: %.4f rad (%.2f deg)\n", 
//                    orient_error, orient_error * 180.0 / M_PI);
            
//             // Determine if the test passed based on error thresholds
//             bool pos_ok = pos_error < POSITION_ERROR_THRESHOLD;
//             bool orient_ok = orient_error < ORIENTATION_ERROR_THRESHOLD;
            
//             if (pos_ok && orient_ok) {
//                 printf("Test PASSED: Errors within acceptable thresholds\n");
//                 return true;
//             } else {
//                 printf("Test FAILED: ");
//                 if (!pos_ok) printf("Position error too large. ");
//                 if (!orient_ok) printf("Orientation error too large.");
//                 printf("\n");
//                 return false;
//             }
//         } else {
//             printf("No solution found for this elbow variant\n");
//         }
//     }
    
//     if (!found_solution) {
//         printf("Test FAILED: No valid solution found for any elbow variant\n");
//     }
    
//     return found_solution;
// }

// /**
//  * @brief Test the inverse kinematics solver with a specific challenging pose
//  * 
//  * @return true if the test passed
//  * @return false if the test failed
//  */
// bool test_specific_pose() {
//     printf("\n===== Testing Specific Pose =====\n");
    
//     // A known challenging but achievable pose
//     vector_t target_pos = {25.0, 0.0, 45.0};  // Directly in front of the robot
//     quaternion_t target_quat = {0.0, 0.0, 0.0, 1.0};  // Identity rotation
    
//     printf("Target Position: [%.3f, %.3f, %.3f]\n", 
//            target_pos.x, target_pos.y, target_pos.z);
//     printf("Target Quaternion: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", 
//            target_quat.w, target_quat.x, target_quat.y, target_quat.z);
    
//     // Set up solution structure and initial values
//     struct kinsolution soln = {0};
//     double q_init[N_JOINTS] = {0}; // Initial joint configuration
    
//     // Try different elbow variants for the solver
//     int n_variations = 8;
//     bool found_solution = false;
    
//     for (int i = 0; i < n_variations && !found_solution; i++) {
//         // Call the inverse kinematics solver
//         if (pseudo_ikin(&soln, target_pos, target_quat, q_init, n_variations, i)) {
//             found_solution = true;
            
//             printf("Found solution with joint angles:\n");
//             for (int j = 0; j < N_JOINTS; j++) {
//                 printf("q[%d] = %.4f rad (%.2f deg)\n", 
//                        j, soln.q[j], soln.q[j] * 180.0 / M_PI);
//             }
            
//             // Verify the solution using forward kinematics
//             Matrix4d T_result = {0};
//             forward_kinematics(&T_result, soln.q);
            
//             // Extract the resulting position and orientation
//             vector_t result_pos = {
//                 T_result.data[0][3],
//                 T_result.data[1][3],
//                 T_result.data[2][3]
//             };
            
//             quaternion_t result_quat;
//             rotation_matrix_to_quaternion(&T_result, &result_quat);
            
//             printf("Result Position: [%.3f, %.3f, %.3f]\n", 
//                    result_pos.x, result_pos.y, result_pos.z);
//             printf("Result Quaternion: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", 
//                    result_quat.w, result_quat.x, result_quat.y, result_quat.z);
            
//             // Calculate errors
//             double pos_error = sqrt(
//                 pow(result_pos.x - target_pos.x, 2) +
//                 pow(result_pos.y - target_pos.y, 2) +
//                 pow(result_pos.z - target_pos.z, 2)
//             );
            
//             double orient_error = quaternion_distance(target_quat, result_quat);
            
//             printf("Position Error: %.4f mm\n", pos_error);
//             printf("Orientation Error: %.4f rad (%.2f deg)\n", 
//                    orient_error, orient_error * 180.0 / M_PI);
            
//             // Determine if the test passed based on error thresholds
//             bool pos_ok = pos_error < POSITION_ERROR_THRESHOLD;
//             bool orient_ok = orient_error < ORIENTATION_ERROR_THRESHOLD;
            
//             if (pos_ok && orient_ok) {
//                 printf("Test PASSED: Errors within acceptable thresholds\n");
//                 return true;
//             } else {
//                 printf("Test FAILED: ");
//                 if (!pos_ok) printf("Position error too large. ");
//                 if (!orient_ok) printf("Orientation error too large.");
//                 printf("\n");
//                 return false;
//             }
//         }
//     }
    
//     if (!found_solution) {
//         printf("Test FAILED: No valid solution found for specific pose\n");
//     }
    
//     return found_solution;
// }

// /**
//  * @brief Test joint limits handling
//  * 
//  * @return true if the test passed
//  * @return false if the test failed
//  */
// bool test_joint_limits() {
//     printf("\n===== Testing Joint Limits =====\n");
    
//     // Create a solution with joints at their limits
//     struct kinsolution soln = {0};
    
//     // Set all joints to their maximum values
//     for (int i = 0; i < N_JOINTS; i++) {
//         soln.q[i] = limits.max[i];
//     }
    
//     // Check if outside_kin_limit correctly identifies the limits
//     bool was_outside = outside_kin_limit(&soln);
    
//     // Set all joints to their minimum values
//     for (int i = 0; i < N_JOINTS; i++) {
//         soln.q[i] = limits.min[i];
//     }
    
//     // Check if outside_kin_limit correctly identifies the limits
//     bool was_outside2 = outside_kin_limit(&soln);
    
//     // Check a position that's slightly outside joint limits
//     for (int i = 0; i < N_JOINTS; i++) {
//         soln.q[i] = limits.max[i] + 0.1;  // Slightly over max
//     }
    
//     bool was_outside3 = outside_kin_limit(&soln);
    
//     printf("Joints at max limits: %s\n", was_outside ? "Correctly identified as at limits" : "FAILED to identify limits");
//     printf("Joints at min limits: %s\n", was_outside2 ? "Correctly identified as at limits" : "FAILED to identify limits");
//     printf("Joints beyond limits: %s\n", was_outside3 ? "Correctly identified as beyond limits" : "FAILED to identify beyond limits");
    
//     return was_outside && was_outside2 && was_outside3;
// }

// int main() {
//     printf("======= Pseudo-Jacobian Inverse Kinematics Tester =======\n");
//     printf("Testing the accuracy of the inverse kinematics solver\n");
//     printf("Position error threshold: %.2f mm\n", POSITION_ERROR_THRESHOLD);
//     printf("Orientation error threshold: %.4f rad (%.2f deg)\n", 
//            ORIENTATION_ERROR_THRESHOLD, ORIENTATION_ERROR_THRESHOLD * 180.0 / M_PI);
    
//     // Seed the random number generator
//     srand(42);  // Fixed seed for reproducibility
    
//     // Test counter
//     int tests_passed = 0;
//     int total_tests = NUM_TEST_CASES + 2;  // Random tests + specific + joint limits test
    
//     // Test a specific challenging pose
//     if (test_specific_pose()) {
//         tests_passed++;
//     }
    
//     // Test joint limits handling
//     if (test_joint_limits()) {
//         tests_passed++;
//     }
    
//     // Run random pose tests
//     for (int i = 0; i < NUM_TEST_CASES; i++) {
//         if (test_random_pose(i + 1)) {
//             tests_passed++;
//         }
//     }
    
//     // Print summary
//     printf("\n======= Test Summary =======\n");
//     printf("Tests passed: %d/%d (%.1f%%)\n", 
//            tests_passed, total_tests, (float)tests_passed / total_tests * 100);
    
//     if (tests_passed == total_tests) {
//         printf("ALL TESTS PASSED!\n");
//         return 0;
//     } else {
//         printf("SOME TESTS FAILED.\n");
//         return 1;  // Non-zero exit code to indicate failure
//     }
// } 