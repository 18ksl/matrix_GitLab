// #include "analytic_ikin.h"
// #include "main.h"
// #include "aml.h"
// #include "pathgen.h"
// #include "graphgen.h"
// // #include "kinematics.h"
// // #include "analytic_ikin.h"
// #include "collision.h"
// // #include "libcomm/util/benchmark.h"
// #include "libcomm/structs/grid.h"
// #include "libcomm/structs/graph.h"
// #include "libcomm/comms/server.h"

// #include <stddef.h>
// #include <stdio.h>
// #include <malloc.h>
// #include <unistd.h>

// unsigned int ELBOW_POINTS = 100;
// unsigned int REAL_EP; //= ELBOW_POINTS/2U; // We only really need to calculate half due to the symmetry

// int lgsize = 0;

// typedef struct
// {
//     double alpha;
//     double a;
//     double d;
//     double q;
// }dh_param_t;

// typedef struct
// {
//     double data[4][4];
// }transform_matrix_t;

// typedef struct
// {
//     vector_t position;
//     matrix_t rotation;
//     quaternion_t q;
// }fkin_result_t;


// // FORWARD KINEMATICS IMPLEMENTATION =========================================================

// void init_dh_params(dh_param_t dh_params[7], const double joint_angles[7]) {
//     // DH parameters based on Franka Emika specifications
//     // Python order is [a, d, theta, alpha] while our struct is [alpha, a, d, q]
//     // Note: The Python version includes a virtual fixed joint and flange that we combine differently
//     dh_params[0] = (dh_param_t){-M_PI_2,   0,    LSH,   joint_angles[0]};  // joint 1
//     dh_params[1] = (dh_param_t){M_PI_2,    0,    0.0,     joint_angles[1]};  // joint 2
//     dh_params[2] = (dh_param_t){M_PI_2,   LE,    LS,   joint_angles[2]};  // joint 3 
//     dh_params[3] = (dh_param_t){-M_PI_2, -LE,    0.0,     joint_angles[3]};  // joint 4 (includes virtual joint)
//     dh_params[4] = (dh_param_t){M_PI_2,    0,    LW,   joint_angles[4]};  // joint 5
//     dh_params[5] = (dh_param_t){M_PI_2,  LEW,    0.0,     joint_angles[5]};  // joint 6
//     dh_params[6] = (dh_param_t){0,         0,    LF,   joint_angles[6]};  // joint 7 (includes flange)
// }

// transform_matrix_t calculate_transform(const dh_param_t *dh) {
//     transform_matrix_t tf;
//     double cos_q = cos(dh->q);     // Using your optimized trig functions
//     double sin_q = sin(dh->q);
//     double cos_alpha = cos(dh->alpha);
//     double sin_alpha = sin(dh->alpha);
    
//     // Row 0
//     tf.data[0][0] = cos_q;
//     tf.data[0][1] = -sin_q*cos_alpha;
//     tf.data[0][2] = sin_q*sin_alpha;
//     tf.data[0][3] = dh->a*cos_q;
    
//     // Row 1
//     tf.data[1][0] = sin_q;
//     tf.data[1][1] = cos_q*cos_alpha;
//     tf.data[1][2] = -cos_q*sin_alpha;
//     tf.data[1][3] = dh->a*sin_q;
    
//     // Row 2
//     tf.data[2][0] = 0.0;
//     tf.data[2][1] = sin_alpha;
//     tf.data[2][2] = cos_alpha;
//     tf.data[2][3] = dh->d;
    
//     // Row 3
//     tf.data[3][0] = 0;
//     tf.data[3][1] = 0;
//     tf.data[3][2] = 0;
//     tf.data[3][3] = 1;
    
//     return tf;
// }

// transform_matrix_t multiply_transforms(const transform_matrix_t *t1, const transform_matrix_t *t2) {
//     transform_matrix_t result;
    
//     for (int i = 0; i < 4; i++) {
//         for (int j = 0; j < 4; j++) {
//             result.data[i][j] = 0;
//             for (int k = 0; k < 4; k++) {
//                 result.data[i][j] += t1->data[i][k] * t2->data[k][j];
//             }
//         }
//     }
    
//     return result;
// }

// fkin_result_t calculate_forward_kinematics(const double joint_angles[7]) {
//     dh_param_t dh_params[7];
//     init_dh_params(dh_params, joint_angles);
    
//     // Calculate individual transformation matrices
//     transform_matrix_t transforms[7];
//     for (int i = 0; i < 7; i++) {
//         transforms[i] = calculate_transform(&dh_params[i]);
//     }
    
//     // Multiply transformation matrices
//     transform_matrix_t result = transforms[0];
//     for (int i = 1; i < 7; i++) {
//         result = multiply_transforms(&result, &transforms[i]);
//     }
    
//     // Extract position and rotation matrix
//     fkin_result_t fkin_result;
    
//     // Position
//     fkin_result.position.x = result.data[0][3];
//     fkin_result.position.y = result.data[1][3];
//     fkin_result.position.z = result.data[2][3];
    
//     // Rotation matrix
//     fkin_result.rotation.x_prime = (vector_t){result.data[0][0], result.data[1][0], result.data[2][0]};
//     fkin_result.rotation.y_prime = (vector_t){result.data[0][1], result.data[1][1], result.data[2][1]};
//     fkin_result.rotation.z_prime = (vector_t){result.data[0][2], result.data[1][2], result.data[2][2]};

//     //convert rotation matrix to quaternion
//     double q[4];
//     q[0] = sqrt(1 + result.data[0][0] + result.data[1][1] + result.data[2][2]) / 2;
//     q[1] = (result.data[2][1] - result.data[1][2]) / (4 * q[0]);
//     q[2] = (result.data[0][2] - result.data[2][0]) / (4 * q[0]);
//     q[3] = (result.data[1][0] - result.data[0][1]) / (4 * q[0]);
//     fkin_result.q = (quaternion_t){q[0], q[1], q[2], q[3]};
    
//     return fkin_result;
// }
// // =====================================================================================

// static inline void get_test_positions(int test, vector_t *positions, quaternion_t *q) 
// {
//     positions[0] = (vector_t){0, 0, 0};  // Base
//     positions[1] = (vector_t){0, 0, 33.3  };  // Shoulder

//     switch (test) {
//         case 1:
//             positions[2] = (vector_t){-6.1193  , 3.8331  , 64.064  };
//             positions[3] = (vector_t){-5.9715  , -4.3486  , 65.113  };
//             positions[4] = (vector_t){-2.004  , -41.445  , 52.834  };
//             positions[5] = (vector_t){-0.78449  , -49.001  , 48.492  };
//             positions[6] = (vector_t){-6.1273  , -45.045  , 40.107  };
//             *q = (quaternion_t){-0.48456, 0.81054, 0.30369, -0.12647};
//             break;
//         case 2:
//             positions[2] = (vector_t){-2.0386  , 2.7855  , 64.711  };
//             positions[3] = (vector_t){0.095111  , 10.735  , 64.144  };
//             positions[4] = (vector_t){7.9813  , 45.996  , 79.542  };
//             positions[5] = (vector_t){5.6978  , 53.868  , 82.745  };
//             positions[6] = (vector_t){15.337  , 57.72  , 80.151  };
//             *q = (quaternion_t){0.72706, 0.30429, 0.61538, 0.0099713};
//             break;
//         case 3:
//             positions[2] = (vector_t){-7.0474  , 14.551  , 60.451  };
//             positions[3] = (vector_t){0.8773  , 16.646  , 61.385  };
//             positions[4] = (vector_t){37.711  , 28.139  , 68.719  };
//             positions[5] = (vector_t){46.238  , 29.848  , 68.622  };
//             positions[6] = (vector_t){46.238  , 29.766  , 57.922  };
//             *q = (quaternion_t){0.9245, -0.38114, -0.0030632, 0.0054092};
//             break;
//         case 4:
//             positions[2] = (vector_t){-22.336  , 0, 55.653  };
//             positions[3] = (vector_t){-16.5  , 0, 61.485  };
//             positions[4] = (vector_t){21.902  , 0, 69.027  };
//             positions[5] = (vector_t){30.702  , 0, 69.027  };
//             positions[6] = (vector_t){30.702  , 0, 59.027  };
//             *q = (quaternion_t){0.92396, -0.3825, 0, 0};
//             break;
//         case 5:
//             positions[2] = (vector_t){-7.0474  , 14.551  , 60.451  };
//             positions[3] = (vector_t){0.8773  , 16.646  , 61.385  };
//             positions[4] = (vector_t){37.711  , 28.139  , 68.719  };
//             positions[5] = (vector_t){46.238  , 29.848  , 68.622  };
//             positions[6] = (vector_t){46.238  , 29.766  , 57.922  };
//             *q = (quaternion_t){0.92396, -0.3825, 0, 0};
//             break;
//         case 6:
//             positions[2] = (vector_t){18.24  , -24.463  , 41.512  };
//             positions[3] = (vector_t){24.213  , -21.674  , 36.551  };
//             positions[4] = (vector_t){56.26  , -14.074  , 15.154  };
//             positions[5] = (vector_t){62.593  , -11.954  , 9.4237  };
//             positions[6] = (vector_t){61.931  , -1.7204  , 12.477  };
//             *q = (quaternion_t){-0.44628, 0.39771, 0.57091, 56.728};
//             break;
//         default:
//             printf("Test case not found.\n");
//             break;
//     }

//     return;
// }

// int main(int argc, char *argv[])
// {
//     // OJO: THE ORDER MATTERS A LOT HERE DON'T TOUCH UNLESS YOU HAVE A BACK UP OF WHAT WORKS
    
//     // Update ELBOW_POINTS for testing -------------------------------------
//     // if (argc != 2)
//     // {
//     //     printf("Usage: %s <ELBOW_POINTS>\n", argv[0]);
//     //     return 1;
//     // }
//     double initial_q[7] = {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4};
    
//     ELBOW_POINTS = 8;//atoi(argv[1]);
//     REAL_EP = ELBOW_POINTS/2U;

//     // Initialize memory ---------------------------------------------------
//     struct pathgen *pPathGen = malloc(sizeof(struct pathgen));
//     // Allocate memory for the global variables
//     pPathGen->v_vals0 = (double *)malloc(REAL_EP * sizeof(double));
//     pPathGen->v_vals1 = (double *)malloc(REAL_EP * sizeof(double));
//     pPathGen->u_vals = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->v_vals = (double *)malloc(ELBOW_POINTS * sizeof(double));

//     // Allocate memory for the CKIN struct
//     pPathGen->ickin.ckin.P2 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->ickin.ckin.P3 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->ickin.ckin.P4 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->ickin.ckin.P5 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));

//     // Allocate memory for the IKIN struct
//     pPathGen->ickin.ikin.J1 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J2 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J3 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J4 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J5 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J6 = (double *)malloc(ELBOW_POINTS * sizeof(double));
//     pPathGen->ickin.ikin.J7 = (double *)malloc(ELBOW_POINTS * sizeof(double));

//     // Allocate memory for the NBT Frame struct
//     pPathGen->fs_nbt.NT = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->fs_nbt.NS = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->fs_nbt.T = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->fs_nbt.BS = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
//     pPathGen->fs_nbt.BT = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));

//     // ---------------------------------------------------------------------
    
//     // Get test data and P7 ------------------------------------------------
//     int test = 4;
//     quaternion_t q;
//     vector_t arm_points[7];
//     get_test_positions(test, arm_points, &q);
//     // ---------------------------------------------------------------------
//     q.x = 0.92;
//     q.y = -0.38;
//     q.z = 0.0;
//     q.w = 0.0;
    
//     // arm_points[6].x = -20.0;
//     // arm_points[6].y = 50.0;
//     // arm_points[6].z = 70.0;
//     // struct timeval start, end;
//     // gettimeofday(&start, NULL);
//     // get_ikin(arm_points[6], q);
//     // gettimeofday(&end, NULL);
//     // double time_taken = ((end.tv_sec - start.tv_sec) * 1e6) + (end.tv_usec - start.tv_usec);

//     // Start timer ---------------------------------------------------------
//     clock_t start = clock();
//     get_ikin(arm_points[6], q, pPathGen->ickin, pPathGen->fs_nbt, pPathGen->u_vals, pPathGen->v_vals, pPathGen->v_vals0, pPathGen->v_vals1, 0, ELBOW_POINTS);
//     clock_t end = clock();
//     double time_taken = (((double)(end - start)) / CLOCKS_PER_SEC) * 1e6;
//     // ---------------------------------------------------------------------
    
//     // Save IKIN data to CSV file -----------------------------------------
//     for (int i = 0; i < ELBOW_POINTS; i++)
//     {
//         printf("%f,%f,%f,%f,%f,%f,%f\n", pPathGen->ickin.ikin.J1[i], pPathGen->ickin.ikin.J2[i], pPathGen->ickin.ikin.J3[i], pPathGen->ickin.ikin.J4[i], pPathGen->ickin.ikin.J5[i], pPathGen->ickin.ikin.J6[i], pPathGen->ickin.ikin.J7[i]);
//     }
//     printf("-------------------------\n");

// //print out the ckin points
// // for (int i = 0; i < ELBOW_POINTS; i++)
// // {
// //     printf("P2: %f,%f,%f\n", pPathGen->ickin.ckin.P2[i].x, pPathGen->ickin.ckin.P2[i].y, pPathGen->ickin.ckin.P2[i].z);
// //     printf("P3: %f,%f,%f\n", pPathGen->ickin.ckin.P3[i].x, pPathGen->ickin.ckin.P3[i].y, pPathGen->ickin.ckin.P3[i].z);
// //     printf("P4: %f,%f,%f\n", pPathGen->ickin.ckin.P4[i].x, pPathGen->ickin.ckin.P4[i].y, pPathGen->ickin.ckin.P4[i].z);
// //     printf("-------------------------\n");
// // }

//     // Print positions
//     for (int i = 0; i < ELBOW_POINTS; i++)
//     {
//         printf("i: %d\n", i);
//         printf("P2: %f,%f,%f\n", pPathGen->ickin.ckin.P2[i].x, pPathGen->ickin.ckin.P2[i].y, pPathGen->ickin.ckin.P2[i].z);
//         printf("P3: %f,%f,%f\n", pPathGen->ickin.ckin.P3[i].x, pPathGen->ickin.ckin.P3[i].y, pPathGen->ickin.ckin.P3[i].z);
//         printf("P4: %f,%f,%f\n", pPathGen->ickin.ckin.P4[i].x, pPathGen->ickin.ckin.P4[i].y, pPathGen->ickin.ckin.P4[i].z);
//         printf("P5: %f,%f,%f\n", pPathGen->ickin.ckin.P5[i].x, pPathGen->ickin.ckin.P5[i].y, pPathGen->ickin.ckin.P5[i].z);

//         printf("-------------------------\n");
//     }

//     //test fkin
//     double joint_angles[7] = {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4};
//     fkin_result_t fkin_result = calculate_forward_kinematics(joint_angles);
//     printf("Forward Kinematics: %f,%f,%f\n", fkin_result.position.x, fkin_result.position.y, fkin_result.position.z);
//     double correction=0;
//     // Calculate forward kinematics
//     for (int i = 0; i < ELBOW_POINTS; i++)
//     {
//         fkin_result = calculate_forward_kinematics((double[]){pPathGen->ickin.ikin.J1[i], pPathGen->ickin.ikin.J2[i], pPathGen->ickin.ikin.J3[i], pPathGen->ickin.ikin.J4[i], pPathGen->ickin.ikin.J5[i], pPathGen->ickin.ikin.J6[i], pPathGen->ickin.ikin.J7[i]});
//         // printf("Forward Kinematics [%d]: %f,%f,%f\n", i, fkin_result.position.x, fkin_result.position.y, fkin_result.position.z);
//         // Error in position
//         double error_x = fabs(fkin_result.position.x - arm_points[6].x);
//         double error_y = fabs(fkin_result.position.y - arm_points[6].y);
//         double error_z = fabs(fkin_result.position.z - arm_points[6].z);
//         // printf("Error in position: %f,%f,%f\n", error_x, error_y, error_z);
//         // // Error in orientation
//         // correction = qang((double[]){q.w, q.x, q.y, q.z}, (double[]){fkin_result.q.w, fkin_result.q.x, fkin_result.q.y, fkin_result.q.z});
//         // printf("Error in orientation: %f\n", correction);
//         // printf("-------------------------\n");
//         // pPathGen->ickin.ikin.J7[i] = M_PI-correction;

//     }
//     // printf("adjusted J7\n");
//     // for (int i = 0; i < ELBOW_POINTS; i++)
//     // {
//     //     printf("%f,%f,%f,%f,%f,%f,%f\n", pPathGen->ickin.ikin.J1[i], pPathGen->ickin.ikin.J2[i], pPathGen->ickin.ikin.J3[i], pPathGen->ickin.ikin.J4[i], pPathGen->ickin.ikin.J5[i], pPathGen->ickin.ikin.J6[i], pPathGen->ickin.ikin.J7[i]);

//     // }


//     // save_ikin_to_csv("ikin.csv");
//     // ---------------------------------------------------------------------

//     // Free memory ---------------------------------------------------------
//     free(pPathGen->v_vals0);
//     free(pPathGen->v_vals1);
//     free(pPathGen->u_vals);
//     free(pPathGen->v_vals);

//     // Free memory for the CKIN struct
//     free(pPathGen->ickin.ckin.P2);
//     free(pPathGen->ickin.ckin.P3);
//     free(pPathGen->ickin.ckin.P4);
//     free(pPathGen->ickin.ckin.P5);

//     // Free memory for the IKIN struct
//     free(pPathGen->ickin.ikin.J1);
//     free(pPathGen->ickin.ikin.J2);
//     free(pPathGen->ickin.ikin.J3);
//     free(pPathGen->ickin.ikin.J4);
//     free(pPathGen->ickin.ikin.J5);
//     free(pPathGen->ickin.ikin.J6);
//     free(pPathGen->ickin.ikin.J7);

//     // Free memory for the NBT Frame struct
//     free(pPathGen->fs_nbt.NT);
//     free(pPathGen->fs_nbt.NS);
//     free(pPathGen->fs_nbt.T);
//     free(pPathGen->fs_nbt.BS);
//     free(pPathGen->fs_nbt.BT);
//     FREE(pPathGen);

//     // ---------------------------------------------------------------------
    

//     // Print results -------------------------------------------------------
//     printf("----------------------------------\n");
//     printf("Execution Time: %f us\n", time_taken);
//     printf("----------------------------------\n");
    
//     return 0;
// }