// /**
//  * @file kinematics.c
//  * @author Kieran, Jose
//  * @brief Kinematics Solver
//  * @version 1.1
//  * @date 2024-06-24
//  *
//  * @copyright Copyright (c) 2024
//  *
//  */

// #include "kinematics.h"

// bool ikin(struct kinsolution *soln, vector_t vec_B_EE, quaternion_t quat, int n_variations, int i_variation)
// { /*
//    * _Summary_:
//    *    This function determines the inverse kinematics of the robot, and the positions of the wrist and elbow with respect to the base.
//    *
//    * _Args_:
//    *    soln:       a pointer toa kinsolution struct representing the solution
//    *    location:   vector_t struct representing the location of the end effector with respect to the base
//    *    quat:       quaternion_t struct representing the rotation from the base frame of the robot to the end effector frame
//    *    n_variations:      int representing the number of elbow variations to consider
//    *    i_variation:     int representing the desired elbow position
//    *
//    * _Returns_:
//    *   kinsolver: void function that adds solution to soln pointer
//    */

//     // vector_t vec_S_W = get_wrist_position(vec_B_EE, quat);

//     vector_t vec_S_W;

//     // COPIUM

//     vector_t shoulder = {0, 0, d1};
//     // vector_t wrist = soln->wrist; //{21.902, 0, 69.727};
//     vector_t orientation_z = get_rotation_matrix_z(quat);
//     // if (isCollinear_z_threshold(orientation_z, 0.01))
//     // {
//     //     printf("COLINEAR POSE ESTIMATE\n");
//     //     vector_t vec_S_W = get_wrist_position(vec_B_EE, quat);

//     //     if (vec_S_W.y == 0)
//     //         vec_S_W.y += 0.000001;
//     //     if (vec_S_W.z == 0)
//     //         vec_S_W.z += 0.000001;

//     //     // assign the wrist position to the solution
//     //     soln->wrist = vec_S_W;
//     //     soln->wrist.z += d1;

//     //     // length of the vector between the shoulder gimbal and wrist gimbal
//     //     double L3 = vec_norm(vec_S_W);

//     //     // angle between the elbow shoulder and wrist
//     //     double angle_EWS = acos(((L2 * L2) + (L3 * L3) - (L1 * L1)) / (2 * L2 * L3));

//     //     double angle_ESW = acos((L1 * L1 + L3 * L3 - L2 * L2) / (2 * L1 * L3));

//     //     double angle_SEW = M_PI - (angle_ESW + angle_EWS);

//     //     // ---------- JOINT 4 ----------
//     //     soln->q[3] = -2 * M_PI + angle_SEW + atan2f(d3, a4) + atan2f(d5, a4);

//     //     // let a be the radius of the circle that the elbow moves along
//     //     double a = L1 * L1 - 0.25 * (L3 + ((L1 * L1 - L2 * L2) / (L3))) * (L3 + ((L1 * L1 - L2 * L2) / (L3)));
//     //     a = sqrt(a);
//     //     vector_t u = (vector_t){1, 0, -vec_S_W.x / vec_S_W.z};

//     //     // sf is the shift to the top of the elbow position
//     //     double sf = -atan((vec_S_W.x * L3) / (vec_S_W.y * vec_S_W.z));

//     //     // shift t to desired elbow position
//     //     double t = elbow_shift(i_variation, sf, n_variations);

//     //     // ---------- JOINT 5 ----------
//     //     soln->q[4] = get_joint5_angle(vec_B_EE, vec_S_W, quat, t);

//     //     // ---------- JOINT 6 ----------
//     //     soln->q[5] = get_joint6_angle(vec_B_EE, vec_S_W, quat, t);

//     //     // circle h(t) that contains the intersection between the shoulder and wrist spheres, also add in the offset from the base to the z coord
//     //     vector_t h = elbow_h(vec_S_W, t);

//     //     // assign elbow position to solution
//     //     soln->elbow = h;

//     //     // ---------- JOINT 7 ----------

//     //     soln->q[6] = -M_PI_4;

//     //     // ---------- JOINT 5 ----------
//     //     // z direction of elbow joint
//     //     vector_t dh = elbow_hp(vec_S_W, t);

//     //     // add back the constant value to derivative
//     //     dh = vec_normalize(dh);
//     //     dh = (vector_t){dh.x, dh.y, dh.z};

//     //     // ---------- JOINT 1 ,2 & 3 ----------

//     //     // Create new basis
//     //     vector_t F = {(1 / L1) * (h.x), (1 / L1) * (h.y), (1 / L1) * (h.z)};
//     //     vector_t T = {(1 / a) * (dh.x), (1 / a) * (dh.y), (1 / a) * (dh.z)};
//     //     T = vec_normalize(T);
//     //     vector_t N = vec_cross(F, T);
//     //     // negative cross product
//     //     N = (vector_t){-N.x, -N.y, -N.z};
//     //     N = vec_normalize(N);
//     //     vector_t s = {L1 * F.x + a4 * N.x,
//     //                   L1 * F.y + a4 * N.y,
//     //                   L1 * F.z + a4 * N.z};
//     //     s = vec_normalize(s);
//     //     soln->q[0] = atan(s.y / s.x);
//     //     soln->q[1] = -acos(s.z);

//     //     vector_t g = {s.y, -s.x, 0};
//     //     g = vec_normalize(g);
//     //     soln->q[2] = acos(-vec_dot(g, T));

//     //     if (vec_dot(T, g) < -1)
//     //         soln->q[2] = acos(1);
//     //     else if (vec_dot(T, g) > 1)
//     //         soln->q[2] = acos(1);

//     //     kin_limit(soln);
//     // }
//     // else
//     {
//         // printf("NON COLINEAR POSE ESTIMATE\n");

//         // qet is ef_arrow
//         vector_t qet = vec_sub(vec_mult(-FRANKA_df, orientation_z), vec_B_EE);

//         if ((1 - abs(orientation_z.z)) < 0.01)
//             orientation_z = (vector_t){0, 0, 1};

//         // soz
//         vector_t soz = toSpherical(orientation_z);

//         // ox & oy
//         vector_t ox = toCartesian((vector_t){soz.x, soz.y, soz.z - M_PI_2});
//         vector_t oy = vec_normalize(vec_cross(orientation_z, ox));

//         // shoulder_plane_main
//         // vector_t shoulder_plane_main = toCartesian(vec_mult((d3 + d1), vec_add(soz, (vector_t){0, 0, -M_PI_2}))); // old implementation
//         vector_t shoulder_plane_main = vec_mult(shoulder.z + d3, toCartesian((vector_t){soz.x, soz.y, soz.z - M_PI_2}));

//         // make curves?
//         vector_t w_curve[shell_points];
//         vector_t elbow_curve[shell_points][shell_points];
//         vector_t wrist_curve[shell_points];
//         vector_t elbow_plane_curve[shell_points];
//         vector_t elbow_plane_curve_prime[shell_points];
//         vector_t elbow_plane_curve_normal[shell_points];

//         memset(w_curve, 0, sizeof(w_curve));
//         memset(elbow_curve, 0, sizeof(elbow_curve));
//         memset(wrist_curve, 0, sizeof(wrist_curve));
//         memset(elbow_plane_curve, 0, sizeof(elbow_plane_curve));
//         memset(elbow_plane_curve_prime, 0, sizeof(elbow_plane_curve_prime));
//         memset(elbow_plane_curve_normal, 0, sizeof(elbow_plane_curve_normal));

//         for (int i = 0; i < shell_points; i++)
//         {
//             double t = (i / shell_points) * 2 * M_PI;
//             double cos_t_, sin_t_;
//             cos_t_ = cos(t);
//             sin_t_ = sin(t);
//             // w_curve[i] = vec_mult(a7, vec_add(vec_add(vec_mult(cos_t_, ox), vec_mult(sin_t_, oy)), qet)); //old implementation
//             w_curve[i] = vec_add(vec_mult(a7 * cos(t), ox), vec_add(vec_mult(a7 * sin(t), oy), qet));

//             // wrist_curve[i] = elbow_h(wrist, t);
//             // elbow_plane_curve[i] = vec_mult(vec_norm(shoulder_plane_main), vec_add(vec_mult(cos_t_, ox), vec_mult(sin_t_, orientation_z)));
//             // elbow_plane_curve_prime[i] = vec_sub(vec_mult(cos_t_, orientation_z), vec_mult(sin_t_, ox));
//             // elbow_plane_curve_normal[i] = vec_cross(vec_normalize(elbow_plane_curve[i]), elbow_plane_curve_prime[i]);

//             // for (int j = 0; j < shell_points; j++)
//             // {
//             //     double t2 = (j / shell_points) * 2 * M_PI;
//             //     elbow_curve[i][j] = elbow_h(w_curve[i], t2);
//             // }
//         }

//         vector_t de_shoulder_plane_main = vec_add(vec_mult(a4, orientation_z), shoulder_plane_main);

//         int dist_shoulder_plane_main = 0;
//         int dish_shoulder = 0;
//         int dist_shoulder_plane_up = 0;

//         for (int i = 0; i < shell_points; i++)
//         {
//             double temp;
//             temp = vec_norm(vec_sub(w_curve[i], shoulder_plane_main));
//             if (temp > dist_shoulder_plane_main)
//                 dist_shoulder_plane_main = temp;
//             temp = vec_norm(vec_sub(w_curve[i], shoulder));
//             if (temp > dish_shoulder)
//                 dish_shoulder = temp;
//             temp = vec_norm(vec_sub(w_curve[i], de_shoulder_plane_main));
//             if (temp > dist_shoulder_plane_up)
//                 dist_shoulder_plane_up = temp;
//         }

//         vector_t eta = get_eta_vector(vec_B_EE, qet); // is e, endt?? and is o, qet?? gonna assume so but idk goddamit jose
//         vector_t eps = get_epsilon_vector(orientation_z, eta);

//         // define wrist
//         vec_S_W = w_curve[dist_shoulder_plane_up];

//         if (vec_S_W.y == 0)
//             vec_S_W.y += 0.000001;
//         if (vec_S_W.z == 0)
//             vec_S_W.z += 0.000001;

//         vec_S_W.z += d1;

//         // assign the wrist position to the solution
//         soln->wrist = vec_S_W;
//         soln->wrist.z += d1;

//         vector_t u = (vector_t){1, 0, -vec_S_W.x / vec_S_W.z};

//         // length of the vector between the shoulder gimbal and wrist gimbal
//         double L3 = vec_norm(vec_S_W);

//         // let a be the radius of the circle that the elbow moves along
//         // double a = L1 * L1 - 0.25 * (L3 + ((L1 * L1 - L2 * L2) / (L3))) * (L3 + ((L1 * L1 - L2 * L2) / (L3)));
//         // a = sqrt(a);

//         // sf is the shift to the top of the elbow position
//         double sf = -atan((vec_S_W.x * L3) / (vec_S_W.y * vec_S_W.z));

//         // shift t to desired elbow position
//         double t = elbow_shift(i_variation, sf, n_variations);

//         // circle h(t) that contains the intersection between the shoulder and wrist spheres, also add in the offset from the base to the z coord
//         vector_t h = elbow_h(vec_S_W, t);

//         // assign elbow position to solution
//         soln->elbow = h;

//         // z direction of elbow joint
//         vector_t dh = elbow_hp(vec_S_W, t);

//         // radius
//         double a = intersection_radius(vec_S_W);

//         // add back the constant value to derivative
//         dh = vec_normalize(dh);
//         dh = (vector_t){dh.x, dh.y, dh.z};

//         // Create new basis
//         vector_t F = {(1 / d3) * (h.x), (1 / d3) * (h.y), (1 / d3) * (h.z)};
//         vector_t T = {(1 / a) * (dh.x), (1 / a) * (dh.y), (1 / a) * (dh.z)};

//         // for theta 6
//         //  u and v
//         vector_t u_hat = toCartesian(vec_add(toSpherical(orientation_z), (vector_t){0, M_PI_2, 0}));
//         vector_t v_hat = vec_cross(orientation_z, u_hat);
//         vector_t w_curve_hat = vec_normalize(vec_add(vec_add(vec_mult(a7 * (cos(t)), u_hat), vec_mult(a7 * sin(t), v_hat)), qet));
//         // f_hat
//         // vector_t f_hat = vec_normalize(vec_sub(vec_mult(t, vec_normalize(F)), w_curve_hat));
//         vector_t f_hat = vec_normalize(vec_sub((vec_normalize(F)), w_curve_hat));

//         // L_hat
//         vector_t L_hat = vec_cross((vec_normalize(T)), f_hat);

//         // calculate Sw
//         vector_t sw = vec_mult(((L2) / sqrt(d5 * d5 + a4 * a4)), vec_add(vec_mult(L2, f_hat), vec_mult(a4, L_hat)));

//         // Joint 5
//         soln->q[4] = acos(-vec_dot((vec_normalize(T)), vec_normalize(eps)));
//         // if (isCollinear_z_threshold(orientation_z, 0.001))
//         // {
//         //     // soln->q[4] += M_PI_2;
//         //     printf("jose is colinear\n");
//         // }

//         // Joint 6
//         soln->q[5] = acos(vec_dot(vec_mult(1 / L2, vec_normalize(sw)), vec_normalize(orientation_z)));

//         // angle between the elbow shoulder and wrist
//         double angle_EWS = acos(((L2 * L2) + (L3 * L3) - (L1 * L1)) / (2 * L2 * L3));

//         double angle_ESW = acos((L1 * L1 + L3 * L3 - L2 * L2) / (2 * L1 * L3));

//         double angle_SEW = M_PI - (angle_ESW + angle_EWS);

//         // ---------- JOINT 4 ----------
//         soln->q[3] = -2 * M_PI + angle_SEW + atan2(d3, a4) + atan2(d5, a4);

//         // ---------- JOINT 7 ----------
//         // linearly independent, relies on end effector attachment (gripper)
//         soln->q[6] = M_PI_4;

//         // ---------- JOINT 1 ,2 & 3 ----------

//         T = vec_normalize(T);
//         vector_t N = vec_cross(F, T);
//         // negative cross product
//         N = (vector_t){-N.x, -N.y, -N.z};
//         N = vec_normalize(N);
//         vector_t s = {d3 * F.x + a4 * N.x,
//                       d3 * F.y + a4 * N.y,
//                       d3 * F.z + a4 * N.z};
//         s = vec_mult(1 / (L1 * L1 + a4 * a4), s);
//         s = vec_normalize(s);
//         soln->q[0] = atan(s.y / s.x);
//         soln->q[1] = -acos(s.z / vec_norm(s));

//         vector_t g = {s.y, -s.x, 0};
//         g = vec_normalize(g);

//         soln->q[2] = acos(vec_dot(T, g));

//         if (vec_dot(T, g) <= -1)
//             soln->q[2] = acos(1);
//         else if (vec_dot(T, g) >= 1)
//             soln->q[2] = acos(1);

//         // printf("arcos of dot: %0.5f\n", acos(vec_dot(T, g)));

//         // soln->q[2] = (((n_variations - 2) / 2 - i_variation) > 0) ? -acos(vec_dot(T, g) - M_PI_2) : acos(vec_dot(T, g) - M_PI_2);
//         return (outside_kin_limit(soln));
//     }
// }