/**
 * @file kinematics.c
 * @author Kieran, Jose
 * @brief Kinematics Solver
 * @version 1.1
 * @date 2024-06-24
 * COPY FROM RTGHPC kinematics.h
 * @copyright Copyright (c) 2024
 *
 */

#ifndef _KINEMATICS_H_
#define _KINEMATICS_H_
#include <math.h>
#include <memory.h>
extern "C"
{
#include "util/linalg.h"
}
#include "stdio.h"
#include "stdbool.h"
#include <stdlib.h>
#define _USE_MATH_DEFINES

#define RADIUS 5
#define N_GIMBALS 3

#define L2 39.28 // l_ow
#define L1 32.66 // l_os

// DH parameters for Franka Emika Panda
#define d1 33.3
#define d3 31.6 // ls
#define d5 38.4 // lw
#define df 10.7
#define a4 8.25 // de
#define a5 -8.25
#define a7 8.80

#define WEA 0.211627

#define shell_points 128

// Struct to hold a kinematics solution
struct kinsolution
{
    double q[7];
    vector_t elbow;
    vector_t wrist;
};

static inline void matrix_print3(mat3x3_t *T)
{
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            printf("%f ", (*T)[i][j]);
        }
        printf("\n");
    }
}

static inline double u_vec_norm(vector_t u)
{
    return sqrt(1 + ((u.x * u.x) / (u.z * u.z)));
}

static inline double intersection_radius(vector_t w)
{
    double d_norm = vec_norm(w);
    return sqrt((L1 * L1) - (0.25) * (d_norm + ((L1 * L1 - L2 * L2) / d_norm)) * (d_norm + ((L1 * L1 - L2 * L2) / d_norm)));
}

static inline vector_t plane_vector(vector_t w)
{
    double tau = 0.5 * (1 + (((L1 * L1) - (L2 * L2)) / (vec_norm(w) * vec_norm(w))));
    return (vector_t){tau * w.x, tau * w.y, tau * w.z};
}

static inline vector_t get_eta_vector(vector_t e, vector_t o)
{
    vector_t eta = vec_cross(o, e);
    return vec_normalize(eta);
}

static inline vector_t get_epsilon_vector(vector_t eta, vector_t o)
{
    return vec_cross(o, eta);
}

static inline double hx(double px, double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return (px + (a / u_norm) * (sin(t - phi) + ((w.x * w.y) / (w.z * d_norm)) * cos(t - phi)));
}

static inline double hy(double py, double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return (py - (((w.x * w.x) / (w.z)) + w.z) * (a / (u_norm * d_norm)) * cos(t - phi));
}

static inline double hz(double pz, double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return (pz + (a / u_norm) * (((w.y / d_norm) * cos(t - phi)) - ((w.x / w.z) * sin(t - phi))));
}

static inline double hpx(double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return (a / u_norm) * (cos(t - phi) - ((w.x * w.y) / (w.z * d_norm)) * sin(t - phi));
}

static inline double hpy(double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return a * ((((w.x * w.x) / w.z) + w.z) * (1 / (u_norm * d_norm)) * sin(t - phi));
}

static inline double hpz(double a, double d_norm, double u_norm, double phi, vector_t w, double t)
{
    return -(a / u_norm) * (((w.y / d_norm) * sin(t - phi)) + ((w.x / w.z) * cos(t - phi)));
}

static inline vector_t toSpherical(vector_t v)
{
    double r = vec_norm(v);
    return (vector_t){r, atan2(v.y, v.x), acos(v.z / r)};
}

static inline vector_t toCartesian(vector_t v)
{
    double vx_dot_sin_v2 = sin(v.z);
    return (vector_t){vx_dot_sin_v2 * cos(v.y), vx_dot_sin_v2 * sin(v.y), v.x * cos(v.z)};
}

static inline vector_t elbow_h(vector_t w, double t)
{
    double phi;
    double d_norm = vec_norm(w);
    double u_norm = u_vec_norm(w);
    vector_t p_vec = plane_vector(w);
    double a = intersection_radius(w);

    if (isCollinear_z(w))
    {
        phi = M_PI_2;
    }
    else
    {
        phi = atan((w.x * d_norm) / (w.y * w.z));
    }
    // Added shoulder to return variable, as shown in python script
    return (vector_t){hx(p_vec.x, a, d_norm, u_norm, phi, w, t), hy(p_vec.y, a, d_norm, u_norm, phi, w, t), hz(p_vec.z, a, d_norm, u_norm, phi, w, t)};
}

static inline vector_t elbow_hp(vector_t w, double t)
{
    double phi;
    double d_norm = vec_norm(w);
    double u_norm = u_vec_norm(w);
    double a = intersection_radius(w);

    vector_t p_vec = plane_vector(w);
    if (isCollinear_z(w))
    {
        phi = M_PI_2;
    }
    else
    {
        phi = atan((w.x * d_norm) / (w.y * w.z));
    }

    return (vector_t){hpx(a, d_norm, u_norm, phi, w, t), hpy(a, d_norm, u_norm, phi, w, t), hpz(a, d_norm, u_norm, phi, w, t)};
}
static inline vector_t check_wrist_pos(vector_t w)
{
    if (w.y == 0)
    {
        w.y += 0.000001;
    }
    if (w.z == 0)
    {
        w.z += 0.000001;
    }
    return w;
}

static inline vector_t get_rotation_matrix_z(quaternion_t q)
{

    double q_norm = sqrt(pow(q.x, 2) + pow(q.y, 2) + pow(q.z, 2) + pow(q.w, 2));

    return (vector_t){(2 * q.x * q.z + 2 * q.y * q.w) / q_norm, (2 * q.y * q.z - 2 * q.x * q.w) / q_norm, ((q.w * q.w) - (q.x * q.x) - (q.y * q.y) + (q.x * q.z)) / q_norm};
}

static inline vector_t get_wrist_position_z(quaternion_t q, vector_t endt, vector_t orientation_z, vector_t eps)
{
    return vec_add(vec_mult(-df, orientation_z), vec_add(vec_mult(a7, eps), endt));
}

// static inline void copium(quaternion_t q, vector_t endt, struct kinsolution *soln)
// {
// vector_t shoulder = {0, 0, d1};
// vector_t wrist = {21.902, 0, 69.727};
// vector_t orientation_z = get_rotation_matrix_z(q);
// // qet is ef_arrow
// vector_t qet = vec_add(vec_mult(-df, orientation_z), endt);

// if ((1 - abs(orientation_z.z)) < 0.01)
//     orientation_z = (vector_t){0, 0, 1};

// // soz
// vector_t soz = toSpherical(orientation_z);

// // ox & oy
// vector_t ox = toCartesian(vec_add(soz, (vector_t){0, 0, -M_PI_2}));
// vector_t oy = vec_normalize(vec_cross(orientation_z, ox));

// // shoulder_plane_main
// vector_t shoulder_plane_main = toCartesian(vec_mult((d3 + d1), vec_add(soz, (vector_t){0, 0, -M_PI_2})));

// // make curves?
// vector_t w_curve[shell_points];
// vector_t elbow_curve[shell_points][shell_points];
// vector_t wrist_curve[shell_points];
// vector_t elbow_plane_curve[shell_points];
// vector_t elbow_plane_curve_prime[shell_points];
// vector_t elbow_plane_curve_normal[shell_points];

// memset(w_curve, 0, sizeof(w_curve));
// memset(elbow_curve, 0, sizeof(elbow_curve));
// memset(wrist_curve, 0, sizeof(wrist_curve));
// memset(elbow_plane_curve, 0, sizeof(elbow_plane_curve));
// memset(elbow_plane_curve_prime, 0, sizeof(elbow_plane_curve_prime));
// memset(elbow_plane_curve_normal, 0, sizeof(elbow_plane_curve_normal));

// for (int i = 0; i < shell_points; i++)
// {
//     double t = (i / shell_points) * 2 * M_PI;
//     double cos_t_, sin_t_;
//     cos_t_ = cos(t);
//     sin_t_ = sin(t);
//     w_curve[i] = vec_mult(a7, vec_add(vec_add(vec_mult(cos_t_, ox), vec_mult(sin_t_, oy)), qet));
//     wrist_curve[i] = elbow_h(wrist, t);
//     elbow_plane_curve[i] = vec_mult(vec_norm(shoulder_plane_main), vec_add(vec_mult(cos_t_, ox), vec_mult(sin_t_, orientation_z)));
//     elbow_plane_curve_prime[i] = vec_sub(vec_mult(cos_t_, orientation_z), vec_mult(sin_t_, ox));
//     elbow_plane_curve_normal[i] = vec_cross(vec_normalize(elbow_plane_curve[i]), elbow_plane_curve_prime[i]);
//     for (int j = 0; j < shell_points; j++)
//     {
//         double t2 = (j / shell_points) * 2 * M_PI;
//         elbow_curve[i][j] = elbow_h(w_curve[i], t2);
//     }
// }

// vector_t de_shoulder_plane_main = vec_add(vec_mult(a4, orientation_z), shoulder_plane_main);

// double dist_shoulder_plane_main = 0;
// double dish_shoulder = 0;
// double dist_shoulder_plane_up = 0;

// for (int i = 0; i < shell_points; i++)
// {
//     double temp;
//     temp = vec_norm(vec_sub(w_curve[i], shoulder_plane_main));
//     if (temp > dist_shoulder_plane_main)
//         dist_shoulder_plane_main = temp;
//     temp = vec_norm(vec_sub(w_curve[i], shoulder));
//     if (temp > dish_shoulder)
//         dish_shoulder = temp;
//     temp = vec_norm(vec_sub(w_curve[i], de_shoulder_plane_main));
//     if (temp > dist_shoulder_plane_up)
//         dist_shoulder_plane_up = temp;
// }

// vector_t eta = get_eta_vector(endt, qet); // is e, endt?? and is o, qet?? gonna assume so but idk goddamit jose
// vector_t eps = get_epsilon_vector(eta, orientation_z);

// // for theta 6
// //  u and v
// vector_t u_hat = toCartesian(vec_add(toSpherical(orientation_z), (vector_t){0, M_PI_2, 0}));
// vector_t v_hat = vec_cross(orientation_z, u_hat);
// vector_t w_curve_hat = vec_normalize(vec_add(vec_add(vec_mult(a7 * (cos(t)), u_hat), vec_mult(sin(t), v_hat))), qet);
// // f_hat
// vector_t f_hat = vec_sub(vec_normalize(F) * t, w_curve_hat);
// // L_hat
// vector_t L_hat = vec_cross(vec_mult(t, vec_normalize(T)), f_hat);

// // calculate Sw
// vector_t sw = ((L2) / sqrt(d5 * d5 + a4 * a4)) * (L2 * f_hat + a4 * L_hat);

// // Joint 5
// soln->q[4] = acos(vec_dot(vec_mult(t, vec_normalize(T)), eps));

// // Joint 6
// soln->q[5] = acos(vec_dot(vec_mult(1 / L2, sw), orientation_z));
//     return 0;
// }
static inline vector_t get_wrist_position(vector_t endf, quaternion_t q)
{
    /*
     * _Summary_:
     *   Calculate the wrist position given the end effector position and orientation
     * _Args_:
     *   endf:   End effector position
     *   q:      End effector orientation
     *
     * _Returns_:
     *   vector_t: Wrist position wrt to the shoulder (-d1)
     */
    vector_t wrist = (vector_t){0.0, 0.0, 0.0};
    vector_t orientation = get_orientation(q);
    vector_t endq = vec_add(endf, orientation); // vec_mult(EE, orientation));

    // check that endt and endf are not collinear
    if (abs(vec_dot(vec_normalize(endq), vec_normalize(endf))) == 1)
    {
        // Here it is done wrt to the shoulder
        endf.z -= d1; // Making the vectors wrt to the shoulder
        endq.z -= d1; // Making the vectors wrt to the shoulder

        vector_t eta = get_eta_vector(endf, endq);
        vector_t epsilon = get_epsilon_vector(eta, orientation);
        wrist = vec_add(vec_mult(a7, epsilon), endf);
    }
    else
    {
        // Here it is done wrt to the base
        vector_t eta = get_eta_vector(endf, endq);
        vector_t epsilon = get_epsilon_vector(eta, orientation);
        wrist = vec_add(vec_mult(a7, epsilon), endf);
        wrist.z -= d1;
    }

    return check_wrist_pos(wrist);
}

static inline double get_joint5_angle(vector_t w, vector_t endf, quaternion_t q, double t)
{ /*
   * _Summary_:
   *    This function determines the 5th joint of the robot.
   *
   * _Args_:
   *    w:      vector_t structure representing the vector from the shoulder to the wrist of the robot
   *    endf:   vector_t structure representing the vector from the base to end effector
   *    q:      quaternion_t structure representing the 4D quaternion of the rotation from the base to the end effector
   *    t:      double representing the shift along the elbow circle
   *
   * _Returns_:
   *   get_joint5_angle: double representing the radians of the 5th joint
   */
    vector_t endq = vec_add(endf, get_orientation(q));
    if (abs(vec_dot(endq, endf)) == 1)
    {
        endf.z -= d1;
        endq.z -= d1;
    }

    vector_t eta = get_eta_vector(endf, endq);
    vector_t elbow_p_hat = vec_mult(1 / intersection_radius(w), elbow_hp(w, t));
    return acos(vec_dot(eta, elbow_p_hat));
}

static inline double get_joint6_angle(vector_t w, vector_t endf, quaternion_t q, double t)
{ /*
   * _Summary_:
   *    This function determines the 6th joint of the robot
   *
   * _Args_:
   *    w:      vector_t structure representing the vector from the shoulder to the wrist of the robot
   *    endf:   vector_t structure representing the vector from the base to end effector
   *    q:      quaternion_t structure representing the 4D quaternion of the rotation from the base to the end effector
   *    t:      double representing the shift along the elbow circle
   *
   * _Returns_:
   *   get_joint6_angle: double representing the radians of the 6th joint
   */

    endf.z -= d1; // Making it wrt to the shoulder
    vector_t orientation = get_orientation(q);

    // End Effector to Elbow vector
    vector_t ee_to_elbow = vec_sub(elbow_h(w, t), endf);
    ee_to_elbow = vec_normalize(ee_to_elbow);

    return acos(vec_dot(orientation, ee_to_elbow)) + WEA;
}

// based on the ith elbow position required, shift the elbow on the elbow circle.
static inline double elbow_shift_jose(int i, double sf, unsigned int elbow_positions)
{ /*
   * _Summary_:
   *    This function determines the circular shift along the elbow circle.
   *
   * _Args_:
   *    i:      int representing the desired elbow position
   *    sf:     double representing the circular shift to the top position of the circle, where the elbow is at its highest. This is used as as reference point.
   *    elbow_positions:      unsigned int representing the total number of possible elbow positions
   *
   * _Returns_:
   *   elbow_shift: double representing the radial shift to the desired elbow position.
   */
    // return (sf - ((1.5) / (elbow_positions - 2)) * (elbow_positions - 2 / 2 - i));
    double shift = - M_PI_2 + i * M_PI / elbow_positions;
    // printf("elbow shift for %d: %0.5f\n", i, shift);
    return shift;
}

static inline bool kin_limit(struct kinsolution *soln)
{
    bool out_of_bounds = false;

    // Check and adjust q[0]
    if (soln->q[0] > 2.606515)
    {
        out_of_bounds = true;
        soln->q[0] = 2.606515;
    }
    else if (soln->q[0] < -2.606515)
    {
        out_of_bounds = true;
        soln->q[0] = -2.606515;
    }

    // Check and adjust q[1]
    if (soln->q[1] > 1.694515)
    {
        out_of_bounds = true;
        soln->q[1] = 1.694515;
    }
    else if (soln->q[1] < -1.694515)
    {
        out_of_bounds = true;
        soln->q[1] = -1.694515;
    }

    // Check and adjust q[2]
    if (soln->q[2] > 2.755665)
    {
        out_of_bounds = true;
        soln->q[2] = 2.755665;
    }
    else if (soln->q[2] < -2.755665)
    {
        out_of_bounds = true;
        soln->q[2] = -2.755665;
    }

    // Check and adjust q[3]
    if (soln->q[3] > -0.14421)
    {
        out_of_bounds = true;
        soln->q[3] = -0.14421;
    }
    else if (soln->q[3] < -2.889995)
    {
        out_of_bounds = true;
        soln->q[3] = -2.889995;
    }

    // Check and adjust q[4]
    if (soln->q[4] > 2.666175)
    {
        out_of_bounds = true;
        soln->q[4] = 2.666175;
    }
    else if (soln->q[4] < -2.666175)
    {
        out_of_bounds = true;
        soln->q[4] = -2.666175;
    }

    // Check and adjust q[5]
    if (soln->q[5] > 4.291055)
    {
        out_of_bounds = true;
        soln->q[5] = 4.291055;
    }
    else if (soln->q[5] < 0.517275)
    {
        out_of_bounds = true;
        soln->q[5] = 0.517275;
    }

    // Check and adjust q[6]
    if (soln->q[6] > 2.865105)
    {
        out_of_bounds = true;
        soln->q[6] = 2.865105;
    }
    else if (soln->q[6] < -2.865105)
    {
        out_of_bounds = true;
        soln->q[6] = -2.865105;
    }

    return out_of_bounds;
}

extern bool ikin(struct kinsolution *soln, vector_t vec_B_EE, quaternion_t quat, int n_variations, int i_variation);

#endif
