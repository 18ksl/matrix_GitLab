/**
 * @file collision.c
 * @author 
 * @brief HPC Collision detection for the Kuka Panda
 * @version 0.1
 * @date 2024-06-24
 * 
 * @copyright Copyright (c) 2024
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
//#define DEBUG
#include "collision.h"
#include "pathgen.h"

/*
* Possible Improvements:
*   - Remove the current 0-th element of the axis_joints and operators arrays
*   - Might need to add more padding to the limits than just the radius to include all the data points
*/


static inline void map_to_origin(struct pose *pPose)
{
    /*
    * _Summary_:
    *   We take the vector represented by each joint to be a vector pointing from the previous joint to 
    *   the current joint. So here we take that vector and map it to the origin by subtracting the
    *   coordinates of the previous joint from the current joint. Giving us teh spline vectors bound to
    *   the origin.
    * 
    * _Args_:
    *   joints:         vector_t pointer to the array of joint vector_ts.
    *   num_joints:     unsigned int representing the number of joints in the robot arm
    * 
    * _Returns_:
    *   axis_joints:    vector_t pointer to the array of joint vector_ts mapped to the origin.
    */

    if (pPose == NULL){
        fprintf(stderr, "Map to origin pose null\n");
        #if !defined NO_MPI
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
        #endif
    }

    pPose->axis_splines[0] = (vector_t){0, 0, 0};

    for (unsigned int i = 1; i < N_GIMBALS; i++){
        pPose->axis_splines[i] = (vector_t){
            pPose->splines[i].x - pPose->splines[i - 1].x, 
            pPose->splines[i].y - pPose->splines[i - 1].y, 
            pPose->splines[i].z - pPose->splines[i - 1].z
        };
    }

}

static inline void get_major_bounds(vector_t *splines, size_t n_splines, struct limits *lims)
{
    /*
    * _Summary_:
    *   This function calculates the bounds of the robot arm. The bounds are the minimum and maximum values
    *   of x, y, and z for the arm. The bounds are calculated by taking the minimum and maximum values of
    *   x, y, and z for the arm and subtracting the radius of the arm to the minimum value and adding the
    *   radius from the maximum value.
    * 
    * _Args_:
    *   splines:    vector_t pointer to the array of joint vector_ts mapped to the origin.
    *   radius:     unsigned int representing the radius of the robot arm.
    *   num_joints: unsigned int representing the number of joints in the robot arm
    * 
    * _Returns_:
    *   bounds:     double pointer to the array of bounds of length 6.
    */

    lims->max.x = splines[0].x;   // max_x
    lims->min.x = splines[0].x;   // min_x
    lims->max.y = splines[0].y;   // max_y
    lims->min.y = splines[0].y;   // min_y
    lims->max.z = splines[0].z;   // max_z
    lims->min.z = splines[0].z;   // min_z

    for (unsigned int i = 0; i < n_splines; i++)
    {
        // Find the minimum and maximum values of x, y, and z for the arm
        if (splines[i].x < lims->min.x) // min_x
            lims->min.x = splines[i].x;
        if (splines[i].x > lims->max.x) // max_x
            lims->max.x = splines[i].x;

        if (splines[i].y < lims->min.y) // min_y
            lims->min.y = splines[i].y;
        if (splines[i].y > lims->max.y) // max_y
            lims->max.y = splines[i].y;

        if (splines[i].z < lims->min.z) // min_z
            lims->min.z = splines[i].z;
        if (splines[i].z > lims->max.z) // max_z
            lims->max.z = splines[i].z;
    }

    // OjO: We might want more padding for the bounds than just the radius
    lims->min.x -= RADIUS;
    lims->max.x += RADIUS;
    lims->min.y -= RADIUS;
    lims->max.y += RADIUS;
    lims->min.z -= RADIUS;
    lims->max.z += RADIUS;
}

static inline void get_minor_bounds(struct pose *pPose)
{
    /*
    * _Summary_:
    *   This function calculates the bounds for the splines of the arm. The bounds are the minimum and maximum 
    *   values of x, y, and z for the splines. The bounds are calculated by taking the minimum and maximum values 
    *   of x, y, and z for the arm and subtracting the radius of the arm to the minimum value and adding the
    *   radius from the maximum value.
    * 
    * _Args_:
    *   splines:    vector_t pointer to the array of joint vector_ts mapped to the origin.
    *   radius:     unsigned int representing the radius of the robot arm.
    *   num_joints: unsigned int representing the number of joints in the robot arm
    * 
    * _Returns_:
    *   bounds:     2D double array pointer of shape (number_of_joints - 1)x6.
    */

    // Define the 2D array to hold the bounds of the robot arm
    // Rows are the splines and Columns are the bounds of the joints
    struct limits *spline_bounds = pPose->minor_limits;
    if(!spline_bounds){
        fprintf(stderr, "Error allocating memory | Spline Bounds");
        #if !defined NO_MPI
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
        #endif
    }

    for (unsigned int i = 1; i < N_GIMBALS; i++) {   
        // Setup splines to check
        vector_t current_splines[2];
        current_splines[0] = pPose->splines[i - 1];
        current_splines[1] = pPose->splines[i];
        // Get bounds of splines
        get_major_bounds(current_splines, 2, &spline_bounds[i-1]);
    }
}

void generate_operators(struct pose *pPose)
{
    /*
    * _Summary_:
    *   This function generates the operators for the robot arm. The operators are the matrices that
    *   rotate the robot arm splines about the axis of the spline.
    * 
    * _Args_:
    *   axis_splines:   vector_t pointer to the array of axis splines.
    *   num_joints:     unsigned int representing the number of joints in the robot arm.
    * 
    * _Returns_:
    *   operators:  3D vector_t array pointer of shape (number_of_joints)x3x3.
    */

    mat3x3_t *operators = pPose->operators;
    vector_t * axis_splines = pPose->axis_splines;

    for (unsigned int i = 0; i < N_GIMBALS; i++){

        vector_t axis_vec;
        vector_t axis_spline_norm;
        vector_t u1, u2;

        // Check if the spline is colinear with the x-axis
        if (vec_colinear(axis_splines[i]))
        {
            axis_vec = (vector_t){0, 1, 0};
        }
        else
        {
            axis_vec = (vector_t){1, 0, 0};
        }

        // Calculate the cross product of the axis spline and the axis vector
        axis_spline_norm = vec_normalize(axis_splines[i]);

        u1 = vec_cross(axis_spline_norm, axis_vec);
        u1 = vec_normalize(u1);

        u2 = vec_cross(axis_spline_norm, u1);
        //u2 = vec_normalize(u2); // DO I NEED THIS?

        operators[i][0][0] = u1.x;
        operators[i][0][1] = u1.y;
        operators[i][0][2] = u1.z;

        operators[i][1][0] = u2.x;
        operators[i][1][1] = u2.y;
        operators[i][1][2] = u2.z;
        
        operators[i][2][0] = axis_spline_norm.x;
        operators[i][2][1] = axis_spline_norm.y;
        operators[i][2][2] = axis_spline_norm.z;

    }
}

unsigned int inCylinder(vector_t spline, mat3x3_t *operator, vector_t point)
{
    /*
    * _Summary_:
    *   This function checks if a point is within a cylinder.
    * 
    * _Args_:
    *   spline:     vector_t structure representing the spline of the robot arm.
    *   operator:   vector_t pointer to the columns of the operators for the current spline of the robot arm.
    *   point:      vector_t structure representing the point to check if it is within the cylinder.
    *   radius:     unsigned int representing the radius of the robot arm.
    * 
    * _Returns_:
    *   int: unsigned int representing if the point is within the cylinder.
    */

    vector_t new_basis_point = matrix_dot(operator, &point);
    
    double spline_length = vec_norm(spline);
    double cyl = (new_basis_point.x * new_basis_point.x) + (new_basis_point.y * new_basis_point.y);
    if( (cyl <= (double)(RADIUS*RADIUS))     &&
        (new_basis_point.z <= spline_length) &&
        (new_basis_point.z >= 0))            {
            return 1;
        }
    return 0;
}

// Returns 1 if the point is within the major limits of the arm
static inline unsigned int checkMajors(struct limits *major_limits, vector_t point){
    if(point.x < major_limits->min.x)
        return 0;
    if(point.x > major_limits->max.x)
        return 0;
    if(point.y < major_limits->min.y)
        return 0;
    if(point.y > major_limits->max.y)
        return 0;
    if(point.z < major_limits->min.z)
        return 0;
    if(point.z > major_limits->max.z)
        return 0;
    return 1;
}

unsigned int inSpline(struct pose *pPose, vector_t point){
    /*
    * _Summary_:
    *   This function checks if a point is within the spline of the robot arm.
    * 
    * _Args_:
    *   splines:        vector_t pointer to the array of joint vector_ts.
    *   axis_splines:   vector_t pointer to the array of axis splines; which are the joint vector_ts mapped to the origin.
    *   point:          vector_t structure representing the point to check if it is within the spline.
    *   operators:      2D vector_t array pointer of shape (number_of_joints)x3x3 representing the operators for the robot arm.
    *   major_limits:   double pointer to the array of bounds of length 6 representing the major bounds of the robot arm.
    *   spline_limits:  2D double array pointer of shape (number_of_joints - 1)x6 representing the minor bounds of the robot arm.
    *   radius:         unsigned int representing the radius of the robot arm.
    *   num_joints:     unsigned int representing the number of joints in the robot arm.
    * 
    * _Returns_:
    *   int: unsigned int representing if the point is within the spline.
    */
    for (unsigned int i = 1; i < N_GIMBALS; i++){
        // Check if the point is within the minor bounds of the spline
        if (point.x < pPose->minor_limits[i - 1].min.x)
            continue;
        if(point.x > pPose->minor_limits[i - 1].max.x)
            continue;
        if(point.y < pPose->minor_limits[i - 1].min.y)
            continue;
        if(point.y > pPose->minor_limits[i - 1].max.y)
            continue;
        if(point.z < pPose->minor_limits[i - 1].min.z)
            continue;
        if(point.z > pPose->minor_limits[i - 1].max.z)
            continue;
        // Shift the point to the origin by the same as the axis spline
        vector_t shifted_point = (vector_t){
            point.x - pPose->splines[i - 1].x,
            point.y - pPose->splines[i - 1].y,
            point.z - pPose->splines[i - 1].z
        };


        // Check if the point is within the cylinder
        if (inCylinder(pPose->axis_splines[i], &pPose->operators[i], shifted_point))
            return 1;
    }
    return 0;
}

unsigned int inArm(struct pose *pPose){
    /*
    * _Summary_:
    *   This function checks if a point is within the spline of the robot arm.
    * 
    * _Args_:
    *   splines:            vector_t pointer to the array of joint vector_ts.
    *   random_points:      vector_t pointer to the array of random points to check if they are within the spline.
    *   radius:             unsigned int representing the radius of the robot arm.
    *   num_joints:         unsigned int representing the number of joints in the robot arm.
    *   num_rand_points:    unsigned int representing the number of random points to check if they are within the spline.
    *   num_valid_points:   unsigned int pointer to the number of valid points within the spline.
    * 
    * _Returns_:
    *   points_inSpline:    vector_t pointer to the array of points that are within the spline.
    */
	
    if(!pPose) {
        #ifdef DEBUG
        if(proc_id == 0) printf("inArm: pPose is NULL\n");
        #endif
        return 0;
    }
    if(!pPose->invalid_points || pPose->n_invalid_points == 0) {
        #ifdef DEBUG
        if(proc_id == 0) printf("inArm: no invalid_points or n_invalid_points=0\n");
        #endif
        return 0;
    }

    #ifdef DEBUG
    if(proc_id == 0) printf("inArm: checking %zu invalid points against robot arm\n", pPose->n_invalid_points);
    if(proc_id == 0) printf("inArm: robot splines:\n");
    if(proc_id == 0) printf("  spline[0]: %f %f %f\n", pPose->splines[0].x, pPose->splines[0].y, pPose->splines[0].z);
    if(proc_id == 0) printf("  spline[1]: %f %f %f\n", pPose->splines[1].x, pPose->splines[1].y, pPose->splines[1].z);
    if(proc_id == 0) printf("  spline[2]: %f %f %f\n", pPose->splines[2].x, pPose->splines[2].y, pPose->splines[2].z);
    if(proc_id == 0) printf("  spline[3]: %f %f %f\n", pPose->splines[3].x, pPose->splines[3].y, pPose->splines[3].z);
    if(proc_id == 0) printf("  spline[4]: %f %f %f\n", pPose->splines[4].x, pPose->splines[4].y, pPose->splines[4].z);



    #endif
    unsigned int num_valid_points_idx = 0;
    map_to_origin(pPose);
    generate_operators(pPose);
    get_major_bounds(pPose->splines, N_GIMBALS, &pPose->major_limits);
    get_minor_bounds(pPose);

    #ifdef DEBUG
    if(proc_id == 0) printf("inArm: major bounds: x[%f,%f] y[%f,%f] z[%f,%f]\n", 
                           pPose->major_limits.min.x, pPose->major_limits.max.x,
                           pPose->major_limits.min.y, pPose->major_limits.max.y,
                           pPose->major_limits.min.z, pPose->major_limits.max.z);
    #endif
    int points_checked = 0;
    int points_in_bounds = 0;
    int points_in_spline = 0;

    for (unsigned int i = 0; i < pPose->n_invalid_points; i++)
    {
        points_checked++;
        // Check that the point is within major bounds
        if(!checkMajors(&pPose->major_limits, pPose->invalid_points[i])) {
            continue;
        }
        points_in_bounds++;
        
        // Check if the point is within a spline
        if (inSpline(pPose, pPose->invalid_points[i])) {
            points_in_spline++;
            #ifdef DEBUG
            if(proc_id == 0) printf("inArm: COLLISION DETECTED with point %f %f %f\n", 
                                   pPose->invalid_points[i].x, pPose->invalid_points[i].y, pPose->invalid_points[i].z);
            #endif
            return 1;
        }
    }
    
    #ifdef DEBUG
    if(proc_id == 0) printf("inArm: checked %d points, %d in bounds, %d in spline, returning 0\n", 
                           points_checked, points_in_bounds, points_in_spline);
    #endif
    return 0;
}


size_t check_invalids(grid_t *pGrid, vector_t **invalids){
    *invalids = (vector_t*)malloc(pGrid->len*sizeof(vector_t));
    size_t n_invalids = 0;
    for(int g_gbl = 0; g_gbl < pGrid->len; g_gbl++){
        if(pGrid->array[g_gbl] <= 0)
            (*invalids)[n_invalids++] = grid_index_to_robot_position(g_gbl, pGrid->max);
    }
    return n_invalids;
}



