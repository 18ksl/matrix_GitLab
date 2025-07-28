/**
 * @file backtrace.c
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief Code to turn a set of graph points into a path
 * @version 3.1
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 *
 */
#include "main.h"
#include "pathgen.h"
// #include "kinematics.h"
#include "float.h"
#include "libcomm/structs/stack.h"
//#define DEBUG
// #include "collision.h" //added for chcking, delete

/**
 * @brief Generates a path from the node stack by converting each node to a robot pose
 * 
 * This function takes the stack of nodes from the path search and converts each node
 * into a robot pose that includes position, joint angles, and elbow configuration.
 * The nodes are processed in reverse order (from target to start) to create the final path.
 * 
 * @param pPG Pointer to the pathgen structure containing the node stack and graph
 * @return void, but sets pPG->path to the generated path array
 */
void pg_gen_path(struct pathgen *pPG){
    // Get the number of nodes in the path and the stack data
    size_t n_path = pPG->node_path->length;
    uint32_t *stack = pPG->node_path->data;

    // Allocate memory for the path array of robot poses
    rpose_t *pPath = malloc(n_path*sizeof(rpose_t));
    if(!pPath){
        fprintf(stderr, "failed to allocate array for path");
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
    }
    pPG->path = pPath;
    #ifdef DEBUG
    MPI_Barrier(MPI_COMM_WORLD);
    // Allocate IKIN/CKIN structures
    if(proc_id == 0) printf("backtrace\n");
    #endif
    ickin_t sol;
    const int n_elbow = pPG->pGraph->n_elbow_positions;
    
    // Allocate CKIN vectors
    vector_t *P2 = malloc(n_elbow * sizeof(vector_t));
    vector_t *P3 = malloc(n_elbow * sizeof(vector_t));
    vector_t *P4 = malloc(n_elbow * sizeof(vector_t));
    vector_t *P5 = malloc(n_elbow * sizeof(vector_t));
    
    // Allocate IKIN arrays
    double *J1 = malloc(n_elbow * sizeof(double));
    double *J2 = malloc(n_elbow * sizeof(double));
    double *J3 = malloc(n_elbow * sizeof(double));
    double *J4 = malloc(n_elbow * sizeof(double));
    double *J5 = malloc(n_elbow * sizeof(double));
    double *J6 = malloc(n_elbow * sizeof(double));
    double *J7 = malloc(n_elbow * sizeof(double));

    // Check all allocations
    if (!P2 || !P3 || !P4 || !P5 || !J1 || !J2 || !J3 || !J4 || !J5 || !J6 || !J7) {
        fprintf(stderr, "Failed to allocate memory for IKIN/CKIN structures\n");
        free(P2); free(P3); free(P4); free(P5);
        free(J1); free(J2); free(J3); free(J4); free(J5); free(J6); free(J7);
        free(pPath);
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
        return;
    }

    // Assign pointers to structure
    sol.ckin.P2 = P2;
    sol.ckin.P3 = P3;
    sol.ckin.P4 = P4;
    sol.ckin.P5 = P5;
    sol.ikin.J1 = J1;
    sol.ikin.J2 = J2;
    sol.ikin.J3 = J3;
    sol.ikin.J4 = J4;
    sol.ikin.J5 = J5;
    sol.ikin.J6 = J6;
    sol.ikin.J7 = J7;

    const int lg_elbow = pPG->pGraph->lg_elbow_positions;
    const int elbow_mask = n_elbow - 1;
    size_t valid_poses = 0;

    // Process each node in the path
    for (size_t i = 0; i < n_path; i++) {
        uint32_t node = stack[i];
        uint32_t gid = node >> lg_elbow;
        uint32_t eid = node & elbow_mask;

        // Get robot position
        vector_t p = grid_index_to_robot_position(gid, pPG->g_max);

        // Calculate inverse kinematics
        if (get_ikin(p, pPG->orientation, &sol, &pPG->fs_nbt, 
                     pPG->u_vals, pPG->v_vals, pPG->v_vals0, pPG->v_vals1, 
                     (int)eid, n_elbow)) {
            if (proc_id == 0) {
                printf("Failed to find valid solution for node %d (%f, %f, %f)\n", 
                       node, p.x, p.y, p.z);
            }
            break;
        }

        // Store pose information directly
        rpose_t *pRp = &pPath[valid_poses++];
        pRp->position = p;
        pRp->joints[0] = J1[eid];
        pRp->joints[1] = J2[eid];
        pRp->joints[2] = J3[eid];
        pRp->joints[3] = J4[eid];
        pRp->joints[4] = J5[eid];
        pRp->joints[5] = J6[eid];
        pRp->joints[6] = J7[eid];
        pRp->elbow_shift = eid;

        if (proc_id == 0) {
            printf("%zu: %d (%0.1f %0.1f %0.1f) eid: %d\n", 
                   valid_poses-1, node, p.x, p.y, p.z, eid);
        }
    }

    // Free allocated memory
    free(P2); free(P3); free(P4); free(P5);
    free(J1); free(J2); free(J3); free(J4); free(J5); free(J6); free(J7);

    // Resize the path array if some poses were invalid
    if (valid_poses < n_path) {
        rpose_t *new_path = realloc(pPath, valid_poses * sizeof(rpose_t));
        if (new_path || valid_poses == 0) {
            pPG->path = new_path;
        }
    }
}
void pg_gen_empty_path(struct pathgen *pPG){
    // Allocate memory for the path array of robot poses
    rpose_t *pPath = malloc(sizeof(rpose_t));
    if(!pPath){
        fprintf(stderr, "failed to allocate array for path");
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
    }
    else
        pPG->path = pPath;
    rpose_t *pRp = pPath;
    memcpy(&pRp->joints, pPG->q, sizeof(vec7d_t)); 
}


