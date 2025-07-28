/**
 * @file validator.c
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief HPC Collision detection for the Panda
 * @version 3.0
 * @date 2025-05-01
 *
 * @copyright Copyright (c) 2025
 *
 */

// #include "kinematics.h"
#include "analytic_ikin.h"
#include "pathgen.h"
#include "collision.h"
#include "main.h"
#define DEBUG
/**
 * @brief Validate a node in the pathgen
 * @param pPG The pathgen struct
 * @param idx The index of the node to validate
 * @return true if the node is valid, false otherwise
 */

bool pg_validate(struct pathgen *pPG, uint32_t idx)
{
    //if (TEST_TWO_ARRAYS(pPG->invalids, pPG->checked, idx)) {
    if (TEST_BIT(pPG->invalids,idx)&&(TEST_BIT(pPG->checked,idx))){
	if(proc_id == VERTEX_OWNER(idx))printf("Both arrays false");

        return false;
    } 
    if(TEST_BIT(pPG->checked,idx)&&(!TEST_BIT(pPG->invalids,idx))) return true;

    const int lg_elbows = pPG->pGraph->lg_elbow_positions;
    const int n_elbows = pPG->pGraph->n_elbow_positions;
    const int variation = idx & (n_elbows - 1); 
    const uint32_t base_idx = idx >> lg_elbows;
    const vector_t loc = grid_index_to_robot_position(base_idx, pPG->g_max);
    // printf("loc: (%f, %f, %f)\n", loc.x, loc.y, loc.z);
    bool invalid_ikin = get_ikin(loc, pPG->orientation, &pPG->ickin, &pPG->fs_nbt, pPG->u_vals, pPG->v_vals, pPG->v_vals0, pPG->v_vals1, variation, n_elbows);
    
    for (int i=0;i<n_elbows;i++){
        uint32_t adj_idx = (base_idx << lg_elbows) | i;
        if(proc_id != VERTEX_OWNER(adj_idx)) continue;

        #ifdef DEBUG
        // printf("Setting checked %u\n", adj_idx);
        #endif
        if(proc_id == VERTEX_OWNER(adj_idx)) SET_BIT(pPG->checked, adj_idx);
        //if(!invalid_ikin) continue;//if the ikin is valid, no need to check if joints are nan
        if(isnan(pPG->ickin.ikin.J1[i])){
            #ifdef DEBUG
            // printf("Setting invalids %u\n", adj_idx);
            #endif
            if(proc_id == VERTEX_OWNER(adj_idx)) SET_BIT(pPG->invalids, adj_idx);
        }
    }

    if (invalid_ikin){
        #ifdef DEBUG
        if(proc_id == VERTEX_OWNER(idx)) printf("pg_validate %d: is NOT a solution %u (%f %f %f %d)check %d inv %d\n",proc_id, idx, loc.x, loc.y, loc.z, variation,TEST_BIT(pPG->invalids, idx), TEST_BIT(pPG->checked, idx));
        #endif
        return false;
    }
    pPG->pPose->splines[0] = (vector_t){0, 0, 33.3};
    pPG->pPose->splines[1] = pPG->ickin.ckin.P2[variation];
    pPG->pPose->splines[2] = pPG->ickin.ckin.P4[variation];
    pPG->pPose->splines[3] = pPG->ickin.ckin.P5[variation];
    pPG->pPose->splines[4] = pPG->ickin.ckin.P6;
    pPG->pPose->splines[5] = pPG->ickin.ckin.P7;
#ifdef DEBUG
    //if(proc_id == 0) printf(" pgv : checking %zu invalid points against robot arm\n", pPG->pPose->n_invalid_points);
    //if(proc_id == 0) printf(" pgv : robot splines:\n");
    //if(proc_id == 0) printf("  spline[0]: %f %f %f\n", pPG->pPose->splines[0].x, pPG->pPose->splines[0].y, pPG->pPose->splines[0].z);
    //if(proc_id == 0) printf("  spline[1]: %f %f %f\n", pPG->pPose->splines[1].x, pPG->pPose->splines[1].y, pPG->pPose->splines[1].z);
    //if(proc_id == 0) printf("  spline[2]: %f %f %f\n", pPG->pPose->splines[2].x, pPG->pPose->splines[2].y, pPG->pPose->splines[2].z);
    //if(proc_id == 0) printf("  spline[3]: %f %f %f\n", pPG->pPose->splines[3].x, pPG->pPose->splines[3].y, pPG->pPose->splines[3].z);
    //if(proc_id == 0) printf("  spline[4]: %f %f %f\n", pPG->pPose->splines[4].x, pPG->pPose->splines[4].y, pPG->pPose->splines[4].z); 
#endif
    int n_cols = inArm(pPG->pPose);
    if(n_cols != 0){
        if(proc_id == VERTEX_OWNER(idx)) SET_BIT(pPG->invalids, idx);
    }else{
        if(proc_id == VERTEX_OWNER(idx)) printf("pg_validate %d: is a solution %u (%f %f %f %d) inv %d check %d\n",proc_id, idx, loc.x, loc.y, loc.z, variation,TEST_BIT(pPG->invalids, idx), TEST_BIT(pPG->checked, idx));

    }
    #ifdef DEBUG
    if(proc_id == VERTEX_OWNER(idx)) printf("pg_validate %d: %u (%f %f %f %d) inArm returned %d invalid %d checked %d\n",proc_id, idx, loc.x,loc.y,loc.z, variation,n_cols, TEST_BIT(pPG->invalids, idx), TEST_BIT(pPG->checked, idx));
    #endif

    return (n_cols == 0);
    //temporary logic to test if the point is valid
    // if(TEST_BIT(pPG->invalids, idx)) return false;
    // return true;

}
/*
 * @brief Validate the ikin solution for a position in the pathgen
 * @param pPG The pathgen struct
 * @param idx The index of the node to validate
 * @return true if specified variation has an ikin solution, false if not
 */
bool pg_validate_ikin(struct pathgen *pPG, uint32_t idx) {
    const int lg_elbows = pPG->pGraph->lg_elbow_positions;
    const int n_elbows = pPG->pGraph->n_elbow_positions;
    const int variation = idx & (n_elbows - 1); 

    const uint32_t base_idx = idx >> lg_elbows;
    const vector_t loc = grid_index_to_robot_position(base_idx, pPG->g_max);

    //vector_t *spl = pPG->pPose->splines;

    // idx >>= pPG->pGraph->lg_elbow_positions;

    // vector_t loc = grid_index_to_robot_position(idx, pPG->g_max);
    bool valid = true;

    bool invalid_ikin = get_ikin(loc, pPG->orientation, &pPG->ickin, &pPG->fs_nbt, pPG->u_vals, pPG->v_vals, pPG->v_vals0, pPG->v_vals1, variation, n_elbows);
    
    for (int i=0;i<n_elbows;i++){
        uint32_t adj_idx = (base_idx << lg_elbows) | i;
        #ifdef DEBUG
        //printf("Setting checked %u\n", adj_idx);
        #endif
        if(proc_id == VERTEX_OWNER(adj_idx)) SET_BIT(pPG->checked, adj_idx);
        //if(!invalid_ikin) continue;//if the ikin is valid, no need to check if joints are nan
        if(isnan(pPG->ickin.ikin.J1[i])){
            #ifdef DEBUG
            //printf("Setting invalids %u\n", adj_idx);
            #endif
            if(proc_id == VERTEX_OWNER(adj_idx)) SET_BIT(pPG->invalids, adj_idx);
        }
    
    }
    
    #ifdef DEBUG
    if (invalid_ikin){
     if(proc_id==VERTEX_OWNER(idx))   printf("pg_validate_ikin %d: get_ikin is NOT a valid %d ikin %u (%f %f %f %d) check %d inv %d\n",proc_id, isnan(pPG->ickin.ikin.J1[variation]),idx, loc.x, loc.y, loc.z, variation,TEST_BIT(pPG->checked,idx),TEST_BIT(pPG->invalids,idx));
    }else{
	if(proc_id==VERTEX_OWNER(idx)) printf("pg_validate_ikin %d: get_ikin is a valid %d ikin %u (%f %f %f %d) check %d inv %d\n",proc_id,isnan(pPG->ickin.ikin.J1[variation]) ,idx, loc.x, loc.y, loc.z, variation,TEST_BIT(pPG->checked,idx),TEST_BIT(pPG->invalids,idx));

    }
    #endif
    return !invalid_ikin;
}

void pg_validate_all(struct pathgen *pPG, uint32_t idx) {
    
    const int lg_elbows = pPG->pGraph->lg_elbow_positions;
    const int n_elbows = pPG->pGraph->n_elbow_positions;
    const int variation = idx & (n_elbows - 1); 
    const uint32_t base_idx = idx >> lg_elbows;
    uint32_t adj_idx;
    if(proc_id==0) printf("pPG->g_max: %d %d %d\n", pPG->g_max.x, pPG->g_max.y, pPG->g_max.z);
    const vector_t loc = grid_index_to_robot_position(base_idx, pPG->g_max);
    if(proc_id==0) printf("loc: %f %f %f\n", loc.x, loc.y, loc.z);


    MPI_Barrier(MPI_COMM_WORLD);
    //befor ikin, print all bits of adj_idx
    for (int i=0;i<n_elbows;i++){
        adj_idx = (base_idx << lg_elbows ) | i;
        if(proc_id == VERTEX_OWNER(adj_idx)) printf("pg_validate_all %d: before validate: %u check: %d inv: %d\n",proc_id, adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
    }
    MPI_Barrier(MPI_COMM_WORLD);

    get_ikin(loc, pPG->orientation, &pPG->ickin, &pPG->fs_nbt, 
                                     pPG->u_vals, pPG->v_vals, pPG->v_vals0, pPG->v_vals1, 
                                     variation, pPG->pGraph->n_elbow_positions);

    for (int i = 0; i < n_elbows; i++) {
        adj_idx = (base_idx<< lg_elbows ) | i;
	if(proc_id != VERTEX_OWNER(adj_idx)) continue;
        SET_BIT((pPG->checked), adj_idx);
	printf("Setting checked %u check: %d inv: %d\n", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
        if (isnan(pPG->ickin.ikin.J1[i])) {
            printf("pg_validate_all %d: ikin soln has NaN %u (%f %f %f %d)\n", proc_id,idx, loc.x, loc.y, loc.z, i);
            SET_BIT((pPG->invalids), adj_idx);
	    printf("Setting invalids %u check: %d inv: %d\n", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
            continue;
        }

        

        pPG->pPose->splines[0] = (vector_t){0, 0, 33.3};
        pPG->pPose->splines[1] = pPG->ickin.ckin.P2[i];
        pPG->pPose->splines[2] = pPG->ickin.ckin.P4[i];
        pPG->pPose->splines[3] = pPG->ickin.ckin.P5[i];
        pPG->pPose->splines[4] = pPG->ickin.ckin.P6;
        pPG->pPose->splines[5] = pPG->ickin.ckin.P7;

        int collision_result = inArm(pPG->pPose);
        #ifdef DEBUG
        printf("pg_validate_all %d: inArm returned %d for %u elbow %d\n",proc_id, collision_result,adj_idx, i);
        #endif
        
        if (!collision_result) {
            #ifdef DEBUG
            printf("pg_validate_all %d: collision detected %u (%f %f %f %d)\n",proc_id, adj_idx, loc.x, loc.y, loc.z, i);
            #endif
            SET_BIT((pPG->invalids), adj_idx);
            #ifdef DEBUG
            printf("pg_validate_all %d: SET_BIT invalids for adj_idx %u (elbow %d) due to collision check: %d inv: %d\n",proc_id, adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));
            #endif

        } else {
#ifdef DEBUG
            printf("pg_validate_all %d: no collision for %u elbow %d check: %d inv %d\n",proc_id,adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));
	        //RESET_BIT(pPG->invalids,adj_idx);
	    printf("pg_validate_all %d: RESETTING %u elbow %d check: %d inv %d\n",proc_id,adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));
#endif
        }

	    
        //after ikin, print all bits of adj_idx
        //for (int i=0;i<n_elbows;i++){
        //    adj_idx = ((base_idx<<lg_elbows ) ) | i;
        //    printf("pg_validate_all: during validate: %u check: %d inv: %d\n", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
        //}
    


    }

}
