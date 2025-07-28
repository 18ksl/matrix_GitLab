/**
 * @file init.c
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief Path Generation Initializer
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 *
 */

#include "pathgen.h"

/**
 * @brief Initialize the pathgen structure
 * 
 * @param pPH The pathgen structure
 */
//#define DEBUG
void pg_init(struct pathgen *pPH){
    // Initialize the invalid_points array for collision detection
    pPH->pPose->n_invalid_points = 0;
    memset(pPH->pPose->invalid_points, 0, pPH->pPose->n_invalid_points*sizeof(unsigned long));
    pPH->left_point=0;
    pPH->right_point=0;
    memset(pPH->open, 0, pPH->n_packed*sizeof(unsigned long));
    memset(pPH->closed, 0, pPH->n_packed*sizeof(unsigned long));
    memset(pPH->invalids, 0, pPH->n_packed*sizeof(unsigned long));
    memset(pPH->checked, 0, pPH->n_packed*sizeof(unsigned long));
    // Logic taken from grid_unpack
    for(size_t i = 0; i < pPH->g_len; i++){
        // If point is invalid
        if(!((pPH->packed_grid[i/32] & (1U << (i % 32))) > 0)){
            // i is the spacial index

            // All elbow positions need to avoid invalid points
            vector_t temp=grid_index_to_robot_position(i, pPH->g_max);
            // Calculate spatial index and elbow position
            
            int elbow_pos = i & (pPH->pGraph->n_elbow_positions - 1);
            
            // Print information about the invalid point
            for(int e=0;e<pPH->pGraph->n_elbow_positions;e++){
                // Mark checked in checked array
                SET_BIT(pPH->checked, i<<pPH->pGraph->lg_elbow_positions|e);
                // Mark as invalid in the invalids array
                SET_BIT(pPH->invalids, i<<pPH->pGraph->lg_elbow_positions|e);
                #ifdef DEBUG
                if (proc_id==0) printf("UNPACK: Invalid point at index %ld(spatial %ld,elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
                   i<<pPH->pGraph->lg_elbow_positions|e, i, e, temp.x, temp.y, temp.z);
                #endif
            }
            
            if(temp.y<0) pPH->left_point++; 
	        else if (temp.y>0) pPH->right_point++;
            pPH->pPose->invalid_points[pPH->pPose->n_invalid_points++] = temp;

            // vector_t temp = grid_index_to_robot_position(i, pPH->g_max);
            // printf("idx %ld %0.3f %0.3f %0.3f\n",i-1, pPH->invalid_points[i-1].x,pPH->invalid_points[i-1].y,pPH->invalid_points[i-1].z);
            // printf("temp %0.1f %0.1f %0.1f\n",temp.x,temp.y,temp.z);
        }
    }
    //add in fake ray at elbow
    // for(int y=-30;y<30;y++){
    //     pPH->pPose->invalid_points[pPH->pPose->n_invalid_points++] = (vector_t){18, y+26, 69};
    // }
}
