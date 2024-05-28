/**
 * @file graph_generator.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Path Planner Algorithm
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "graph_generator.h"

// Local functions
int prConvertGrid(grid_t *grid, CSR_t *graph);

int graph_generate(grid_t *pGrid, graph_t **pGraph, grid_point_t orientation){
    // if(pGrid == NULL) return -1;
    // (*pGraph)->pCSR = csr_new(pGrid->len, pGrid->len*6);
    // return prConvertGrid(pGrid, (*pGraph)->pCSR);
    return -1;
}


int prConvertGrid(grid_t *grid, CSR_t *graph){
    int i, n = 0, f = 0;
    // Initialize the CSR graph
    graph->N[0] = 0;

    for(i = 0; i < grid->len; i++){
        // Spacial Checks (left, right, up, down, front, back) //

        // Get the XYZ coordinate of the chunk
        grid_point_t xyz = grid_point(i, grid->max);
        // if node is invalid, no other connections will be made
        if(!grid_check(grid, xyz)){
            continue;
        }
        
        // Check right, then left
        xyz.x += 1;
        if(xyz.x < grid->max.x){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("right %d ", graph->F[f-1]);
            }
        }
        xyz.x -= 2;
        if(xyz.x >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("left %d ", graph->F[f-1]);
            }
        }
        xyz.x += 1; // reset x

        // Check up, then down
        xyz.z += 1;
        if(xyz.z < grid->max.z){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }
        xyz.z -= 2;
        if(xyz.z >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }
        xyz.z += 1; // reset z

        // Check forwards, then backwards
        xyz.y += 1;
        if(xyz.y < grid->max.y){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }
        xyz.y -= 2;
        if(xyz.y >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }

        xyz.y += 1; // reset y

        // Increment to next node
        n++;
    }
    // graph->N[f+1] = graph->N[f];
    return f;
}
