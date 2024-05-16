/**
 * @file test.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Disregard this file.. For testing purposes only
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include "grid.h"
#include "csr.h"
#include "planner.h"

#define _BENCHMARK
#ifdef _BENCHMARK
    #include <time.h>
#endif

// Enable this define to print debug messages
// #define _DEBUGPRINT

#define size_x 100
#define size_y 100
#define size_z 100

// Define the number of nodes in the graph as X*Y*Z (volume)
#define nodes size_x * size_y * size_z
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define edges nodes*6


int test(int argc, char **argv){

    // Generate a sample 3D array
    grid_t *grid = 
        grid_new(((grid_point_t){size_x, size_y, size_z}));
    // Generate a Cube in the array (for testing)
    // grid_place_cube(
    //         &grid,
    //         ((grid_point_t){2, 2, 2}),
    //         ((grid_point_t){1, 1, 1})
    //         );

    // Allocate memory for a CSR Graph
    CSR_t *graph;

    graph = csr_new(
            nodes,
           edges 
            );
    
#ifdef _BENCHMARK
    // Get the starttime of the algorithm
    clock_t begin = clock();
#endif

    int connected_edges = planner_conversion(grid, graph);

#ifdef _BENCHMARK
    // Get the endtime of the algorithm
    clock_t end = clock();
    // Compute and print runtime
    double runtime = (double)(end-begin)/CLOCKS_PER_SEC;
    printf("Graph Generation Runtime: %lf ms\n", runtime*1000);
#endif

    printf("Verticies: %d Connected Edges: %d/%d\n", graph->V, connected_edges, graph->E);

    /* ---------- START BFS ---------- */
    // Get the grid array index of the start node
    int start_node = grid_idx((grid_point_t){0, 0, 0}, grid->max);

#ifdef _BENCHMARK
    // Get the starttime of the algorithm
    begin = clock();
#endif
    int *parents = planner_path_parents(graph, start_node);
#ifdef _BENCHMARK
    // Get the endtime of the algorithm
    end = clock();
    // Compute and print runtime
    runtime = (double)(end-begin)/CLOCKS_PER_SEC;
    printf("Graph Search Runtime: %lf ms\n", runtime*1000);
#endif

    // Get the grid array index of the end node
    int tx =1, ty = 3, tz = 2;
    int target = grid_idx((grid_point_t){tx, ty, tz}, grid->max);
    printf("Target Node: %d: (%d %d %d)\n",target, tx, ty, tz);
    
    // Run Traceback on the grid search
    path_t * path = planner_trace_parents(parents, start_node, target, 20);
    planner_trace(path, grid->max);
    // Free the parents array
    free(parents);

    /* ---------- END BFS ---------- */

    // Spacial array is no longer needed 
    grid_free(&grid);

    csr_free(&graph);
    
    return 0;
}
