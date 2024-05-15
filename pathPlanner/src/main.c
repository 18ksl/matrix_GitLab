/**
 * @file main.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#define _BENCHMARK

#include <stdio.h>
#include "grid.h"
#include "csr.h"
#include "planner.h"
#include "network.h"
#ifdef _BENCHMARK
    #include <time.h>
#endif

#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

#include "packer.h"

#define size_x 100
#define size_y 100
#define size_z 100

// Define the number of nodes in the graph as X*Y*Z (volume)
#define nodes size_x * size_y * size_z
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define edges nodes*6


int main(int argc, char **argv){

    // Initialize the network connection
    network_t *net = network_open(8080);

    for(;;){
    /****************** BEGIN RX GRID *********************/
        printf("Waiting for connection\n");
        network_socket_t soc = network_accept(net);

        // Allocate memory for a new grid
        grid_t *grid = 
            grid_new(((grid_point_t){size_x, size_y, size_z}));

        // Allocate memory for a CSR Graph
        CSR_t *graph = csr_new(
                nodes,
                edges 
                );
        printf("Receiving data..\n");

        int arrOut_size = (grid->len +31)/32;

        int *data = malloc(arrOut_size*sizeof(int));

        read(soc, data, arrOut_size);
        unpackArray(data, (int*)grid->array, grid->len);
        // Receive start and end points
        grid_point_t start = {1, 2, 3}, target = {4, 5, 6};

        network_read(soc, &start, sizeof(grid_point_t));
        network_read(soc, &target, sizeof(grid_point_t));

        printf("Start Node (%d %d %d)\n", start.x, start.y, start.z);
        printf("Target Node (%d %d %d)\n", target.x, target.y, target.z);

    /****************** END RX GRID *********************/
    /************** BEGIN CSR CONVERSION ****************/
        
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

    /************** END CSR CONVERSION ****************/
    /************** BEGIN GRAPH SEARCH ****************/
        printf("Searching Graph\n");
        int * parents = planner_path_parents(graph, grid_idx(start, grid->max));
        path_t *path =  planner_trace_parents(parents, grid_idx(start, grid->max), grid_idx(target, grid->max), 20);
        if(parents != NULL){
            printf("freeing parents\n");
            free(parents);
            parents = NULL;
        }
        printf("Sending Data back..\n");
        printf("Path Stats: Len %ld\n", path->len);
        network_write(soc, &path->len, sizeof(size_t));
        network_write(soc, path->endeffector, path->len*sizeof(int));
        network_write(soc, path->elbow, path->len*sizeof(int));
        planner_free(&path);
        // Spacial array is no longer needed 
        grid_free(&grid);
        csr_free(&graph);
        network_close(soc);
    }

    network_free(&net);

    return 0;
}
