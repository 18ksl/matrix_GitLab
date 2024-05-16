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

#include "narval.pb-c.h"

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

        // grid_t *g2 = 
        //     grid_new(((grid_point_t){size_x, size_y, size_z}));

        // Allocate memory for a CSR Graph
        CSR_t *graph = csr_new(
                nodes,
                edges 
                );
        printf("Receiving data..\n");
        printf("Grid Length: %ld\n", grid->len);

        // int arrOut_size = (grid->len +31)/32;

        // int *data = malloc(arrOut_size*sizeof(int));

        // read(soc, data, arrOut_size);
        // unpackArray(data, (int*)grid->array, grid->len);
        // if(data != NULL){
        //     free(data);
        //     data = NULL;
        // }

        // grid_place_cube(grid, (gririd_point_t){6, 6, 8}, (grid_point_t){30, 48, 24});

        size_t rx_buffer_len = nodes*10*sizeof(int);
        uint8_t * rx_buffer = malloc(rx_buffer_len);
        ssize_t rx_size = network_read(soc, rx_buffer, rx_buffer_len);
        printf("%ld/%ld bytes read from network\n", rx_size, rx_buffer_len);
        SearchRequest * request = search_request__unpack(NULL, rx_size, rx_buffer);
        
        // Load the grid from the message
        if(request->grid_data == NULL){
            perror("Grid NULL");
            exit(EXIT_FAILURE);
        }
        if(request->n_grid_data != grid->len){
            printf("WARN: Grid length mismatch %ld != %ld\n", grid->len, request->n_grid_data);
            // free(grid->array);
            // grid->len = request->n_grid_data;
            // grid->array = malloc(grid->len*sizeof(int));
            // printf("New grid length: %ld\n", grid->len);
        }
        memcpy(grid->array, request->grid_data, request->n_grid_data);
        // Receive start and end points
        grid_point_t start = {0, 0, 0}, target = {0, 0, 0};
        if(request->start != NULL){
            start.x = request->start->x;
            start.y = request->start->y;
            start.z = request->start->z;
        }
        if(request->target != NULL){
            target.x = request->target->x;
            target.y = request->target->y;
            target.z = request->target->z;
        }
        // Unpacked data no longer needed
        // search_request__free_unpacked(request, NULL);
        // if(rx_buffer != NULL){
        //     free(rx_buffer);
        //     rx_buffer = NULL;
        //     rx_buffer_len = 0;
        // }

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
        int start_idx = grid_idx(start, grid->max);
        printf("Searching Graph from %d\n", start_idx);

#ifdef _BENCHMARK
        // Get the starttime of the algorithm
        clock_t begin_path = clock();
#endif

        int * parents = planner_path_parents(graph, start_idx);
        path_t *path =  planner_trace_parents(parents, start_idx, grid_idx(target, grid->max), 20);

#ifdef _BENCHMARK
        // Get the endtime of the algorithm
        end = clock();
        // Compute and print runtime
        runtime = (double)(end-begin_path)/CLOCKS_PER_SEC;
        printf("Graph Search Runtime: %lf ms\n", runtime*1000);
#endif

        if(parents != NULL){
            printf("freeing parents\n");
            free(parents);
            parents = NULL;
        }
        printf("Sending Data back..\n");
        printf("Path Stats: Len %ld\n", path->len);

        runtime = (double)(end-begin)/CLOCKS_PER_SEC;
        printf("\t\tProgram Runtime: %lf ms\n", runtime*1000);

        // network_write(soc, &path->len, sizeof(size_t));
        // network_write(soc, path->endeffector, path->len*sizeof(int));
        // network_write(soc, path->elbow, path->len*sizeof(int));
        planner_free(&path);
        // Spacial array is no longer needed 
        // grid_free(&g2);
        csr_free(&graph);
        network_close(soc);
        grid_free(&grid);
    }

    network_free(&net);

    return 0;
}
