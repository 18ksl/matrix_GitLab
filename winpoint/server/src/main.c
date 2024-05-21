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
#include "main.h"
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "narval.pb-c.h"
#include <mpi.h>

#define size_x 100
#define size_y 100
#define size_z 100

// Define the number of nodes in the graph as X*Y*Z (volume)
#define nodes size_x * size_y * size_z
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define edges nodes*6

// Must match client program
#define rx_buffer_len 2000022L


int main(int argc, char **argv){

    int provided;
    MPI_Init_thread(&argc, &argv, MPI_THREAD_SERIALIZED, &provided);

    if(provided > MPI_THREAD_SERIALIZED){
        perror("Thread level insufficient");
        abort();
    }

    int proc_id, proc_num;
    MPI_Comm_rank(MPI_COMM_WORLD, &proc_id);
    MPI_Comm_size(MPI_COMM_WORLD, &proc_num);

    if(proc_id == 0){
        // Initialize the network connection
        network_t *net = network_open(8080);


        for(;;){
            /****************** BEGIN RX GRID *********************/
            printf("Waiting for connection\n");
            network_socket_t soc = network_accept(net);

            struct timespec start_clock;
            clock_gettime(CLOCK_REALTIME, &start_clock);

            // Allocate memory for a new grid
            grid_t *grid = malloc(sizeof(grid_t));
            grid->len = grid->len = size_x * size_y * size_z;
            grid->max = (grid_point_t){size_x, size_y, size_z};

            // Allocate memory for a CSR Graph
            CSR_t *graph = csr_new(
                    nodes,
                    edges 
                    );

            uint8_t * rx_buffer = malloc(rx_buffer_len);
            // ssize_t rx_size = recv(soc, rx_buffer ,rx_buffer_len, MSG_PEEK);
            // printf("RX Size: %ld\n", rx_buffer_len);
            ssize_t rx_size = recv(soc, rx_buffer, rx_buffer_len, MSG_WAITALL);
            printf("%ld/%ld bytes read from network\n", rx_size, rx_buffer_len);
            SearchRequest * request = search_request__unpack(NULL, rx_size, rx_buffer);

            if(request == NULL){
                perror("request NULL");
                exit(EXIT_FAILURE);
            }
            // Load the grid from the message
            if(request->grid_data == NULL){
                perror("Grid NULL");
                exit(EXIT_FAILURE);
            }
            if(request->n_grid_data != grid->len){
                printf("WARN: Grid length mismatch %ld != %ld\n", grid->len, request->n_grid_data);
            }

            grid->array = (unsigned int *)request->grid_data;
            grid->len = request->n_grid_data;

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

            printf("Start Node (%d %d %d)\n", start.x, start.y, start.z);
            printf("Target Node (%d %d %d)\n", target.x, target.y, target.z);

            /****************** END RX GRID *********************/
            /************** BEGIN CSR CONVERSION ****************/

            // Get the starttime of the algorithm
            double time_graph_generation = clock();

            int connected_edges = planner_conversion(grid, graph);

            // Get the endtime of the algorithm
            BENCHMARK(time_graph_generation);

            printf("Graph Generation Runtime: %lf ms\n", time_graph_generation);
            printf("Verticies: %d Connected Edges: %d/%d\n", graph->V, connected_edges, graph->E);

            /************** END CSR CONVERSION ****************/

            /************** BEGIN GRAPH SEARCH ****************/

            int start_idx = grid_idx(start, grid->max);
            // printf("Searching Graph from %d\n", start_idx);

            // Get the starttime of the algorithm
            double begin_path = clock();

            int * parents = planner_path_parents(graph, start_idx);
            path_t *path =  planner_trace_parents(parents, start_idx, grid_idx(target, grid->max), 200);

            // Get the endtime of the algorithm
            BENCHMARK(begin_path);
            // printf("Graph Search Runtime: %lf ms\n", begin_path);

            if(parents != NULL){
                // printf("freeing parents\n");
                free(parents);
                parents = NULL;
            }
            // printf("Sending Data back..\n");
            // printf("Path Stats: Len %ld\n", path->len);

            // runtime = (double)(end-begin)/CLOCKS_PER_SEC;
            // printf("\t\tProgram Runtime: %lf ms\n", runtime*1000);

            SearchResponse * response = malloc(sizeof(SearchResponse));
            search_response__init(response);
            // Copy over request data
            response->target = request->target;
            response->start = request->target;

            response->n_path_elbow = path->len;
            response->path_elbow = path->elbow;
            response->n_path_endeffector = path->len;
            response->path_endeffector = path->endeffector;
            response->has_path_length = 1;
            response->path_length = path->len;
            response->has_compute_ms = 1;
            response->compute_ms = begin_path + time_graph_generation;
            response->has_timestamp = 1;
            response->timestamp = clock();

            size_t tx_buffer_len = search_response__get_packed_size(response);
            // printf("Packed Size: %ld\n", tx_buffer_len);
            uint8_t * tx_buffer = malloc(tx_buffer_len);
            search_response__pack(response, tx_buffer);
            send(soc, tx_buffer, tx_buffer_len, 0);

            // Free all dynamically allocated memory
            FREE(response);
            FREE(rx_buffer);
            FREE(tx_buffer);
            search_request__free_unpacked(request, NULL);
            planner_free(&path);
            csr_free(&graph);
            close(soc);
            FREE(graph);
            printf("\n");

        }

        network_free(&net);
    }
    printf("Process %d / %d exiting\n", proc_id, proc_num);
    MPI_Finalize();

    return 0;
}
