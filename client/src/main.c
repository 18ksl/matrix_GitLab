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
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "packer.h"

#define size_x 100
#define size_y 100
#define size_z 100

#define PORT 8080

// Define the number of nodes in the graph as X*Y*Z (volume)
#define nodes size_x * size_y * size_z
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define edges nodes*6


int main(int argc, char **argv){

    // Initialize the network connection
    // network_t *net = network_open(8080);
 int status, valread, soc;
    struct  sockaddr_in serv_addr;
    if((soc = socket(AF_INET, SOCK_STREAM, 0)) < 0){
        perror("socket");
        exit(EXIT_FAILURE);
    }

    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(PORT);

    if(inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0){
        perror("invalid address");
        exit(EXIT_FAILURE);
    }

    if((status = connect(soc, (struct sockaddr*)&serv_addr, sizeof(serv_addr))) < 0){
        perror("connection failed");
        exit(EXIT_FAILURE);
    }

    /****************** BEGIN RX GRID *********************/

    // network_socket_t soc = network_accept(net);

    // Allocate memory for a new grid
    grid_t *grid = 
        grid_new(((grid_point_t){size_x, size_y, size_z}));

    grid_place_cube(grid, (grid_point_t){6, 6, 8}, (grid_point_t){30, 48, 24});

    CSR_t *graph = csr_new(nodes, edges);
    int ce = planner_conversion(grid, graph);
    printf("Grid Length: %ld\n", grid->len);
    printf("Verticies: %d Connected Edges: %d/%d\n", graph->V, ce, graph->E);

    
    // int arrOut_size = (grid->len +31)/32;

    printf("Sending Data..\n");
    // int *data = malloc(arrOut_size*sizeof(int));
    // packArray((int*)grid->array, data, grid->len);
    // send(soc, data, arrOut_size, 0);

    network_write_grid(soc, grid);

    // Receive start and end points
    grid_point_t start = {2, 3, 5}, target = {1, 8, 7};
    network_write(soc, &start, sizeof(grid_point_t));
    network_write(soc, &target, sizeof(grid_point_t));
    printf("Start Node (%d %d %d)\n", start.x, start.y, start.z);
    printf("Target Node (%d %d %d)\n", target.x, target.y, target.z);
    /****************** END TX GRID *********************/
    printf("waiting for path..\n");
    path_t *path = malloc(sizeof(path_t));

    network_read(soc, &path->len, sizeof(size_t));

    path->elbow = malloc(path->len*sizeof(int));
    path->endeffector = malloc(path->len*sizeof(int));

    network_read(soc, path->endeffector, path->len*sizeof(int));
    network_read(soc, path->elbow, path->len*sizeof(int));

    planner_trace(path, grid->max);

    // Spacial array is no longer needed 
    grid_free(&grid);
    network_close(soc);


    
    
    return 0;
}
