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

#define size_x 37
#define size_y 37
#define size_z 37

// Define the number of nodes in the graph as X*Y*Z (volume)
#define nodes size_x * size_y * size_z
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define edges nodes*6

#ifndef PORT
#define PORT 8080
#endif

int main(int argc, char **argv){

    // Initialize the network connection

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

        // Allocate memory for a new grid
    grid_t *grid = 
        grid_new(((grid_point_t){size_x, size_y, size_z}));

    // grid_place_cube(grid, (grid_point_t){6, 6, 8}, (grid_point_t){30, 48, 24});
    // grid_t *g2 = 
    //     grid_new(((grid_point_t){size_x, size_y, size_z}));

    // Allocate memory for a CSR Graph
    CSR_t *graph = csr_new(
            nodes,
            edges
        );
    
    grid_point_t start = {2, 3, 5}, target = {1, 8, 7};
    GridPoint s, t;
    grid_point__init(&s);
    grid_point__init(&t);
    s.x = start.x;
    s.y = start.y;
    s.z = start.z;
    t.x = target.x;
    t.y = target.y;
    t.z = target.z;
    
    printf("Generating Search request:\n");
    printf("Start: (%d %d %d)\n", s.x, s.y, s.z);
    printf("Target: (%d %d %d)\n", t.x, t.y, t.z);

    SearchRequest * request = malloc(sizeof(SearchRequest));
    search_request__init(request);
    request->n_grid_data = grid->len;
    request->grid_data = (int*)grid->array;
    request->target = &t;
    request->start = &s;

    printf("Generated message..\n Grid Len %ld\n", request->n_grid_data);


    size_t tx_buffer_len = search_request__get_packed_size(request);
    printf("Packed Size: %ld\n", tx_buffer_len);
    uint8_t * tx_buffer = malloc(tx_buffer_len);
    search_request__pack(request, tx_buffer);
    network_write(soc, tx_buffer, tx_buffer_len);


    csr_free(&graph);
    network_close(soc);
    grid_free(&grid);

return 0;
}
