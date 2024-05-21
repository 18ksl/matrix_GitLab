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
#include <stdio.h>
#include "grid.h"
#include "csr.h"
#include "path.h"
#include "main.h"
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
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

#ifndef PORT
#define PORT 8080
#endif

long long cur_time(void){
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000 + (long long)tv.tv_usec / 1000;
}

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

    long long time_connect = cur_time();
    printf("Connected to server at %lld\n", time_connect);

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
    
    long long time_request_init = cur_time();
    grid_point_t start = {0, 0, 0}, target = {5, 5, 5};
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
    request->has_timestamp = 1;
    request->timestamp = (long int)(cur_time() & 0xFFFFFFFF);

    printf("Generated message..\n Grid Len %ld\n", request->n_grid_data);


    size_t tx_buffer_len = search_request__get_packed_size(request);
    printf("Packed Size: %ld\n", tx_buffer_len);
    uint8_t * tx_buffer = malloc(tx_buffer_len);
    search_request__pack(request, tx_buffer);
    long long request_time = cur_time();
    send(soc, tx_buffer, tx_buffer_len, 0);

    printf("Request sent at %lld\n", request_time);
    printf("Took %lld ms to generate request\n", request_time - time_request_init);

    printf("Waiting for data RX..\n");

    size_t rx_buffer_len = nodes*sizeof(int);
    uint8_t * rx_buffer = malloc(rx_buffer_len);
    ssize_t rx_size = recv(soc, rx_buffer, rx_buffer_len, 0);
    long long time_rx = cur_time();
    SearchResponse * response = search_response__unpack(NULL, rx_size, rx_buffer);

    printf("Response Received:\n");

    long long time_response = cur_time();

    printf("Time to receive: %lld ms\n", time_rx - request_time);
    printf("Time to unpack: %lld ms\n", time_response - time_rx);

    path_t path;
    if(response->has_path_length)
        path.len = response->path_length;
    else
        path.len = response->n_path_endeffector;

    path.endeffector = response->path_endeffector;
    path.elbow = response->path_elbow;
    if(response->has_compute_ms){
        printf("Compute took %d ms\n", response->compute_ms);
        printf("Time to copy rx data: %lld ms\n", time_rx - request_time - response->compute_ms);
        printf("Network Round trip time: %lld ms\n", time_response-time_connect-response->compute_ms);
    }
    
    // planner_trace(&path, grid->max);

    csr_free(&graph);
    close(soc);
    grid_free(&grid);

return 0;
}
