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
#include "main.h"
#include "comms.h"
#include <time.h>
#include "util/benchmark.h"
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "narval.pb-c.h"

#define SIZE_X 100
#define SIZE_Y 100
#define SIZE_Z 100

// Define the number of nodes in the graph as X*Y*Z (volume)
#define NUM_NODES ( SIZE_X * SIZE_Y * SIZE_Z )
// Define the number of edges in the graph as each node having 6 edges (up, down, left, right , ...)
#define NUM_EDGES NUM_NODES*6

#ifndef PORT
#define PORT 8080
#endif

static inline long long cur_time(void){
    return UTCTimeMS();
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
    
        // Allocate memory for client side grid
    grid_t *grid = 
        grid_new(((grid_point_t){SIZE_X, SIZE_Y, SIZE_Z}));

    grid->array[55] = 0;
    grid->array[97] = 0;
    grid->array[1234] = 0;
    grid_place_cube(grid, (grid_point_t){3, 5, 7}, (grid_point_t){23, 77, 44});

    // Send init message
    BufferUpdate * pInitMsg = malloc(sizeof(BufferUpdate));
    buffer_update__init(pInitMsg);
    pInitMsg->grid_max_x = SIZE_X;
    pInitMsg->grid_max_y = SIZE_Y;
    pInitMsg->grid_max_z = SIZE_Z;
    pInitMsg->grid_length = grid->len;

    size_t n_init_packed = buffer_update__get_packed_size(pInitMsg);
    uint8_t *init_buff = malloc(n_init_packed);
    buffer_update__pack(pInitMsg, init_buff);
    send(soc, &n_init_packed, sizeof(n_init_packed), 0);
    send(soc, init_buff, n_init_packed, 0);


    long long time_init = cur_time();

    int num_transmits = 10000;

    for(int _ = 0; _ < num_transmits; _++){
        long long time_request_init = cur_time();

        grid_point_t start = {3, 5, 7}, end = {12, 18, 27};
        printf("Generating Search request:\n");
        printf("Start: (%d %d %d)\n", start.x, start.y, start.z);
        printf("Target: (%d %d %d)\n", end.x, end.y, end.z);
        

        SearchRequest * request = malloc(sizeof(SearchRequest));
        search_request__init(request);
        request->has_timestamp = 1;
        // request->start_point = grid_idx(start, grid->max);
        // request->end_point = grid_idx(end, grid->max);

        request->timestamp = UTCTimeMS();//(long int)(cur_time() & 0xFFFFFFFF);
        // request->update_chunks[1] = chunk2;
        // request->grid_length = grid->len;
        request->n_grid_data = comms_packGrid(grid, &request->grid_data);
        printf("Packed Grid Length %ld\n", request->n_grid_data);

        // request->grid_max_x = SIZE_X;//(uint32_t)grid->max.x;
        // request->grid_max_y = SIZE_Y;//(uint32_t)grid->max.y;
        // request->grid_max_z = SIZE_Z;//(uint32_t)grid->max.z;
        // request->has_grid_max_x = 1;
        // request->has_grid_max_y = 1;
        // request->has_grid_max_z = 1;

        size_t tx_buffer_len = search_request__get_packed_size(request);
        printf("Packed Size: %ld\n", tx_buffer_len);
        uint8_t * tx_buffer = malloc(tx_buffer_len);
        search_request__pack(request, tx_buffer);
        long long request_time = cur_time();
        send(soc, &tx_buffer_len, sizeof(size_t), 0);
        send(soc, tx_buffer, tx_buffer_len, 0);

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);
        
        uint8_t rx_buf[4];
        while(rx_buf[0] != 'O' && rx_buf[1] != 'K')
            recv(soc, rx_buf, 3, MSG_WAITALL);
        printf("%s\n", rx_buf);

        long long responce_time = cur_time();
        printf("Took %lld ms to receive responce to request %d\n", responce_time - request_time, _);

        clock_t time_delay_start = clock();
        clock_t time_delay_current = clock()-1000*CLOCKS_PER_SEC/1000;

        while(time_delay_start > time_delay_current){
            time_delay_current = clock()-20*CLOCKS_PER_SEC/1000;
        };


    }

    long long time_final = cur_time();

    printf("Program Runtime: %lld ms\n", time_final - time_init);
    printf("Average runtime per cycle = %lf\n", (double)(time_final - time_init)/(double)num_transmits);

    close(soc);
    grid_free(&grid);

    return 0;

}
