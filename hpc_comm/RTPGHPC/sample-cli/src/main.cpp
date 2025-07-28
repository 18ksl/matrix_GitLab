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

#include "main.hpp"

// System includes
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

// Common includes

extern "C"
{
#include "libcomm/structs/grid.h"
#include "libcomm/util/benchmark.h"
#include "libcomm/defs/coordinates.h"
#include "libcomm/defs/definitions.h"
#include "libcomm/comms/msgs.h"
}
#include <inttypes.h>

// Define Grid sizes
#define SIZE_X 100
#define SIZE_Y 100
#define SIZE_Z 100

#define RAY_LEN 500

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
#endif

// Number of iterations to send and recv grid + responce
#define LOOP_ITERATIONS 1

// Time to wait for initialization in ms
#define INIT_TIME 1500

int main(int argc, char **argv)
{

    /************* BEGIN Network Init *****************/
    int status = 0, valread = 0, soc = 0;
    struct sockaddr_in serv_addr;
    if ((soc = socket(AF_INET, SOCK_STREAM, 0)) < 0)
    {
        perror("socket");
        exit(EXIT_FAILURE);
    }

    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(PORT);

    if (inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0)
    {
        perror("invalid address");
        exit(EXIT_FAILURE);
    }

    if ((status = connect(soc, (struct sockaddr *)&serv_addr, sizeof(serv_addr))) < 0)
    {
        perror("connection failed");
        exit(EXIT_FAILURE);
    }

    long long time_connect = UTCTimeMS();
    printf("Connected to server at %lld\n", time_connect);

    /************* END Network Init *****************/

    /****************** BEGIN GRID INIT *********************/

    // Allocate memory for client side grid (test grid)
    grid_t *pGrid =
        grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

    // grid_place_cube(pGrid, {3, 3, 3}, {7, 7, 7});

    /****************** END GRID INIT *********************/

    /****************** BEGIN Send Init Message *********************/

    msg_init_t initMsg;
    initMsg.header.msgtype = eMSGINIT;
    initMsg.grid_size = pGrid->max;
    memcpy(&initMsg.grid_size, &pGrid->max, sizeof(cartesian_t));
    // initMsg.grid_size = pGrid->max;
    initMsg.grid_len = pGrid->len;
    initMsg.n_elbow_variations = 8U;

    // Init message can be sent in one block
    send(soc, &initMsg, sizeof(msg_init_t), 0);

    /****************** END Send Init Message *********************/


 /****************** BEGIN GET BLASTER INFO *********************/
 vector_t ray_values[RAY_LEN]; // 6 metres

 // Read coordinates from output2_unique.txt file
 FILE *coord_file = fopen("output2_unique.txt", "r");
 if (coord_file == NULL) {
     printf("Error: Could not open output2_unique.txt\n");
     return 1;
 }

 double x, y, z;
 int counter = 0;

 // Read each line from the file
//  while (fscanf(coord_file, "%lf,%lf,%lf", &x, &y, &z) == 3) {
//      // Check if coordinates are within grid bounds
//      if (x < -SIZE_X / 2 || x > (SIZE_X / 2)-1 || y < -SIZE_Y / 2 || y > (SIZE_Y / 2)-1 || z < 0 || z > SIZE_Z-1)
//          continue;
  
//      pGrid->array[grid_robot_position_to_index((vector_t){x, y, z}, pGrid->max)] = 0;
//      counter++;
//  }

//  fclose(coord_file);
//  printf("Set %d positions to 0 from output2_unique.txt\n", counter);


 /****************** END GET BLASTER INFO *********************/

 /****CONSTANT POINTS FOR TESTING */
    // for (int x = 30-5; x <= 30+5; x++) {
    //     for(int y = 0-5; y <= 0+5; y++){
    //         for (int z = 59-5; z <= 59+5; z++) {
    //             int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pGrid->max) << ((int)log(initMsg.n_elbow_variations)) | 0;//0th elbow position
    //             // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
    //             int spatial_idx = i >> (int)log(initMsg.n_elbow_variations);
    //             vector_t temp = grid_index_to_robot_position(spatial_idx, (cartesian_t){SIZE_X,SIZE_Y,SIZE_Z});
    //             int elbow_pos = i & (8 - 1);
    //             printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
    //             i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
    //             pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pGrid->max)] = 0;
    //         }
    //     }
    // }


    long long t_setup = UTCTimeMS();

    // Wait 2 seconds for grid initialization
    while ((t_setup + INIT_TIME) > UTCTimeMS())
    {
        asm("nop");
    }

    // Get the time before the transmit loop starts
    long long time_init = UTCTimeMS();

    // Setup iteration time recording
    long long *iteration_times = (long long *)malloc(LOOP_ITERATIONS * sizeof(long long));
    long long max_time = 0, min_time = 9999999;
    int max_time_iter = 0, min_time_iter = 0;

    // Keep the connection to the server and run LOOP_ITERATIONS requests
    for (int iter = 0; iter < LOOP_ITERATIONS; iter++)
    {

        long long time_request_init = UTCTimeMS();

        // Test Start and target coordinates
        vector_t start = {25, 0, 59},
                 target = {25, 0, 65};
        printf("Generating Search request:\n");
        printf("Start: (%0.1f %0.1f %0.1f)\n", start.x, start.y, start.z);
        printf("Target: (%0.1f %0.1f %0.1f)\n", target.x, target.y, target.z);

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;
        requestMsg.start = start;
        requestMsg.target = target;
        requestMsg.hitting_end_effector = 0;
        double init_q[7] = {0.0, -0.785, 0.0, -1.571, 0.0, 1.571, 0.785};
        memcpy(requestMsg.q, init_q, sizeof(init_q));
         // Quanternian Orientation of End Effector (EE)
        requestMsg.orientation = (quaternion_t){0.92396, -0.3825, 0, 0};

        // Elbow Shift must be between 0 and (ELBOW_ORIENTATIONS-1)
        // (ELBOW_ORIENTATIONS is set up on the HPC side)
        requestMsg.elbow_shift = 3;
        size_t packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        size_t msg_size = MSG_SIZE(msg_request_t) + packed_size * sizeof(uint32_t);
        printf("Packed Size: %ld\n", msg_size);

        long long request_time = UTCTimeMS();

        // Send
        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, packed_size * sizeof(uint32_t), 0);
        // END Send Request

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);
        FREE(requestMsg.packed_grid);

        // WAIT for server responce

        // Receive Server Responce in two parts..
        msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));
        // Receive main message
        recv(soc, pResp, sizeof(msg_response_t), MSG_WAITALL);
        // Allocate and receive the path
        pResp->path = (rpose_t *)malloc(pResp->n_path * sizeof(rpose_t));
        recv(soc, pResp->path, pResp->n_path * sizeof(rpose_t), MSG_WAITALL);

        long long responce_time = UTCTimeMS();
        printf("Took %lld ms to receive responce to request %d\n", responce_time - request_time, iter);

        // Display the path to the console
        rpose_t *pPath = pResp->path;
        for (int i = 1; i < pResp->n_path; i++)
        {
            vec7d_t *vec = &pPath[i].joints;
            vector_t p = pPath[i].position;
            printf("%i: %0.2f %0.2f %0.2f %0.2f %0.2f %0.2f %0.2f ", i,
                   (*vec)[0], (*vec)[1], (*vec)[2], (*vec)[3], (*vec)[4], (*vec)[5], (*vec)[6]);
            printf("(%0.0f %0.0f %0.0f) %d\n", p.x, p.y, p.z, pPath[i].elbow_shift);
        }

        FREE(pResp->path);
        FREE(pResp);

        // Track iteration times
        long long tResponce = responce_time - request_time;

        iteration_times[iter] = tResponce;

        if (tResponce > max_time)
        {
            max_time = tResponce;
            max_time_iter = iter;
        }
        if (tResponce < min_time && tResponce > 5)
        {
            min_time = tResponce;
            min_time_iter = iter;
        }
        // WAIT 3 SECONDS ///////////////////////////////////////////////////////////////////
        sleep(3);
    }

    long long time_final = UTCTimeMS();

    printf("Program Runtime: %lld ms\n", time_final - time_init);
    printf("Average runtime per cycle = %lf\n", (double)(time_final - time_init) / (double)LOOP_ITERATIONS);

    printf("Max time %lld, min time: %lld\n", max_time, min_time);

    long long quarter_time = 0;
    for (int i = 0; i < LOOP_ITERATIONS / 4; i++)
    {
        quarter_time += iteration_times[i];
    }
    quarter_time /= (LOOP_ITERATIONS / 4);
    printf("First Quarter Average: %lld ms\n", quarter_time);

    quarter_time = 0;
    for (int i = LOOP_ITERATIONS / 4; i < LOOP_ITERATIONS / 2; i++)
    {
        quarter_time += iteration_times[i];
    }
    quarter_time /= (LOOP_ITERATIONS / 4);

    printf("Second Quarter Average: %lld ms\n", quarter_time);

    quarter_time = 0;
    for (int i = LOOP_ITERATIONS / 2; i < LOOP_ITERATIONS * 3 / 4; i++)
    {
        quarter_time += iteration_times[i];
    }
    quarter_time /= (LOOP_ITERATIONS / 4);

    printf("Third Quarter Average: %lld ms\n", quarter_time);

    quarter_time = 0;
    for (int i = LOOP_ITERATIONS * 3 / 4; i < LOOP_ITERATIONS; i++)
    {
        quarter_time += iteration_times[i];
    }
    quarter_time /= (LOOP_ITERATIONS / 4);

    printf("Fourth Quarter Average: %lld ms\n", quarter_time);

    close(soc);
    grid_free(&pGrid);
    FREE(iteration_times);

    return 0;
}
