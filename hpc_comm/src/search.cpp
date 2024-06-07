/**
 * @file main.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io) and Kieran Lachmansingh
 * @brief
 * @version 0.1
 * @date 2024-06-04
 *
 * @copyright Copyright (c) 2024
 *
 */

// Custom includes
#include "hpc_comm/comms.hpp"
#include "hpc_comm/main.hpp"
#include "messages_cpp/msg/searchresp.hpp"
#include "messages_cpp/msg/searchreq.hpp"



// System includes
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "rclcpp/rclcpp.hpp"


// Common includes
#include <time.h>
extern "C"
{
#include "grid.h"
#include "util/benchmark.h"
#include "util/coordinates.h"
#include "util/definitions.h"
}

// Define Grid sizes
#define SIZE_X 100
#define SIZE_Y 100
#define SIZE_Z 100

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
#endif

// Number of iterations to send and recv grid + responce
#define LOOP_ITERATIONS 200
using namespace std::chrono_literals;

class SearchNode : public rclcpp::Node
{
public:
    SearchNode()
        : Node("search_node")
    {
        // Run initialization of network and save socket
        init();

        publisher_ = this->create_publisher<messages_cpp::msg::Searchresp>("Search_Response", 10);

        subscription_ = this->create_subscription<messages_cpp::msg::Searchreq>(
            "Search_Request", 10, std::bind(&SearchNode::search_request, this, std::placeholders::_1));
    }

private:
    void search_request(const messages_cpp::msg::Searchreq &msg)
    {
        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        // zero out some sections of the grid
        pGrid->array[55] = 0;
        pGrid->array[97] = 0;
        pGrid->array[1234] = 0;
        grid_place_cube(pGrid, (cartesian_t){3, 5, 7}, (cartesian_t){23, 77, 44});

        /****************** END GRID INIT *********************/

        /****************** BEGIN Send Init Message *********************/
        uint8_t *init_buff;
        size_t n_init_buff = comms_initConnection(pGrid, &init_buff);

        send(soc, &n_init_buff, sizeof(size_t), 0);
        send(soc, init_buff, n_init_buff, 0);

        FREE(init_buff);

        /****************** END Send Init Message *********************/

        // Get the time before the transmit loop starts
        long long time_init = UTCTimeMS();

        long long *iteration_times = (long long *)malloc(LOOP_ITERATIONS * sizeof(long long));
        long long max_time = 0, min_time = 9999999;
        int max_time_iter = 0, min_time_iter = 0;

        for (int iter = 0; iter < LOOP_ITERATIONS; iter++)
        {

            long long time_request_init = UTCTimeMS();

            cartesian_t start = {3, 5, 7}, target = {12, 18, 27};
            printf("Generating Search request:\n");
            printf("Start: (%d %d %d)\n", start.x, start.y, start.z);
            printf("Target: (%d %d %d)\n", target.x, target.y, target.z);

            // Send a request
            uint8_t *request_buffer;
            size_t request_buffer_len = comms_packRequest(pGrid, start, target, (quaternion_t){0, 0, 0, 0}, 0, &request_buffer);

            printf("Packed Size: %ld\n", request_buffer_len);

            long long request_time = UTCTimeMS();

            send(soc, &request_buffer_len, sizeof(size_t), 0);
            send(soc, request_buffer, request_buffer_len, 0);
            // END Send Request

            printf("Request sent at %lld\n", request_time);
            printf("Took %lld ms to generate request\n", request_time - time_request_init);
            if (request_buffer != NULL)
            {
                free(request_buffer);
                request_buffer = NULL;
            }

            // WAIT for server responce

            // Server only responds with OK
            // @WARN UNIMPL

            uint8_t rx_buf[4] = {0, 0, 0, 0};
            while (rx_buf[0] != 'O' && rx_buf[1] != 'K')
                recv(soc, rx_buf, 3, MSG_WAITALL);
            printf("%s\n", rx_buf);

            long long responce_time = UTCTimeMS();
            printf("Took %lld ms to receive responce to request %d\n", responce_time - request_time, iter);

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
    }
    void init()
    {
        /************* BEGIN Network Init *****************/
        int status, valread, soc;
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
    }
    rclcpp::Publisher<messages_cpp::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<messages_cpp::msg::Searchreq>::SharedPtr subscription_;
    int soc;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}