

// System includes
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "messages_cpp/srv/search.hpp"
#include <cstdlib>
#include <stddef.h>
#include <malloc.h>
#include <memory.h>

// Common includes
#include "common/grid.h"
#include "common/comms.h"
#include <time.h>
#include "common/util/benchmark.h"
#include "common/util/coordinates.h"
#include "common/narval.pb-c.h"

// Define Grid sizes
#define SIZE_X 100
#define SIZE_Y 100
#define SIZE_Z 100

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8080
#endif

// Number of iterations to send and recv grid + responce
#define LOOP_ITERATIONS 200

// define benchmark and free
#define BENCHMARK(timestamp) timestamp = (1000.00 * (double)(clock() - timestamp) / CLOCKS_PER_SEC)

#define FREE(arr)    \
    if (arr != NULL) \
    {                \
        free(arr);   \
        arr = NULL;  \
    }

void search(const std::shared_ptr<messages_cpp::srv::Search::Request> ros_request,
            std::shared_ptr<messages_cpp::srv::Search::Response> ros_response, int soc)
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Incoming search request\nstart: %0.2f %0.2f %0.2f"
                                              "\ntarget: %0.2f %0.2f %0.2f",
                ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z,
                ros_request->target.position.x, ros_request->target.position.y, ros_request->target.position.z);

    /****************** BEGIN RX GRID *********************/

    // Allocate memory for client side grid (test grid)
    grid_t *pGrid =
        grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

    // zero out some sections of the grid
    pGrid->array[55] = 0;
    pGrid->array[97] = 0;
    pGrid->array[1234] = 0;
    grid_place_cube(pGrid, (cartesian_t){3, 5, 7}, (cartesian_t){23, 77, 44});

    // BEGIN Send init message
    BufferUpdate *pInitMsg = (BufferUpdate*) malloc(sizeof(BufferUpdate));
    buffer_update__init(pInitMsg);
    pInitMsg->grid_max_x = SIZE_X;
    pInitMsg->grid_max_y = SIZE_Y;
    pInitMsg->grid_max_z = SIZE_Z;
    pInitMsg->grid_length = pGrid->len;

    size_t n_init_packed = buffer_update__get_packed_size(pInitMsg);
    uint8_t *init_buff = malloc(n_init_packed);
    buffer_update__pack(pInitMsg, init_buff);
    send(soc, &n_init_packed, sizeof(n_init_packed), 0);
    send(soc, init_buff, n_init_packed, 0);

    if (init_buff != NULL)
    {
        free(init_buff);
        init_buff = NULL;
    }

    if (pInitMsg != NULL)
    {
        free(pInitMsg);
        pInitMsg = NULL;
    }
    // END Send init message

    // Get the time before the transmit loop starts
    long long time_init = UTCTimeMS();

    long long *iteration_times = malloc(LOOP_ITERATIONS * sizeof(long long));
    long long max_time = 0, min_time = 0;
    int max_time_iter = 0, min_time_iter = 0;

    for (int iter = 0; iter < LOOP_ITERATIONS; iter++)
    {

        long long time_request_init = UTCTimeMS();

        cartesian_t start = {3, 5, 7}, target = {12, 18, 27};
        printf("Generating Search request:\n");
        printf("Start: (%d %d %d)\n", start.x, start.y, start.z);
        printf("Target: (%d %d %d)\n", target.x, target.y, target.z);

        uint8_t *request_buffer;
        size_t request_buffer_len = comms_packRequest(pGrid, {ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z},
                                                      {ros_request->target.position.x, ros_request->target.position.y, ros_request->target.position.z},
                                                      {ros_request->start.orientation.x, ros_request->start.orientation.y, ros_request->start.orientation.z, ros_request->start.orientation.w},
                                                      0, &request_buffer);

        printf("Packed Size: %ld\n", request_buffer_len);

        long long request_time = UTCTimeMS();

        send(soc, &request_buffer_len, sizeof(size_t), 0);
        send(soc, request_buffer, request_buffer_len, 0);

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);
        if (request_buffer != NULL)
        {
            free(request_buffer);
            request_buffer = NULL;
        }

        // WAIT for server responce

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
        if (tResponce < min_time)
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

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sending back successful response.");
    // ros_response->path = ros_request->a + ros_request->b;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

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

    std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("search_request_client");
    auto service_callback = [&soc](const std::shared_ptr<messages_cpp::srv::Search::Request> request,
                                   std::shared_ptr<messages_cpp::srv::Search::Response> response)
    {
        search(request, response, soc);
    };
    auto service = node->create_service<messages_cpp::srv::Search>("search", service_callback);

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ready to send to HPC.");

    rclcpp::spin(node);
    rclcpp::shutdown();
}