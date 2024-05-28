
/**
 * @file server.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief TCP server that allows client connections
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "server.h"
#include "comms.h"
#include "narval.pb-c.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

server_instance_t *server_init(int port){
    server_instance_t *pInstance = malloc(sizeof(server_instance_t));
    pInstance->port = port;
    int opt = 1;

    if((pInstance->port_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0){
        perror("setsockopt");
        exit(EXIT_FAILURE);
    }

    if(setsockopt(pInstance->port_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt))){
        perror("setsockopt");
        exit(EXIT_FAILURE);
    }

    pInstance->address.sin_family = AF_INET;
    pInstance->address.sin_addr.s_addr = INADDR_ANY;
    pInstance->address.sin_port = htons(port);

    if(bind(pInstance->port_fd, (struct sockaddr*)&pInstance->address, sizeof(pInstance->address)) < 0){
        perror("bind");
        exit(EXIT_FAILURE);
    }

    if(listen(pInstance->port_fd, 6) < 0){
        perror("listen");
        exit(EXIT_FAILURE);
    }

    return pInstance;
}

int server_connect(server_instance_t *pInstance, grid_t **pGrid){
    socklen_t addrlen = sizeof(pInstance->address);
    int socket = 0;
    int x = (socket = accept(pInstance->port_fd, (struct sockaddr*)&pInstance->address, &addrlen));
    if(x < 0) return x;
    pInstance->socket = socket;

    // Assume that the first transmission is a grid_info message
    BufferUpdate *gridInfo = NULL;
    ssize_t rx_bytes = -1;
    size_t  buffer_len = 0;
    rx_bytes = recv(pInstance->socket, &buffer_len, sizeof(size_t), MSG_WAITALL);
    // printf("Client sent %ld init bytes\n", rx_bytes);
    if(rx_bytes < 0) return -1;
    uint8_t *buffer = malloc(sizeof(buffer_len));
    rx_bytes = recv(pInstance->socket, buffer, buffer_len, MSG_WAITALL);
    
    // printf("Client sent init message %ld bytes\n", rx_bytes);
    gridInfo = buffer_update__unpack(NULL, rx_bytes, buffer);
    // printf("grid info addr %ld\n", gridInfo);
    if(gridInfo == NULL) return -1;

    if((*pGrid) == NULL)
        (*pGrid) = malloc(sizeof(grid_t));
    
    (*pGrid)->len = gridInfo->grid_length;
    (*pGrid)->max.x = gridInfo->grid_max_x;
    (*pGrid)->max.y = gridInfo->grid_max_y;
    (*pGrid)->max.z = gridInfo->grid_max_x;
    (*pGrid)->array = NULL;

    if(buffer != NULL){
        free(buffer);
    }
    buffer_update__free_unpacked(gridInfo, NULL);
    return socket;
}


int server_receive(server_instance_t *pInstance, grid_t *pGrid, graph_point_t *pStart, graph_point_t *pTarget){
    size_t rx_buffer_size;
    ssize_t rx_bytes = recv(pInstance->socket, &rx_buffer_size, sizeof(size_t), MSG_WAITALL);
    // If there is data, read it,
    // else, assume that the network connection was closed or errored out
    if(rx_bytes > 0 && rx_buffer_size > 0){
        SearchRequest *pRequest;
        uint8_t *rx_buffer = malloc(rx_buffer_size);
        ssize_t rx_bytes_read = recv(pInstance->socket, rx_buffer, rx_buffer_size, MSG_WAITALL);
        printf("Received %ld bytes from the network\n", rx_bytes_read);
        pRequest = search_request__unpack(NULL, rx_bytes_read, rx_buffer);
        // Debugging information for protobuffer
        printf("Request addr: %ld\n", (long)pRequest);

        if(pRequest == NULL){
            perror("Invalid message sent to server");
            exit(EXIT_FAILURE);
        }

        if(pGrid->array != NULL) free(pGrid->array);
        pGrid->array = malloc(pGrid->len*sizeof(int));
        
        int length = comms_unpackGrid(pGrid, pRequest->grid_data);
        if(length != pGrid->len){
            printf("Grid Length Mismatch %d != %ld", length, pGrid->len);
        }
        
        pStart->grid_location.x = pRequest->start_x;
        pStart->grid_location.y = pRequest->start_y;
        pStart->grid_location.z = pRequest->start_z;

        pTarget->grid_location.x = pRequest->target_x;
        pTarget->grid_location.y = pRequest->target_y;
        pTarget->grid_location.z = pRequest->target_z;

        // IDK robots orientation scheme
        pStart->grid_orientation.x = pRequest->roll;
        pStart->grid_orientation.y = pRequest->pitch;
        pStart->grid_orientation.z = pRequest->yaw;

        pTarget->grid_orientation.x = pRequest->roll;
        pTarget->grid_orientation.y = pRequest->pitch;
        pTarget->grid_orientation.z = pRequest->yaw;

        pStart->elbow_location = pRequest->elbow_position;
        pTarget->elbow_location = 0;

        // Free the RX buffer as it is no longer needed
        if(rx_buffer != NULL){
            free(rx_buffer);
            rx_buffer = NULL;
        }
        // Free the request as it is no longer needed
        search_request__free_unpacked(pRequest, NULL);
        return 0;
    }
    return 1;
}

int server_transmit(server_instance_t *pInstance, path_t *pPath){
    send(pInstance->socket, "OK", 3, 0);
    printf("Sent OK\n");
    return 0;
}

void server_free(server_instance_t **pInstance){
    if(*pInstance != NULL){
        free(*pInstance);
        *pInstance = NULL;
    }
}

