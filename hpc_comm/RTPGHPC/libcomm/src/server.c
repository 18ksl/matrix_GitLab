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

#include "libcomm/comms/server.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <asm-generic/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

#include "libcomm/comms/msgs.h"

// Open a TCP socket
server_instance_t *server_init(void){
    server_instance_t *pInstance = malloc(sizeof(server_instance_t));
    pInstance->port = PORT;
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
    pInstance->address.sin_port = htons(PORT);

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

// Stalls waiting for a client to connect
int server_connect(server_instance_t *pInstance){
    socklen_t addrlen = sizeof(pInstance->address);
    int socket = 0;
    int x = (socket = accept(pInstance->port_fd, (struct sockaddr*)&pInstance->address, &addrlen));
    if(x < 0) return x;
    pInstance->socket = socket;

    // Assume that the first transmission is a grid_info message
    msg_init_t initMsg;
    ssize_t rx_bytes = -1;
    // Wait to recv msg header
    printf("Waiting for init message\n");
    rx_bytes = recv(pInstance->socket, &initMsg, sizeof(msg_init_t), MSG_WAITALL);

    // Failure to recv msg header
    if(rx_bytes < sizeof(msg_header_t)) return -1;
    if(initMsg.header.msgtype != eMSGINIT) return -1;

    // Save the initialization message
    memcpy(&pInstance->initMsg, &initMsg, sizeof(msg_init_t));

    return socket;
}


int server_receive(server_instance_t *pInstance, msg_request_t *pRequest){
    // Recv the request message
    ssize_t rx_bytes = recv(pInstance->socket, pRequest, sizeof(msg_request_t), MSG_WAITALL);
    // Handle success
    if(rx_bytes > 0){
        // Calculate grid size & Allocate memory for the grid
        size_t packed_size = (pInstance->initMsg.grid_len + 31)/32;
        pRequest->packed_grid = malloc(packed_size*sizeof(uint32_t));
        // Recv the rest of the msg, place in packed grid
        ssize_t rx_bytes_read = recv(
                pInstance->socket,
                pRequest->packed_grid,
                packed_size*sizeof(uint32_t), 
                MSG_WAITALL);

        printf("Received %ld bytes from the network\n", rx_bytes_read + rx_bytes);

        return 0;
    }
    // Handle error
    return 1;
}

int server_transmit(server_instance_t *pInstance, msg_response_t *pResponse){
    // send(pInstance->socket, "OK", 3, 0);
    send(pInstance->socket, pResponse, sizeof(msg_response_t), 0);
    send(pInstance->socket, pResponse->path, pResponse->n_path*sizeof(rpose_t), 0);
    printf("Sent OK\n");
    return 0;
}

void server_free(server_instance_t **pInstance){
    if(*pInstance != NULL){
        free(*pInstance);
        *pInstance = NULL;
    }
}

