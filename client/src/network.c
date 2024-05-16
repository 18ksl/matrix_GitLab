/**
 * @file network.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "network.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

network_t *network_open(int port){
    network_t *net = malloc(sizeof(network_t));
    net->port = port;
    int opt = 1;

    if((net->server_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0){
        perror("setsockopt");
        exit(EXIT_FAILURE);
    }

    if(setsockopt(net->server_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt))){
        perror("setsockopt");
        exit(EXIT_FAILURE);
    }

    net->address.sin_family = AF_INET;
    net->address.sin_addr.s_addr = INADDR_ANY;
    net->address.sin_port = htons(port);

    if(bind(net->server_fd, (struct sockaddr*)&net->address, sizeof(net->address)) < 0){
        perror("bind");
        exit(EXIT_FAILURE);
    }

    if(listen(net->server_fd, 6) < 0){
        perror("listen");
        exit(EXIT_FAILURE);
    }

    return net;
}

network_socket_t network_accept(network_t *net){
    socklen_t addrlen = sizeof(net->address);
    int socket = 0;
    int x = (socket = accept(net->server_fd, (struct sockaddr*)&net->address, &addrlen));
    if(x < 0) return x;
    return socket;

}

ssize_t network_read(network_socket_t soc, void *buffer, size_t len){
    return read(soc, buffer, len);
}

ssize_t network_read_grid(network_socket_t soc, const grid_t *grid){
    ssize_t ret = 0;
    for(int i = 0; i < grid->len; i+=grid->max.x){
        ret = read(soc, &(grid->array[i]), grid->max.x);
    }
   return ret;
}

ssize_t network_write(network_socket_t soc, const void *buffer, size_t len){
    return send(soc, buffer, len, 0);
}

ssize_t network_write_grid(network_socket_t soc, const grid_t *grid){
    ssize_t ret = 0;
    for(int i = 0; i < grid->len; i+= grid->max.x){
        ret = send(soc, &(grid->array[i]), grid->max.x, 0);
    }
   return ret;
}

void network_close(network_socket_t soc){
    close(soc);
}

void network_free(network_t **net){
    if(net == NULL) return;
    if(*net != NULL){
        free(*net);
        *net = NULL;
    }
}
