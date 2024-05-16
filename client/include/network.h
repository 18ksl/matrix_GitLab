/**
 * @file network.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _NETWORK_H_
#define _NETWORK_H_

#include <stddef.h>
#include <stdio.h>
#include <netinet/in.h>
#include "grid.h"

typedef struct {
    int server_fd, port;
    struct sockaddr_in address;
} network_t;

typedef int network_socket_t;

extern network_t *network_open(int port);

extern network_socket_t network_accept(network_t *net);

extern ssize_t network_read(network_socket_t soc, void *buffer, size_t len);

extern ssize_t network_read_grid(network_socket_t soc, const grid_t *grid);

extern ssize_t network_write(network_socket_t soc, const void *buffer, size_t len);

extern ssize_t network_write_grid(network_socket_t soc, const grid_t *grid);

extern void network_close(network_socket_t socket);

extern void network_free(network_t **net);


#endif

