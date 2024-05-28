/**
 * @file server.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief TCP server that allows client connections
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _SERVER_H_
#define _SERVER_H_

#include <stddef.h>
#include <netinet/in.h>
#include "grid.h"
#include "graph.h"

typedef struct {
    int port_fd, port;
    struct sockaddr_in address;
    int socket;
} server_instance_t;

/**
 * @brief Initialize a new server object
 *
 * @param port Network port to use
 * @return pointer to the initialized server instance
 */
extern server_instance_t *server_init(int port);

/**
 * @brief Establish a connection to a client
 *
 * @param pInstance network instance to initialize a connection on
 * @param pGrid Grid to initialize along with the connection
 * @returns the socket fd or error
 */
extern int server_connect(server_instance_t *pInstance, grid_t **pGrid);


/**
 * @brief Receive data from a client
 *
 * @param pInstance 
 * @param pGrid pointer to a grid initialized by `server_connect`
 * @param pStart UNINITIALIZED pointer to the start graph point
 * @param pTarget UNINITIALIZED pointer to a target graph port
 * @return 
 */
extern int server_receive(server_instance_t *pInstance, grid_t *pGrid, graph_point_t *pStart, graph_point_t *pTarget);

/**
 * @brief Transmit a path back to the client
 *
 * @param pPath pointer to the path to transmit
 * @returns 
 */
extern int server_transmit(server_instance_t *pInstance, path_t *pPath);


/**
 * @brief Close and Free a server instance
 *
 * @param pInstance pointer to the instance to free
 */
extern void server_free(server_instance_t **pInstance);

#endif
