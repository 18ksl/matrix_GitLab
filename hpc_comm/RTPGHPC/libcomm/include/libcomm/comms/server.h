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
#include "libcomm/defs/coordinates.h"
#include "libcomm/defs/definitions.h"
#include "libcomm/structs/grid.h"
#include "libcomm/structs/graph.h"
#include "libcomm/comms/msgs.h"

typedef struct {
    int port_fd, port;
    struct sockaddr_in address;
    int socket;
    msg_init_t initMsg;
} server_instance_t;

/**
 * @brief Initialize a new server object
 *
 * @return pointer to the initialized server instance
 */
extern server_instance_t *server_init(void);

/**
 * @brief Establish a connection to a client
 *
 * @param pInstance network instance to initialize a connection on
 * @param pGrid Grid to initialize along with the connection
 * @returns the socket fd or error
 */
extern int server_connect(server_instance_t *pInstance);


/**
 * @brief Receive data from a client (SINGLE THREADED)
 *
 * @param pInstance Initialized server instace 
 * @param pRequest preallocated pointer for this function to dump the request into
 * @return Success or error value
 */
int server_receive(server_instance_t *pInstance, msg_request_t *pRequest);


/**
 * @brief Transmit a path back to the client
 *
 * @param pPath pointer to the path to transmit
 * @returns 
 */
extern int server_transmit(server_instance_t *pInstance, msg_response_t *pResponse);


/**
 * @brief Close and Free a server instance
 *
 * @param pInstance pointer to the instance to free
 */
extern void server_free(server_instance_t **pInstance);

#endif
