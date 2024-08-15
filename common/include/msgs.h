/**
 * @file msgs.hpp
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Network messages for client-server data transfer
 * @version 1.0
 * @date 2024-07-09
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _MSGS_H_
#define _MSGS_H_

#include <stddef.h>
#include <netinet/in.h>
#include "util/coordinates.h"
#include "util/linalg.h"

#define MSG_DATA(m) (&m + sizeof(msg_init_t))
#define MSG_SIZE(m) (sizeof(m)-sizeof(msg_init_t))

enum eMSGTYPE {eMSGHEADER, eMSGINIT, eMSGREQUEST, eMSGRESPONSE, eMSGACK};

typedef struct msg_header_t {
    enum eMSGTYPE msgtype;
    uint32_t msg_size;
} msg_header_t;

typedef struct msg_init_t {
    msg_header_t header;
    cartesian_t grid_size;
    uint32_t grid_len;
} msg_init_t;

typedef struct msg_request_t {
    msg_header_t header;
    cartesian_t start;
    unsigned int elbow_shift;
    cartesian_t target;
    quaternion_t orientation;
    uint32_t packed_size;
    uint32_t *packed_grid;
} msg_request_t;

typedef struct msg_response_t {
    msg_header_t header;
    cartesian_t start;
    cartesian_t target;
    quaternion_t orientation;
    uint32_t path_size;
    vec7d_t  *path;
} msg_response_t;


#endif
