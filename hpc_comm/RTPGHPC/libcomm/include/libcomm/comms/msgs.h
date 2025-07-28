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
#include "libcomm/defs/coordinates.h"
#include "libcomm/util/linalg.h"
#include "libcomm/structs/grid.h"

#define MSG_DATA(m) (&m + sizeof(msg_init_t))
#define MSG_SIZE(m) (sizeof(m)-sizeof(msg_init_t))
#define PACKED __attribute__((__packed__))

enum PACKED eMSGTYPE {
    eMSGHEADER, 
    eMSGINIT,
    eMSGREQUEST,
    eMSGRESPONSE, 
    eMSGACK
};

typedef struct PACKED msg_header_t {
    enum eMSGTYPE msgtype;
} msg_header_t;

typedef struct msg_init_t {
    msg_header_t header;
    cartesian_t grid_size;
    uint32_t grid_len;
    // MUST be power of two
    uint8_t n_elbow_variations;
} msg_init_t;

typedef struct msg_request_t {
    msg_header_t header;
    vector_t start;
    vector_t target;
    uint8_t hitting_end_effector;
    uint8_t elbow_shift;
    quaternion_t orientation;
    double q[7];
    uint32_t *packed_grid;
} msg_request_t;


typedef struct msg_response_t {
    msg_header_t header;
    uint32_t n_path;
    rpose_t *path;
} msg_response_t;


#endif
