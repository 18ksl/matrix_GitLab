/**
 * @file graphgen.h
 * @author Jacob Chisholm
 * @author Kieran Lachmansingh
 * @brief Graph Generator for RTPC-HPC
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 * 
 */

#ifndef _GRAPH_GEN_H_
#define _GRAPH_GEN_H_

#include "main.h"
#include "libcomm/structs/graph.h"
#include "libcomm/structs/grid.h"

extern graph_t * gg_generate(cartesian_t max, int variations);

#endif
