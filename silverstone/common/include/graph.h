/**
 * @file graph.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Common definitions for all graph_ files
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _GRAPH_H_
#define _GRAPH_H_

#include "grid.h"
#include "util/definitions.h"
#include "csr.h"

typedef struct{
    grid_point_t grid_location;
    grid_point_t grid_orientation;
    int elbow_location;
} graph_point_t;

typedef struct {
    CSR_t *pCSR;
    grid_point_t grid_max;
    int n_elbow_positions;
} graph_t;

typedef struct {
    size_t len;
    graph_point_t points[BUFFER_SIZE];
} path_t;

/**
 * @brief Convert a 3D position into a graph node idx
 *
 *
 *
 * @param pPoint Pointer to a graph point node
 * @param pGraph Pointer to the Graph
 * @returns The Graph IDX of the node
 */
extern int graph_locateNode(graph_point_t *pPoint, graph_t *pGraph);

/**
 * @brief Convert a graph index to a Grid point + Elbow position
 *
 * @param idx Graph IDX
 * @param pGraph Graph
 * @returns a graph point
 */
extern graph_point_t graph_locatePoint(int idx, graph_t *pGraph);

/**
 * @brief Turn a list of nodes into a path (list of 3D points + Elbow positions)
 *
 * @param pNodes List of nodes
 * @param n_nodes Number of nodes in the array
 * @return A Path (list of 3D points + Elbow positions)

 */
extern path_t *graph_path(int *pNodes, size_t n_nodes);

#endif
