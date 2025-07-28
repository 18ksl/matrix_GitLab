/**
 * @file pcsr.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Packed CSR implementation in C
 * @version 0.1
 * @date 2024-06-10
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#ifndef _PCSR_H_
#define _PCSR_H_

#include <stddef.h>
#include <stdint.h>
#include <malloc.h>
#include <memory.h>

typedef struct {
    uint32_t start, // Start index in the edges array
             // end,   // End index in the edges array
             n_neighbors; // Number of edges assigned to the node
} vertex_t;

// typedef struct {
//     uint32_t weight, // Weight assigned to the edge
//              dest;   // Destination Node
// } edge_t;

typedef uint32_t edge_t;

typedef struct {
    uint32_t max_verticies, // max Vertex ID [1..V]
             max_edges,     // total number of edges
             n_verticies,   // Number of verticies
             n_edges;       // Number of edges in the graph
    vertex_t *vertexlist; // Index Array
    edge_t *edgelist; // Vertex ID's accessed by N
} pcsr_t;

/**
 * @brief Allocate memory for a static Packed CSR Graph
 *
 * @param graph pointer to a CSR graph object
 * @param verticies number of verticies in the graph (memory allocation)
 * @param edges number of edges in the graph (memory allocation)
 */
static inline pcsr_t* pcsr_new(int verticies, int edges){
    pcsr_t *g        = (pcsr_t*) malloc(sizeof(pcsr_t));
    g->max_verticies = verticies;
    g->max_edges     = edges;
    g->n_verticies   = 0;
    g->n_edges       = 0;
    g->vertexlist    = (vertex_t*) malloc((verticies+1)*sizeof(vertex_t));
    g->edgelist      = (edge_t*) calloc((edges), sizeof(edge_t));
    return g;
}

/**
 * @brief Free a Packed CSR graph
 *
 * @param graph 
 */
static inline void pcsr_free(pcsr_t **graph){
    if((*graph) != NULL){
        if((*graph)->vertexlist != NULL){
            free((*graph)->vertexlist);
            (*graph)->vertexlist = NULL;
        }
        if((*graph)->edgelist != NULL){
            free((*graph)->edgelist);
            (*graph)->edgelist = NULL;
        }
        free(*graph);
        *graph = NULL;
    }
}

#endif
