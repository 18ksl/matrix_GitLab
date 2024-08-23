/**
 * @file csr.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#ifndef _CSR_H_
#define _CSR_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>


typedef struct {
    long int V, // max Vertex ID [1..V]
        E, // total number of edges
       *N, // Index Array
       *F; // Vertex ID's accessed by N
} CSR_t;

/**
 * @brief Allocate memory for a static CSR Graph
 *
 * @param graph pointer to a CSR graph object
 * @param verticies number of verticies in the graph (memory allocation)
 * @param edges number of edges in the graph (memory allocation)
 */
static inline CSR_t* csr_new(int verticies, int edges){
    CSR_t *graph = (CSR_t *) malloc(sizeof(CSR_t));
    graph->V = verticies;
    graph->E = edges;
    graph->N = (long int*) malloc((verticies+1)*sizeof(long int));
    graph->F = (long int*) calloc((edges), sizeof(long int));
    return graph;
}

/**
 * @brief Free a CSR graph
 *
 * @param graph 
 */
static inline void csr_free(CSR_t **graph){
    if((*graph) != NULL){
        if((*graph)->N != NULL){
            free((*graph)->N);
            (*graph)->N = NULL;
        }
        if((*graph)->F != NULL){
            free((*graph)->F);
            (*graph)->F = NULL;
        }
        free(*graph);
        *graph = NULL;
    }
}

/**
 * @brief Print out the adjacencies list for the graph
 *
 * @param g 
 */
static inline void csr_print_adjacencies(CSR_t *g){
    for(int a = 1; a <= g->V; a++){
        long int *begin = g->F + g->N[a];
        long int *end   = g->F + g->N[1+a];
        printf("%d: ", a);
        for(long int *b = begin; b < end; b++)
            printf(" %ld", *b);
        printf("\n");
    }
}

static inline void csr_print_array(CSR_t *g){
    printf("N: ");
    for(int i = 0; i <= g->V+1; i++)
        printf(" %ld ", g->N[i]);
    printf("\n");

    // Print out F
    printf("F: ");
    for(int i = 0; i <= g->E+1; i++)
        printf(" %ld ", g->F[i]);
    printf("\n");
}

#endif
