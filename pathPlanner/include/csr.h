#ifndef _CSR_H_
#define _CSR_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>


struct CSR{
    int V, // max Vertex ID [1..V]
        E, // total number of edges
       *N, // Index Array
       *F; // Vertex ID's accessed by N
};
typedef struct CSR CSR_t;

extern void csr_new(CSR_t *graph, int verticies, int edges);

extern void csr_free(CSR_t *graph);

extern void csr_print_adjacencies(CSR_t *g);

extern void csr_print(CSR_t *g);

#endif
