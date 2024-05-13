#include "csr.h"


void csr_new(CSR_t *graph, int verticies, int edges){
    // struct CSR *g = malloc(sizeof(struct CSR));
    graph->V = verticies;
    graph->E = edges;
    graph->N = (int*) malloc((verticies+1)*sizeof(int));
    graph->F = (int*) malloc((edges)*sizeof(int));
}

void csr_free(CSR_t *graph){
    if(graph->N != NULL){
        free(graph->N);
        graph->N = NULL;
    }
    if(graph->F != NULL){
        free(graph->F);
        graph->F = NULL;
    }
}

void csr_print_adjacencies(struct CSR *g){
    for(int a = 1; a <= g->V; a++){
        int *begin = g->F + g->N[a];
        int *end   = g->F + g->N[1+a];
        printf("%d:", a);
        for(int *b = begin; b < end; b++)
            printf(" %d", *b);
        printf("\n");
    }
}

void csr_print(struct CSR *g){
    // Print out N
    printf("N: ");
    for(int i = 0; i <= g->V+1; i++)
        printf(" %d ", g->N[i]);
    printf("\n");

    // Print out F
    printf("F: ");
    for(int i = 0; i <= g->E+1; i++)
        printf(" %d ", g->F[i]);
    printf("\n");
}

