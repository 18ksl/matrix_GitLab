#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <grid.h>
#include "stack.h"

#define _BENCHMARK
#ifdef _BENCHMARK
    #include <time.h>
#endif

// Enable this define to print debug messages
// #define _DEBUGPRINT

#define size_x 314
#define size_y 314
#define size_z 314

#define nodes size_x * size_y * size_z
#define edges nodes*6

void p(void){
    for(int z = 0; z < 10; z++){
        for(int y = 0; y < 10; y++){
            for(int x = 0; x < 10; x++){
                printf("(%d, %d, %d) : %ld\n", x, y, z, grid_idx((grid_point_t){x,y,z}, (grid_point_t){10,10,10}));
            }
        }
    }
}


int main(int argc, char **argv){
    // stack_t s;
    // int t = 0;
    // stack_new(&s);
    // // stack_push(&s, t);
    // // for(int i  = 0; i < 100000; i++)
    //     for(int j = 0; j < 99; j++)
    //         stack_push(&s, j);
    // // stack_pop(&s, &t);
    // // for(int i  = 0; i < 100000; i++)
    //     for(int j = 0; j < 99; j++){
    //         int x;
    //         stack_pop(&s, &x);
    //         // if(j != (99-x))
    //             printf("j %d x %d %d", j, 98-x, x);
    //             if(j == (98-x))
    //                 printf("\tOK\n");
    //             else 
    //                 printf("\t__\n");
    //     }
    // stack_free(&s);
    // return 0;
    // Generate a sample 3D array
    grid_t grid;
    grid_new(
            &grid, 
            ((grid_point_t){size_x, size_y, size_z})
            );
    // printf("Grid (%d): ", grid.len);
    // for(int i = 0; i < grid.len; i++)
    //     printf("%d ", grid.array[i]);
    // printf("\n");
    // grid_print(&grid);
    // Generate a Cube in the array
    // grid_place_cube(
    //         &grid,
    //         ((grid_point_t){2, 2, 2}),
    //         ((grid_point_t){1, 1, 1})
    //         );

    CSR_t graph;

    csr_new(
            &graph, 
            nodes,
           edges 
            );
    
#ifdef _BENCHMARK
    clock_t begin = clock();
#endif
    int connected_edges = conv_pos_csr(&grid, &graph);
#ifdef _BENCHMARK
    clock_t end = clock();
    double runtime = (double)(end-begin)/CLOCKS_PER_SEC;
    printf("Graph Generation Runtime: %lf ms\n", runtime*1000);
#endif

    printf("Verticies: %d Connected Edges: %d/%d\n", graph.V, connected_edges, graph.E);
    // csr_print_adjacencies(&graph);
    // csr_print(&graph);
    CSR_t *g = &graph;
    // OLD graph print
    // for(int a = 1; a <= g->V; a++){
    //     int *begin = g->F + g->N[a];
    //     int *end   = g->F + g->N[1+a];
    //     grid_point_t gp = grid_point(a-1, grid.max);
    //     printf("%d: (%d %d %d) ", a, gp.x, gp.y, gp.z);
    //     for(int *b = begin; b < end; b++)
    //         printf(" %d", *b);
    //     printf("\n");
    // }

    /* ---------- START BFS ---------- */
    int start_node = grid_idx((grid_point_t){0, 0, 0}, grid.max);

    begin = clock();
    int *parents = dijkstra(&graph, start_node);
    end = clock();
    
    runtime = (double)(end-begin)/CLOCKS_PER_SEC;
    printf("Graph Search Runtime: %lf ms\n", runtime*1000);

    // printf("Nodes:   ");
    // for(int i = 0; i < graph.V; i++){
    //     printf("%02d ", i);
    // }
    // printf("\n");
    //
    // printf("Parents: ");
    // for(int i = 0; i < graph.V; i++){
    //     printf("%02d ", parents[i]);
    // }
    // printf("\n");
    int tx =35, ty = 8, tz = 20;
    int target = grid_idx((grid_point_t){tx, ty, tz}, grid.max);
    printf("Target Node: %d: (%d %d %d)\n",target, tx, ty, tz);
    
    for(int i = 0; i < 25; i++){
        grid_point_t p = grid_point(parents[target], grid.max);
        printf("Traceback: %d: (%d %d %d)\n",parents[target], p.x, p.y, p.z);
        if(parents[target] == start_node) break;
        // printf("Traceback: %d\n", parents[target]);
        target = parents[target];
    }
    free(parents);

    /* ---------- END BFS ---------- */

    // Spacial array is no longer needed 
    grid_free(&grid);

    csr_free(&graph);
    
    return 0;
}
