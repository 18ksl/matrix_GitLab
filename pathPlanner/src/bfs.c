#include <stddef.h>
#include <malloc.h>
#include <memory.h>
#include "csr.h"
#include "main.h"
#include "stack.h"
// #include "mpi/mpi.h"

int * dijkstra(CSR_t *graph, int start_idx){
    // Allocate memory to hold the shortest path to the node
    int *distance = malloc(graph->V*sizeof(int));
    int *parent = malloc(graph->V*sizeof(int));
    int *visited = malloc(graph->V*sizeof(int));
    memset(visited, 0, graph->V*sizeof(int));
    for(int i = 0; i < graph->V; i++)
        distance[i] = 0x7FFFFFFF;
    stack_t stack;
    stack_new(&stack);
    distance[start_idx] = 0;
    stack_push(&stack, start_idx);
    while(stack.length > 0){
        int node = 0;
        (void)stack_pop(&stack, &node);
        visited[node] = 1;
        int *start = graph->F + graph->N[node];
        int *end   = graph->F + graph->N[node+1];

        // grid_point_t p = grid_point(node, (grid_point_t){3, 3, 3});
        // printf("exploring %d: (%d %d %d)\n",node, p.x, p.y, p.z);

        for(int *child = start; child < end; child++){
            // if child is not visited, add it to the stack
            if(visited[*child] == 0){
                // p = grid_point(*child, (grid_point_t){3, 3, 3});
                // printf("adding %d: (%d %d %d) to the stack\n",*child, p.x, p.y, p.z);
                stack_push(&stack, *child);
            }
            if(distance[*child] > distance[node]){
                distance[*child] = distance[node]+1;
                parent[*child] = node;
                // p = grid_point(*child, (grid_point_t){3, 3, 3});
                // printf("%d: (%d %d %d) now linked to %d\n",*child, p.x, p.y, p.z, node);
    }
        }
    }
    
    // if(visited != NULL){
    //     free(visited);
    //     visited = NULL;
    // }
    if(distance != NULL){
        free(distance);
        distance = NULL;
    }

    return parent;
}

// Returns the number of Verticies added
int conv_pos_csr(grid_t *grid, CSR_t *graph){
    int i, n = 0, f = 0;
    graph->N[0] = 0;
    // graph->N[1] = 0;
    for(i = 0; i < grid->len; i++){
        // Spacial Checks (left, right, up, down, front, back) //
            // Get the XYZ coordinate of the chunk
        grid_point_t xyz = grid_point(i, grid->max);
        // printf("checking connections: %d: (%d %d %d)\n", i, xyz.x, xyz.y, xyz.z);
        // if node is invalid, no other connections will be made
        if(!grid_check(grid, xyz)){
            // graph.N[n+1] = graph.N[n];
            // n++;
            // printf("INVALID NODE\n");
            continue;
        }
        
        // Check right, then left
        xyz.x += 1;
        if(xyz.x < grid->max.x){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("right %d ", graph->F[f-1]);
            }
        }
        xyz.x -= 2;
        if(xyz.x >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("left %d ", graph->F[f-1]);
            }
        }
        xyz.x += 1; // reset x

        // Check up, then down
        xyz.z += 1;
        if(xyz.z < grid->max.z){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("up %d ", graph->F[f-1]);
            }
        }
        xyz.z -= 2;
        if(xyz.z >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("down %d ", graph->F[f-1]);
            }
        }
        xyz.z += 1; // reset z

        // Check forwards, then backwards
        xyz.y += 1;
        if(xyz.y < grid->max.y){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("forwards %d ", graph->F[f-1]);
            }
        }
        xyz.y -= 2;
        if(xyz.y >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
                // printf("backwards %d ", graph->F[f-1]);
            }
        }
        // printf("\n");
        xyz.y += 1; // reset y


        // Increment to next node
        n++;
    }
    return f;
}

