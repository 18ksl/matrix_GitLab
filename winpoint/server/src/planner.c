/**
 * @file planner.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#include "planner.h"
#include "stack.h"
#include "grid.h"

path_t * planner_path(CSR_t *graph, int start_idx){
    return NULL;
}

int* planner_path_parents(CSR_t *graph, int start_idx){
    // Allocate memory to hold the shortest path to the node
    int *distance = malloc(graph->V*sizeof(int));
    int *parent = malloc(graph->V*sizeof(int));
    int *visited = malloc(graph->V*sizeof(int));
    memset(visited, 0, graph->V*sizeof(int));
    memset(parent, 0, graph->V*sizeof(int));
    for(int i = 0; i < graph->V; i++)
        distance[i] = 0x7FFFFFFF;
    stack_t *sp = malloc(sizeof(stack_t));
    stack_new(sp);
    distance[start_idx] = 0;
    stack_push(sp, start_idx);
    while(sp->length > 0){
        int node = 0;
        (void)stack_pop(sp, &node);
        visited[node] = 1;
        int *start = graph->F + graph->N[node];
        int *end   = graph->F + graph->N[node+1];

        for(int *child = start; child < end; child++){
            // if child is not visited, add it to the stack
            if(visited[*child] == 0){
                stack_push(sp, *child);
            }
            // if the distance to the child is longer than the distance to the current node,
            //     set this node as the new parent node
            if(distance[*child] > distance[node]){
                distance[*child] = distance[node]+1;
                parent[*child] = node;
            }
        }
    }
    stack_free(sp);
    if(sp != NULL){
        free(sp);
        sp = NULL;
    }
    // Free the distance array
    if(distance != NULL){
        free(distance);
        distance = NULL;
    }
    if(visited != NULL){
        free(visited);
        visited = NULL;
    }

    return parent;
}

int planner_conversion(grid_t *grid, CSR_t *graph){
    int i, n = 0, f = 0;
    // Initialize the CSR graph
    graph->N[0] = 0;

    for(i = 0; i < grid->len; i++){
        // Spacial Checks (left, right, up, down, front, back) //

        // Get the XYZ coordinate of the chunk
        grid_point_t xyz = grid_point(i, grid->max);
        // if node is invalid, no other connections will be made
        if(!grid_check(grid, xyz)){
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
            }
        }
        xyz.z -= 2;
        if(xyz.z >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }
        xyz.z += 1; // reset z

        // Check forwards, then backwards
        xyz.y += 1;
        if(xyz.y < grid->max.y){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }
        xyz.y -= 2;
        if(xyz.y >= 0){
            if(grid_check(grid, xyz)){
                graph->F[f++] = grid_idx(xyz, grid->max);
                graph->N[n+1] = f;
            }
        }

        xyz.y += 1; // reset y

        // Increment to next node
        n++;
    }
    // graph->N[f+1] = graph->N[f];
    return f;
}

path_t * planner_trace_parents(int *parents, int start, int target, size_t len){
    path_t *path = malloc(sizeof(path_t));
    path->endeffector = malloc(sizeof(int)*len);
    path->elbow = malloc(sizeof(int)*len);
    for(int i = 0; i < len; i++){
        if(start == target){
            path->len = i;
            path->endeffector = realloc(path->endeffector, sizeof(int)*i);
            path->elbow = realloc(path->elbow, sizeof(int)*i);
            return path;
        }
        path->elbow[i] = 0;
        path->endeffector[i] = target;
        target = parents[target];
    }
    path->len = len;
    return path;
}

void planner_trace(path_t *path, grid_point_t max){
    printf("Running Traceback on Path (%ld):\n", path->len);
    printf("Node\tElbow\tPosition\n");
    for(int i = 0; i < path->len; i++){
        int pos_endeffector = path->endeffector[i];
        printf("%d\t", pos_endeffector);
        int pos_elbow = path->elbow[i];
        printf("%d\t", pos_elbow);
        grid_point_t p = grid_point(pos_endeffector, max);
        printf("(%d %d %d)", p.x, p.y, p.z);
        printf("\n");
    }
}

void planner_free(path_t **path){
    if(path == NULL) return;
    if(*path != NULL){
        if((*path)->elbow != NULL){
            free((*path)->elbow);
            (*path)->elbow = NULL;
        }

        if((*path)->endeffector!= NULL){
            free((*path)->endeffector);
            (*path)->endeffector = NULL;
        }
        free(*path);
        *path = NULL;
    }
}
