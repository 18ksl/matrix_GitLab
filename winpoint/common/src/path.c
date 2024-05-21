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
#include "path.h"
#include "path.h"
#include "grid.h"

path_t * path_trace_parents(int *parents, int start, int target, size_t len){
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

void path_trace(path_t *path, grid_point_t max){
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

void path_free(path_t **path){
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
