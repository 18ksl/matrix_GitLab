/**
 * @file segment.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to segment and recombine the grid
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "segment.h"
// include for MPI header
#include "main.h"
#include <inttypes.h>

grid_t *segment(grid_t *pGrid, int proc_id, int n_procs, int *z_segments){
    // Only proc 0 will contain the grid, all other procs will contain a null grid
    size_t segment_len = 0;
    grid_t *pLocalGrid = malloc(sizeof(grid_t));
    int txTag = 7;
    MPI_Request tx_requests[n_procs];
    size_t n_packed_buffer = sizeof(size_t) + sizeof(grid_point_t);
    uint8_t *packed_buffer = NULL;
    if(proc_id == 0){
        segment_len = (pGrid->max.z/n_procs)*pGrid->max.x*pGrid->max.y;
        printf("segmenting grid into segments of %ld\n", segment_len);
        pLocalGrid->max = pGrid->max;
        pLocalGrid->max.z = pLocalGrid->max.z/n_procs;
        pLocalGrid->len = segment_len;
        *z_segments = pGrid->max.z/n_procs;
        for(int txProc = 1; txProc < n_procs; txProc++){
            pLocalGrid->array = &(pGrid->array[segment_len*(txProc-1)]);
            MPI_Isend(pLocalGrid->array, pLocalGrid->len, MPI_INT, txProc, txTag+txProc, MPI_COMM_WORLD, &tx_requests[txProc]);
        }
        packed_buffer = malloc(n_packed_buffer);
        int position = 0;
        MPI_Pack(&pLocalGrid->len, sizeof(size_t), MPI_UINT8_T, packed_buffer, n_packed_buffer, &position, MPI_COMM_WORLD);
        MPI_Pack(&(pLocalGrid->max), sizeof(grid_point_t), MPI_UINT8_T, packed_buffer, n_packed_buffer, &position, MPI_COMM_WORLD);
        pLocalGrid->array = &pGrid->array[segment_len*n_procs];
        pLocalGrid->len = pGrid->len - ((*z_segments)*n_procs)*pGrid->max.x*pGrid->max.y;
        pLocalGrid->max = pGrid->max;
        pLocalGrid->max.z = pGrid->max.z - n_procs*(*z_segments);
    }

    if(packed_buffer == NULL) packed_buffer = malloc(n_packed_buffer);

    MPI_Bcast(packed_buffer, n_packed_buffer, MPI_PACKED, 0, MPI_COMM_WORLD);

    // Proc 0 is now finished
    if(proc_id == 0) return pLocalGrid;

    // Unpack info to allocate buffer
    int position = 0;
    MPI_Unpack(packed_buffer, n_packed_buffer, &position, &(pLocalGrid->len), sizeof(size_t), MPI_UINT8_T, MPI_COMM_WORLD);
    MPI_Unpack(packed_buffer, n_packed_buffer, &position, &(pLocalGrid->max), sizeof(grid_point_t), MPI_UINT8_T, MPI_COMM_WORLD);

    // Allocate buffer for local grid copy
    pLocalGrid->array = malloc(pLocalGrid->len*sizeof(int));

    MPI_Irecv(pLocalGrid->array, pLocalGrid->len, MPI_INT, 0, txTag+proc_id, MPI_COMM_WORLD, &tx_requests[proc_id]);

    MPI_Status status;
    MPI_Wait(&tx_requests[proc_id], &status);

    // Return the local grid
    return pLocalGrid;
}

graph_t *unsegment(graph_t *pGraph, int procID, int n_procs, int z_segments){
    return NULL;
}


