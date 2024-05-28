/**
 * @file main.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 2.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 * Size of an buffer dictates how many bytes it is
 * Length of a buffer dictates how many objects the buffer holds
 * 
 */
#define _BENCHMARK

#include "main.h"
#include "grid.h"
#include "graph.h"
#include "util/benchmark.h"
#include "graph_solver.h"
#include "graph_generator.h"
#include "segment.h"
#include "server.h"

// GLOBALS
grid_t *pGrid = NULL;
graph_t *pGraph = NULL;
graph_point_t start_point, target_point;
server_instance_t *pServer = NULL;

int proc_id, n_procs;

int main(int argc, char **argv){
    /************** Begin MPI Initialize *****************/
    int provided;
    MPI_Init_thread(&argc, &argv, MPI_THREAD_SERIALIZED, &provided);

    if(provided > MPI_THREAD_SERIALIZED){
        perror("Thread level insufficient");
        abort();
    }

    MPI_Comm_rank(MPI_COMM_WORLD, &proc_id);
    MPI_Comm_size(MPI_COMM_WORLD, &n_procs);
    
    // Verify all threads are online
    printf("MPI Init %d / %d\n", proc_id, n_procs);
    MPI_Barrier(MPI_COMM_WORLD);

    /************** End MPI Initialize *****************/
           
    // Use process 0 to initialize the network
    if(proc_id == 0){
        // Open a network connection
        printf("Waiting to open the network connection\n");
        pServer = server_init(PORT);
        // Wait for port connection
        printf("Waiting for a client connection\n");
        int connect = server_connect(pServer, &pGrid);
        printf("Network connection accepted with code %d\n", connect);
        if(connect < 0){
            perror("cli connect failed");
            exit(EXIT_FAILURE);
        }
        else{
            printf("New Client:\nGrid Len: %ld (%d %d %d)\n", pGrid->len, pGrid->max.x, pGrid->max.y, pGrid->max.z);
        }
    }
    
    uint64_t time_start = UTCTimeMS();

    // Make all threads wait until network connection is established
    MPI_Barrier(MPI_COMM_WORLD);

    // GLOBAL socket information crucial to all nodes
    int socket_error = 0;
    socklen_t socket_error_size = sizeof(socket_error);
    // Testing - Successful iterations of the program
    int n_completed_loops = 0;
    // Loop receiving data until the socket is closed
    while(socket_error == 0){

    /************** BEGIN Receive data from network *****************/
        if(proc_id == 0){
            printf("Starting loop %d\n", n_completed_loops);
            printf("Waiting for RX Data\n");
            socket_error = server_receive(pServer, pGrid, &start_point, &target_point);
            // int valids = 0;
            // for(int i = 0; i < pGrid->len; i++)
            //     if(pGrid->array[i] == 1) valids++;
            //
            // printf("Received grid with %d valid nodes\n", valids);
        }
    
        /************** END Receive data from network *****************/

        // Broadcast sync the error from 0 to other processes
        MPI_Bcast(&socket_error, 1, MPI_INT, 0, MPI_COMM_WORLD);
        // Break on error condition
        if(socket_error != 0){
            break;
            printf("thread %d socket error %d\n", proc_id, socket_error);
        }
        // MPI_Barrier(MPI_COMM_WORLD);

        /************** BEGIN Graph Creation *****************/

        int z_segments = 0;
        graph_t *pLocalGraph = NULL;
        grid_t *pLocalGrid = NULL;

        if(proc_id == 0) printf("Beginning Grid Segment\n");
        // Segment the graph and get this thread local graph
        pLocalGrid = segment(pGrid, proc_id, n_procs, &z_segments);

        if(proc_id == 0) printf("Graph Segmented into Z Segments of length %d\n", z_segments);

        MPI_Barrier(MPI_COMM_WORLD);

        printf("thread %d starting graph generation\n", proc_id);

        // Generate a local graph from the local grid
        int verticies = graph_generate(pLocalGrid, &pLocalGraph, target_point.grid_orientation);

        printf("Thread %d Graph Generation complete: %d Verticies found\n", proc_id, verticies);

        MPI_Barrier(MPI_COMM_WORLD);

        if(proc_id == 0) printf("Beginning Graph Combination\n");
        // Recombine all procs local graphs into a central graph
        pGraph = unsegment(pLocalGraph, proc_id, n_procs, z_segments);


        // Debug
        int valids = 0;
        for(int i = 0; i < pLocalGrid->len; i++)
            if(pLocalGrid->array[i] == 1) valids++;

        printf("thread %d grid len:   %ld\n", proc_id, pLocalGrid->len);
        printf("thread %d valid nodes: %d\n", proc_id, valids);

        // Do NOT use grid_free on thread 0 as it references the master grid
        if(proc_id != 0) grid_free(&pLocalGrid);
        else             FREE(pLocalGrid);
        
        /************** END Graph creation *****************/

        MPI_Barrier(MPI_COMM_WORLD);

        /************** BEGIN Graph Search *****************/
        
        int *node_buffer = NULL;
        int node_idx_buffer[2] = {0, 0};
       
        // Echo the node indexes from thread 0
        if(proc_id == 0){
            node_idx_buffer[0] = graph_locateNode(&start_point, pGraph);
            node_idx_buffer[1] = graph_locateNode(&target_point, pGraph);
        }

        MPI_Bcast(node_idx_buffer, 2, MPI_INT, 0, MPI_COMM_WORLD);
        
        printf("thread %d start = %d end = %d\n", proc_id, node_idx_buffer[0], node_idx_buffer[1]);

        int n_node_buffer = graph_solve(pLocalGraph, node_idx_buffer[0], node_idx_buffer[1], &node_buffer);

        if(proc_id == 0) printf("Solution Length: %d\n", n_node_buffer);

        // CSR is no longer needed
        if(pGraph != NULL)
            csr_free(&pGraph->pCSR);

        /************** END Graph Search *****************/


        // Use thread 0 to transmit the responce to the client
        if(proc_id == 0){
            server_transmit(pServer, NULL);
            // Get the status of the socket
            getsockopt(pServer->socket, SOL_SOCKET, SO_ERROR, &socket_error, &socket_error_size);
        }

        // Share the status of the socket with the other threads
        MPI_Bcast(&socket_error, 1, MPI_INT, 0, MPI_COMM_WORLD);
        // printf("proc %d checkin loop %d\n", proc_id, n_completed_loops);
        // Increment debug counter
        n_completed_loops++;

    } // END main loop

    // Print out benchmark info
    if(proc_id == 0){
        uint64_t runtime = benchmark(time_start, UTCTimeMS());
        printf("Program runtime: %lu ms\n", runtime);
        printf("Iterations: %d\n", n_completed_loops);
        printf("Average iteration time: %0.4lf\n", (double)((double)runtime)/((double)n_completed_loops));
    }

    // Free all remaining dynamic objects

    if(pServer != NULL)
        server_free(&pServer);

    if(pGrid != NULL){
        grid_free(&pGrid);
    }
    if(pGraph != NULL){
       csr_free(&pGraph->pCSR);
    }

    printf("Process %d / %d exiting\n", proc_id, n_procs);
    MPI_Finalize();
    return 0;
}

