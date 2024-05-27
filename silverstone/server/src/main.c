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
#include "network.h"
#include "benchmark.h"
#include "planner.h"
#include "grid.h"
#include "comms.h"
#include "narval.pb-c.h"

#define GRID_POINT_EXPAND(gp)  gp->x, gp->y, gp->z


// GLOBALS
grid_t *pGrid = NULL;
CSR_t *pGraph = NULL;
network_t *pNetwork = NULL;
network_socket_t prSocket = 0;
int prProcID, prNumProcs;
int search_start_index = 0;
int search_target_index = 0;

int main(int argc, char **argv){
    /************** Begin MPI Initialize *****************/
    int provided;
    MPI_Init_thread(&argc, &argv, MPI_THREAD_SERIALIZED, &provided);

    if(provided > MPI_THREAD_SERIALIZED){
        perror("Thread level insufficient");
        abort();
    }

    MPI_Comm_rank(MPI_COMM_WORLD, &prProcID);
    MPI_Comm_size(MPI_COMM_WORLD, &prNumProcs);
    
    // Verify all threads are online
    printf("MPI Init %d / %d\n", prProcID, prNumProcs);
    MPI_Barrier(MPI_COMM_WORLD);

    // Create required datatypes
    // vCreateMPIDatatypes();
    /************** End MPI Initialize *****************/
           
    // Use process 0 to initialize the network
    if(prProcID == 0){
        // Open a network connection
        printf("Waiting to open the network connection\n");
        pNetwork = network_open(PORT);
        // Wait for port connection
        printf("Waiting for a client connection\n");
        prSocket = network_accept(pNetwork);
        printf("Network connection accepted with fd %d\n", prSocket);
    }


    // Make all nodes wait until network connection is established
    MPI_Barrier(MPI_COMM_WORLD);

    // GLOBAL socket information crucial to all nodes
    int socket_error = 0;
    socklen_t socket_error_size = sizeof(socket_error);
    // Testing - Successful iterations of the program
    int num_completed_loops = 0;

    // Loop receiving data until the socket is closed
    while(socket_error == 0){

    /************** BEGIN Receive data from network *****************/
        if(prProcID == 0){
            printf("Starting loop %d\n", num_completed_loops);
            printf("Waiting for RX Data\n");

            // Get size of incoming data
            size_t rx_buffer_size;
            ssize_t rx_bytes = recv(prSocket, &rx_buffer_size, sizeof(size_t), MSG_WAITALL);
            // If there is data, read it,
            // else, assume that the network connection was closed or errored out
            if(rx_bytes > 0 && rx_buffer_size > 0){
                SearchRequest *pRequest;
                uint8_t *rx_buffer = malloc(rx_buffer_size);
                ssize_t rx_bytes_read = recv(prSocket, rx_buffer, rx_buffer_size, MSG_WAITALL);
                printf("Received %ld bytes from the network\n", rx_bytes_read);
                pRequest = search_request__unpack(NULL, rx_bytes_read, rx_buffer);
                // Debugging information for protobuffer
                printf("Request addr: %ld\n", (long)pRequest);

                if(pRequest == NULL){
                    perror("Invalid message sent to server");
                    exit(EXIT_FAILURE);
                }

                pGrid = comms_unpackGrid(pRequest->grid_data, pRequest->n_grid_data, pRequest->grid_length);
                search_start_index = pRequest->start_point;
                search_target_index = pRequest->end_point;
                // Add new grid dimensions if the request has them
                if(pRequest->has_grid_max_x)
                    pGrid->max.x = pRequest->grid_max_x;
                if(pRequest->has_grid_max_y)
                    pGrid->max.y = pRequest->grid_max_y;
                if(pRequest->has_grid_max_z)
                    pGrid->max.z = pRequest->grid_max_z;


                printf("Grid max = (%d %d %d)\n", GRID_POINT_EXPAND((&pGrid->max)));
                // Free the RX buffer as it is no longer needed
                FREE(rx_buffer);
                // Free the request as it is no longer needed
                search_request__free_unpacked(pRequest, NULL);
            }
            else{ // if there is no data, set the error to 1
                socket_error = 1;
            }
        }
    
        /************** END Receive data from network *****************/

        // Broadcast sync the error from 0 to other processes
        MPI_Bcast(&socket_error, 1, MPI_INT, 0, MPI_COMM_WORLD);
        // Break on error condition
        if(socket_error != 0) break;

        MPI_Barrier(MPI_COMM_WORLD);

        /************** BEGIN Grid Distribution *****************/
        grid_t *pLocalGrid = NULL;
        int segment_len = 0;
        int tag_Gridtx = 7;
        grid_point_t localGridDimensions;
        MPI_Request requests_Gridtx[prNumProcs];

        int segment_position = 0;
        int *segment_buffer = malloc(4*sizeof(int));

        if(prProcID == 0){
            segment_len = (pGrid->max.z/prNumProcs)*pGrid->max.x*pGrid->max.y;
            int remainder_len = pGrid->len - prNumProcs*segment_len;
            
            localGridDimensions = pGrid->max;
            localGridDimensions.z = pGrid->max.z/prNumProcs;

            printf("grid split into z segments of %d\n", localGridDimensions.z);
            printf("grid segments of length: %d\n", segment_len);
            printf("Remaining length %d\n", remainder_len);

            MPI_Pack(&segment_len, 1, MPI_INT, segment_buffer, 4*sizeof(int), &segment_position, MPI_COMM_WORLD);
            MPI_Pack(&(localGridDimensions), 3, MPI_INT, segment_buffer, 4*sizeof(int), &segment_position, MPI_COMM_WORLD);
        }
        
        MPI_Bcast(segment_buffer, 4*sizeof(int), MPI_PACKED, 0, MPI_COMM_WORLD);

        segment_position = 0;
        MPI_Unpack(segment_buffer, 4*sizeof(int), &segment_position, &segment_len, 1, MPI_INT, MPI_COMM_WORLD);
        MPI_Unpack(segment_buffer, 5*sizeof(int), &segment_position, &(localGridDimensions), 3, MPI_INT, MPI_COMM_WORLD);


        if(prProcID == 0){
            for(int txProc = 1; txProc < prNumProcs; txProc++){
                MPI_Isend(&(pGrid->array[segment_len*(txProc-1)]), segment_len, MPI_INT, txProc, tag_Gridtx+txProc, MPI_COMM_WORLD, &(requests_Gridtx[txProc]));
            }

            // Setup overflow workload for proc0
            localGridDimensions.z = pGrid->max.z - localGridDimensions.z*prNumProcs;
            pLocalGrid = grid_new(localGridDimensions);
            memcpy(pLocalGrid->array, &(pGrid->array[prNumProcs*segment_len]), (pGrid->len - prNumProcs*segment_len)*sizeof(int));
        }
        else{
            pLocalGrid = grid_new(localGridDimensions);
            // pSegment = malloc(segment_len*sizeof(int));
            MPI_Irecv(pLocalGrid->array, segment_len, MPI_INT, 0, tag_Gridtx+prProcID, MPI_COMM_WORLD, &(requests_Gridtx[prProcID]));
            MPI_Status status;
            MPI_Wait(&(requests_Gridtx[prProcID]), &status);
        }
        int valids = 0;
        for(int i = 0; i < pLocalGrid->len; i++){
            if(pLocalGrid->array[i] > 0)
                valids++;
        }
        printf("proc %d recvd %d valid nodes\n", prProcID, valids);


        /************** END Grid Distribution *****************/

        MPI_Barrier(MPI_COMM_WORLD);

        /************** BEGIN Graph creation *****************/

        pGraph = csr_new(pLocalGrid->len, pLocalGrid->len*6);
        
        int verticies = planner_convertCSR(pLocalGrid, pGraph);

        printf("proc %d found %d verticies in its graph\n", prProcID, verticies);
        
        MPI_Barrier(MPI_COMM_WORLD);


        /************** END Graph creation *****************/


        if(prProcID == 0){
            send(prSocket, "OK", 3, 0);
            printf("Sent OK\n");
        }
        // MPI_Barrier(MPI_COMM_WORLD);
        getsockopt(prSocket, SOL_SOCKET, SO_ERROR, &socket_error, &socket_error_size);
        MPI_Bcast(&socket_error, 1, MPI_INT, 0, MPI_COMM_WORLD);
        printf("proc %d checkin loop %d\n", prProcID, num_completed_loops);
        num_completed_loops++;
    } // END main loop

    close(prSocket);

    if(pGrid != NULL){
        grid_free(&pGrid);
    }
    if(pGraph != NULL){
       csr_free(&pGraph);
    }
    if(pNetwork != NULL){
        network_free(&pNetwork);
    }

    MPI_Barrier(MPI_COMM_WORLD);
    printf("Process %d / %d exiting\n", prProcID, prNumProcs);
    MPI_Finalize();
    return 0;
}

