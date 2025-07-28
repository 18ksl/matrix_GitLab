/**
 * @file main.c
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 * 
 * 
 */

#include "main.h"
#include "aml.h"
#include "pathgen.h"
#include "graphgen.h"
// #include "kinematics.h"
// #include "analytic_ikin.h"
#include "collision.h"
// #include "libcomm/util/benchmark.h"
#include "libcomm/structs/grid.h"
#include "libcomm/structs/graph.h"
#include "libcomm/comms/server.h"

#include <stddef.h>
#include <stdio.h>
#include <malloc.h>
#include <unistd.h>

int lgsize = 0;
server_instance_t *pServer = NULL;
cartesian_t max;
size_t len;

void print_path(stack_t *node_path)
{
    printf("Path (length %zu): ", node_path->length);
    printf("Path data: ");
    for (size_t i = 0; i < node_path->length; i++) {
        printf("%u ", node_path->data[i]);
    }
    printf("\n");    
}

struct pathgen *initialize(int argc, char **argv){
    aml_init(&argc, &argv);
    
    // Init Path Generation Structure
    struct pathgen *pPathGen = NULL;
    pPathGen = malloc(sizeof(struct pathgen));

    if(!pPathGen){
        MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
    }

    // n_procs is not a power of two
    if((n_procs & (n_procs-1)) != 0){
        fprintf(stderr, "Number of processes %d is not a power of 2\n", n_procs);
        MPI_Abort(MPI_COMM_WORLD, 1);
    }

    for(lgsize = 0; lgsize < n_procs; ++lgsize){
        if(n_procs == (1 << lgsize)) break;
    }

    // Verify lgsize was created properly
    assert(lgsize < n_procs);
    // Verify all threads are online
    printf("proc %d pid %d ppid %u\n", proc_id, getpid(), getppid());
    MPI_Barrier(MPI_COMM_WORLD);


    // Initialize the Network Connection
    if(proc_id == 0){
        printf("Waiting for Network Connection\n");
        pServer = server_init();
        printf("Waiting for client connection\n");
        int cfd = server_connect(pServer);
        printf("Client connected with fd = %d\n", cfd);
        if(cfd < 0){
            fprintf(stderr, "cli connection failure");
            MPI_Abort(MPI_COMM_WORLD, MPI_ERR_PORT);
        }
        max = pServer->initMsg.grid_size;
        len = pServer->initMsg.grid_len;
        printf("New Client: %ld (%d %d %d)\n", len, max.x, max.y, max.z);
    }

    MPI_Bcast(&max, 3, MPI_INT, 0, MPI_COMM_WORLD);
    if(proc_id == 0)
        if(len != (max.x*max.y*max.z)){
            fprintf(stderr, "cli data failure");
            MPI_Abort(MPI_COMM_WORLD, -1);
        }
    
    len = max.x*max.y*max.z;

    int n_elbow_variations = 0;
    if(proc_id == 0)
        n_elbow_variations = pServer->initMsg.n_elbow_variations;
    MPI_Bcast(&n_elbow_variations, 1, MPI_INT, 0, MPI_COMM_WORLD);

    pPathGen->pGraph = gg_generate(max, n_elbow_variations);

    if(!pPathGen->pGraph){
            fprintf(stderr, "graph creation failure");
            MPI_Abort(MPI_COMM_WORLD, -1);
    }

    return pPathGen;
}

int main(int argc, char **argv){

    struct pathgen *pPathGen = initialize(argc, argv);

    // Initialize loop memory
    int sockerr = 0;
    int n_completed_loops = 0;
    msg_request_t *pRequest = malloc(sizeof(msg_request_t));
    size_t packed_size = (len+31)/32;
    uint32_t * packed_grid = malloc(packed_size*sizeof(uint32_t));

    // Initialize pathgen struct
    size_t n_verticies = pPathGen->pGraph->pCSR->max_verticies;
    if(proc_id == 0) printf("Graph has %ld verticies\n", n_verticies*n_procs);
    size_t n_packed = (n_verticies + ulong_bits -1) /ulong_bits;
    pPathGen->n_packed = n_packed;
    pPathGen->h1 = heap_new(n_verticies);
    pPathGen->h2 = heap_new(n_verticies);
    pPathGen->node_path = stack_new();
    pPathGen->invalids = malloc(n_packed*sizeof(unsigned long));
    pPathGen->checked = malloc(n_packed*sizeof(unsigned long));
    pPathGen->closed = malloc(n_packed*sizeof(unsigned long));
    pPathGen->open = malloc(n_packed*sizeof(unsigned long));
    pPathGen->distances = malloc(n_verticies*sizeof(float));
    pPathGen->parents = malloc(n_verticies*sizeof(uint32_t));

    pPathGen->pPose = malloc(sizeof(struct pose));
    
    int REAL_EP = pPathGen->pGraph->n_elbow_positions/2U;
    // Allocate memory for the global variables
    pPathGen->v_vals0 = (double *)malloc(REAL_EP * sizeof(double));
    pPathGen->v_vals1 = (double *)malloc(REAL_EP * sizeof(double));
    pPathGen->u_vals = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->v_vals = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));

    // Allocate memory for the CKIN struct
    pPathGen->ickin.ckin.P2 = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->ickin.ckin.P3 = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->ickin.ckin.P4 = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->ickin.ckin.P5 = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));

    // Allocate memory for the IKIN struct
    pPathGen->ickin.ikin.J1 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J2 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J3 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J4 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J5 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J6 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));
    pPathGen->ickin.ikin.J7 = (double *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(double));

    // Allocate memory for the NBT Frame struct
    pPathGen->fs_nbt.NT = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->fs_nbt.NS = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->fs_nbt.T = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->fs_nbt.BS = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));
    pPathGen->fs_nbt.BT = (vector_t *)malloc(pPathGen->pGraph->n_elbow_positions * sizeof(vector_t));

    pPathGen->pPose->invalid_points = malloc(len*sizeof(vector_t));
    pPathGen->g_max = max;
    pPathGen->g_len = len;

    while(sockerr == 0){
        // BEGIN Client Request
        MPI_Barrier(MPI_COMM_WORLD);
        double t_start = MPI_Wtime();
        double tl_start = MPI_Wtime();
        if(proc_id == 0){
            printf("Waiting for Client Request\n");
            sockerr = server_receive(pServer, pRequest);
            FREE(packed_grid); packed_grid = pRequest->packed_grid;
        }

        MPI_Bcast(&sockerr, 1, MPI_INT, 0, MPI_COMM_WORLD);
        if(sockerr != 0){
            break;
            printf("thread %d encountered socket error %d\n", proc_id, sockerr);
        }

        double t_end = MPI_Wtime();

        if(proc_id == 0)
            printf("BENCH: %f (client network rx)\n", t_end - t_start);

        // Broadcast the request to all MPI processes
        MPI_Bcast(pRequest, sizeof(msg_request_t), MPI_BYTE, 0, MPI_COMM_WORLD);
        MPI_Bcast(packed_grid, packed_size, MPI_UINT32_T, 0, MPI_COMM_WORLD);

        // Initialize pathgen with request
        //vector_t s = pRequest->start;
        //if(proc_id == 0) printf("Start (%0.0f %0.0f %0.0f)\n", s.x, s.y, s.z);
        // cartesian_t S = grid_robot_position_to_coordinates(s, max);
        // printf("Start (%d %d %d)\n", S.x, S.y, S.z);
        // printf("Max (%d %d %d)\n", max.x, max.y, max.z);

        pPathGen->start_idx   = (grid_robot_position_to_index(pRequest->start, max) << pPathGen->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
        pPathGen->target_idx  = (grid_robot_position_to_index(pRequest->target, max) << pPathGen->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
        if (proc_id==0) printf("Target idx: %d Start idx: %d\n",pPathGen->target_idx,pPathGen->start_idx);
        pPathGen->orientation = pRequest->orientation;
        memcpy(pPathGen->q, pRequest->q, sizeof(pRequest->q)); // starting joint position
        // if (proc_id == 0) printf("Joints: %0.0f %0.0f %0.0f %0.0f %0.0f %0.0f\n", pRequest->q[0], pRequest->q[1], pRequest->q[2], pRequest->q[3], pRequest->q[4], pRequest->q[5]);
        if (proc_id ==0) printf("Start (%0.0f %0.0f %0.0f)\n", pRequest->start.x, pRequest->start.y, pRequest->start.z);
        if (proc_id ==0) printf("Target (%0.0f %0.0f %0.0f)\n", pRequest->target.x, pRequest->target.y, pRequest->target.z);
        if (proc_id == 0) printf("Request Orientation: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", pRequest->orientation.w, pRequest->orientation.x, pRequest->orientation.y, pRequest->orientation.z);
        pPathGen->hitting_end_effector = pRequest->hitting_end_effector;
        if ((proc_id ==0)&&(pPathGen->hitting_end_effector)) printf("Hitting end effector");
	pPathGen->packed_grid = packed_grid;
        pPathGen->g_packed    = packed_size;

        // if(proc_id == 0)
        //     printf("BENCH: %f (request bcast)\n", t_after_rx - t_loop_start);
        t_start = MPI_Wtime();

        // Initialize the invalid_points array
        pg_init(pPathGen);
        if(proc_id == 0) printf("Grid has %ld invalid points\n", pPathGen->pPose->n_invalid_points);

        t_end = MPI_Wtime();

        if(proc_id == 0)
            printf("BENCH: %f (path gen init)\n", t_end - t_start);

        t_start = MPI_Wtime();

        // Generate a path
        if(pPathGen->hitting_end_effector){
            pg_solver_multigoal(pPathGen); 
        } else {
            pg_solver(pPathGen);
        }
        if(proc_id == 0) print_path(pPathGen->node_path);
        t_end = MPI_Wtime();
        // MPI_Barrier(MPI_COMM_WORLD);

        //     if (proc_id == 0) {
        // for (int i = 0; i < pPathGen->node_path->length; i++) {
        //         vector_t pos = grid_combined_index_to_robot_position(pPathGen->node_path->data[i], pPathGen->g_max, pPathGen->pGraph->lg_elbow_positions);
        //         int elbow_pos = pPathGen->node_path->data[i] & (pPathGen->pGraph->n_elbow_positions - 1);
        //         printf("  Step %u: (%0.1f, %0.1f, %0.1f) elbow: %d\n", i, pos.x, pos.y, pos.z, elbow_pos);
        //     }
        // }

        if(proc_id == 0)
            printf("BENCH: %f (search)\n", t_end - t_start);

        t_start = MPI_Wtime();

        // Free any previously allocated path before generating a new one
        // if (pPathGen->path != NULL) {
            // FREE(pPathGen->path);
            pPathGen->path = NULL;
        // }

        // Generate appropriate path based on node_path length
        if(pPathGen->node_path->length == 0) {
            pg_gen_empty_path(pPathGen);
            if(proc_id == 0) printf("No path found to target\n");
        } else {
            pg_gen_path(pPathGen);
        }

        t_end = MPI_Wtime();

        // Handle response transmission (only on proc 0)
        if(proc_id == 0) {
            printf("BENCH: %f (backtrace)\n", t_end - t_start);
            msg_response_t *pRsp = malloc(sizeof(msg_response_t));
            if (!pRsp) {
                fprintf(stderr, "Failed to allocate response memory\n");
                sockerr = -1;
                MPI_Bcast(&sockerr, 1, MPI_INT, 0, MPI_COMM_WORLD);
                break;
            }
            
            pRsp->header.msgtype = eMSGRESPONSE;
            
            if(pPathGen->node_path->length == 0) {
                // Single point response for empty path
                pRsp->n_path = 1;
                pRsp->path = malloc(sizeof(rpose_t));
                if (!pRsp->path) {
                    fprintf(stderr, "Failed to allocate response path memory\n");
                    FREE(pRsp);
                    sockerr = -1;
                    MPI_Bcast(&sockerr, 1, MPI_INT, 0, MPI_COMM_WORLD);
                    break;
                }
                memcpy(&pRsp->path->joints, pPathGen->q, sizeof(vec7d_t));
                pRsp->path->elbow_shift = pRequest->elbow_shift;
                pRsp->path->position = pRequest->start;
            } else {
                // Full path response
                printf("Preparing response with %ld nodes\n", pPathGen->node_path->length);
                pRsp->n_path = pPathGen->node_path->length;
                pRsp->path = pPathGen->path;
            }
            
            server_transmit(pServer, pRsp);
            
            // pRsp is freed by server_transmit, but we need to keep a local copy of path
            // if we allocated it ourselves (empty path case)
            if (pPathGen->node_path->length == 0) {
                FREE(pPathGen->path);
                pPathGen->path = NULL;
            }
        } else {
            // Non-root processes should free their path memory
            FREE(pPathGen->path);
            pPathGen->path = NULL;
        }

        // Make sure all processes know about any errors that occurred
        MPI_Bcast(&sockerr, 1, MPI_INT, 0, MPI_COMM_WORLD);
        if (sockerr != 0) break;

        if(proc_id == 0){
            double t_total = MPI_Wtime() - tl_start;
            printf("BENCH: %f (loop total)\n", t_total);
            printf("BENCH: %f (compute total)\n", t_total-t_end);
            socklen_t socksize = sizeof(sockerr);
            getsockopt(pServer->socket, SOL_SOCKET, SO_ERROR, &sockerr, &socksize);
        }
    }
    // Free Request Data
    //FREE(pRequest->packed_grid);
    FREE(pRequest);

    // Free Pathgen Data
    FREE(pPathGen->node_path);
    heap_free(pPathGen->h1);
    heap_free(pPathGen->h2);
    FREE(pPathGen->invalids);
    FREE(pPathGen->checked);
    FREE(pPathGen->distances);
    FREE(pPathGen->parents);
    FREE(pPathGen->pGraph->pCSR->vertexlist);
    FREE(pPathGen->pGraph->pCSR->edgelist);
    FREE(pPathGen->pGraph->pCSR);
    FREE(pPathGen->pGraph);

    FREE(pPathGen->pPose->invalid_points);
    FREE(pPathGen->pPose);

    // Free memory for the global variables
    free(pPathGen->v_vals0);
    free(pPathGen->v_vals1);
    free(pPathGen->u_vals);
    free(pPathGen->v_vals);

    // Free memory for the CKIN struct
    free(pPathGen->ickin.ckin.P2);
    free(pPathGen->ickin.ckin.P3);
    free(pPathGen->ickin.ckin.P4);
    free(pPathGen->ickin.ckin.P5);

    // Free memory for the IKIN struct
    free(pPathGen->ickin.ikin.J1);
    free(pPathGen->ickin.ikin.J2);
    free(pPathGen->ickin.ikin.J3);
    free(pPathGen->ickin.ikin.J4);
    free(pPathGen->ickin.ikin.J5);
    free(pPathGen->ickin.ikin.J6);
    free(pPathGen->ickin.ikin.J7);

    // Free memory for the NBT Frame struct
    free(pPathGen->fs_nbt.NT);
    free(pPathGen->fs_nbt.NS);
    free(pPathGen->fs_nbt.T);
    free(pPathGen->fs_nbt.BS);
    free(pPathGen->fs_nbt.BT);

    
    FREE(pPathGen);


    aml_finalize();

    if(proc_id == 0) printf("Client Disconnected\n");

    return 0;
}


