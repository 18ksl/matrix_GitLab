/**
 * @file solver.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @author Kieran Lachmansingh 
 * @brief MPI program to solve a CSR Graph
 * @version 1.4
 * @date 2024-07-19
 * 
 * @copyright Copyright (c) 2024
 * 
 * MPI A* Graph Solver
 *
 * Inspiration taken from Graph500 reference code.
 *   Modified to only explore nodes in the cartesian direction
 *   of the target node. Also takes into account changes in elbow position.
 * Inspiration taken from https://github.com/jakezych/parallel-a-star/tree/main
 */


#include "analytic_ikin.h"
#include "main.h"
#include "pathgen.h"
#include "libcomm/structs/stack.h"
#include "libcomm/structs/heap.h"
#include <assert.h>
#include "aml.h"
#include <math.h>
#include <float.h>
#include <limits.h>
#include <collision.h>

#define AML_VISIT 1

#define DEBUG
#define MAX_ITERATIONS 3000
// Graph packed arrays
unsigned long *invalids; // invalid set - nodes that have been validated
unsigned long *checked; // checked set - nodes that have been checked for validity (safe to move there or not)
unsigned long *closed; // closed set
unsigned long *open; // open set

float *distances; // record g scores of nodes
uint32_t *cameFrom; // holds pointers to parent nodes
heap_t *h1; // heaps used for holding incoming messages (of nodes)
heap_t *h2;
stack_t *sp; // stack to record path (using values from cameFrom)

int pathFound; // Flag to indicate if the path is found
int pathCost; // Cost of the current best path
// Graph 
pcsr_t *pCSR;
struct pathgen *pPGen;

// Grid+Graph informations
cartesian_t g_max;
cartesian_t trg_cart = {0};
cartesian_t strt_cart = {0};
vector_t debug_start={0};
int         trg_pose = 0;
int         strt_pose = 0;
int         lgvariations = 0;
int         variations = 0;


uint32_t target = 0xBEEF; // Target node
uint32_t source = 0xBEEF; // Source node
double *q; // Joint starting position

// Weights - Adjust these to weight differently
float w_pose = 1.0, w_dist = 1.0, w_penalty = 0.8;

int handle_ID = 1;

// returns distance from a node to the target
// float distance_heuristic(uint32_t node){
//     cartesian_t xyz = grid_index_to_coordinates(node >> lgvariations, g_max);
//     cartesian_t target_xyz = trg_cart;
    
//     float d_x = (float)abs(target_xyz.x - xyz.x);
//     float d_y = (float)abs(target_xyz.y - xyz.y);
//     float d_z = (float)abs(target_xyz.z - xyz.z);
    
//     // Use Euclidean distance as heuristic - better for environments with diagonal movement
//     return sqrt(d_x*d_x + d_y*d_y + d_z*d_z);
// }
double calculate_move_weight(uint32_t _start, uint32_t goal) {
    // Extract elbow positions with a single mask operation
    const uint32_t mask = variations - 1;
    const int parent_elbow = _start & mask;
    const int child_elbow = goal & mask;
    
    // Extract grid positions (most frequent operation - 6.84 ir)
    const uint32_t parent_grid = _start >> lgvariations;
    const uint32_t child_grid = goal >> lgvariations;
    


    // Define hemispheres: 0 to variations/2-1 and variations/2 to variations-1
    const double midpoint = variations / 2 - 0.5;
    const double elbow_distance = abs(parent_elbow - child_elbow) / (double)variations;

    const double parent_center_penalty = abs(parent_elbow - midpoint) / (double)variations;
    const double child_center_penalty = abs(child_elbow - midpoint) / (double)variations;
    
    // Make it truly symmetric by using the same weight for both
    const double center_penalty = 0.3 * (parent_center_penalty + child_center_penalty);
    
    double elbow_weight = elbow_distance + center_penalty;

    // Fast path: Check if only elbow position changed (second most frequent condition)
    if (parent_grid == child_grid) {
        // Early return for same elbow position
        return elbow_weight;
    }
   
    // Calculate coordinate differences directly without temporary storage
    // Extract coordinates only once (profiling shows this is expensive)
    cartesian_t parent_xyz = grid_index_to_coordinates(parent_grid, g_max);
    cartesian_t child_xyz = grid_index_to_coordinates(child_grid, g_max);
    
    int dx = child_xyz.x - parent_xyz.x;
    int dy = child_xyz.y - parent_xyz.y;
    int dz = child_xyz.z - parent_xyz.z;
    
    // Use branchless absolute value (more efficient than branch)
    dx = (dx >= 0) ? dx : -dx;
    dy = (dy >= 0) ? dy : -dy;
    dz = (dz >= 0) ? dz : -dz;
    
    // Pre-compute constants to avoid repeated calculations
    static const double SQRT2 = 1.414214f;
    static const double SQRT3 = 1.732051f;
    
    // Optimize most common cases based on profiling (dx/dy/dz = 0 checks are frequent)
    // Single axis movements (high frequency)
    if (dx == 0 && dy == 0) return elbow_weight + (double)dz;  // 1.44 ir
    if (dx == 0 && dz == 0) return elbow_weight + (double)dy;  // 1.33 ir
    if (dy == 0 && dz == 0) return elbow_weight + (double)dx;  // 1.28 ir
    
    // Process the next most common case - planar movement
    if (dx == 0) {  // Movement in YZ plane (0.70 ir)
        if (dy == dz) return elbow_weight + dy * SQRT2;   // 45° diagonal (0.42 ir)
        return elbow_weight + SQRT2 * (dy < dz ? dy : dz) + (dy > dz ? dy - dz : dz - dy);
    }
    
    if (dy == 0) {  // Movement in XZ plane (0.56 ir)
        if (dx == dz) return elbow_weight + dx * SQRT2;   // 45° diagonal (0.14 ir)
        return elbow_weight + SQRT2 * (dx < dz ? dx : dz) + (dx > dz ? dx - dz : dz - dx);
    }
    
    if (dz == 0) {  // Movement in XY plane (0.42 ir)
        if (dx == dy) return elbow_weight + dx * SQRT2;   // 45° diagonal (0.70 ir)
        return elbow_weight + SQRT2 * (dx < dy ? dx : dy) + (dx > dy ? dx - dy : dy - dx);
    }
    
    // 3D diagonal case - perfect diagonal
    if (dx == dy && dy == dz) {  // 1.11 ir
        return elbow_weight + dx * SQRT3;
    }
    
    // General 3D movement with 2 equal dimensions
    if (dx == dy || dx == dz || dy == dz) {
        // Find max value without branches
        int max_diff = (dx > dy) ? ((dx > dz) ? dx : dz) : ((dy > dz) ? dy : dz);
        int sum = dx + dy + dz;
        return elbow_weight + max_diff * SQRT2 + (sum - 2*max_diff);
    }
    
    // General case - use fast square root
    return elbow_weight + sqrt((double)(dx*dx + dy*dy + dz*dz));
}

// Sends a visit message to the destination vertex
void send_visit(edge_t dest_v, edge_t src_v, float delta){
    // this line is used for matching | send_visit(neighbour, node, tentativeGScore);
    vmsg m = {delta, src_v, dest_v};
    // printf("[DEBUG] Process %d: Sending visit message from node %u to node %u (delta=%f)\n", 
    //        proc_id, src_v, dest_v, delta);
    aml_send(&m, AML_VISIT, sizeof(vmsg), VERTEX_OWNER(dest_v));
}

// called once for each valid neighbour node that needs to be explored
// on the process that owns the destination vertex
// handles node update from other processors
// Uses ID 1 for normal visit
void visit_hndl(int from, void *dat, int size){
    if(handle_ID == 2) return;
    vmsg *m = dat;
    uint32_t dest_v = m->dest_v;
    float new_score = m->delta;
    
    #ifdef DEBUG
    if (proc_id == VERTEX_OWNER(dest_v)) {
        //printf("[DEBUG] Process %d: Received visit message for node %u (%f %f %f) from node %u (delta=%f)\n",
        //       proc_id, dest_v, grid_index_to_robot_position(dest_v >> lgvariations, g_max).x, grid_index_to_robot_position(dest_v >> lgvariations, g_max).y, grid_index_to_robot_position(dest_v >> lgvariations, g_max).z, m->src_v, new_score);
    }
    #endif
    
    // Quick validity check using a single if statement
    // Skip processing entirely if node is already known to be invalid
    if (TEST_TWO_ARRAYS(checked, invalids, dest_v)) {
        // printf("[DEBUG] Process %d: Node %u is already known to be invalid\n", proc_id, dest_v);
        return;
    }
    
    // Instead of checking if the node is valid, move it to after a path has been found

    // Cache local index to avoid recalculation
    uint32_t local_dest = VERTEX_LOCAL(dest_v);
    
    // Cache current distance for comparison
    float current_distance = distances[local_dest];
    
    // Early exit if new score isn't better (avoids unnecessary operations)
    if (new_score >= current_distance) {
        return;
    }
    
    // We have a better path - update all relevant data at once
    
    // Reset from closed set if needed (only one bit operation)
    if (TEST_BIT(closed, dest_v)) {
        RESET_BIT(closed, dest_v);
    }

    // Update path tracking data
    cameFrom[local_dest] = m->src_v;
    distances[local_dest] = new_score;
    
    // Only set open bit if needed (avoid redundant operations)
    if (!TEST_BIT(open, dest_v)) {
        SET_BIT(open, dest_v);
    }
    
    // Precompute the f-score to avoid recalculation in heap_insert
    float h_score = calculate_move_weight(dest_v,target);
    float f_score = new_score + h_score;
    
    // Insert into heap (only once we're sure this is necessary)
    heap_insert(h2, (heap_node_t){dest_v, f_score});
    
    // Debug output (guarded by macro to eliminate overhead when not debugging)
    #ifdef DEBUG
    // printf("Process %d: Setting parent of node %u to %u (g=%f, h=%f, f=%f)\n", 
    //         proc_id, dest_v, m->src_v, new_score, h_score, f_score);
    #endif
}

void reset_search() {
    // Reset all closed flags with a single memset
    memset(closed, 0, pPGen->n_packed * sizeof(unsigned long));
    // Reset distances and parents only for vertices owned by this process
    size_t max_vertices = pPGen->pGraph->pCSR->max_verticies;
    // size_t local_vertices = PROCESS_SIZE(max_vertices);
    
    // if (local_vertices > 0) {
        // Use memset for bulk initialization where possible
        memset(distances, 0xFF, max_vertices * sizeof(float));  // Set all to 0xFFFFFFFF (bit pattern for FLT_MAX)
        memset(cameFrom, 0xFF, max_vertices * sizeof(uint32_t)); // Set all to UINT32_MAX
    // }
    
    // Clear frontiers
    heap_clear(h1);
    heap_clear(h2);

    // Restart from the source node
    if (proc_id == VERTEX_OWNER(source)) {
        SET_BIT(open, source);
        distances[VERTEX_LOCAL(source)] = 0.0;
        heap_insert(h2, (heap_node_t){source, 0.0});
    }
}

int reconstructPath(uint32_t target_node, uint32_t source_node, uint32_t owner_proc) {
    // Clear any existing path
    stack_clear(sp);
    
    // First collect all nodes in a temporary array (only on owner process)
    uint32_t *temp_path = NULL;
    size_t temp_length = 0;
    size_t temp_capacity = 1000; // Initial capacity
    
    if (proc_id == owner_proc) {
        temp_path = malloc(temp_capacity * sizeof(uint32_t));
        if (!temp_path) {
            printf("Error: Failed to allocate memory for temporary path\n");
            return 0;
        }
    }
    
    // Build the path in reverse first (from target to source)
    uint32_t current = target_node;
    uint32_t last_node = UINT32_MAX;
    int iterations = 0;
    int max_iterations = 1000; // Safety limit
    
    if (proc_id == owner_proc) {
        #ifdef DEBUG
        printf("Process %d reconstructing path from source %u to target %u\n", 
               proc_id, source_node, target_node);
        #endif
    }
    
    // First collect the path in reverse order (target to source)
    while (current != source_node && iterations < max_iterations) {
        iterations++;
        #ifdef DEBUG
        if(iterations%5==0) printf("iteration %d\n", iterations);
        #endif

        // Combine validation steps
        if (!TEST_BIT(checked, current)) {
            SET_BIT(checked, current);
            // Only validate if not already checked
            if (pg_validate(pPGen, current)) {
                // Valid node, continue
            } else {
                SET_BIT(invalids, current);
                // Invalid node, exit early
                if (proc_id == owner_proc) {
                    free(temp_path);
                }
                #ifdef DEBUG
                // printf("Node %u (%0.1f %0.1f %0.1f %d) [iteration %d] is invalid\n", current, grid_index_to_robot_position(current >> lgvariations, g_max).x, grid_index_to_robot_position(current >> lgvariations, g_max).y, grid_index_to_robot_position(current >> lgvariations, g_max).z, iterations);
                #endif
                return 0;
            }
        }
        
        // The owner process adds this node to the temporary path
        if (proc_id == owner_proc) {
            if (temp_length >= temp_capacity) {
                temp_capacity *= 2;
                uint32_t *new_temp = realloc(temp_path, temp_capacity * sizeof(uint32_t));
                if (!new_temp) {
                    free(temp_path);
                    return 0;
                }
                temp_path = new_temp;
            }
            temp_path[temp_length++] = current;
        }
        
        // Get the parent of the current node
        uint32_t parent_node = UINT32_MAX;
        int owner = VERTEX_OWNER(current);
        
        // If the current node is owned by the current process, then get the parent node
        if (proc_id == owner) {
            uint32_t local_idx = VERTEX_LOCAL(current);
            parent_node = cameFrom[local_idx];
        }
        
        // Broadcast parent to all processes
        MPI_Bcast(&parent_node, 1, MPI_UINT32_T, owner, MPI_COMM_WORLD);
        
        // Sanity checks
        if (parent_node == UINT32_MAX) {
            if (proc_id == owner_proc) {
                printf("Error: Node %u has no parent!\n", current);
                free(temp_path);
            }
            return 0;
        }
        
        if (parent_node == current) {
            if (proc_id == owner_proc) {
                printf("Error: Node %u has itself as parent!\n", current);
                free(temp_path);
            }
            return 0;
        }
        
        if (parent_node == last_node) {
            if (proc_id == owner_proc) {
                printf("Error: Cycle detected in path! %u -> %u -> %u\n", 
                       last_node, current, parent_node);
                free(temp_path);
            }
            return 0;
        }
        
        // Move to the parent node
        last_node = current;
        current = parent_node;
    }
    
    // Add the source node to complete the path
    if (proc_id == owner_proc && iterations < max_iterations) {
        // Add source node to temp path
        if (temp_length >= temp_capacity) {
            temp_capacity++;
            uint32_t *new_temp = realloc(temp_path, temp_capacity * sizeof(uint32_t));
            if (!new_temp) {
                free(temp_path);
                return 0;
            }
            temp_path = new_temp;
        }
        temp_path[temp_length++] = source_node;

        // Now push nodes onto stack in reverse order to get source->target
        for (size_t i = temp_length; i > 0; i--) {
            stack_push(sp, temp_path[i-1]);
        }
        
        free(temp_path);

        if (sp->length > 0) {
            printf("Path complete with %lu steps\n", sp->length);
        } else {
            printf("Error: Failed to reconstruct path!\n");
        }
    }
    
    // Check for path reconstruction failure
    if (iterations >= max_iterations && proc_id == owner_proc) {
        printf("Warning: Path reconstruction exceeded maximum iterations!\n");
    }

    if(pathCost < sp->length){
        #ifdef DEBUG
        printf("Previous path is shorter than current path\n");
        #endif
        return 0;
    }
    
    // Broadcast the path length to all processes
    MPI_Bcast(&sp->length, 1, MPI_UINT32_T, owner_proc, MPI_COMM_WORLD);
    
    // Make sure all processes have enough capacity for the path
    if (proc_id != owner_proc && sp->length > 0) {
        if (sp->capacity < sp->length) {
            sp->capacity = sp->length;
            sp->data = realloc(sp->data, sp->capacity * sizeof(uint32_t));
        }
    }
    
    // Broadcast the entire path to all processes
    if (sp->length > 0) {
        MPI_Bcast(sp->data, sp->length, MPI_UINT32_T, owner_proc, MPI_COMM_WORLD);
    }
    
    pathCost = sp->length;
    return 1;
}


// main algorithm loop
void solver(void){   
    uint32_t sum = 1;
    int global_target_found = 0;
    uint32_t path_owner = UINT32_MAX;
    int final_dist=(int)calculate_move_weight(source,target)/2;
    double avg_dist=FLT_MAX;
    double avg_dist_sum=0;
    
    while(sum > 0) {
        int local_target_found = 0;
        
        // Process nodes in current heap
        while(h1->length > 0 && !global_target_found) {
            uint32_t node = heap_pop(h1);
            //  printf("Processing node %u (%0.1f %0.1f %0.1f %d)\n", node, grid_index_to_robot_position(node >> lgvariations, g_max).x, grid_index_to_robot_position(node >> lgvariations, g_max).y, grid_index_to_robot_position(node >> lgvariations, g_max).z, node & (variations - 1));
            
            // Remove from open set
            RESET_BIT(open, node);
            // Add to closed set
            SET_BIT(closed, node);

            // Check if target node is reached
            if(node == target) {
                printf("Target node %u (%0.1f %0.1f %0.1f %d) found\n", node, grid_index_to_robot_position(node >> lgvariations, g_max).x, grid_index_to_robot_position(node >> lgvariations, g_max).y, grid_index_to_robot_position(node >> lgvariations, g_max).z, node & (variations - 1));
                local_target_found = 1;
                path_owner = proc_id;
                //break;
            }

            //update avg distance
            avg_dist += calculate_move_weight(node,target);
            avg_dist_sum++;
            // Process neighbors
            uint32_t start = pCSR->vertexlist[VERTEX_LOCAL(node)].start;
            uint32_t end = start + pCSR->vertexlist[VERTEX_LOCAL(node)].n_neighbors;

            for(int e = start; e < end; e++) {
                edge_t neighbour = pCSR->edgelist[e];
                float tentativeGScore = distances[VERTEX_LOCAL(node)] + 1;
                send_visit(neighbour, node, tentativeGScore);
            }
        }

        // Synchronize AML messages
        aml_barrier();

        // Log time since last sync
        #ifdef TIMING
        double current_time = MPI_Wtime();
        double elapsed = current_time - last_sync_time;
        if (proc_id == 0) {
            printf("Sync %ld completed - Time since last sync: %.4f seconds\n", 
                   counter, elapsed);
        }
        last_sync_time = current_time;
        #endif

        //if current average distance from start to node is at least 90% of the distance from start to target, then broadcast
        //avg_dist = avg_dist / avg_dist_sum;
        //if(abs(avg_dist) <= abs(0.1 * distance_heuristic(source))){
            // printf("avg dist: %f\n", avg_dist);
        //    broadcast_flag = true;
        //}
        //if(broadcast_flag){
            MPI_Allreduce(&local_target_found, &global_target_found, 1, MPI_INT, MPI_MAX, MPI_COMM_WORLD);
        //}
        //reset avg distance
        avg_dist_sum = 0;
        avg_dist = 0;

        // If target was found, determine which process found it
        if (global_target_found) {
            #ifdef DEBUG
            if (local_target_found) {
                printf("Process %d broadcasting that it found the target\n", proc_id);
            }
            #endif
            
            // Broadcast the ID of the process that found the target
            MPI_Allreduce(&path_owner, &path_owner, 1, MPI_UINT32_T, MPI_MIN, MPI_COMM_WORLD);
            
            // Collaborative path reconstruction
            if(reconstructPath(target, source, path_owner)){
                // Path has been found, set the flag
                if (proc_id == 0) printf("Path found\n");
                pathFound = 1;
                return;
            }else{
                if (proc_id == 0) printf("Exited reconstruct path\n");
                reset_search();
                global_target_found = 0;
                local_target_found = 0;
            }
            
        }

        // If target not found, continue with next batch of nodes by swapping heaps
        heap_t *tmp = h1;
        h1 = h2;
        h2 = tmp;

        // Check if any nodes are left to process
        MPI_Allreduce(&h1->length, &sum, 1, MPI_INT32_T, MPI_SUM, MPI_COMM_WORLD);
    }
    if(sum == 0 && !global_target_found && proc_id == 0){
        printf("A* completed without finding target\n");

	    stack_clear(sp);
    }
    pg_solver_multigoal(pPGen); //Added a backup to find nearest valid node
}

int find_closest_node(uint32_t target, uint32_t source_elbow, struct pathgen *pPG, int ELBOW_POINTS) {
    
    int local_target_found=0;
    int global_target_found=0;    
    uint32_t best_node;
    double current_distance,best_distance;
    best_distance=FLT_MAX;
	
    // Extract the current elbow position from target
    int target_elbow = target & (variations - 1);//in the main.c we set the target tothe same elbow posn as the source
    uint32_t base_idx = target >> lgvariations;//this is the spatial index
    int current_elbow = target_elbow;

   
    #ifdef DEBUG
    if (proc_id == 0) printf("find closest node | target: %d | start: %d | target_elbow: %d source_elbow: %d\n",target,source, target_elbow, source_elbow);
    #endif
    
    pg_validate_all(pPG, target);
	if (proc_id==0)printf("-----\n");
	MPI_Barrier(MPI_COMM_WORLD);
    //befor ikin, print all bits of adj_idx
    for (int i=0;i<pPG->pGraph->n_elbow_positions;i++){
        uint32_t adj_idx = (base_idx << pPG->pGraph->lg_elbow_positions) | i;
        if(proc_id==VERTEX_OWNER(adj_idx)) printf("pg_validate_all %d: after validate: %u check: %d inv: %d\n",proc_id, adj_idx, TEST_BIT(checked,adj_idx), TEST_BIT(invalids,adj_idx));
    }
    MPI_Barrier(MPI_COMM_WORLD);
    // First try the current position
    //const uint32_t base_idx = target >> lgvariations;
    uint32_t current_vertex = (base_idx << lgvariations) | current_elbow;
    int current_invalid = TEST_BIT(invalids, current_vertex);
    vector_t loc = grid_index_to_robot_position(base_idx, pPG->g_max);
    
    #ifdef DEBUG
    //if(proc_id == VERTEX_OWNER(current_vertex)) printf("Testing current position: vertex=%u, check: %d inv: %d\n", current_vertex, TEST_BIT(checked,current_vertex), TEST_BIT(invalids,current_vertex));
    #endif
    
    //if ((proc_id == VERTEX_OWNER(current_vertex))&& !TEST_BIT(invalids,current_vertex)) {
    //    #ifdef DEBUG
    //    if(proc_id == VERTEX_OWNER(current_vertex)) printf("idx: %u is valid (%0.1f %0.1f %0.1f %d)\n", current_vertex, loc.x, loc.y, loc.z, current_elbow);
    //    #endif
    //    return current_elbow;
    //} else {
    //    #ifdef DEBUG
    //    if(proc_id == VERTEX_OWNER(current_vertex)) printf("1st check: idx: %u is INVALID (%0.1f %0.1f %0.1f %d)\n",current_vertex, loc.x, loc.y, loc.z, current_elbow);
    //    #endif
    //}

    
    // Calculate heuristic distances for all other elbow positions
   // uint32_t source_vertex = target | source_elbow;  // Reconstruct source vertex
    
    for (int i = 0; i < variations; i++) {
        uint32_t test_vertex = (base_idx << lgvariations) | i;
        //if (i == source_elbow) {
        //    if(proc_id==0) printf("skipping current position: %u check: %d inv: %d\n", test_vertex, TEST_BIT(checked,test_vertex), TEST_BIT(invalids,test_vertex));
        //    continue;  // Skip current position (already tested)
        //}
                
        if(proc_id == VERTEX_OWNER(test_vertex)) printf("test_vertex: %u check: %d inv: %d\n", test_vertex, TEST_BIT(checked,test_vertex), TEST_BIT(invalids,test_vertex));
        if (!TEST_BIT(invalids, test_vertex)&&(proc_id == VERTEX_OWNER(test_vertex))) {
            // Calculate heuristic distance from source to this candidate
            current_distance = calculate_move_weight(test_vertex,pPG->start_idx);
            printf("best_dist: %0.3f current_dist: %0.3f test_vert: %u start_idx: %u\n",best_distance,current_distance,test_vertex,pPG->start_idx);
	    
	    if (current_distance>=best_distance){
		continue;
	    }//skip if distance is not better
            best_distance = current_distance;
            best_node=test_vertex;
	    local_target_found=true;
            
            #ifdef DEBUG
            if(proc_id == VERTEX_OWNER(test_vertex)) printf("Valid candidate: elbow=%d, current_dist=%.6f\n", i,current_distance);
            #endif
        } else {
            #ifdef DEBUG
            if(proc_id == VERTEX_OWNER(test_vertex)) printf("idx: %u is INVALID (%0.1f %0.1f %0.1f %d)|check %d inv %d\n", test_vertex, loc.x, loc.y, loc.z, i,TEST_BIT(checked,test_vertex),TEST_BIT(invalids,test_vertex));
            #endif
        }
    }

    //need to communicate with all procs who has the best target
    
    struct {
	    double distance;
	    int path_owner;
    } local_vals, global_vals;

    if(local_target_found){
	    local_vals.distance = best_distance;
	    local_vals.path_owner = proc_id;
    }else{
	    local_vals.distance = FLT_MAX;
	    local_vals.path_owner = proc_id;
    }
    MPI_Allreduce(&local_vals,&global_vals, 1, MPI_DOUBLE_INT,MPI_MINLOC,MPI_COMM_WORLD);
    MPI_Barrier(MPI_COMM_WORLD);
    if(global_vals.distance == FLT_MAX){
	printf("No valid position found in any elbow configuration\n");
	return UINT32_MAX;
    }
    MPI_Bcast(&best_node, 1, MPI_UINT32_T, global_vals.path_owner, MPI_COMM_WORLD);

    target = best_node;
    
    #ifdef DEBUG
    printf("Selected best candidate: %u, global_dist=%.6f (%0.1f %0.1f %0.1f %d)\n", 
                            target, global_vals.distance, loc.x, loc.y, loc.z, target & (variations-1));
    #endif
    
    return target&(variations-1);
}

// Initializer / Caller
void pg_solver(struct pathgen *pPG){
    // Initialize all globals
    invalids  = pPG->invalids;
    checked = pPG->checked;
    distances = pPG->distances;
    cameFrom = pPG->parents;
    closed = pPG->closed;
    open = pPG->open;
    // Initialize heaps and stack
    h1 = pPG->h1;
    h2 = pPG->h2;
    sp = pPG->node_path;
    pCSR = pPG->pGraph->pCSR;
    g_max = pPG->g_max;
    lgvariations = pPG->pGraph->lg_elbow_positions;
    variations = pPG->pGraph->n_elbow_positions;
    pPGen = pPG;
    // Initialize target and source verticies
    target = pPG->target_idx;
    source = pPG->start_idx;
    q = pPG->q; //Initialize joint starting position
    // Initialize pathFound flag
    pathFound = 0;
    pathCost = INT_MAX;
    stack_clear(sp);
    heap_clear(h1);
    heap_clear(h2);
    // Setup target node distance cals
    trg_cart = grid_index_to_coordinates(target >> lgvariations, g_max); //trg_cart is the spatial index
    trg_pose = target & (variations - 1); //trg_pose is the elbow position
    // Setup start node
    strt_cart = grid_index_to_coordinates(source >> lgvariations, g_max);
    strt_pose = source & (variations - 1);
    size_t n_verticies = pPG->pGraph->pCSR->max_verticies;

    int closest_elbow = find_closest_node(target, strt_pose, pPG, pPG->pGraph->n_elbow_positions);
    #ifdef DEBUG
    printf("closest_elbow: %d\n", closest_elbow);
    #endif
    
    // If no valid elbow position found, we need to handle this case
    if (closest_elbow == UINT32_MAX) {
        if(proc_id == 0) printf("No valid elbow position found for target position\n");
        pathFound = 0;
        if(proc_id == 0) printf("Switching to multigoal solver\n");
        pg_solver_multigoal(pPG);
        return;
    }
    
    target = target & ~(variations - 1);
    target |= closest_elbow;

    // Erase out all previous data
    stack_clear(sp);
    heap_clear(h1);
    heap_clear(h2);
    memset(closed, 0, pPG->n_packed*sizeof(unsigned long));
    memset(open, 0, pPG->n_packed*sizeof(unsigned long));
    for(int i = 0; i < n_verticies; i++){
        distances[i] = FLT_MAX; // Initialize distances to infinity
        cameFrom[i] = UINT32_MAX;  // Use UINT32_MAX to indicate no parent
    }
    trg_cart = grid_index_to_coordinates(target >> lgvariations, g_max);
    trg_pose = target & (variations - 1);
    // Setup the start node as the first node to search
    if(proc_id == VERTEX_OWNER(source)){
        printf("Starting Graph Search:\n");
        printf("starting Vertex owned by process %d\n", proc_id);
        printf("Graph Search using %d (%d) variations\n", variations, lgvariations);
        printf("Starting Vertex = %d (%d)\n", source, source & (variations - 1));
        vector_t cart = grid_index_to_robot_position(source>>lgvariations, g_max);
        printf("Starting Position relative to robot base (%0.1f %0.1f %0.1f)\n", cart.x, cart.y, cart.z);
        printf("Target Vertex   =  %d (%d)\n", target, target & (variations - 1));
        //printf("Target Position (%d %d %d)\n", trg_cart.x, trg_cart.y, trg_cart.z);
        printf("Target Position (%d %d %d | %d)\n", trg_cart.x, trg_cart.y, trg_cart.z, target & (variations - 1));

	printf("Target Position relative to robot base (%0.1f %0.1f %0.1f)\n", 
            grid_index_to_robot_position(target>>lgvariations, g_max).x, 
            grid_index_to_robot_position(target>>lgvariations, g_max).y, 
            grid_index_to_robot_position(target>>lgvariations, g_max).z);
	//	printf("Starting Position (%d %d %d)\n",strt_cart.x,strt_cart.y,strt_cart.z);
                printf("Starting Position (%d %d %d | %d)\n",strt_cart.x,strt_cart.y,strt_cart.z, source & (variations - 1));

	printf("Travel Distance = %0.2f\n\n", calculate_move_weight(source,target));
        // Insert the source node into the heap
        heap_insert(h1, (heap_node_t){source, 0.0});
        distances[VERTEX_LOCAL(source)] = 0.0;
        SET_BIT(open, source);
    }
MPI_Barrier(MPI_COMM_WORLD);    
    // Register the visit callback for AML
    aml_register_handler(visit_hndl, AML_VISIT);
    handle_ID = 1; //set to 1 for normal visit
    // Run the solver

    solver();

    if(proc_id == VERTEX_OWNER(target)){
        printf("Finished Graph Solve\n");
        printf("Target Vertex   =  %d (%d)\n", target, target & (variations - 1));
        printf("Target Distance %0.2f \n", distances[VERTEX_LOCAL(target)]);
        printf("Starting Vertex = %d (%d)\n", source, source & (variations - 1));
    }
    printf("%d Finished Graph Solve\n",proc_id);
    if(pPG->node_path->length == 0){
    	printf("No valid elbow position found for target position\n");
        	pathFound = 0;
        	printf("Switching to multigoal solver\n");
       		pg_solver_multigoal(pPG);
    		return;

    }
}



