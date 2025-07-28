/**
* @file solver_multigoal.c
* @author Kieran Lachmansingh
* @author Jacob Chisholm (https://Jchisholm204.github.io)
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
#include <immintrin.h>
#include <math.h>
#include <float.h>
#include <limits.h>
#include <collision.h>

// #define DEBUG
#define AML_VISIT 1

//#define DEBUG
#define MAX_ITERATIONS 3000
// Graph packed arrays
extern unsigned long *invalids; // invalid set - nodes that have been validated
extern unsigned long *checked; // checked set - nodes that have been checked for validity (safe to move there or not)
extern unsigned long *closed; // closed set
extern unsigned long *open; // open set

extern float *distances; // record g scores of nodes
extern uint32_t *cameFrom; // holds pointers to parent nodes
extern heap_t *h1; // heaps used for holding incoming messages (of nodes)
extern heap_t *h2;
extern stack_t *sp; // stack to record path (using values from cameFrom)

extern int pathFound; // Flag to indicate if the path is found
extern int pathCost; // Cost of the current best path
// Graph 
extern pcsr_t *pCSR;
extern struct pathgen *pPGen;

// Grid+Graph informations
extern cartesian_t g_max;
extern cartesian_t trg_cart;
extern cartesian_t strt_cart;
extern vector_t debug_start;
extern int         trg_pose;
extern int         strt_pose;
extern int         lgvariations;
extern int         variations;


extern uint32_t target; // Target node
extern uint32_t source; // Source node
extern double *q; // Joint starting position

// Weights - Adjust these to weight differently
extern float w_pose;
extern float w_dist;
extern float w_penalty;

extern int handle_ID;


double calculate_move_ee_weight(uint32_t _start, uint32_t goal){
    cartesian_t preferred_position = {30, 0, 60};
    double distance_weight = 0.1;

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

    // Calculate distance preference penalty
    double distance_preference_penalty = 0.0;
    if (distance_weight > 0.0) {
        cartesian_t child_xyz = grid_index_to_coordinates(child_grid, g_max);
        double dx_pref = child_xyz.x - preferred_position.x;
        double dy_pref = child_xyz.y - preferred_position.y;
        double dz_pref = child_xyz.z - preferred_position.z;
        distance_preference_penalty = distance_weight * sqrt(dx_pref*dx_pref + dy_pref*dy_pref + dz_pref*dz_pref);
    }

    // Fast path: Check if only elbow position changed (second most frequent condition)
    if (parent_grid == child_grid) {
        // Early return for same elbow position
        return 25*elbow_weight + distance_preference_penalty;
    }
   
    // Calculate coordinate differences directly without temporary storage
    // Extract coordinates only once (profiling shows this is expensive)
    cartesian_t parent_xyz = grid_index_to_coordinates(parent_grid, g_max);
    cartesian_t child_xyz = (distance_weight > 0.0) ? 
        grid_index_to_coordinates(child_grid, g_max) : // Already calculated above
        grid_index_to_coordinates(child_grid, g_max);
    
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
    if (dx == 0 && dy == 0) return elbow_weight + (double)dz + distance_preference_penalty;
    if (dx == 0 && dz == 0) return elbow_weight + (double)dy + distance_preference_penalty;
    if (dy == 0 && dz == 0) return elbow_weight + (double)dx + distance_preference_penalty;
    
    // Process the next most common case - planar movement
    if (dx == 0) {  // Movement in YZ plane (0.70 ir)
        if (dy == dz) return elbow_weight + dy * SQRT2 + distance_preference_penalty;
        return elbow_weight + SQRT2 * (dy < dz ? dy : dz) + (dy > dz ? dy - dz : dz - dy) + distance_preference_penalty;
    }
    
    if (dy == 0) {  // Movement in XZ plane (0.56 ir)
        if (dx == dz) return elbow_weight + dx * SQRT2 + distance_preference_penalty;
        return elbow_weight + SQRT2 * (dx < dz ? dx : dz) + (dx > dz ? dx - dz : dz - dx) + distance_preference_penalty;
    }
    
    if (dz == 0) {  // Movement in XY plane (0.42 ir)
        if (dx == dy) return elbow_weight + dx * SQRT2 + distance_preference_penalty;
        return elbow_weight + SQRT2 * (dx < dy ? dx : dy) + (dx > dy ? dx - dy : dy - dx) + distance_preference_penalty;
    }
    
    // 3D diagonal case - perfect diagonal
    if (dx == dy && dy == dz) {  // 1.11 ir
        return elbow_weight + dx * SQRT3 + distance_preference_penalty;
    }
    
    // General 3D movement with 2 equal dimensions
    if (dx == dy || dx == dz || dy == dz) {
        // Find max value without branches
        int max_diff = (dx > dy) ? ((dx > dz) ? dx : dz) : ((dy > dz) ? dy : dz);
        int sum = dx + dy + dz;
        return elbow_weight + max_diff * SQRT2 + (sum - 2*max_diff) + distance_preference_penalty;
    }
    
    // General case - use fast square root
    return elbow_weight + sqrt((double)(dx*dx + dy*dy + dz*dz)) + distance_preference_penalty;
}

// Sends a visit message to the destination vertex
// Uses ID 2 for nearest neighbor
void send_visit_multigoal(edge_t dest_v, edge_t src_v, float delta){
    // this line is used for matching | send_visit(neighbour, node, tentativeGScore);
    vmsg m = {delta, src_v, dest_v};
    // printf("[DEBUG] [NN] Process %d: Sending visit message from node %u to node %u (delta=%f)\n", 
    //        proc_id, src_v, dest_v, delta);
    aml_send(&m, AML_VISIT, sizeof(vmsg), VERTEX_OWNER(dest_v));
}

// same as visit_hndl but uses ID 2 for nearest neighbor
void visit_hndl_multigoal(int from, void *dat, int size){
    if(handle_ID == 1) return;
    
    vmsg *m = dat;
    uint32_t dest_v = m->dest_v;
    float new_score = m->delta;
    
    #ifdef DEBUG
    if (proc_id == VERTEX_OWNER(dest_v)) {
        // printf("[DEBUG] [NN] Process %d: Received visit message for node %u (%f %f %f) from node %u (delta=%f)\n",
        //        proc_id, dest_v, grid_index_to_robot_position(dest_v >> lgvariations, g_max).x, grid_index_to_robot_position(dest_v >> lgvariations, g_max).y, grid_index_to_robot_position(dest_v >> lgvariations, g_max).z, m->src_v, new_score);
    }
    #endif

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
    // if (TEST_BIT(closed, dest_v)) {
    //     RESET_BIT(closed, dest_v);
    // }

    // Update path tracking data
    cameFrom[local_dest] = m->src_v;
    
    distances[local_dest] = new_score;
    
    // Only set open bit if needed (avoid redundant operations)
    if (!TEST_BIT(open, dest_v)) {
        SET_BIT(open, dest_v);
    }
    
    // Precompute the f-score to avoid recalculation in heap_insert
    float h_score = calculate_move_ee_weight(dest_v,target);
    float f_score = new_score + h_score;
    
    // Insert into heap (only once we're sure this is necessary)
    heap_insert(h2, (heap_node_t){dest_v, f_score});
    
    // Debug output (guarded by macro to eliminate overhead when not debugging)
    #ifdef DEBUG
    // printf("Process %d: Setting parent of node %u to %u (g=%f, h=%f, f=%f)\n", 
    //         proc_id, dest_v, m->src_v, new_score, h_score, f_score);
    #endif
}

void reset_search_multigoal() {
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

int reconstructPath_multigoal(uint32_t target_node, uint32_t source_node, uint32_t owner_proc) {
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

    #ifdef DEBUG
    MPI_Barrier(MPI_COMM_WORLD);
    #endif
    
    if (proc_id == owner_proc) {
        #ifdef DEBUG
        printf("Process %d reconstructing path from source %u to target %u\n", 
            proc_id, source_node, target_node);
        #endif
    }

    #ifdef DEBUG
    MPI_Barrier(MPI_COMM_WORLD);
    #endif

        // Only validate the first node if not already checked
        // we know the robot is in a collision zone so we have 
        //to skip the check of whether the robot is in a collision zone
        //make sure target isnt in collision
//     if (pg_validate(pPGen, current)) {
        
//     }else{
//         if (proc_id == owner_proc){
//             free(temp_path);
//         }
// #ifdef DEBUG
//                 printf("Node %u (%0.1f %0.1f %0.1f %d) [iteration %d] is invalid inv %d checked %d\n", current,
//                 grid_index_to_robot_position(current >> lgvariations, g_max).x,
//                 grid_index_to_robot_position(current >> lgvariations, g_max).y,
//                 grid_index_to_robot_position(current >> lgvariations, g_max).z,
//                 iterations,
//                 (int)TEST_BIT(invalids, current),
//                 (int)TEST_BIT(checked, current));

//                 #endif
//         return 0;
//     }
    // First collect the path in reverse order (target to source)
    while (current != source_node && iterations < max_iterations) {
        iterations++;
    // make sure to skip first node
    
        if ((pg_validate_ikin(pPGen, current))) {
            //     // Valid node, continue
            } else {
                MPI_Barrier(MPI_COMM_WORLD);
                // Invalid node, exit early
                if (proc_id == owner_proc) {
                    free(temp_path);
                }
                //#ifdef DEBUG
                printf("Proc %d Node %u (%0.1f %0.1f %0.1f %d) [iteration %d] has bad ikin inv %d checked %d\n",proc_id ,current, 
                grid_index_to_robot_position(current >> lgvariations, g_max).x, 
                grid_index_to_robot_position(current >> lgvariations, g_max).y, 
                grid_index_to_robot_position(current >> lgvariations, g_max).z, 
                iterations,
                TEST_BIT(invalids, current),
                TEST_BIT(checked, current));
                
                //#endif
                return 0;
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

/**
* @brief Determine if a target node is blocked by inspecting its neighbors.
* 
* A target node is considered "blocked" if **none of its neighbors** pass
* the `TEST_TWO_ARRAYS(checked, invalids, e)` condition.
* 
* @param target_node The target node to check.
* @return 1 if the node is blocked (no valid neighbors), 0 otherwise.
*/
int blocked_target(uint32_t target_node){
    //get spatial position of target node
    vector_t target_pos = grid_index_to_robot_position(target_node >> lgvariations, g_max);
    uint32_t spatial_idx = target_node >> lgvariations;
    // Get neighbors of current node
    uint32_t start = pCSR->vertexlist[VERTEX_LOCAL(target_node)].start;
    uint32_t end = start + pCSR->vertexlist[VERTEX_LOCAL(target_node)].n_neighbors;
    //check if target node is blocked
    int result = 0;
    for (uint32_t e = start; e < end; e++) {
    edge_t neighbour = pCSR->edgelist[e];
    result = !(result || TEST_TWO_ARRAYS(checked, invalids, neighbour));
    }

    return result;
}

// nearest neighbor algorithm loop
void multigoal_solver(void){   
    uint32_t sum = 1;
    int global_target_found = 0;
    uint32_t path_owner = UINT32_MAX;
    uint32_t current_node;
    uint32_t best_node=target;
    float current_distance,best_distance;
	    best_distance=FLT_MAX;
    // distances[VERTEX_LOCAL(best_node)] = 0;
    // printf("target: %f\n", distances[VERTEX_LOCAL(target)]);
    while (sum > 0) { // Safety limit
        int local_target_found = 0;
        while(h1->length > 0 && !global_target_found){
            heap_node_t node = heap_pop_dist(h1);
            current_node = node.node;
            current_distance = node.f_score;
            // RESET_BIT(open, current_node);//remove from open set
            // SET_BIT(closed, current_node);// add to closed set

        
            #ifdef DEBUG
            printf("Process %d: Nearest neighbor: current node %u (%0.1f %0.1f %0.1f %d) %0.3f %d\n", 
                                proc_id,
                                current_node, 
                                grid_index_to_robot_position(current_node >> lgvariations, g_max).x, 
                                grid_index_to_robot_position(current_node >> lgvariations, g_max).y, 
                                grid_index_to_robot_position(current_node >> lgvariations, g_max).z, 
                                current_node & (variations - 1),
                                current_distance,
                                TEST_BIT(invalids, current_node));
            #endif
            
            // Check if we've reached the target
            
            if (
                !TEST_BIT(invalids, current_node) &&
                !blocked_target(current_node) &&
		(proc_id==VERTEX_OWNER(current_node))){
                // since we're looking for the nearest node, we know we've already marked the invalid nodes of the object (init.c)
                // therefore, we only need to see if the next node has been checked or not
                // if its been checked and its not surrounded by invalid nodes, we can check if there are any invalid voxels in the robot by validating it
                // by branching and separating the validationg and the checks, we don't need to compute the validation of the robot for every node
                if(pg_validate(pPGen, current_node)&&current_distance<best_distance){

			
                    local_target_found = 1;
                    best_node = current_node;
                    best_distance = current_distance;
                    path_owner = proc_id;

			printf("Process %d: [MG]: Valid node found! %u (%0.1f %0.1f %0.1f %d) %0.3f check: %d inv: %d\n", 
                proc_id,
                best_node, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).x, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).y, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).z, 
                best_node & (variations - 1),
                best_distance,
		TEST_BIT(checked,best_node),
		TEST_BIT(invalids,best_node));
                                                                          
                }
            }
            
            
            // Get neighbors of current node
            uint32_t start = pCSR->vertexlist[VERTEX_LOCAL(current_node)].start;
            uint32_t end = start + pCSR->vertexlist[VERTEX_LOCAL(current_node)].n_neighbors;
                // send msgs to all neighbours
            for (uint32_t e = start; e < end; e++) {
                edge_t neighbour = pCSR->edgelist[e];
                float tentativeGScore = distances[VERTEX_LOCAL(current_node)] + 1;
                send_visit_multigoal(neighbour, current_node, tentativeGScore) ;
                    
            }
        }
        aml_barrier();
        MPI_Allreduce(&local_target_found, &global_target_found, 1, MPI_INT, MPI_MAX, MPI_COMM_WORLD);
        
        if (global_target_found) {
                        
            struct {
                    double distance;
                    int path_owner;
                } local_vals, global_vals;

            if(local_target_found){

                //printf("Process %d: Nearest neighbor: Valid node found! %u (%0.1f %0.1f %0.1f %d) %0.3f\n", 
                //proc_id,
                //best_node, 
                //grid_index_to_robot_position(best_node >> lgvariations, g_max).x, 
                //grid_index_to_robot_position(best_node >> lgvariations, g_max).y, 
                //grid_index_to_robot_position(best_node >> lgvariations, g_max).z, 
                //best_node & (variations - 1),
                //best_distance);
    
            }
            // TODO: try changing all distances to 0 to match logic of solver()
            // local_vals.distance = best_distance : FLT_MAX;
            // local_vals.distance = (best_node == target) ? FLT_MAX : best_distance;
            // local_vals.path_owner = path_owner;
            if (local_target_found) {
                local_vals.distance = best_distance;       // actual distance
                local_vals.path_owner = proc_id;
            } else {
                local_vals.distance = FLT_MAX;
                local_vals.path_owner = proc_id;
            }
            MPI_Allreduce(&local_vals, &global_vals, 1, MPI_DOUBLE_INT, MPI_MINLOC, MPI_COMM_WORLD);

            // MPI_Barrier(MPI_COMM_WORLD);
            MPI_Bcast(&best_node, 1, MPI_UINT32_T, global_vals.path_owner, MPI_COMM_WORLD);

            target = best_node;
                printf("Process %d: [MG] : New target: %u (%0.1f %0.1f %0.1f %d) %0.3f\n", 
                proc_id,
                best_node, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).x, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).y, 
                grid_index_to_robot_position(best_node >> lgvariations, g_max).z, 
                best_node & (variations - 1),
                best_distance);

            // Collaborative path reconstruction
            if(reconstructPath_multigoal(target, source, global_vals.path_owner)){
                // Path has been found, set the flag
                if (proc_id == 0) printf("Path found\n");
                pathFound = 1;
                return;
            }else{
                if (proc_id == 0) printf("[NN] Exited reconstruct path\n");
                //continue search
                reset_search_multigoal();
                global_target_found = 0;
                local_target_found = 0;
                best_node=source;//reset to source incase target has been shifted
            }

        }

        // If target not found, continue with next batch of nodes by swapping heaps
        heap_t *tmp = h1;
        h1 = h2;
        h2 = tmp;

        MPI_Allreduce(&h1->length, &sum, 1, MPI_INT32_T, MPI_SUM, MPI_COMM_WORLD);

    }
    
    if (sp->length >= 1000) {
        if(proc_id == 0) printf("Nearest neighbor: Maximum path length reached\n");
    }else if (sum ==0 && !global_target_found && proc_id == 0){
        if(proc_id == 0) printf("Nearest neighbor: No node found\n");
    }
    
}

// Initializer / Caller
void pg_solver_multigoal(struct pathgen *pPG){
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
    trg_cart = grid_index_to_coordinates(target >> lgvariations, g_max);
    trg_pose = target & (variations - 1);
    // Setup start node
    strt_cart = grid_index_to_coordinates(source >> lgvariations, g_max);
    strt_pose = source & (variations - 1);
    size_t n_verticies = pPG->pGraph->pCSR->max_verticies;
    //reset open and closed
    memset(closed, 0, pPG->n_packed*sizeof(unsigned long));
    memset(open, 0, pPG->n_packed*sizeof(unsigned long));
    for(int i = 0; i < n_verticies; i++){
        distances[i] = FLT_MAX; // Initialize distances to infinity
        cameFrom[i] = UINT32_MAX;  // Use UINT32_MAX to indicate no parent
    }
    trg_cart = grid_index_to_coordinates(target >> lgvariations, g_max);
    //if(proc_id==VERTEX_OWNER(target)) printf("Target Position he (%d %d %d | %d)\n", trg_cart.x, trg_cart.y, trg_cart.z, target & (variations - 1));
    //target=source>>lgvariations;
    target=target|strt_pose;
    uint32_t base_idx = target>>lgvariations;
    //      if(proc_id==VERTEX_OWNER(target)) printf("Target Position hea (%d %d %d | %d)\n", trg_cart.x, trg_cart.y, trg_cart.z, target & (variations - 1));
    for(int i=0;i<variations;i++){
	uint32_t adj_idx = (base_idx << lgvariations)|i;
	if(proc_id!=VERTEX_OWNER(adj_idx)) continue;
        SET_BIT(checked,adj_idx);
        SET_BIT(invalids,adj_idx);
	printf("[MG]Proc %d Set %u to check %d inv %d (ee)\n",proc_id,adj_idx,TEST_BIT(checked,adj_idx),TEST_BIT(invalids,adj_idx));
    }
    
    // Register the visit callback for AML
    handle_ID = 2;
    aml_register_handler(visit_hndl_multigoal, AML_VISIT);

        // Setup the start node as the first node to search
    if(proc_id == VERTEX_OWNER(target)){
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
        //        printf("Starting Position (%d %d %d | %d)\n",debug_start.x,debug_start.y,debug_start.z, source & (variations - 1));

    printf("Travel Distance = %0.2f\n\n", calculate_move_ee_weight(target,source));
        // Insert the source node into the heap
        heap_insert(h1, (heap_node_t){target, 0.0});
        distances[VERTEX_LOCAL(target)] = 0.0;
        SET_BIT(open, source);
    printf("--------------------------------------\n");
    }
    handle_ID = 2; //set to 2 for nearest neighbor
    multigoal_solver();



    if(proc_id == 0) printf("Finished Graph Solve\n");
    return;
}



