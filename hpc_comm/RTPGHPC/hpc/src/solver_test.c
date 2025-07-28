// #include <stdio.h>
// #include <stdlib.h>
// #include <assert.h>
// #include <math.h>
// #include "pathgen.h"
// #include "main.h"
// #include "graphgen.h"
// #include "kinematics.h"
// #include "collision.h"
// #include "libcomm/util/benchmark.h"
// #include "libcomm/structs/grid.h"
// #include "libcomm/structs/graph.h"
// #include "libcomm/comms/server.h"
// #include <float.h>

// #include <stddef.h>
// #include <stdio.h>
// #include <malloc.h>
// #include <unistd.h>

// // //#define DEBUG

// cartesian_t max = {100, 100, 100};
// size_t len = 100*100*100;
// int lgsize = 0;

// // Test helper functions
// void print_path(stack_t *node_path)
// {
//     printf("Path (length %zu): ", node_path->length);
//     printf("Path data: ");
//     for (size_t i = 0; i < node_path->length; i++) {
//         printf("%u ", node_path->data[i]);
//     }
//     printf("\n");    
// }

// bool is_valid_move(uint32_t from, uint32_t to, pcsr_t *graph)
// {
//     // Only the owner of the 'from' vertex can validate this move
//     int owner = VERTEX_OWNER(from);
//     bool is_valid = false;
    
//     if (proc_id == owner) {
//         // This processor owns the vertex, so check locally
//         uint32_t local_idx = VERTEX_LOCAL(from);
//         uint32_t start = graph->vertexlist[local_idx].start;
//         uint32_t end = start + graph->vertexlist[local_idx].n_neighbors;
        
//         for (uint32_t e = start; e < end; e++) {
//             if (graph->edgelist[e] == to) {
//                 is_valid = true;
//                 break;
//             }
//         }
//     }
    
//     // Broadcast the result from the owner to all processors
//     MPI_Bcast(&is_valid, 1, MPI_C_BOOL, owner, MPI_COMM_WORLD);
//     return is_valid;
// }

// bool validate_path(stack_t *path, uint32_t source, uint32_t target, pcsr_t *graph)
// {
//     // if (path->length < 2) {
//     //     printf("Path too short\n");
//     //     return false;
//     // }
//     // Print path length
//     // printf("Path length: %zu\n", path->length);

//     // Print out each element in the path
//     printf("Path elements: ");
//     for (size_t i = 0; i < path->length; i++)
//     {
//         printf("%u ", path->data[i]);
//     }
//     printf("\n");

//     if (path->data[0] != target || path->data[path->length - 1] != source)
//     {
//         printf("Path doesn't connect source to target\n");
//         return false;
//     }

//     // Validate each step in the path
//     for (size_t i = 0; i < path->length - 1; i++)
//     {
//         if (!is_valid_move(path->data[i], path->data[i + 1], graph))
//         {
//             printf("Invalid move between nodes %u and %u\n",
//                    path->data[i], path->data[i + 1]);
//             return false;
//         }
//     }
//     return true;
// }

// // void add_obstacle(grid_t *pGrid){
// //     // constant points for testing
// //     for (int x = -1; x <= 1; x++) {
// //         for(int y = -1; y <= 1; y++){
// //             for (int z = 18; z <= 20; z++) {
// //                 int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->g_max) << (pg->pGraph->lg_elbow_positions) | 0;//0th elbow position
// //                 // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
// //                 int spatial_idx = i >> pg->pGraph->lg_elbow_positions;
// //                 vector_t temp = grid_index_to_robot_position(spatial_idx, pg->g_max);
// //                 int elbow_pos = i & (pg->pGraph->n_elbow_positions - 1);
// //                 // printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
// //                 // i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
// //                 pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->pGraph->grid_max)] = 0;
// //             }
// //         }
// //     }
// // }

// // Test cases
// void test_simple_path(struct pathgen *pg, msg_request_t *pRequest)
// {
//     if (proc_id == 0)
//     {
//         printf("\nTesting simple path...\n");
//     }

//     pg->start_idx = (grid_robot_position_to_index((vector_t){30, 0, 60}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//     pg->target_idx = grid_robot_position_to_index((vector_t){31, 0, 62}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions;
//     if (proc_id == 0)
//     {
//         // printf("Start point: %d %d %d\n", grid_index_to_coordinates((pg->start_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).x, grid_index_to_coordinates((pg->start_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).y, grid_index_to_coordinates((pg->start_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).z);
//         // printf("Target point: %d %d %d\n", grid_index_to_coordinates((pg->target_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).x, grid_index_to_coordinates((pg->target_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).y, grid_index_to_coordinates((pg->target_idx>>pg->pGraph->lg_elbow_positions), pg->pGraph->grid_max).z);
//         printf("Start position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//         printf("Target position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//     }
//     pg->hitting_end_effector = false;
//     pg->orientation = (quaternion_t){0.92, 0.38, 0, 0};
//     memset(pg->invalids, 0, pg->n_packed*sizeof(unsigned long));
//     memset(pg->checked, 0, pg->n_packed*sizeof(unsigned long));
//     // Run solver
//     // MPI_Barrier(MPI_COMM_WORLD);
//     pg_solver(pg);
//     #ifdef DEBUG
//     print_path(pg->node_path);
//     fprintf(stderr, "Path length: %zu\n", pg->node_path->length);
//     #endif

//     // Validate results
//     if (pg->node_path->length <= 0) {
//         fprintf(stderr, "Path should not be empty (proc_id: %d)\n", proc_id);
//         abort();
//     }
//     // if (!validate_path(pg->node_path, pg->start_idx, pg->target_idx, pg->pGraph->pCSR)) {
//     //     fprintf(stderr, "Path should be valid (proc_id: %d)\n", proc_id);
//     //     abort();
//     // }
//     if (proc_id == 0){
//         printf("Simple path test passed!\n");
//     }
//     MPI_Barrier(MPI_COMM_WORLD);
// }

// void test_nearest_neighbor(struct pathgen *pg, msg_request_t *pRequest)
// {
//     // if (proc_id == 0)
//     // {
//     //     printf("\nTesting complex path...\n");
//     // }
//     pg->start_idx = (grid_robot_position_to_index((vector_t){31, 0, 58}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//     pg->target_idx = grid_robot_position_to_index((vector_t){31, 0, 58}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions;
//     pg->orientation = (quaternion_t){0.92, 0.38, 0, 0};
//     pg->hitting_end_effector = true;
//     // if (proc_id == 0){
//     //     printf("Start position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//     //     printf("Target position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//     // }
//     grid_t *pGrid = grid_new(pg->pGraph->grid_max);

// //      /****************** BEGIN GET BLASTER INFO *********************/
// //  vector_t ray_values[700]; // 6 metres

// //  // Read coordinates from output2_unique.txt file
// //  FILE *coord_file = fopen("output2_unique.txt", "r");
// //  if (coord_file == NULL) {
// //      printf("Error: Could not open output2_unique.txt\n");
// //  }

// //  double x, y, z;
// //  int counter = 0;

// //  // Read each line from the file
// //  while (fscanf(coord_file, "%lf,%lf,%lf", &x, &y, &z) == 3) {
// //      // Check if coordinates are within grid bounds
// //      if (x < -100 / 2 || x > (100 / 2)-1 || y < -100 / 2 || y > (100 / 2)-1 || z < 0 || z > 100-1)
// //          continue;
  
// //      pGrid->array[grid_robot_position_to_index((vector_t){x, y, z}, pGrid->max)] = 0;
// //      counter++;
// //  }

// //  fclose(coord_file);
// //  printf("Set %d positions to 0 from output2_unique.txt\n", counter);
// //  // RCLCPP_INFO(this->get_logger(), "counter: %d", counter);

// //  // RCLCPP_INFO(this->get_logger(), "blaster after");

// //  /****************** END GET BLASTER INFO *********************/

//     // constant points for testing
//     for (int x = 31-5; x <= 31+5; x++) {
//         for(int y = 0-5; y <= 0+5; y++){
//             for (int z = 58-5; z <= 58+5; z++) {
//                 int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->g_max) << (pg->pGraph->lg_elbow_positions) | 0;//0th elbow position
//                 // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
//                 int spatial_idx = i >> pg->pGraph->lg_elbow_positions;
//                 vector_t temp = grid_index_to_robot_position(spatial_idx, pg->g_max);
//                 int elbow_pos = i & (pg->pGraph->n_elbow_positions - 1);
//                 // printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
//                 // i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
//                 pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->pGraph->grid_max)] = 0;
//             }
//         }
//     }

// // load in blaster object from file



//     // compression of grid
//     size_t packed_size = grid_pack(pGrid, &pg->packed_grid);

//     pg_init(pg);
//     // Run solver
//     pg_solver_multigoal(pg);

//     MPI_Barrier(MPI_COMM_WORLD);
//     printf("Nearest neighbor test passed!\n");

//     // printf("Generated path:\n");
//     // for (int i = 0; i < pg->node_path->length; i++) {
//     //     vector_t pos = grid_combined_index_to_robot_position(pg->node_path->data[i], pg->g_max, pg->pGraph->lg_elbow_positions);
//     //     printf("Step %d: %0.1f %0.1f %0.1f\n", i, pos.x, pos.y, pos.z);
//     // }
    
//     // Validate results
//     // if (pg->node_path->length <= 0) {
//     //     fprintf(stderr, "Path should not be empty (proc_id: %d)\n", proc_id);
//     //     abort();
//     // }
//     // if (!validate_path(pg->node_path, pg->start_idx, pg->target_idx, pg->pGraph->pCSR)) {
//     //     fprintf(stderr, "Path should be valid (proc_id: %d)\n", proc_id);
//     //     abort();
//     // }
//     // if (proc_id == 0){
//     //     printf("Complex path test passed!\n");   
//     // }
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // #ifdef DEBUG
//     // print_path(pg->node_path);
//     // #endif
// }

// void test_complex_path(struct pathgen *pg, msg_request_t *pRequest)
// {
//     // if (proc_id == 0)
//     // {
//     //     printf("\nTesting complex path...\n");
//     // }
//     pg->start_idx = (grid_robot_position_to_index((vector_t){-19, -19, 0}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//     pg->target_idx = grid_robot_position_to_index((vector_t){19, 19, 39}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions;
//     // if (proc_id == 0){
//     //     printf("Start position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->start_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//     //     printf("Target position: %0.1f %0.1f %0.1f\n", grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).x, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).y, grid_combined_index_to_robot_position(pg->target_idx, pg->g_max, pg->pGraph->lg_elbow_positions).z);
//     // }
//     grid_t *pGrid = grid_new(pg->pGraph->grid_max);

//     // constant points for testing
//     for (int x = -2; x <= 2; x++) {
//         for(int y = -2; y <= 2; y++){
//             for (int z = 17; z <= 21; z++) {
//                 int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->g_max) << (pg->pGraph->lg_elbow_positions) | 0;//0th elbow position
//                 // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
//                 int spatial_idx = i >> pg->pGraph->lg_elbow_positions;
//                 vector_t temp = grid_index_to_robot_position(spatial_idx, pg->g_max);
//                 int elbow_pos = i & (pg->pGraph->n_elbow_positions - 1);
//                 // printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
//                 // i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
//                 pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->pGraph->grid_max)] = 0;
//             }
//         }
//     }

//     // compression of grid
//     size_t packed_size = grid_pack(pGrid, &pg->packed_grid);

//     pg_init(pg);
//     // Run solver
//     pg_solver(pg);

//     // printf("Generated path:\n");
//     // for (int i = 0; i < pg->node_path->length; i++) {
//     //     vector_t pos = grid_combined_index_to_robot_position(pg->node_path->data[i], pg->g_max, pg->pGraph->lg_elbow_positions);
//     //     printf("Step %d: %0.1f %0.1f %0.1f\n", i, pos.x, pos.y, pos.z);
//     // }
    
//     // Validate results
//     // if (pg->node_path->length <= 0) {
//     //     fprintf(stderr, "Path should not be empty (proc_id: %d)\n", proc_id);
//     //     abort();
//     // }
//     // if (!validate_path(pg->node_path, pg->start_idx, pg->target_idx, pg->pGraph->pCSR)) {
//     //     fprintf(stderr, "Path should be valid (proc_id: %d)\n", proc_id);
//     //     abort();
//     // }
//     // if (proc_id == 0){
//     //     printf("Complex path test passed!\n");   
//     // }
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // #ifdef DEBUG
//     // print_path(pg->node_path);
//     // #endif
// }

// void test_obstacle_path(struct pathgen *pg, msg_request_t *pRequest)
// {
//     if (proc_id == 0){
//         printf("\nTesting path with obstacles...\n");
//     }


//     pg->start_idx = (grid_robot_position_to_index((vector_t){30, -30, 70}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//     pg->target_idx = grid_robot_position_to_index((vector_t){30, -25, 70}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions;

//     grid_t *pGrid = grid_new(pg->pGraph->grid_max);

//     if(proc_id==0){
//         printf("Setting obstacles...\n");
//     }

//     // // // constant points for testing 
//     // for (int x = 2; x <= 7; x++) {
//     //     for(int y = 2; y <= 7; y++){
//     //         for (int z = 2; z <= 7; z++) {
//     //             int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->g_max) << (pg->pGraph->lg_elbow_positions) | 0;//0th elbow position
//     //             int spatial_idx = i >> pg->pGraph->lg_elbow_positions;
//     //             vector_t temp = grid_index_to_robot_position(spatial_idx, pg->g_max);
//     //             int elbow_pos = i & (pg->pGraph->n_elbow_positions - 1);
//     //             // printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
//     //             // i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
//     //             if (proc_id == 0){
//     //                 // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
//     //             }
//     //             pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pg->pGraph->grid_max)] = 0;
//     //         }
//     //     }
//     // }

//     // compression of grid
//     size_t packed_size = grid_pack(pGrid, &pg->packed_grid);

//     pg_init(pg);

//     // Run solver
//     pg_solver(pg);

//     // Validate results
//     // assert(pg->node_path->length > 0 && "Path should not be empty");
//     // assert(validate_path(pg->node_path, pg->start_idx, pg->target_idx, pg->pGraph->pCSR) &&
//     //        "Path should be valid");
    

//     // print_path(pg->node_path);
//     // printf("Obstacle path test passed!\n");
// }

// void test_no_path(struct pathgen *pg, msg_request_t *pRequest)
// {
//     if (proc_id == 0)
//     {
//         printf("\nTesting impossible path...\n");
//     }
//     memset(pg->invalids, 0, pg->n_packed*sizeof(unsigned long));
//     memset(pg->checked, 0, pg->n_packed*sizeof(unsigned long));

//     pg->start_idx = (grid_robot_position_to_index((vector_t){-4, -4, 0}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//     pg->target_idx = grid_robot_position_to_index((vector_t){1, 1, 1}, pg->pGraph->grid_max) << pg->pGraph->lg_elbow_positions;

//     grid_t *pGrid = grid_new(pg->pGraph->grid_max);


//     for (int x = 0; x <= 2; x++) {
//         for (int y = 0; y <= 2; y++) {
//             for (int z = 0; z <= 2; z++) {
//                 // Skip the center point (1,1,1) to create a barrier around it
//                 if (x == 1 && y == 1 && z == 1) {
//                     continue;
//                 }
//                 int i = grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z}, pg->g_max) << (pg->pGraph->lg_elbow_positions) | 0; // 0th elbow position
//                 // printf("Setting obstacle at %d %d %d | %d\n", x, y, z, i);
//                 int spatial_idx = i >> pg->pGraph->lg_elbow_positions;
//                 vector_t temp = grid_index_to_robot_position(spatial_idx, pg->g_max);
//                 int elbow_pos = i & (pg->pGraph->n_elbow_positions - 1);
//                 // printf("Invalid point at index %d (spatial: %d, elbow: %d): (%0.1f, %0.1f, %0.1f)\n", 
//                 //        i, spatial_idx, elbow_pos, temp.x, temp.y, temp.z);
//                 pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z}, pg->pGraph->grid_max)] = 0;
//             }
//         }
//     }

//     // compression of grid
//     size_t packed_size = grid_pack(pGrid, &pg->packed_grid);

//     pg_init(pg);

//     // Run solver
//     pg_solver(pg);

//     // Validate results
//     // Depending on your implementation, this might mean checking for an empty path
//     // or some other indication that no path was found
//     printf("No path test completed\n");
// }

// // Calculate the cost of moving from one node to another
// float calculate_move(uint32_t from, uint32_t to, int lg_elbow_positions, cartesian_t grid_max) {
//     // Extract spatial coordinates (ignoring elbow position)
//     cartesian_t from_xyz = grid_index_to_coordinates(from >> lg_elbow_positions, grid_max);
//     cartesian_t to_xyz = grid_index_to_coordinates(to >> lg_elbow_positions, grid_max);
    
//     // Calculate the difference in each dimension
//     int dx = abs(to_xyz.x - from_xyz.x);
//     int dy = abs(to_xyz.y - from_xyz.y);
//     int dz = abs(to_xyz.z - from_xyz.z);
    
//     // Debug output to understand the costs
//     #ifdef DEBUG
//     if (proc_id == 0) {
//         printf("Move from (%d,%d,%d) to (%d,%d,%d): dx=%d, dy=%d, dz=%d\n",
//                from_xyz.x, from_xyz.y, from_xyz.z,
//                to_xyz.x, to_xyz.y, to_xyz.z,
//                dx, dy, dz);
//     }
//     #endif
    
//     // Check if this is a diagonal move
//     if (dx + dy + dz > 1) {
//         // Diagonal move - cost should be slightly less than multiple cardinal moves
//         // to encourage diagonal movement
//         float euclidean = sqrt(dx*dx + dy*dy + dz*dz);
//         float cost = euclidean * 0.95; // Make diagonals slightly cheaper
//         #ifdef DEBUG
//         if (proc_id == 0) {
//             printf("Diagonal move cost: %f (vs. %d cardinal moves)\n", 
//                    cost, dx + dy + dz);
//         }
//         #endif
//         return cost;
//     } else if (dx + dy + dz == 1) {
//         // Cardinal move - cost is 1.0
//         #ifdef DEBUG
//         if (proc_id == 0) {
//             printf("Cardinal move cost: 1.0\n");
//         }
//         #endif
//         return 1.0;
//     } else {
//         // Same position, different elbow - cost is 0.5
//         #ifdef DEBUG
//         if (proc_id == 0) {
//             printf("Elbow change cost: 0.5\n");
//         }
//         #endif
//         return 0.5;
//     }
// }

// void reset_pathgen_state(struct pathgen *pg) {
//     // Clear heaps
//     heap_clear(pg->h1);
//     heap_clear(pg->h2);
    
//     // Reset arrays
//     size_t n_verticies = pg->pGraph->pCSR->max_verticies;
//     size_t n_packed = pg->n_packed;
    
//     memset(pg->invalids, 0, n_packed * sizeof(unsigned long));
//     memset(pg->checked, 0, n_packed * sizeof(unsigned long));
//     memset(pg->closed, 0, n_packed * sizeof(unsigned long));
//     memset(pg->open, 0, n_packed * sizeof(unsigned long));
    
//     for (int i = 0; i < n_verticies; i++) {
//         pg->distances[i] = FLT_MAX;
//         pg->parents[i] = 0;
//     }
    
//     // Reset any other state variables
//     pg->start_idx = 0;
//     pg->target_idx = 0;

//     stack_clear(pg->node_path);    
//     // Ensure all processes are synchronized
//     MPI_Barrier(MPI_COMM_WORLD);
// }

// void test_path_optimality(struct pathgen *pg, msg_request_t *pRequest) {
//     if (proc_id == 0) {
//         printf("\nTesting path optimality...\n");
//     }
//     memset(pg->invalids, 0, pg->n_packed*sizeof(unsigned long));
//     memset(pg->checked, 0, pg->n_packed*sizeof(unsigned long));

//     // Test multiple scenarios with known optimal paths
//     struct {
//         vector_t start;
//         vector_t target;
//         int expected_length;
//         float expected_cost;
//         const char* description;
//     } test_cases[] = {
//         // Straight line tests (cardinal directions)
//         {{0, 0, 0}, {3, 0, 0}, 4, 3.0, "Straight horizontal path"},
//         {{0, 0, 0}, {0, 3, 0}, 4, 3.0, "Straight vertical path"},
//         {{0, 0, 0}, {0, 0, 3}, 4, 3.0, "Straight depth path"},
        
//         // Diagonal movement tests
//         {{0, 0, 0}, {2, 2, 0}, 3, 2.85, "2D diagonal path"}, // sqrt(8) * 0.95
//         {{0, 0, 0}, {2, 2, 2}, 3, 3.31, "3D diagonal path"}, // sqrt(12) * 0.95
        
//         // Complex movement test
//         {{-2, -2, 0}, {2, 2, 2}, 5, 4.75, "Complex diagonal path"}
//     };

//     int total_tests = sizeof(test_cases) / sizeof(test_cases[0]);
//     int passed_tests = 0;

//     for (int i = 0; i < total_tests; i++) {
//         if (proc_id == 0) {
//             printf("\nTest case %d: %s\n", i + 1, test_cases[i].description);
//             printf("Start: (%0.1f, %0.1f, %0.1f), Target: (%0.1f, %0.1f, %0.1f)\n",
//                    test_cases[i].start.x, test_cases[i].start.y, test_cases[i].start.z,
//                    test_cases[i].target.x, test_cases[i].target.y, test_cases[i].target.z);
//         }

//         // Set start and target positions
//         pg->start_idx = (grid_robot_position_to_index(test_cases[i].start, pg->pGraph->grid_max) 
//                         << pg->pGraph->lg_elbow_positions) + pRequest->elbow_shift;
//         pg->target_idx = grid_robot_position_to_index(test_cases[i].target, pg->pGraph->grid_max) 
//                         << pg->pGraph->lg_elbow_positions;

//         // Run solver
//         pg_solver(pg);

//         // Validate path exists
//         if (pg->node_path->length == 0) {
//             if (proc_id == 0) {
//                 printf("Test failed: No path found\n");
//             }
//             continue;
//         }

//         // Validate results
//         bool length_optimal = abs((int)pg->node_path->length - test_cases[i].expected_length) <= 1;
        
//         if (proc_id == 0) {
//             printf("Path length: %zu (expected: %d)\n", 
//                    pg->node_path->length, test_cases[i].expected_length);
            
//             // Print path coordinates
//             printf("Path coordinates:\n");
//             for (size_t j = 0; j < pg->node_path->length; j++) {
//                 vector_t pos = grid_combined_index_to_robot_position(pg->node_path->data[j], 
//                                                                    pg->g_max, 
//                                                                    pg->pGraph->lg_elbow_positions);
//                 int elbow_pos = pg->node_path->data[j] & (pg->pGraph->n_elbow_positions - 1);
//                 printf("  Step %zu: (%0.1f, %0.1f, %0.1f) elbow: %d\n", j, pos.x, pos.y, pos.z, elbow_pos);
//             }

//             if (length_optimal) {
//                 printf("Test passed: Path is optimal\n");
//                 passed_tests++;
//             } else {
//                 printf("Test failed: ");
//                 if (!length_optimal) printf("Path length not optimal. ");
//                 printf("\n");
//             }
//         }
//         MPI_Barrier(MPI_COMM_WORLD);
//         reset_pathgen_state(pg);
//     }

//     if (proc_id == 0) {
//         printf("\nOptimality testing complete: %d/%d tests passed\n", 
//                passed_tests, total_tests);
//     }
// }

// struct pathgen *initialize(int argc, char **argv)
// {
//     aml_init(&argc, &argv);

//     // Init Path Generation Structure
//     struct pathgen *pPathGen = NULL;
//     pPathGen = malloc(sizeof(struct pathgen));

//     if (!pPathGen)
//     {
//         MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
//     }

//     // n_procs is not a power of two
//     if ((n_procs & (n_procs - 1)) != 0)
//     {
//         fprintf(stderr, "Number of processes %d is not a power of 2\n", n_procs);
//         MPI_Abort(MPI_COMM_WORLD, 1);
//     }


//     for (lgsize = 0; lgsize < n_procs; ++lgsize)
//     {
//         if (n_procs == (1 << lgsize))
//             break;
//     }

//     // Verify lgsize was created properly
//     assert(lgsize < n_procs);
//     // Verify all threads are online
//     printf("proc %d pid %d ppid %u\n", proc_id, getpid(), getppid());
//     MPI_Barrier(MPI_COMM_WORLD);

//     MPI_Bcast(&max, 3, MPI_INT, 0, MPI_COMM_WORLD);
//     if (proc_id == 0)
//         if (len != (max.x * max.y * max.z))
//         {
//             fprintf(stderr, "cli data failure");
//             MPI_Abort(MPI_COMM_WORLD, -1);
//         }

//     int n_elbow_variations = 8;

//     pPathGen->pGraph = gg_generate(max, n_elbow_variations);

//     if (!pPathGen->pGraph)
//     {
//         fprintf(stderr, "graph creation failure");
//         MPI_Abort(MPI_COMM_WORLD, -1);
//     }

//     return pPathGen;
// }

// // Function to count the number of set bits in an unsigned long
// size_t count_set_bits(unsigned long n) {
//     size_t count = 0;
    
//     // Brian Kernighan's algorithm: repeatedly clear the least significant set bit
//     while (n) {
//         n &= (n - 1);
//         count++;
//     }
    
//     return count;
// }


// // Add this after your test runs (e.g., after test_path_optimality or before cleanup)
// void count_checked_nodes(struct pathgen *pg) {
//     // Count how many nodes were checked on this process
//     size_t local_checked_count = 0;
//     for (size_t i = 0; i < pg->n_packed; i++) {
//         local_checked_count += count_set_bits(pg->checked[i]);
//     }
    
//     // For comparison, count how many nodes are in the closed set too
//     size_t local_closed_count = 0;
//     for (size_t i = 0; i < pg->n_packed; i++) {
//         local_closed_count += count_set_bits(pg->closed[i]);
//     }
    
//     // Sum the counts across all processes
//     size_t total_checked = 0;
//     size_t total_closed = 0;
//     size_t max_checked = 0;
//     size_t min_checked = SIZE_MAX;
    
//     MPI_Reduce(&local_checked_count, &total_checked, 1, MPI_UNSIGNED_LONG, MPI_SUM, 0, MPI_COMM_WORLD);
//     MPI_Reduce(&local_closed_count, &total_closed, 1, MPI_UNSIGNED_LONG, MPI_SUM, 0, MPI_COMM_WORLD);
//     MPI_Reduce(&local_checked_count, &max_checked, 1, MPI_UNSIGNED_LONG, MPI_MAX, 0, MPI_COMM_WORLD);
//     MPI_Reduce(&local_checked_count, &min_checked, 1, MPI_UNSIGNED_LONG, MPI_MIN, 0, MPI_COMM_WORLD);
    
//     if (proc_id == 0) {
//         size_t total_nodes = pg->pGraph->pCSR->max_verticies * n_procs;
//         double percent_checked = (total_checked * 100.0) / total_nodes;
//         double percent_closed = (total_closed * 100.0) / total_nodes;
        
//         printf("\n========== Node Exploration Stats ==========\n");
//         printf("Total nodes in graph: %zu\n", total_nodes);
//         printf("Total nodes checked: %zu (%.2f%%)\n", total_checked, percent_checked);
//         printf("Total nodes closed: %zu (%.2f%%)\n", total_closed, percent_closed);
//         printf("Min nodes checked by any process: %zu\n", min_checked);
//         printf("Max nodes checked by any process: %zu\n", max_checked);
//         printf("Load balance ratio (max/min): %.2f\n", (double)max_checked / min_checked);
//         printf("===========================================\n");
//     }
// }

// int main(int argc, char **argv)
// {   
    
//     // Create a test graph and pathgen structure
//     struct pathgen *pg = initialize(argc, argv);
//     // for testing use 10^3=1000 verticies
//     size_t n_verticies = pg->pGraph->pCSR->max_verticies;
//     size_t packed_size = (len + 31) / 32;
//     uint32_t *packed_grid = malloc(packed_size * sizeof(uint32_t));

//     // create fake request
//     msg_request_t *pRequest = malloc(sizeof(msg_request_t));

//     size_t n_packed = (n_verticies + ulong_bits - 1) / ulong_bits;
//     pg->n_packed = n_packed;
//     pg->h1 = heap_new(n_verticies);
//     pg->h2 = heap_new(n_verticies);
//     pg->node_path = stack_new();
//     pg->invalids = malloc(n_verticies * sizeof(unsigned long));
//     pg->checked = malloc(n_verticies * sizeof(unsigned long));
//     pg->closed = malloc(n_verticies * sizeof(unsigned long));
//     pg->open = malloc(n_verticies * sizeof(unsigned long));
//     pg->distances = malloc(n_verticies * sizeof(float));
//     pg->parents = malloc(n_verticies * sizeof(uint32_t));

//     pg->pPose = malloc(sizeof(struct pose));
//     pg->pPose->invalid_points = malloc(len*sizeof(vector_t));
//     pg->g_max = max;
//     pg->g_len = len;

//     pRequest->packed_grid = malloc(n_packed * sizeof(uint32_t));
//     pRequest->header.msgtype = eMSGREQUEST;
//     // start and target determined by the test cases
//     pRequest->elbow_shift = 4;
//     pRequest->orientation = (quaternion_t){0, 0, 0, 1};
//     double init_q[7] = {0.0, -0.785, 0.0, -1.571, 0.0, 1.571, 0.785};
//     memcpy(pRequest->q, init_q, sizeof(init_q));

//     pg->pGraph->pCSR->max_verticies = n_verticies;

//     // create fake grid
//     memset(pRequest->packed_grid, 1, n_packed * sizeof(uint32_t));

//     // initialize pg with fake request
//     pg->orientation = pRequest->orientation;
//     memcpy(pg->q, pRequest->q, sizeof(pRequest->q));
//     pg->packed_grid = pRequest->packed_grid;

//     // Initialize all variables
//     long long time_start = 0;
//     long long time_end = 0;
//     long long local_time = 0;
//     long long total_time = 0;
//     long long min_time = 0;
//     long long max_time = 0;
//     long long avg_time = 0;

//     memset(pg->invalids, 0, pg->n_packed*sizeof(unsigned long));
//     memset(pg->checked, 0, pg->n_packed*sizeof(unsigned long));

//     int REAL_EP = pg->pGraph->n_elbow_positions/2U;
//     // Allocate memory for the global variables
//     pg->v_vals0 = (double *)malloc(REAL_EP * sizeof(double));
//     pg->v_vals1 = (double *)malloc(REAL_EP * sizeof(double));
//     pg->u_vals = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->v_vals = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));

//     // Allocate memory for the CKIN struct
//     pg->ickin.ckin.P2 = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->ickin.ckin.P3 = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->ickin.ckin.P4 = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->ickin.ckin.P5 = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));

//     // Allocate memory for the IKIN struct
//     pg->ickin.ikin.J1 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J2 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J3 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J4 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J5 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J6 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));
//     pg->ickin.ikin.J7 = (double *)malloc(pg->pGraph->n_elbow_positions * sizeof(double));

//     // Allocate memory for the NBT Frame struct
//     pg->fs_nbt.NT = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->fs_nbt.NS = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->fs_nbt.T = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->fs_nbt.BS = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));
//     pg->fs_nbt.BT = (vector_t *)malloc(pg->pGraph->n_elbow_positions * sizeof(vector_t));

//     // Get start time
//     time_start = MPI_Wtime() * 1e9; // Convert to nanoseconds for consistency
//     // test_complex_path(pg, pRequest);
//     // test_simple_path(pg, pRequest);
//     test_nearest_neighbor(pg, pRequest);

//     time_end = MPI_Wtime() * 1e9;
//     local_time = time_end - time_start;

//     // Array to gather all process times on rank 0
//     long long *all_times = NULL;
//     if (proc_id == 0) {
//         all_times = malloc(n_procs * sizeof(long long));
//     }

//     // Gather timing data from all processes
//     MPI_Gather(&local_time, 1, MPI_LONG_LONG, all_times, 1, MPI_LONG_LONG, 0, MPI_COMM_WORLD);

//     // Gather timing statistics
//     MPI_Reduce(&local_time, &total_time, 1, MPI_LONG_LONG, MPI_SUM, 0, MPI_COMM_WORLD);
//     MPI_Reduce(&local_time, &min_time, 1, MPI_LONG_LONG, MPI_MIN, 0, MPI_COMM_WORLD);
//     MPI_Reduce(&local_time, &max_time, 1, MPI_LONG_LONG, MPI_MAX, 0, MPI_COMM_WORLD);

//     if (proc_id == 0) {
//         // Calculate average time
//         avg_time = total_time / n_procs;
        
//         // Print both total and average times
//         printf("\n========== Timing Results ==========\n");
//         printf("Average time across %d processes: %.6f seconds\n", n_procs, avg_time / 1e9);
//         printf("Total time across all processes: %.6f seconds\n", total_time / 1e9);
//         printf("Time range: min=%.6f seconds, max=%.6f seconds\n", min_time / 1e9, max_time / 1e9);
        
//         // Print individual process times
//         printf("\nIndividual process times:\n");
//         for (int i = 0; i < n_procs; i++) {
//             printf("Process %2d: %.6f seconds\n", i, all_times[i] / 1e9);
//         }
//         printf("====================================\n");
        
//         // Free the allocated memory
//         free(all_times);
//     }
//     if (proc_id == 0) {
//         for (int i = 0; i < pg->node_path->length; i++) {
//             vector_t pos = grid_combined_index_to_robot_position(pg->node_path->data[i], pg->g_max, pg->pGraph->lg_elbow_positions);
//             int elbow_pos = pg->node_path->data[i] & (pg->pGraph->n_elbow_positions - 1);
//             printf("  Step %u: (%0.1f, %0.1f, %0.1f) elbow: %d\n", i, pos.x, pos.y, pos.z, elbow_pos);
//         }
//     }

//     // Run tests
//     // test_simple_path(pg, pRequest);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // reset_pathgen_state(pg);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     MPI_Barrier(MPI_COMM_WORLD);
//     // reset_pathgen_state(pg);

    
    
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // test_obstacle_path(pg, pRequest);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // reset_pathgen_state(pg);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // test_no_path(pg, pRequest);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // reset_pathgen_state(pg);
//     // MPI_Barrier(MPI_COMM_WORLD);
//     // test_path_optimality(pg, pRequest);

//     // Count nodes explored
//     // count_checked_nodes(pg);

//     // Cleanup
//     // FREE(pg->backtrace);
//     // FREE(pg->path);
//     FREE(pRequest->packed_grid);
//     FREE(pRequest);
//     FREE(pg->node_path);
//     heap_free(pg->h1);
//     heap_free(pg->h2);
//     FREE(pg->invalids);
//     FREE(pg->checked);
//     FREE(pg->distances);
//     FREE(pg->parents);
//     FREE(pg->pGraph->pCSR->vertexlist);
//     FREE(pg->pGraph->pCSR->edgelist);
//     FREE(pg->pGraph->pCSR);
//     FREE(pg->pPose->invalid_points);
//     FREE(pg->pPose);
//     // FREE(pg->packed_grid);
//     FREE(pg);
//     // Finalize MPI
//     aml_finalize();

//     // printf("\nAll tests completed successfully!\n");
//     return 0;
// }