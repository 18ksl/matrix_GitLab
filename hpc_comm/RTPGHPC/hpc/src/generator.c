/**
 * @file generator.c
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief Graph Generator for RTPG-HPC
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 * 
 */


// C includes
#include "main.h"
#include "aml.h"
#include "graphgen.h"
#include "libcomm/structs/pcsr.h"

#define DIRS 27 // (from 7) 27 directions (6 cartesian directions + 12 planar diagonals + 8 true diagonals + 1 elbow)
#define PLANAR_DIAGONALS
#define TRUE_DIAGONALS

// Pure translational movement - maintain same elbow position
void add_translational_edge(edge_t **pEdge, vertex_t *pVertex, int g_gbl, int current_elbow_pos, int lgvariations) {
    int e = (g_gbl << lgvariations) + current_elbow_pos;  // Keep same elbow position
    *(*pEdge) = e;
    (*pEdge)++;
    pVertex->n_neighbors += 1;
}

// Pure elbow movement - maintain same position
// Only connect to adjacent positions (±1)
void add_elbow_edges(edge_t **pEdge, vertex_t *pVertex, int g_gbl, int current_elbow_pos, 
                     int variations, int lgvariations) {
    int e_base = g_gbl << lgvariations;
    
    // Connect to previous position if not at 0
    if (current_elbow_pos > 0) {
        int e = e_base + (current_elbow_pos - 1);
        *(*pEdge) = e;
        (*pEdge)++;
        pVertex->n_neighbors += 1;
    }
    
    // Connect to next position if not at variations-1
    if (current_elbow_pos < variations - 1) {
        int e = e_base + (current_elbow_pos + 1);
        *(*pEdge) = e;
        (*pEdge)++;
        pVertex->n_neighbors += 1;
    }
}

graph_t * gg_generate(cartesian_t max, int variations){
    if(proc_id == 0)
        printf("Starting Graph Generation for %d poses\n", variations);

    // Check that the requested variations was a power of two 
    if((variations & (variations-1)) != 0){
        fprintf(stderr, "Number of Elbow Variations %d is not a power of 2\n", variations);
        MPI_Abort(MPI_COMM_WORLD, 1);
    }

    // generate the log_2 of variations
    int lgvariations = 0;
    for(lgvariations = 0; lgvariations < variations; ++lgvariations){
        if(variations == (1 << lgvariations)) break;
    }

    // Verify lgvariations was created properly
    assert(lgvariations < variations);

    // Allocate the graph
    graph_t *pGraph = malloc(sizeof(graph_t));

    // Figure out the local sizes
    size_t grid_len = max.x*max.y*max.z;
    size_t n_verticies = grid_len*variations;
    size_t n_local_verticies = PROCESS_SIZE(n_verticies);
    size_t n_edges = n_verticies*variations*DIRS;
    size_t n_local_edges = n_local_verticies*variations*DIRS;

    // Allocate the packed CSR graph
    pGraph->pCSR = malloc(sizeof(pcsr_t));
    pGraph->pCSR->max_verticies = n_local_verticies;
    pGraph->pCSR->max_edges = n_local_edges;
    pGraph->pCSR->vertexlist = malloc(n_local_verticies*sizeof(vertex_t));
    pGraph->pCSR->edgelist = malloc(n_local_edges*sizeof(edge_t));
    pGraph->pCSR->n_verticies = 0;
    pGraph->pCSR->n_edges = 0;

    pGraph->n_elbow_positions = variations;
    pGraph->lg_elbow_positions = lgvariations;
    pGraph->grid_max = max;

    printf("Generating Graph (%d %d %d)\n", max.x, max.y, max.z);

    for(int v_loc = 0; v_loc < n_local_verticies; v_loc++){
        // Setup the global index
        int v_gbl = VERTEX_GLOBAL(v_loc);
        int g_gbl = v_gbl >> lgvariations;
        int current_elbow_pos = v_gbl & (variations - 1);
        cartesian_t xyz = grid_index_to_coordinates(g_gbl, max);
        // Get pointers to the vertex and its edges
        vertex_t *pVertex = &pGraph->pCSR->vertexlist[v_loc];
        pVertex->start = v_loc*variations*DIRS;
        pVertex->n_neighbors = 0;
        edge_t *pEdge = &pGraph->pCSR->edgelist[pVertex->start];

        // First add all pure elbow movements at current position
        add_elbow_edges(&pEdge, pVertex, g_gbl, current_elbow_pos, variations, lgvariations);
        
        // CARTESIAN LINKS - pure translational
        
        // Up
        xyz.z += 1;
        if(xyz.z < max.z) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.z -= 1;

        // Down
        xyz.z -= 1;
        if(xyz.z >= 0) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.z += 1;

        // Left
        xyz.y += 1;
        if(xyz.y < max.y) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.y -= 1;

        // Right
        xyz.y -= 1;
        if(xyz.y >= 0) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.y += 1;

        // Forward
        xyz.x += 1;
        if(xyz.x < max.x) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;

        // Backward
        xyz.x -= 1;
        if(xyz.x >= 0) {
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;

        // PLANAR DIAGONAL LINKS
#ifdef PLANAR_DIAGONALS
        // Link to Forward Left Diagonal
        xyz.x += 1;
        xyz.y += 1;
        if(xyz.x < max.x && xyz.y < max.y){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.y -= 1;
        // END link to Forward Left Diagonal

        // Link to Forward Right Diagonal
        xyz.x += 1;
        xyz.y -= 1;
        if(xyz.x < max.x && xyz.y >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        } 
        xyz.x -= 1;
        xyz.y += 1;
        // END link to Forward Right Diagonal

        // Link to Backward Left Diagonal
        xyz.x -= 1;
        xyz.y += 1;
        if(xyz.x >= 0 && xyz.y < max.y){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;
        xyz.y -= 1;
        // END link to Backward Left Diagonal

        // Link to Backward Right Diagonal
        xyz.x -= 1;
        xyz.y -= 1;
        if(xyz.x >= 0 && xyz.y >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);        
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;
        xyz.y += 1;
        // END link to Backward Right Diagonal

        // PLANAR DIAGONAL LINKS (XZ PLANE)

        // Link to Forward Up Diagonal (XZ plane)
        xyz.x += 1;
        xyz.z += 1;
        if(xyz.x < max.x && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.z -= 1;
        // END link to Forward Up Diagonal

        // Link to Forward Down Diagonal (XZ plane)
        xyz.x += 1;
        xyz.z -= 1;
        if(xyz.x < max.x && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        } 
        xyz.x -= 1;
        xyz.z += 1;
        // END link to Forward Down Diagonal

        // Link to Backward Up Diagonal (XZ plane)
        xyz.x -= 1;
        xyz.z += 1;
        if(xyz.x >= 0 && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;
        xyz.z -= 1;
        // END link to Backward Up Diagonal

        // Link to Backward Down Diagonal (XZ plane)
        xyz.x -= 1;
        xyz.z -= 1;
        if(xyz.x >= 0 && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);        
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;
        xyz.z += 1;
        // END link to Backward Down Diagonal

        // PLANAR DIAGONAL LINKS (YZ PLANE)

        // Link to Left Up Diagonal (YZ plane)
        xyz.y += 1;
        xyz.z += 1;
        if(xyz.y < max.y && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.y -= 1;
        xyz.z -= 1;
        // END link to Left Up Diagonal

        // Link to Left Down Diagonal (YZ plane)
        xyz.y += 1;
        xyz.z -= 1;
        if(xyz.y < max.y && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        } 
        xyz.y -= 1;
        xyz.z += 1;
        // END link to Left Down Diagonal

        // Link to Right Up Diagonal (YZ plane)
        xyz.y -= 1;
        xyz.z += 1;
        if(xyz.y >= 0 && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);    
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.y += 1;
        xyz.z -= 1;
        // END link to Right Up Diagonal

        // Link to Right Down Diagonal (YZ plane)
        xyz.y -= 1;
        xyz.z -= 1;
        if(xyz.y >= 0 && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);        
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.y += 1;
        xyz.z += 1;
        // END link to Right Down Diagonal
#endif


        // TRUE DIAGONAL LINKS
#ifdef TRUE_DIAGONALS
        // Link to Forward Left Upper Diagonal
        xyz.x += 1;
        xyz.y += 1;
        xyz.z += 1;
        if(xyz.x < max.x && xyz.y < max.y && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.y -= 1;
        xyz.z -= 1;
        // END link to Forward Left Upper Diagonal

        // Link to Forward Left Lower Diagonal  
        xyz.x += 1;
        xyz.y += 1;
        xyz.z -= 1;
        if(xyz.x < max.x && xyz.y < max.y && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.y -= 1;
        xyz.z += 1;
        // END link to Forward Left Lower Diagonal

        // Link to Forward Right Upper Diagonal
        xyz.x += 1;
        xyz.y -= 1;
        xyz.z += 1;
        if(xyz.x < max.x && xyz.y >= 0 && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.y += 1;
        xyz.z -= 1;
        // END link to Forward Right Upper Diagonal

        // Link to Forward Right Lower Diagonal
        xyz.x += 1;
        xyz.y -= 1;
        xyz.z -= 1;
        if(xyz.x < max.x && xyz.y >= 0 && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x -= 1;
        xyz.y += 1;
        xyz.z += 1;
        // END link to Forward Right Lower Diagonal

        // Link to Backward Left Upper Diagonal
        xyz.x -= 1;
        xyz.y += 1;
        xyz.z += 1;
        if(xyz.x >= 0 && xyz.y < max.y && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }
        xyz.x += 1;
        xyz.y -= 1;
        xyz.z -= 1;
        // END link to Backward Left Upper Diagonal

        // Link to Backward Left Lower Diagonal
        xyz.x -= 1;
        xyz.y += 1;
        xyz.z -= 1;
        if(xyz.x >= 0 && xyz.y < max.y && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }       
        xyz.x += 1;
        xyz.y -= 1;
        xyz.z += 1;
        // END link to Backward Left Lower Diagonal

        // Link to Backward Right Upper Diagonal    
        xyz.x -= 1;
        xyz.y -= 1;
        xyz.z += 1;
        if(xyz.x >= 0 && xyz.y >= 0 && xyz.z < max.z){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }   
        xyz.x += 1;
        xyz.y += 1;
        xyz.z -= 1;
        // END link to Backward Right Upper Diagonal

        // Link to Backward Right Lower Diagonal
        xyz.x -= 1;
        xyz.y -= 1;
        xyz.z -= 1;
        if(xyz.x >= 0 && xyz.y >= 0 && xyz.z >= 0){
            g_gbl = grid_coordinates_to_index(xyz, max);
            add_translational_edge(&pEdge, pVertex, g_gbl, current_elbow_pos, lgvariations);
        }       
        xyz.x += 1;
        xyz.y += 1;
        xyz.z += 1;
        // END link to Backward Right Lower Diagonal
#endif
        
    } // END vloc

    if(proc_id == 0) printf("Finished Graph Generation\n");

    return pGraph;

}