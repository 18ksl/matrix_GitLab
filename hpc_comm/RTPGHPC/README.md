# RTPG-HPC

*Real Time Path Generation using High Performance Computing*

## Description
Monolithic repository for the RTPG research project.
RTPH-HPC is a Path Planner for a 7 DOF Robotic Arm. A Franka Emika Panda was used as the primary test robot.

Organization:
- `hpc/` - HPC Server Side program (this is the path planner)
- `sample-cli/` - test client for interacting with the server
- `libcom` - Common Library (import this to interact with the server)
    - `comms` - Structs/functions used in network communications 
    - `defs` - Common definitions (eg port number to use)
    - `structs` - Common Structures (eg grid/graph structures)
    - `util` - Benchmarking functions and linear algebra library

## Versions
### Version 0.x
This version can be found under `labcaesar/matrix`.
### Version 1.x
Forked from `labcaesar/matrix`
- Pregenerated graph
- Collision detection occurs during graph search
- Improved A* and fixed distance tracking
- Preallocated all memory
- Removed all CXX code (retained CXX compatibility in makefile)
- NO changes to client-server interaction
