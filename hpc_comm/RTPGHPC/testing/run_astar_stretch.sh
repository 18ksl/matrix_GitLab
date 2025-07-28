#!/bin/bash

for grid_size in 10 20 40 80; do
  for convergence_interval in 1 2 4 5 10 20; do
    python3 reference.py $grid_size 0 0 $((grid_size-1)) $((grid_size-1))
    # echo "grid_size: $grid_size, convergence_interval: $convergence_interval"
    for mpi_processes in 2 4 8; do
        for stretch in 1 2 4 8; do
            mpirun -n $mpi_processes python3 astar_stretch.py $grid_size 0 0 $((grid_size-1)) $((grid_size-1)) $convergence_interval $stretch
        done
    done
  done
done