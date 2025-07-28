#!/bin/bash

# Allocate 4 CPU cores
#salloc --time=0:20:0 --mem-per-cpu=2G --ntasks=4 --account=rrg-regrant


# Allocate a whole node
salloc --time=1:00:0 --nodes=1 --ntasks-per-node=64 --mem-per-cpu=2G --account=rrg-regrant
