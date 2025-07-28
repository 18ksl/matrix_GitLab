import numpy as np

def grid_heuristic(parent_xyze, child_xyze):
    elbow_weight = elbow_heuristic(parent_xyze[3], child_xyze[3])
    if parent_xyze[0] == child_xyze[0] and parent_xyze[1] == child_xyze[1] and parent_xyze[2] == child_xyze[2]:
        return elbow_weight
    dx = child_xyze[0] - parent_xyze[0]
    dy = child_xyze[1] - parent_xyze[1]
    dz = child_xyze[2] - parent_xyze[2]

    #branchless absolute value
    dx = dx if dx >= 0 else -dx
    dy = dy if dy >= 0 else -dy
    dz = dz if dz >= 0 else -dz
    
    #pre-compute constants
    SQRT2 = 1.414214
    SQRT3 = 1.732051
    
    #most common cases
    if dx == 0 and dy == 0:
        return elbow_weight + dz
    if dx == 0 and dz == 0:
        return elbow_weight + dy
    if dy == 0 and dz == 0:
        return elbow_weight + dx
    
    #planar movement
    if dx == 0:
        if dy == dz:
            return elbow_weight + SQRT2 * dy
        return elbow_weight + SQRT2 * (dy if dy < dz else dz) + (dy - dz if dy > dz else dz - dy)

    if dy == 0:
        if dx == dz:
            return elbow_weight + SQRT2 * dx
        return elbow_weight + SQRT2 * (dx if dx < dz else dz) + (dx - dz if dx > dz else dz - dx)

    if dz == 0:
        if dx == dy:
            return elbow_weight + SQRT2 * dx
        return elbow_weight + SQRT2 * (dx if dx < dy else dy) + (dx - dy if dx > dy else dy - dx)
    
    #3D diagonal case
    if dx == dy and dy == dz:
        return elbow_weight + SQRT3 * dx
    
    #general 3D movement with 2 equal dimensions
    if dx == dy or dx == dz or dy == dz:
        max_diff = max(dx, dy, dz)
        sum = dx + dy + dz
        return elbow_weight + SQRT2 * max_diff + (sum - 2*max_diff)
    
    #general 3D movement with 3 different dimensions
    max_diff = max(dx, dy, dz)
    sum = dx + dy + dz
    return elbow_weight + SQRT2 * max_diff + (sum - 2*max_diff)

def elbow_heuristic(parent_elbow, child_elbow):
    variations = 8
    midpoint = variations/2 - 0.5  # 3.5 for proper symmetry around center
    
    # Symmetric distance calculation
    # Distance from parent to child
    elbow_distance = abs(parent_elbow - child_elbow) / variations
    
    # Symmetric penalty based on distance from center for both parent and child
    parent_center_penalty = abs(parent_elbow - midpoint) / variations
    child_center_penalty = abs(child_elbow - midpoint) / variations
    
    # Make it truly symmetric by using the same weight for both
    center_penalty = 0.3 * (parent_center_penalty + child_center_penalty)
    
    return elbow_distance + center_penalty
    
def main():
    # #scenario 1 parent in left hemisphere (0-3)
    # parent_elbow = 1
    # heuristic(parent_elbow)
    # print("--------------------------------")
    
    # #scenario 2 parent in right hemisphere (4-7)
    # parent_elbow = 6
    # heuristic(parent_elbow)
    
    for parent_elbow in range(8):
        for child_elbow in range(8):

            parent_xyze = [30, 0, 59, parent_elbow]
            child_xyze = [30, 0, 59, child_elbow]
            print(f"parent {parent_xyze}, child {child_xyze}, cost: {grid_heuristic(parent_xyze, child_xyze):.3f}")
        print("--------------------------------")


if __name__ == "__main__":
    main()