#!/usr/bin/env python3
"""
Python test suite for analyzing bit patterns in robot coordinate systems.
This script tests bit manipulation, encoding/decoding, and bit-level operations
for grid coordinates and elbow position encoding.
"""

import math
from typing import List, Tuple, NamedTuple
from dataclasses import dataclass

@dataclass
class Cartesian:
    """3D integer coordinates (grid coordinates)"""
    x: int
    y: int
    z: int
    
    def __str__(self):
        return f"({self.x}, {self.y}, {self.z})"

@dataclass
class Vector:
    """3D floating point coordinates (robot-relative position)"""
    x: float
    y: float
    z: float
    
    def __str__(self):
        return f"({self.x:.1f}, {self.y:.1f}, {self.z:.1f})"

class RobotCoordinateBitTester:
    """Test suite for bit patterns in robot coordinate systems"""
    
    def __init__(self, max_coords: Cartesian, lg_elbow_positions: int = 3):
        """
        Initialize bit tester for robot coordinates.
        
        Args:
            max_coords: Maximum X, Y, Z coordinates for the grid
            lg_elbow_positions: Log2 of number of elbow positions
        """
        self.max = max_coords
        self.grid_size = max_coords.x * max_coords.y * max_coords.z
        self.lg_elbow_positions = lg_elbow_positions
        self.num_elbow_positions = 1 << lg_elbow_positions
        
        # Calculate bit requirements
        self.spatial_bits = math.ceil(math.log2(max(1, self.grid_size)))
        self.total_bits = self.spatial_bits + lg_elbow_positions
        
        print(f"Grid: {max_coords} ({self.grid_size} positions)")
        print(f"Spatial index needs {self.spatial_bits} bits")
        print(f"Elbow positions: {self.num_elbow_positions} ({lg_elbow_positions} bits)")
        print(f"Combined index needs {self.total_bits} bits")
        print()
    
    def coordinates_to_index(self, p: Cartesian) -> int:
        """Convert 3D grid coordinates to linear index"""
        return (p.z * self.max.x * self.max.y) + (p.y * self.max.x) + p.x
    
    def index_to_coordinates(self, idx: int) -> Cartesian:
        """Convert linear index to 3D grid coordinates"""
        z = idx // (self.max.x * self.max.y)
        idx -= (z * self.max.x * self.max.y)
        y = idx // self.max.x
        x = idx % self.max.x
        return Cartesian(x, y, z)
    
    def robot_position_to_coordinates(self, vec: Vector) -> Cartesian:
        """Convert robot-relative position to grid coordinates"""
        x = int(round(vec.x + (self.max.x >> 1)))
        y = int(round(vec.y + (self.max.y >> 1)))
        z = int(round(vec.z))
        return Cartesian(x, y, z)
    
    def coordinates_to_robot_position(self, p: Cartesian) -> Vector:
        """Convert grid coordinates to robot-relative position"""
        return Vector(
            float(p.x - (self.max.x >> 1)),
            float(p.y - (self.max.y >> 1)),
            float(p.z)
        )
    
    def create_combined_index(self, spatial_idx: int, elbow_position: int) -> int:
        """Create combined index with elbow position"""
        return (spatial_idx << self.lg_elbow_positions) | elbow_position
    
    def extract_spatial_index(self, combined_idx: int) -> int:
        """Extract spatial index from combined index"""
        return combined_idx >> self.lg_elbow_positions
    
    def extract_elbow_position(self, combined_idx: int) -> int:
        """Extract elbow position from combined index"""
        return combined_idx & ((1 << self.lg_elbow_positions) - 1)
    
    def print_binary(self, value: int, bits: int = None) -> str:
        """Print binary representation with specified width"""
        if bits is None:
            bits = max(8, value.bit_length())
        return format(value, f'0{bits}b')
    
    def analyze_coordinate_bits(self, coord: Cartesian) -> dict:
        """Analyze bit patterns for a single coordinate"""
        spatial_idx = self.coordinates_to_index(coord)
        robot_pos = self.coordinates_to_robot_position(coord)
        
        # Analyze individual coordinate bits
        x_bits = coord.x.bit_length()
        y_bits = coord.y.bit_length()
        z_bits = coord.z.bit_length()
        
        return {
            'coordinate': coord,
            'robot_position': robot_pos,
            'spatial_index': spatial_idx,
            'x_bits': x_bits,
            'y_bits': y_bits,
            'z_bits': z_bits,
            'x_binary': self.print_binary(coord.x, 8),
            'y_binary': self.print_binary(coord.y, 8),
            'z_binary': self.print_binary(coord.z, 8),
            'spatial_binary': self.print_binary(spatial_idx, self.spatial_bits),
        }

def test_coordinate_bit_patterns():
    """Test bit patterns of various coordinates"""
    print("=== Testing Coordinate Bit Patterns ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Test interesting coordinate patterns
    test_coordinates = [
        Cartesian(0, 0, 0),    # Origin
        Cartesian(1, 0, 0),    # X-axis
        Cartesian(0, 1, 0),    # Y-axis
        Cartesian(0, 0, 1),    # Z-axis
        Cartesian(7, 7, 7),    # Max corner
        Cartesian(4, 4, 4),    # Center
        Cartesian(1, 2, 3),    # Mixed
        Cartesian(7, 0, 0),    # X boundary
        Cartesian(0, 7, 0),    # Y boundary
        Cartesian(0, 0, 7),    # Z boundary
    ]
    
    print("Grid Coord    Robot Pos     Spatial   X-bits Y-bits Z-bits   X-binary   Y-binary   Z-binary   Spatial-binary")
    print("-" * 120)
    
    for coord in test_coordinates:
        if (coord.x < tester.max.x and coord.y < tester.max.y and coord.z < tester.max.z):
            analysis = tester.analyze_coordinate_bits(coord)
            print(f"{analysis['coordinate']!s:12} {analysis['robot_position']!s:12} "
                  f"{analysis['spatial_index']:7d}   {analysis['x_bits']:6d} {analysis['y_bits']:6d} {analysis['z_bits']:6d}   "
                  f"{analysis['x_binary']:8s}   {analysis['y_binary']:8s}   {analysis['z_binary']:8s}   "
                  f"{analysis['spatial_binary']}")
    
    print()

def test_elbow_position_bit_encoding():
    """Test bit encoding of elbow positions"""
    print("=== Testing Elbow Position Bit Encoding ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Test various spatial indices with different elbow positions
    test_cases = [
        (0, [0, 1, 7]),           # Origin with different elbows
        (42, [0, 3, 5, 7]),       # Middle index
        (100, [0, 1, 2, 4]),      # Higher index
        (511, [0, 7]),            # Max spatial index
    ]
    
    print("Spatial  Elbow  Combined    Spatial-Binary       Elbow-Binary  Combined-Binary")
    print("-" * 85)
    
    for spatial_idx, elbow_positions in test_cases:
        if spatial_idx < tester.grid_size:
            for elbow_pos in elbow_positions:
                combined = tester.create_combined_index(spatial_idx, elbow_pos)
                
                spatial_bin = tester.print_binary(spatial_idx, tester.spatial_bits)
                elbow_bin = tester.print_binary(elbow_pos, tester.lg_elbow_positions)
                combined_bin = tester.print_binary(combined, tester.total_bits)
                
                print(f"{spatial_idx:7d}  {elbow_pos:5d}  {combined:8d}    {spatial_bin:15s}    {elbow_bin:12s}  {combined_bin}")
    
    print()

def test_bit_extraction_operations():
    """Test bit extraction and manipulation"""
    print("=== Testing Bit Extraction Operations ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Test extraction operations
    test_combined_indices = [5, 42, 85, 341, 1000, 2047]
    
    print("Combined  Combined-Binary     Extracted-Spatial  Extracted-Elbow  Spatial-Binary   Elbow-Binary")
    print("-" * 95)
    
    for combined_idx in test_combined_indices:
        if combined_idx < (1 << tester.total_bits):
            extracted_spatial = tester.extract_spatial_index(combined_idx)
            extracted_elbow = tester.extract_elbow_position(combined_idx)
            
            combined_bin = tester.print_binary(combined_idx, tester.total_bits)
            spatial_bin = tester.print_binary(extracted_spatial, tester.spatial_bits)
            elbow_bin = tester.print_binary(extracted_elbow, tester.lg_elbow_positions)
            
            print(f"{combined_idx:8d}  {combined_bin:15s}    {extracted_spatial:16d}  {extracted_elbow:15d}  {spatial_bin:13s}    {elbow_bin}")
    
    print()

def test_robot_position_bit_patterns():
    """Test bit patterns in robot positions"""
    print("=== Testing Robot Position Bit Patterns ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Test robot positions and their bit representations
    robot_positions = [
        Vector(0.0, 0.0, 0.0),      # Center
        Vector(-4.0, -4.0, 0.0),    # Back-left corner
        Vector(3.0, 3.0, 7.0),      # Front-right-top
        Vector(-1.0, 2.0, 3.0),     # Mixed
        Vector(0.0, 0.0, 4.0),      # Center at height
        Vector(-2.5, 1.5, 2.5),     # Fractional (will be rounded)
    ]
    
    print("Robot Position    Grid Coord    Spatial   Grid-X-Bin  Grid-Y-Bin  Grid-Z-Bin  Index-Binary")
    print("-" * 90)
    
    for robot_pos in robot_positions:
        try:
            grid_coord = tester.robot_position_to_coordinates(robot_pos)
            spatial_idx = tester.coordinates_to_index(grid_coord)
            
            x_bin = tester.print_binary(grid_coord.x, 4)
            y_bin = tester.print_binary(grid_coord.y, 4)
            z_bin = tester.print_binary(grid_coord.z, 4)
            idx_bin = tester.print_binary(spatial_idx, tester.spatial_bits)
            
            print(f"{robot_pos!s:16} {grid_coord!s:12} {spatial_idx:7d}   {x_bin:10s}  {y_bin:10s}  {z_bin:10s}  {idx_bin}")
            
        except Exception as e:
            print(f"{robot_pos!s:16} ERROR: {e}")
    
    print()

def test_bit_manipulation_macros():
    """Test bit manipulation operations similar to the original macros"""
    print("=== Testing Bit Manipulation Operations ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Create bit arrays for testing (similar to original SET_BIT, TEST_BIT macros)
    bit_array = [0] * 64  # Array of 64-bit integers represented as Python ints
    
    # Test positions to set bits for
    test_positions = [
        Vector(0.0, 0.0, 0.0),
        Vector(-2.0, 1.0, 3.0),
        Vector(1.5, -1.5, 5.0),
        Vector(3.0, 3.0, 7.0),
    ]
    
    print("Testing bit array operations:")
    print("Robot Position -> Grid Coord -> Spatial Index -> Bit Operations")
    print("-" * 80)
    
    for pos in test_positions:
        try:
            grid_coord = tester.robot_position_to_coordinates(pos)
            spatial_idx = tester.coordinates_to_index(grid_coord)
            
            # Simulate SET_BIT macro (set bit at spatial_idx position)
            word_index = spatial_idx >> 6  # Divide by 64
            bit_position = spatial_idx & 63  # Modulo 64
            
            # Extend array if needed
            while word_index >= len(bit_array):
                bit_array.append(0)
            
            # Set the bit
            bit_array[word_index] |= (1 << bit_position)
            
            # Test the bit
            is_set = (bit_array[word_index] & (1 << bit_position)) != 0
            
            print(f"{pos!s:16} -> {grid_coord!s:12} -> {spatial_idx:7d} -> word[{word_index}] bit {bit_position:2d} {'✓' if is_set else '✗'}")
            
            # Show the bit pattern of the affected word
            word_binary = tester.print_binary(bit_array[word_index], 64)
            print(f"  Word {word_index} binary: ...{word_binary[-16:]} (showing last 16 bits)")
            
        except Exception as e:
            print(f"{pos!s:16} -> ERROR: {e}")
    
    print()

def test_combined_index_round_trip():
    """Test round-trip conversion with combined indices"""
    print("=== Testing Combined Index Round-Trip Conversions ===")
    
    tester = RobotCoordinateBitTester(Cartesian(8, 8, 8), lg_elbow_positions=3)
    
    # Test round-trip: robot_pos + elbow -> combined_index -> robot_pos + elbow
    test_cases = [
        (Vector(0.0, 0.0, 0.0), 0),
        (Vector(-2.0, 1.0, 3.0), 5),
        (Vector(1.0, -1.0, 2.0), 7),
        (Vector(3.0, 3.0, 7.0), 3),
    ]
    
    print("Original Robot Pos + Elbow -> Combined Index -> Recovered Robot Pos + Elbow")
    print("-" * 80)
    
    for robot_pos, elbow_pos in test_cases:
        try:
            # Convert to spatial index
            grid_coord = tester.robot_position_to_coordinates(robot_pos)
            spatial_idx = tester.coordinates_to_index(grid_coord)
            
            # Create combined index
            combined_idx = tester.create_combined_index(spatial_idx, elbow_pos)
            
            # Extract components
            recovered_spatial = tester.extract_spatial_index(combined_idx)
            recovered_elbow = tester.extract_elbow_position(combined_idx)
            
            # Convert back to robot position
            recovered_coord = tester.index_to_coordinates(recovered_spatial)
            recovered_robot_pos = tester.coordinates_to_robot_position(recovered_coord)
            
            # Show binary representations
            combined_bin = tester.print_binary(combined_idx, tester.total_bits)
            spatial_bin = tester.print_binary(spatial_idx, tester.spatial_bits)
            elbow_bin = tester.print_binary(elbow_pos, tester.lg_elbow_positions)
            
            success = (recovered_spatial == spatial_idx and recovered_elbow == elbow_pos)
            
            print(f"{robot_pos!s:16} + E{elbow_pos} -> {combined_idx:4d} -> {recovered_robot_pos!s:16} + E{recovered_elbow} {'✓' if success else '✗'}")
            print(f"  Binary: {spatial_bin}|{elbow_bin} = {combined_bin}")
            
        except Exception as e:
            print(f"{robot_pos!s:16} + E{elbow_pos} -> ERROR: {e}")
    
    print()

def test_bit_boundary_analysis():
    """Analyze bit boundaries and potential overflow issues"""
    print("=== Bit Boundary Analysis ===")
    
    for grid_size in [(4,4,4), (8,8,8), (16,16,16), (32,32,32)]:
        tester = RobotCoordinateBitTester(Cartesian(*grid_size), lg_elbow_positions=3)
        
        max_spatial = tester.grid_size - 1
        max_combined = tester.create_combined_index(max_spatial, tester.num_elbow_positions - 1)
        
        print(f"Grid {grid_size}:")
        print(f"  Max spatial index: {max_spatial} ({tester.print_binary(max_spatial, tester.spatial_bits)})")
        print(f"  Max combined index: {max_combined} ({tester.print_binary(max_combined, tester.total_bits)})")
        print(f"  Bits required: {tester.spatial_bits} spatial + {tester.lg_elbow_positions} elbow = {tester.total_bits} total")
        
        # Check for potential overflow in 32-bit systems
        if tester.total_bits > 32:
            print(f"  ⚠️ WARNING: Requires more than 32 bits!")
        elif tester.total_bits > 16:
            print(f"  ⚠️ Note: Requires more than 16 bits")
        else:
            print(f"  ✓ Fits in 16-bit integers")
        
        print()

if __name__ == "__main__":
    test_coordinate_bit_patterns()
    test_elbow_position_bit_encoding()
    test_bit_extraction_operations()
    test_robot_position_bit_patterns()
    test_bit_manipulation_macros()
    test_combined_index_round_trip()
    test_bit_boundary_analysis()