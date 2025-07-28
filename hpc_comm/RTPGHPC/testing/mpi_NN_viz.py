#!/usr/bin/env python3
"""
MPI A* Process Exploration Visualizer
-----------------------------------
Visualizes how different MPI processes explore points in parallel A* search.
Shows 4D points (x,y,z,e) in 3D space with color-coding by process ID.
"""

import re
import sys
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.animation import FuncAnimation
from matplotlib.colors import ListedColormap
import matplotlib.cm as cm

def parse_exploration_data(file_path=None, text_data=None):
    """Parse the exploration data from MPI A* output."""
    exploration_points = []
    
    # Determine data source (file or direct text)
    if file_path:
        with open(file_path, 'r') as f:
            lines = f.readlines()
    elif text_data:
        lines = text_data.strip().split('\n')
    else:
        raise ValueError("Either file_path or text_data must be provided")
    
    # Regular expression for parsing MPI exploration lines
    # Pattern: "Process X: Nearest neighbor: current node Y (x y z e) distance flag"
    exploration_regex = r"Process (\d+): Nearest neighbor: current node (\d+) \((-?\d+\.\d+) (-?\d+\.\d+) (-?\d+\.\d+) (\d+)\) ([\d\.-]+) (\d+)"
    
    for line_num, line in enumerate(lines):
        match = re.search(exploration_regex, line)
        if match:
            process_id = int(match.group(1))
            node_id = int(match.group(2))
            x = float(match.group(3))
            y = float(match.group(4))
            z = float(match.group(5))
            e = int(match.group(6))  # 4th dimension (configuration)
            distance = float(match.group(7))
            flag = int(match.group(8))
            
            exploration_points.append({
                'process_id': process_id,
                'node_id': node_id,
                'x': x, 'y': y, 'z': z, 'e': e,
                'distance': distance,
                'flag': flag,
                'order': len(exploration_points)  # Order of exploration
            })
    
    if not exploration_points:
        print("WARNING: No exploration points found in the data!")
        return []
    
    print(f"Found {len(exploration_points)} exploration points")
    
    # Get unique processes
    unique_processes = sorted(set(point['process_id'] for point in exploration_points))
    print(f"Processes involved: {unique_processes}")
    
    # Show statistics per process
    for proc_id in unique_processes:
        proc_points = [p for p in exploration_points if p['process_id'] == proc_id]
        print(f"Process {proc_id}: {len(proc_points)} points explored")
    
    return exploration_points

def visualize_parallel_exploration(exploration_points, animate=True, save_file=None, 
                                 show_config=True, rotation=True):
    """Create a 3D visualization of parallel exploration by MPI processes."""
    
    if len(exploration_points) < 1:
        print("Error: No points to visualize")
        return
    
    fig = plt.figure(figsize=(12, 10))
    ax = fig.add_subplot(111, projection='3d')
    
    # Extract data
    xs = np.array([p['x'] for p in exploration_points])
    ys = np.array([p['y'] for p in exploration_points])
    zs = np.array([p['z'] for p in exploration_points])
    es = np.array([p['e'] for p in exploration_points])
    process_ids = np.array([p['process_id'] for p in exploration_points])
    distances = np.array([p['distance'] for p in exploration_points])
    
    # Get unique processes and create color map
    unique_processes = sorted(set(process_ids))
    n_processes = len(unique_processes)
    
    # Create distinct colors for each process
    colors = cm.get_cmap('tab10')(np.linspace(0, 1, max(10, n_processes)))
    process_colors = {proc_id: colors[i % len(colors)] for i, proc_id in enumerate(unique_processes)}
    
    # Map process IDs to colors
    point_colors = [process_colors[pid] for pid in process_ids]
    
    if not animate:
        # Static visualization
        # Plot all points, colored by process
        scatter = ax.scatter(xs, ys, zs, c=point_colors, s=50, alpha=0.7, edgecolors='black', linewidth=0.5)
        
        # If showing configuration, vary point size by 'e' value
        if show_config:
            # Scale point sizes based on configuration value
            sizes = 30 + (es - np.min(es)) * 50 / (np.max(es) - np.min(es) + 1e-10)
            scatter = ax.scatter(xs, ys, zs, c=point_colors, s=sizes, alpha=0.7, edgecolors='black', linewidth=0.5)
        
        # Add legend for processes
        legend_elements = [plt.Line2D([0], [0], marker='o', color='w', 
                                    markerfacecolor=process_colors[pid], markersize=10,
                                    label=f'Process {pid}') for pid in unique_processes]
        ax.legend(handles=legend_elements, loc='upper right')
        
        # Configure plot
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_title('MPI A* Parallel Exploration\n(Point size = configuration value)' if show_config else 'MPI A* Parallel Exploration')
        
        # Set equal aspect ratio
        max_range = np.max([np.max(xs) - np.min(xs), np.max(ys) - np.min(ys), np.max(zs) - np.min(zs)])
        mid_x, mid_y, mid_z = (np.max(xs) + np.min(xs)) / 2, (np.max(ys) + np.min(ys)) / 2, (np.max(zs) + np.min(zs)) / 2
        ax.set_xlim(mid_x - max_range/2, mid_x + max_range/2)
        ax.set_ylim(mid_y - max_range/2, mid_y + max_range/2)
        ax.set_zlim(mid_z - max_range/2, mid_z + max_range/2)
        
        plt.tight_layout()
        if save_file:
            plt.savefig(save_file, dpi=300, bbox_inches='tight')
        plt.show()
    
    else:
        # Animated visualization showing exploration over time
        def update(frame):
            ax.clear()
            
            # Show points up to current frame
            if frame == 0:
                return ax
            
            current_xs = xs[:frame+1]
            current_ys = ys[:frame+1]
            current_zs = zs[:frame+1]
            current_es = es[:frame+1]
            current_colors = point_colors[:frame+1]
            current_processes = process_ids[:frame+1]
            
            # Plot current points
            if show_config:
                sizes = 30 + (current_es - np.min(es)) * 50 / (np.max(es) - np.min(es) + 1e-10)
                ax.scatter(current_xs, current_ys, current_zs, c=current_colors, s=sizes, 
                          alpha=0.7, edgecolors='black', linewidth=0.5)
            else:
                ax.scatter(current_xs, current_ys, current_zs, c=current_colors, s=50, 
                          alpha=0.7, edgecolors='black', linewidth=0.5)
            
            # Highlight the most recent point
            if frame > 0:
                recent_size = 100 if show_config else 80
                ax.scatter([current_xs[-1]], [current_ys[-1]], [current_zs[-1]], 
                          c=[current_colors[-1]], s=[recent_size], alpha=1.0, 
                          edgecolors='white', linewidth=2)
            
            # Add legend
            legend_elements = [plt.Line2D([0], [0], marker='o', color='w', 
                                        markerfacecolor=process_colors[pid], markersize=10,
                                        label=f'Process {pid}') for pid in unique_processes]
            ax.legend(handles=legend_elements, loc='upper right')
            
            # Configure plot
            ax.set_xlabel('X')
            ax.set_ylabel('Y')
            ax.set_zlabel('Z')
            
            # Show current process info
            current_proc = current_processes[-1] if len(current_processes) > 0 else 0
            title = f'MPI A* Exploration - Step {frame+1}/{len(exploration_points)}\nCurrent: Process {current_proc}'
            if show_config:
                title += f' | Config: {current_es[-1] if len(current_es) > 0 else 0}'
            ax.set_title(title)
            
            # Set consistent limits
            max_range = np.max([np.max(xs) - np.min(xs), np.max(ys) - np.min(ys), np.max(zs) - np.min(zs)])
            mid_x, mid_y, mid_z = (np.max(xs) + np.min(xs)) / 2, (np.max(ys) + np.min(ys)) / 2, (np.max(zs) + np.min(zs)) / 2
            ax.set_xlim(mid_x - max_range/2, mid_x + max_range/2)
            ax.set_ylim(mid_y - max_range/2, mid_y + max_range/2)
            ax.set_zlim(mid_z - max_range/2, mid_z + max_range/2)
            
            # Optional rotation
            if rotation:
                ax.view_init(elev=30, azim=frame % 360)
            
            return ax
        
        # Create animation
        anim = FuncAnimation(fig, update, frames=len(exploration_points), interval=100, blit=False)
        
        # Save if requested
        if save_file:
            print(f"Saving animation to {save_file}...")
            anim.save(save_file, writer='pillow', fps=10)
        
        plt.tight_layout()
        plt.show()

def analyze_exploration_patterns(exploration_points):
    """Analyze and print statistics about exploration patterns."""
    if not exploration_points:
        return
    
    print("\n=== EXPLORATION ANALYSIS ===")
    
    # Process statistics
    process_stats = {}
    for point in exploration_points:
        pid = point['process_id']
        if pid not in process_stats:
            process_stats[pid] = {
                'count': 0,
                'distances': [],
                'configs': [],
                'positions': []
            }
        
        process_stats[pid]['count'] += 1
        process_stats[pid]['distances'].append(point['distance'])
        process_stats[pid]['configs'].append(point['e'])
        process_stats[pid]['positions'].append((point['x'], point['y'], point['z']))
    
    # Print statistics
    for pid, stats in sorted(process_stats.items()):
        print(f"\nProcess {pid}:")
        print(f"  Points explored: {stats['count']}")
        print(f"  Distance range: {min(stats['distances']):.2f} - {max(stats['distances']):.2f}")
        print(f"  Configurations: {set(stats['configs'])}")
        print(f"  Spatial extent: X=[{min(p[0] for p in stats['positions']):.1f}, {max(p[0] for p in stats['positions']):.1f}], "
              f"Y=[{min(p[1] for p in stats['positions']):.1f}, {max(p[1] for p in stats['positions']):.1f}], "
              f"Z=[{min(p[2] for p in stats['positions']):.1f}, {max(p[2] for p in stats['positions']):.1f}]")
    
    # Temporal analysis
    print(f"\n=== TEMPORAL ANALYSIS ===")
    print(f"Total exploration steps: {len(exploration_points)}")
    
    # Show process interleaving
    process_sequence = [p['process_id'] for p in exploration_points[:20]]  # First 20 steps
    print(f"First 20 steps by process: {process_sequence}")

def main():
    """Main function to handle CLI arguments and run visualization."""
    import argparse
    
    parser = argparse.ArgumentParser(description='Visualize MPI A* parallel exploration.')
    parser.add_argument('-f', '--file', help='Path to file containing MPI output')
    parser.add_argument('-a', '--animate', action='store_true', help='Create an animation of the exploration')
    parser.add_argument('-s', '--save', help='Save the visualization to file')
    parser.add_argument('-r', '--rotate', action='store_true', help='Rotate view during animation')
    parser.add_argument('-c', '--no-config', action='store_true', help='Don\'t show configuration values as point sizes')
    parser.add_argument('-d', '--debug', action='store_true', help='Show debugging information')
    parser.add_argument('--analyze', action='store_true', help='Print detailed analysis of exploration patterns')
    
    args = parser.parse_args()
    
    # If no file is provided, try to read from stdin
    if not args.file:
        print("No file provided. Reading from stdin...")
        if not sys.stdin.isatty():  # Check if data is being piped in
            text_data = sys.stdin.read()
            exploration_points = parse_exploration_data(text_data=text_data)
        else:
            parser.print_help()
            return
    else:
        try:
            exploration_points = parse_exploration_data(file_path=args.file)
        except Exception as e:
            print(f"Error parsing exploration data: {e}")
            if args.debug:
                import traceback
                traceback.print_exc()
            return
    
    # Verify we have data to visualize
    if len(exploration_points) == 0:
        print("Error: No exploration points found in the data.")
        return
    
    # Analyze patterns if requested
    if args.analyze:
        analyze_exploration_patterns(exploration_points)
    
    # Create visualization
    visualize_parallel_exploration(
        exploration_points, 
        animate=args.animate, 
        save_file=args.save, 
        show_config=not args.no_config,
        rotation=args.rotate
    )

if __name__ == "__main__":
    main()