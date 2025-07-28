import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Load your data into a Pandas DataFrame
data = pd.read_csv('astar_results.csv')

# Get unique values of SIZE (number of MPI processes)
sizes = data['SIZE'].unique()

# Set up the plot for multiple heatmaps
fig, axes = plt.subplots(len(sizes), 1, figsize=(10, 8), sharex=True, sharey=True)

# Loop over each unique SIZE value and create a heatmap for it
for i, size in enumerate(sizes):
    # Filter the data for the current SIZE
    size_data = data[data['SIZE'] == size]
    
    # Pivot the data to create a grid where:
    # 'LENGTH' is on the x-axis
    # 'COMM_INTERVAL' is on the y-axis
    # 'TIME' is the value
    pivot_data = size_data.pivot_table(index='COMM_INTERVAL', columns='LENGTH', values='TIME', aggfunc='mean')

    # Plot the heatmap for this SIZE
    ax = axes[i]
    cax = ax.imshow(pivot_data, aspect='auto', cmap='viridis', origin='lower', interpolation='nearest')
    
    # Add a colorbar to show the time scale
    fig.colorbar(cax, ax=ax, label='TIME')

    # Add labels and titles
    ax.set_xlabel('LENGTH')
    ax.set_ylabel('COMM_INTERVAL')
    ax.set_title(f'Heatmap of TIME for SIZE = {size}')
    
    # Add ticks for better readability
    ax.set_xticks(np.arange(len(pivot_data.columns)))
    ax.set_yticks(np.arange(len(pivot_data.index)))
    ax.set_xticklabels(pivot_data.columns)
    ax.set_yticklabels(pivot_data.index)

# Adjust layout for better spacing between plots
plt.tight_layout()

# Show the plot
plt.show()
