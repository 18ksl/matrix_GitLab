import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

## heatmap plot comparing comm interval with grid length and comm interval compared to time

# Load your data into a Pandas DataFrame
data = pd.read_csv('astar_results.csv')

# Pivot the data to create a grid where:
# - 'LENGTH' is on the x-axis
# - 'COMM_INTERVAL' is on the y-axis
# - 'TIME' is the value
pivot_data = data.pivot_table(index='COMM_INTERVAL', columns='LENGTH', values='TIME', aggfunc='mean')

# Plot the heatmap
plt.figure(figsize=(10, 8))
plt.imshow(pivot_data, aspect='auto', cmap='viridis', origin='lower', interpolation='nearest')

# Add a colorbar to show the time scale
plt.colorbar(label='TIME')

# Add labels to the axes
plt.xlabel('LENGTH')
plt.ylabel('COMM_INTERVAL')
plt.title('Heatmap of TIME vs LENGTH and COMM_INTERVAL')

# Add ticks for better readability
plt.xticks(np.arange(len(pivot_data.columns)), pivot_data.columns)
plt.yticks(np.arange(len(pivot_data.index)), pivot_data.index)

# Show the plot
plt.show()
