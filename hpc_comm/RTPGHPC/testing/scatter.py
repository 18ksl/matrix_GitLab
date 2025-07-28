import pandas as pd
import plotly.express as px

# Load your data into a Pandas DataFrame
data = pd.read_csv('astar_results.csv')

# Create a 3D scatter plot to compare LENGTH, COMM_INTERVAL, and SIZE with TIME
fig = px.scatter_3d(data, 
                    x='LENGTH', 
                    y='COMM_INTERVAL', 
                    z='TIME', 
                    color='SIZE', 
                    title="3D Scatter Plot of TIME vs LENGTH, COMM_INTERVAL, and SIZE",
                    labels={"TIME": "Execution Time", "LENGTH": "Length", "COMM_INTERVAL": "Comm Interval", "SIZE": "MPI Processes"})

# Show the plot
fig.show()
