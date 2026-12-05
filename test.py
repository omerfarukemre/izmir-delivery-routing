import gurobipy as gp
import pandas as pd
import folium

print("Gurobi:", gp.gurobi.version())
print("Pandas:", pd.__version__)
print("Folium:", folium.__version__)