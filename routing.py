import math
import pandas as pd
import gurobipy as gp
from gurobipy import GRB
import folium
import requests

# 1. Load data
df = pd.read_csv("data/locations.csv")
print(df)

# 2. Straight-line (Haversine) distance matrix, in km
def haversine(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * 6371 * math.asin(math.sqrt(a))

n = len(df)
dist = [[0.0] * n for _ in range(n)]
for i in range(n):
    for j in range(n):
        dist[i][j] = haversine(df.loc[i, "latitude"], df.loc[i, "longitude"],
                               df.loc[j, "latitude"], df.loc[j, "longitude"])
dist_hav = dist  # keep for comparison

# 3. Road distance matrix from OSRM (km); replaces dist
coord_str = ";".join(f"{df.loc[k, 'longitude']},{df.loc[k, 'latitude']}" for k in range(n))
url = f"https://router.project-osrm.org/table/v1/driving/{coord_str}?annotations=distance"
resp = requests.get(url, timeout=30).json()
if resp.get("code") != "Ok":
    raise RuntimeError(f"OSRM error: {resp}")
dist = [[d / 1000 for d in row] for row in resp["distances"]]

print("Haversine matrix (straight-line, km):")
for row in dist_hav:
    print([round(d, 2) for d in row])
print("Road distance matrix (km):")
for row in dist:
    print([round(d, 2) for d in row])

# 4. Gurobi model (uses road distances)
model = gp.Model("tsp")
model.Params.OutputFlag = 0

# x[i, j] = 1 if the vehicle drives from i to j
x = model.addVars(n, n, vtype=GRB.BINARY, name="x")
# u[i] = visit order of customer i (for MTZ subtour elimination)
u = model.addVars(range(1, n), lb=1, ub=n - 1, vtype=GRB.CONTINUOUS, name="u")

# No self-loops
for i in range(n):
    model.addConstr(x[i, i] == 0)

# Objective: minimize total distance
model.setObjective(
    gp.quicksum(dist[i][j] * x[i, j] for i in range(n) for j in range(n)),
    GRB.MINIMIZE,
)

# Each node is left exactly once
for i in range(n):
    model.addConstr(gp.quicksum(x[i, j] for j in range(n)) == 1)

# Each node is entered exactly once
for j in range(n):
    model.addConstr(gp.quicksum(x[i, j] for i in range(n)) == 1)

# Subtour elimination (MTZ)
for i in range(1, n):
    for j in range(1, n):
        if i != j:
            model.addConstr(u[i] - u[j] + (n - 1) * x[i, j] <= n - 2)

model.optimize()
print("Solve time (s):", round(model.Runtime, 2))
print("Optimal:", model.Status == GRB.OPTIMAL)
print("Total road distance (km):", model.ObjVal)

# Extract the route starting from the depot
current = 0
route = [0]
while True:
    for j in range(n):
        if x[current, j].X > 0.5:
            route.append(j)
            current = j
            break
    if current == 0:
        break

print("Route:", " -> ".join(df.loc[k, "name"] for k in route))

# 5. Map (road geometry from OSRM)
m = folium.Map(location=[df.loc[0, "latitude"], df.loc[0, "longitude"]], zoom_start=13)

for k in range(n):
    folium.Marker(
        location=[df.loc[k, "latitude"], df.loc[k, "longitude"]],
        popup=df.loc[k, "name"],
    ).add_to(m)

route_str = ";".join(f"{df.loc[k, 'longitude']},{df.loc[k, 'latitude']}" for k in route)
url = f"https://router.project-osrm.org/route/v1/driving/{route_str}?overview=full&geometries=geojson"
r = requests.get(url, timeout=30).json()

line = r["routes"][0]["geometry"]["coordinates"]  # [lon, lat] pairs
line = [[lat, lon] for lon, lat in line]          # folium expects [lat, lon]

folium.PolyLine(locations=line, weight=4).add_to(m)
m.save("route_map.html")

# 6. Nearest-neighbor heuristic (on the road distance matrix)
unvisited = set(range(1, n))
nn_route = [0]
current = 0

while unvisited:
    nxt = min(unvisited, key=lambda j: dist[current][j])
    nn_route.append(nxt)
    unvisited.remove(nxt)
    current = nxt

nn_route.append(0)

nn_cost = sum(dist[nn_route[k]][nn_route[k + 1]] for k in range(len(nn_route) - 1))

print("Nearest-neighbor route:", " -> ".join(df.loc[k, "name"] for k in nn_route))
print("Nearest-neighbor distance (km):", round(nn_cost, 2))
print("Gurobi optimum (km):", round(model.ObjVal, 2))
print("Improvement over nearest neighbor (%):", round((nn_cost - model.ObjVal) / nn_cost * 100, 1))

# 7. Plan on straight-line distances, then measure the tour on real roads
hm = gp.Model("tsp_straight")
hm.Params.OutputFlag = 0
hx = hm.addVars(n, n, vtype=GRB.BINARY)
hu = hm.addVars(range(1, n), lb=1, ub=n - 1)

for i in range(n):
    hm.addConstr(hx[i, i] == 0)
    hm.addConstr(gp.quicksum(hx[i, j] for j in range(n)) == 1)
    hm.addConstr(gp.quicksum(hx[j, i] for j in range(n)) == 1)
for i in range(1, n):
    for j in range(1, n):
        if i != j:
            hm.addConstr(hu[i] - hu[j] + (n - 1) * hx[i, j] <= n - 2)

hm.setObjective(
    gp.quicksum(dist_hav[i][j] * hx[i, j] for i in range(n) for j in range(n)),
    GRB.MINIMIZE,
)
hm.optimize()

hav_route = [0]
cur = 0
while True:
    for j in range(n):
        if hx[cur, j].X > 0.5:
            hav_route.append(j)
            cur = j
            break
    if cur == 0:
        break

hav_road_cost = sum(dist[hav_route[k]][hav_route[k + 1]] for k in range(len(hav_route) - 1))
print("Straight-line-optimal tour, measured on roads (km):", round(hav_road_cost, 2))
print("Extra distance vs. road-optimal tour (%):", round((hav_road_cost - model.ObjVal) / model.ObjVal * 100, 1))