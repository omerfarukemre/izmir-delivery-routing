import math
import pandas as pd
import gurobipy as gp
from gurobipy import GRB
import folium
import requests

# 1. CSV'yi oku
df = pd.read_csv("data/locations.csv")
print(df)

# 2. Haversine mesafe matrisi (kuş uçuşu, km)
def haversine(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    return 2 * 6371 * math.asin(math.sqrt(a))

n = len(df)
dist = [[0.0] * n for _ in range(n)]
for i in range(n):
    for j in range(n):
        dist[i][j] = haversine(df.loc[i, "latitude"], df.loc[i, "longitude"],
                               df.loc[j, "latitude"], df.loc[j, "longitude"])
dist_hav = dist   # karşılaştırma için sakla

# 3. OSRM yol mesafesi matrisi (km), dist'i bununla değiştirir
coord_str = ";".join(f"{df.loc[k, 'longitude']},{df.loc[k, 'latitude']}" for k in range(n))
url = f"https://router.project-osrm.org/table/v1/driving/{coord_str}?annotations=distance"
resp = requests.get(url, timeout=30).json()
if resp.get("code") != "Ok":
    raise RuntimeError(f"OSRM hatası: {resp}")
dist = [[d / 1000 for d in row] for row in resp["distances"]]

print("Haversine matrisi:")
for row in dist_hav:
    print([round(d, 2) for d in row])
print("Yol mesafesi matrisi:")
for row in dist:
    print([round(d, 2) for d in row])

# 4. Gurobi modeli (artık yol mesafesiyle)
model = gp.Model("tsp")
model.Params.OutputFlag = 0

x = model.addVars(n, n, vtype=GRB.BINARY, name="x")
u = model.addVars(range(1, n), lb=1, ub=n - 1, vtype=GRB.CONTINUOUS, name="u")

for i in range(n):
    model.addConstr(x[i, i] == 0)

model.setObjective(
    gp.quicksum(dist[i][j] * x[i, j] for i in range(n) for j in range(n)),
    GRB.MINIMIZE,
)

for i in range(n):
    model.addConstr(gp.quicksum(x[i, j] for j in range(n)) == 1)
for j in range(n):
    model.addConstr(gp.quicksum(x[i, j] for i in range(n)) == 1)

for i in range(1, n):
    for j in range(1, n):
        if i != j:
            model.addConstr(u[i] - u[j] + (n - 1) * x[i, j] <= n - 2)

model.optimize()
print("Toplam yol mesafesi (km):", model.ObjVal)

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

print("Rota:", " -> ".join(df.loc[k, "name"] for k in route))

# 5. Harita (yol geometrisiyle)
m = folium.Map(location=[df.loc[0, "latitude"], df.loc[0, "longitude"]], zoom_start=13)
for k in range(n):
    folium.Marker(
        location=[df.loc[k, "latitude"], df.loc[k, "longitude"]],popup=df.loc[k, "name"],
    ).add_to(m)
route_str = ";".join(f"{df.loc[k, 'longitude']},{df.loc[k, 'latitude']}" for k in route)
url = f"https://router.project-osrm.org/route/v1/driving/{route_str}?overview=full&geometries=geojson"
r = requests.get(url, timeout=30).json()

line = r["routes"][0]["geometry"]["coordinates"]   # [boylam, enlem] çiftleri
line = [[lat, lon] for lon, lat in line]           # folium için [enlem, boylam]

folium.PolyLine(locations=line, weight=4).add_to(m)
m.save("route_map.html")