import math
import pandas as pd
import gurobipy as gp          
from gurobipy import GRB

# 1. CSV'yi oku
df = pd.read_csv("data/locations.csv")
print(df)

# 2. Haversine fonksiyonu (sonuç km)
def haversine(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    return 2 * 6371 * math.asin(math.sqrt(a))
  

# 3. Mesafe matrisi
n = len(df)
dist = [[0.0] * n for _ in range(n)]
for i in range(n):
    for j in range(n):
        dist[i][j] = haversine(df.loc[i, "latitude"], df.loc[i, "longitude"], df.loc[j, "latitude"], df.loc[j, "longitude"])

# 4. Yazdır
for row in dist:
    print([round(d, 2) for d in row])

model = gp.Model("tsp")

# Karar değişkenleri
x = model.addVars(n, n, vtype=GRB.BINARY, name="x")
u = model.addVars(range(1, n), lb=1, ub=n - 1, vtype=GRB.CONTINUOUS, name="u")

# Bir nokta kendine gitmesin
for i in range(n):
    model.addConstr(x[i, i] == 0)

# Amaç: toplam mesafe
model.setObjective(
    gp.quicksum(dist[i][j] * x[i, j] for i in range(n) for j in range(n)),
    GRB.MINIMIZE,
)

# Kısıt 1: her noktadan bir kez çık
for i in range(n):
    model.addConstr(gp.quicksum(x[i, j] for j in range(n)) == 1) 

# Kısıt 2: her noktaya bir kez gir
for j in range(n):
    model.addConstr(gp.quicksum(x[i, j] for i in range(n)) == 1)

# Kısıt 3: alt tur eleme (MTZ)
for i in range(1, n):
    for j in range(1, n):
        if i != j:
            model.addConstr(u[i] - u[j] + (n - 1) * x[i, j] <= n - 2)

model.optimize()
print("Toplam mesafe (km):", model.ObjVal)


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

print([df.loc[k, "name"] for k in route])