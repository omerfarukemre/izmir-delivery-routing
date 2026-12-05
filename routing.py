import math
import pandas as pd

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

print(haversine(38.434018, 27.244368, 38.441634, 27.231446))