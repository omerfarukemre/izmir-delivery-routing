# izmir-delivery-routing

Optimal delivery routing for a distribution depot in Bornova, İzmir.
A Traveling Salesman Problem (TSP) solved to optimality with Gurobi on real road distances.

![Optimal route](images/route_map.png)

## Problem

One vehicle leaves the depot, visits 15 customers exactly once, and returns to the depot.
The goal is to minimize the total driving distance.

## Data

- 1 depot and 15 customers with real İzmir coordinates (`data/locations.csv`).
  Customer names are generic placeholders. The `demand` column is not used yet.
- Road distances between all 16 points come from the OSRM routing API (driving distance).
  These distances are directional: A→B can differ from B→A because of one-way roads
  and access ramps.

## Method

- Mixed-integer program (MIP) in Python with Gurobi.
- Decision variable `x[i, j]` is 1 if the vehicle drives directly from i to j.
- Objective: minimize the total distance of the chosen arcs.
- Constraints: every node is left exactly once and entered exactly once.
- Subtour elimination (Miller-Tucker-Zemlin): each customer gets an order variable `u[i]`.
  If the vehicle drives from i to j, then `u[j]` must come after `u[i]`. A closed loop that
  skips the depot cannot satisfy this, so the solution must be a single tour.
- Baseline: nearest-neighbor heuristic on the same road distance matrix.

## Results

| Method | Distance (km) |
|---|---|
| Nearest-neighbor heuristic | 98.19 |
| Gurobi (optimal) | 81.54 |

The optimal route is 17% shorter than the heuristic route (the heuristic is about 20% longer).
Gurobi proved optimality in about 0.5 seconds.

The heuristic always moves to the closest unvisited customer. It visits the customers around
the depot first, then sweeps the western customers and ends at Customer_9, which forces a
23.5 km trip back to the depot. The optimal tour plans the whole route at once and ends at
Customer_3, only 3.4 km from the depot.

## Findings

- **Straight-line distance is misleading.** Customer_2 and Customer_4 are 1.05 km apart as
  the crow flies, but 7.29 km apart by road (Customer_2 → Customer_4).
- **Road distances are asymmetric.** Depot → Customer_4 is 8.67 km, Customer_4 → Depot is
  4.7 km. I checked the 4.7 km direction against Google Maps.
- **Planning on straight-line distances costs extra.** The tour that is optimal for
  straight-line distances is 10.1% longer when driven on real roads
  (89.75 km vs. 81.54 km).

## How to run

```
pip install gurobipy pandas folium requests
python routing.py
```

The script prints the distance matrices, the optimal route and the comparisons, and writes
`route_map.html`. To see the map tiles, serve the folder locally
(`python -m http.server 8000`) and open `http://localhost:8000/route_map.html`.

## Limitations and next steps

- Single vehicle, no capacities or time windows.
- Uses the free OSRM demo server, which is fine for small experiments only.
- The 15 customers are a hand-picked sample, so the 17% and 10% figures apply to this
  instance, not in general.
- Next: capacitated multi-vehicle routing (CVRP).