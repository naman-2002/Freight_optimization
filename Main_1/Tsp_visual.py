import os
import folium
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from distance_matrix import d_mat
import pandas as pd

def visualize_tsp_route_from_best_routes(row, df_full, d_mat):
    indices = eval(row['Delivery Indices']) if isinstance(row['Delivery Indices'], str) else list(row['Delivery Indices'])

    coords = [(df_full.loc[i, "City - State Province"],
               df_full.loc[i, "Lati_Des"],
               df_full.loc[i, "Longi_Des"]) for i in indices]
    cities, lats, lons = zip(*coords)
    location_lookup = {city: (lat, lon) for city, lat, lon in coords}

    n = len(cities)
    matrix = [[d_mat[city1][city2] if city2 in d_mat[city1] else float('inf')
               for city2 in cities] for city1 in cities]

    manager = pywrapcp.RoutingIndexManager(n, 1, 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_idx, to_idx):
        return int(matrix[from_idx][to_idx] * 1000)

    transit_cb_idx = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_cb_idx)

    search_params = pywrapcp.DefaultRoutingSearchParameters()
    search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC

    solution = routing.SolveWithParameters(search_params)
    if not solution:
        print("No TSP solution found.")
        return None

    index = routing.Start(0)
    tsp_order = []
    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        tsp_order.append(node)
        index = solution.Value(routing.NextVar(index))

    tsp_cities = [cities[i] for i in tsp_order]
    m = folium.Map(location=location_lookup[tsp_cities[0]], zoom_start=6)

    for i, city in enumerate(tsp_cities):
        folium.Marker(location_lookup[city], tooltip=f"{i+1}. {city}").add_to(m)
        if i > 0:
            folium.PolyLine([location_lookup[tsp_cities[i-1]], location_lookup[city]], color='blue').add_to(m)

    return m

import os
import folium
import pandas as pd

# Load your DataFrames
best_routes_df1 = pd.read_csv("Output_Data\\best_routes_df1.csv")
final_clustered_df = pd.read_csv("Output_Data\\final_clustered_deliveries.csv")

# Ensure Output_Data directory exists
os.makedirs("Output_Data", exist_ok=True)

# Group by cluster and plot one map per cluster
for cluster_id in best_routes_df1['Cluster'].unique():
    cluster_routes = best_routes_df1[best_routes_df1['Cluster'] == cluster_id]
    # Collect all delivery indices for this cluster in TSP order
    indices = []
    for _, row in cluster_routes.iterrows():
        inds = eval(row['Delivery Indices']) if isinstance(row['Delivery Indices'], str) else list(row['Delivery Indices'])
        indices.extend(inds)
    # Remove duplicates while preserving order
    seen = set()
    indices = [x for x in indices if not (x in seen or seen.add(x))]
    if not indices:
        continue

    # Get city names and coordinates in TSP order
    coords = [(final_clustered_df.loc[i, "City - State Province"],
               final_clustered_df.loc[i, "Lati_Des"],
               final_clustered_df.loc[i, "Longi_Des"]) for i in indices]
    cities, lats, lons = zip(*coords)
    location_lookup = {city: (lat, lon) for city, lat, lon in coords}

    # Center map on first city
    m = folium.Map(location=[lats[0], lons[0]], zoom_start=6)

    # Plot markers and route edges in TSP order
    for i, city in enumerate(cities):
        folium.Marker(location_lookup[city], tooltip=f"{i+1}. {city}").add_to(m)
        if i > 0:
            folium.PolyLine([location_lookup[cities[i-1]], location_lookup[city]], color='blue').add_to(m)

    filename = f"Output_Data/cluster_map_{cluster_id}.html"
    m.save(filename)
    print(f"Saved: {filename}")