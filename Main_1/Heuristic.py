# # Delivery Optimization Algorithm (Greedy TL Refinement with Enhanced Combination Strategy)

# This refined code enhances the greedy-based TL formation heuristic. Within each 7-day window, high-weight orders are considered, and all valid combinations (up to 4 stops) approaching 45,000 lbs are evaluated. Additional logic ensures leftover initial-date orders are checked and potentially recombined if their collective weight justifies TL instead of LTL. Now, combinations are further filtered based on a 250 km maximum pairwise distance constraint among drop cities using a precomputed distance matrix `d_mat`, evaluated via TSP.

import pandas as pd
import numpy as np
from itertools import combinations
from datetime import timedelta
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from distance_matrix import d_mat

# Constants
TL_MIN = 18000  # lbs
TL_TARGET = 35000  # lbs
TL_MAX = 45000  # lbs
MAX_STOPS = 4
WINDOW_SIZE = 5
MAX_DISTANCE_KM = 250  # km

final_clustered_df = pd.read_csv("Output_Data\\final_clustered_deliveries.csv")
final_clustered_df['Request.dlv.dt'] = pd.to_datetime(final_clustered_df['Request.dlv.dt'])

# Function to solve TSP and check max distance between drop cities

def is_tsp_feasible(combo):
    cities = [final_clustered_df.loc[idx, "City - State Province"] for idx in combo]
    n = len(cities)
    if n <= 1:
        return True

    city_indices = {city: i for i, city in enumerate(cities)}
    dist_matrix = [[0]*n for _ in range(n)]
    for i, city1 in enumerate(cities):
        for j, city2 in enumerate(cities):
            if i != j:
                dist_matrix[i][j] = d_mat.get(city1, {}).get(city2, float('inf'))

    manager = pywrapcp.RoutingIndexManager(n, 1, 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return int(dist_matrix[from_node][to_node] * 1000)

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC

    solution = routing.SolveWithParameters(search_parameters)
    if not solution:
        return False

    index = routing.Start(0)
    while not routing.IsEnd(index):
        prev_index = index
        index = solution.Value(routing.NextVar(index))
        from_node = manager.IndexToNode(prev_index)
        to_node = manager.IndexToNode(index)
        dist_km = dist_matrix[from_node][to_node]
        if dist_km > MAX_DISTANCE_KM:
            return False

    return True

used_indices = set()
best_routes = []
final_clustered_df = final_clustered_df.sort_values("Request.dlv.dt")

for cluster_id in final_clustered_df['Destination_Cluster_Pickup'].unique():
    cluster_df = final_clustered_df[final_clustered_df['Destination_Cluster_Pickup'] == cluster_id].copy()
    valid_dates = cluster_df['Request.dlv.dt'].dropna()
    if valid_dates.empty:
        continue

    current_date = valid_dates.min()
    latest_date = valid_dates.max()

    while current_date <= latest_date and not cluster_df[~cluster_df.index.isin(used_indices)].empty:
        window_end = current_date + timedelta(days=WINDOW_SIZE - 1)
        window_df = cluster_df[(cluster_df['Request.dlv.dt'] >= current_date) &
                               (cluster_df['Request.dlv.dt'] <= window_end)]

        # if the current date having no deliveries, move to the next date
        if window_df.empty:
            current_date += timedelta(days=1)
            continue

        top_orders = window_df.loc[~window_df.index.isin(used_indices)]
        top_orders = top_orders.sort_values(by='Weight_Updated (Lb)', ascending=False).head(6)
        valid_combos = []

        for r in range(1, min(MAX_STOPS + 1, len(top_orders)) + 1):
            for combo in combinations(top_orders.index, r):
                total_weight = final_clustered_df.loc[list(combo), 'Weight_Updated (Lb)'].sum()
                if len(combo) <= MAX_STOPS and total_weight <= TL_MAX and is_tsp_feasible(combo):
                    shipment_type = 'TL' if total_weight >= TL_MIN else 'LTL'
                    valid_combos.append((combo, total_weight, shipment_type))

        while valid_combos:
            best_combo, best_weight, shipment_type = sorted(valid_combos, key=lambda x: -x[1])[0]
            used_indices.update(best_combo)
            best_routes.append({
                'Cluster': cluster_id,
                'Start Date': current_date,
                'End Date': window_end,
                'Delivery Indices': best_combo,
                'Shipment Type': shipment_type,
                'Total Weight': best_weight
            })

            window_df = window_df[~window_df.index.isin(used_indices)]
            top_orders = window_df.sort_values(by='Weight_Updated (Lb)', ascending=False).head(6)
            valid_combos = []
            for r in range(1, min(MAX_STOPS + 1, len(top_orders)) + 1):
                for combo in combinations(top_orders.index, r):
                    total_weight = final_clustered_df.loc[list(combo), 'Weight_Updated (Lb)'].sum()
                    if len(combo) <= MAX_STOPS and total_weight <= TL_MAX and is_tsp_feasible(combo):
                        shipment_type = 'TL' if total_weight >= TL_MIN else 'LTL'
                        valid_combos.append((combo, total_weight, shipment_type))

        initial_date_indices = window_df[(window_df['Request.dlv.dt'] == current_date) &
                                         (~window_df.index.isin(used_indices))].index

        initial_total_weight = final_clustered_df.loc[initial_date_indices, 'Weight_Updated (Lb)'].sum()
        if not initial_date_indices.empty:
            if initial_total_weight <= TL_MIN:
                for idx in initial_date_indices:
                    weight = final_clustered_df.loc[idx, 'Weight_Updated (Lb)']
                    used_indices.add(idx)
                    best_routes.append({
                        'Cluster': cluster_id,
                        'Start Date': current_date,
                        'End Date': window_end,
                        'Delivery Indices': (idx,),
                        'Shipment Type': 'LTL',
                        'Total Weight': weight
                    })
            else:
                remaining_indices = window_df[~window_df.index.isin(used_indices)].sort_values(by='Weight_Updated (Lb)', ascending=False).index
                combined_indices = list(initial_date_indices)
                leftover_combination = list(initial_date_indices)
                for idx in remaining_indices:
                    if idx not in combined_indices:
                        combined_indices.append(idx)
                        total_weight = final_clustered_df.loc[combined_indices, 'Weight_Updated (Lb)'].sum()
                        if TL_TARGET <= total_weight <= TL_MAX and len(combined_indices) <= MAX_STOPS and is_tsp_feasible(combined_indices):
                            used_indices.update(combined_indices)
                            best_routes.append({
                                'Cluster': cluster_id,
                                'Start Date': current_date,
                                'End Date': window_end,
                                'Delivery Indices': tuple(combined_indices),
                                'Shipment Type': 'TL',
                                'Total Weight': total_weight
                            })
                            break
                        leftover_combination = combined_indices.copy()

                final_weight = final_clustered_df.loc[leftover_combination, 'Weight_Updated (Lb)'].sum()
                if leftover_combination and TL_MIN <= final_weight < TL_TARGET and len(leftover_combination) <= MAX_STOPS and is_tsp_feasible(leftover_combination):
                    used_indices.update(leftover_combination)
                    best_routes.append({
                        'Cluster': cluster_id,
                        'Start Date': current_date,
                        'End Date': window_end,
                        'Delivery Indices': tuple(leftover_combination),
                        'Shipment Type': 'TL',
                        'Total Weight': final_weight
                    })

        current_date += timedelta(days=1)

# Step 3: Final Result
best_routes_df1 = pd.DataFrame(best_routes)
# print(best_routes_df1)


# prompt: Now can i get the routes of the above shipments(best conditions)

import pandas as pd
import numpy as np
from itertools import permutations
from Function_H import calculate_route_distance, find_best_tsp_route

# def calculate_route_distance(indices, distance_matrix, df):
#     """Calculates the total distance of a route given a sequence of indices."""
#     if len(indices) < 2:
#         return 0.0  # No distance for a single point or empty route

#     total_dist = 0.0
#     # Start from the pickup location for the first stop
#     pickup_city = df.loc[indices[0], "FPCity-State Province"]

#     # Check if pickup location is in the distance matrix (origin)
#     if pickup_city not in distance_matrix:
#          # Handle cases where pickup location is not in the distance matrix
#          # This could happen if df_l didn't contain the FP location.
#          # You might want to raise an error, skip, or handle this case appropriately.
#          print(f"Warning: Pickup location '{pickup_city}' not found in distance matrix.")
#          return np.inf # Return infinity to indicate an invalid route

#     current_location = pickup_city

#     for i in range(len(indices)):
#         dest_city = df.loc[indices[i], "City - State Province"]

#         # Check if the destination city is in the distance matrix as a destination from the current location
#         if current_location in distance_matrix and dest_city in distance_matrix[current_location]:
#              dist = distance_matrix[current_location][dest_city]
#              total_dist += dist
#              current_location = dest_city # Move to the next delivery location
#         else:
#              # Handle cases where destination location is not in the distance matrix from the current location
#              print(f"Warning: Distance between '{current_location}' and '{dest_city}' not found in distance matrix.")
#              return np.inf # Indicate an invalid route

#     return total_dist


# def find_best_tsp_route(delivery_indices, distance_matrix, df):
#     """Finds the best route (shortest distance) for a given set of delivery indices using permutations."""
#     if len(delivery_indices) > MAX_STOPS:
#         # This should ideally not happen due to the `MAX_STOPS` check earlier, but as a safeguard:
#         print(f"Warning: Too many stops ({len(delivery_indices)}) for TSP, exceeding MAX_STOPS ({MAX_STOPS}).")
#         return None, np.inf # Indicate an invalid scenario

#     if len(delivery_indices) <= 1:
#         return delivery_indices, 0.0 # Single stop or no stops have no route distance

#     min_distance = np.inf
#     best_route = None

#     # The starting point is the pickup location, which is the same for all deliveries in a combo
#     # The delivery locations are the stops after the pickup.
#     # We need to find the optimal sequence of delivery locations.

#     # Generate all permutations of the delivery indices
#     for perm in permutations(delivery_indices):
#         current_route_indices = list(perm)
#         # Calculate the distance of this route: Pickup -> Delivery1 -> Delivery2 -> ...
#         dist = calculate_route_distance(current_route_indices, distance_matrix, df)

#         if dist < min_distance:
#             min_distance = dist
#             best_route = current_route_indices

#     return best_route, min_distance


# Assuming df_final, d_mat (distance matrix dictionary), TL_MIN, TL_MAX, MAX_STOPS,
# WINDOW_SIZE are defined in the preceding code.
# Assuming final_clustered_df is the result of your previous clustering step.

# Add a column to store the calculated route distance
best_routes_df1['Route Distance (miles)'] = None
best_routes_df1['Optimal Route Indices'] = None


# Iterate through the generated routes in best_routes_df1
for index, row in best_routes_df1.iterrows():
    delivery_indices = list(row['Delivery Indices'])
    shipment_type = row['Shipment Type']

    # Only calculate TSP route for TL shipments with more than one delivery stop
    if shipment_type == 'TL' and len(delivery_indices) > 1:
        # Find the optimal permutation of delivery indices for this TL route
        # The starting point for TSP calculation should implicitly be the pickup location
        # We need to calculate distance from pickup to first stop, then between stops
        # find_best_tsp_route is modified to handle this

        optimal_route, route_distance = find_best_tsp_route(delivery_indices, d_mat, final_clustered_df)

        best_routes_df1.loc[index, 'Optimal Route Indices'] = str(optimal_route) # Store as string
        best_routes_df1.loc[index, 'Route Distance (miles)'] = route_distance
    elif shipment_type == 'LTL' or len(delivery_indices) <= 1:
         # For LTL or single-stop TL, the route is just Pickup -> Destination
         # The distance is simply the distance from pickup to the single destination
         if len(delivery_indices) == 1:
             idx = delivery_indices[0]
             pickup_city = final_clustered_df.loc[idx, "FPCity-State Province"]
             dest_city = final_clustered_df.loc[idx, "City - State Province"]
             if pickup_city in d_mat and dest_city in d_mat[pickup_city]:
                  distance = d_mat[pickup_city][dest_city]
                  best_routes_df1.loc[index, 'Optimal Route Indices'] = str(delivery_indices)
                  best_routes_df1.loc[index, 'Route Distance (miles)'] = distance
             else:
                  print(f"Warning: Distance for single stop route from '{pickup_city}' to '{dest_city}' not found.")
                  best_routes_df1.loc[index, 'Route Distance (miles)'] = np.nan # Indicate missing distance
         else: # Should not happen with the current logic but handle empty case
              best_routes_df1.loc[index, 'Route Distance (miles)'] = 0.0 # No distance for no stops


print("\nBest Routes DataFrame with Route Distances:")
print(best_routes_df1.head())

# Now you have the `best_routes_df1` DataFrame with the 'Route Distance (miles)' and
# 'Optimal Route Indices' columns calculated for the identified TL routes.
# You can use this information to calculate the cost for each route based on your defined cost model.

# Example of calculating cost (assuming a cost per mile for TL and per pound for LTL)
COST_PER_MILE_TL = 2.5 # Example cost per mile for TL
COST_PER_POUND_LTL = 0.1 # Example cost per pound for LTL

best_routes_df1['Estimated Cost'] = best_routes_df1.apply(
    lambda row: (row['Route Distance (miles)'] * COST_PER_MILE_TL) if row['Shipment Type'] == 'TL'
                else (row['Total Weight'] * COST_PER_POUND_LTL), axis=1
)

print("\nBest Routes DataFrame with Estimated Costs:")
print(best_routes_df1.head())

# To get the actual route cities for a TL shipment:
def get_route_cities(optimal_indices_str, df):
    """Retrieves the City - State Province names for a list of indices."""
    try:
        # Convert the string representation of the list back to a list of indices
        optimal_indices = eval(optimal_indices_str)
        cities = [df.loc[idx, "City - State Province"] for idx in optimal_indices]
        # Add the pickup city at the beginning
        if optimal_indices: # Ensure the list is not empty
            pickup_city = df.loc[optimal_indices[0], "FPCity-State Province"]
            cities.insert(0, pickup_city)
        return " -> ".join(cities)
    except Exception as e:
        print(f"Error getting route cities for indices '{optimal_indices_str}': {e}")
        return "Error"

best_routes_df1['Route (Cities)'] = best_routes_df1.apply(
    lambda row: get_route_cities(row['Optimal Route Indices'], final_clustered_df) if row['Shipment Type'] == 'TL'
                else f"{final_clustered_df.loc[row['Delivery Indices'][0], 'FPCity-State Province']} -> {final_clustered_df.loc[row['Delivery Indices'][0], 'City - State Province']}",
    axis=1
)

print("\nBest Routes DataFrame with Route Cities:")
print(best_routes_df1[['Cluster', 'Start Date', 'End Date', 'Shipment Type', 'Total Weight', 'Route Distance (miles)', 'Estimated Cost', 'Route (Cities)']].head())

# You can save this dataframe for further analysis or visualization
# best_routes_df1.to_csv('optimal_shipment_routes.csv', index=False)
# print("\nOptimal shipment routes saved to 'optimal_shipment_routes.csv'")
best_routes_df1.to_csv("Output_Data/best_routes_df1.csv", index=False)
print("\nBest routes DataFrame saved to 'Output_Data/best_routes_df1.csv'")