import numpy as np
from itertools import permutations

MAX_STOPS = 4  # Maximum number of stops allowed in the TSP route

def find_best_tsp_route(delivery_indices, distance_matrix, df):
    """Finds the best route (shortest distance) for a given set of delivery indices using permutations."""
    if len(delivery_indices) > MAX_STOPS:
        # This should ideally not happen due to the `MAX_STOPS` check earlier, but as a safeguard:
        print(f"Warning: Too many stops ({len(delivery_indices)}) for TSP, exceeding MAX_STOPS ({MAX_STOPS}).")
        return None, np.inf # Indicate an invalid scenario

    if len(delivery_indices) <= 1:
        return delivery_indices, 0.0 # Single stop or no stops have no route distance

    min_distance = np.inf
    best_route = None

    # Generate all permutations of the delivery indices
    for perm in permutations(delivery_indices):
        current_route_indices = list(perm)
        # Calculate the distance of this route: Pickup -> Delivery1 -> Delivery2 -> ...
        dist = calculate_route_distance(current_route_indices, distance_matrix, df)

        if dist < min_distance:
            min_distance = dist
            best_route = current_route_indices

    return best_route, min_distance


def calculate_route_distance(indices, distance_matrix, df):
    """Calculates the total distance of a route given a sequence of indices."""
    if len(indices) < 2:
        return 0.0  # No distance for a single point or empty route

    total_dist = 0.0
    # Start from the pickup location for the first stop
    pickup_city = df.loc[indices[0], "FPCity-State Province"]

    # Check if pickup location is in the distance matrix (origin)
    if pickup_city not in distance_matrix:
         # Handle cases where pickup location is not in the distance matrix
         # This could happen if df_l didn't contain the FP location.
         # You might want to raise an error, skip, or handle this case appropriately.
         print(f"Warning: Pickup location '{pickup_city}' not found in distance matrix.")
         return np.inf # Return infinity to indicate an invalid route

    current_location = pickup_city

    for i in range(len(indices)):
        dest_city = df.loc[indices[i], "City - State Province"]

        # Check if the destination city is in the distance matrix as a destination from the current location
        if current_location in distance_matrix and dest_city in distance_matrix[current_location]:
             dist = distance_matrix[current_location][dest_city]
             total_dist += dist
             current_location = dest_city # Move to the next delivery location
        else:
             # Handle cases where destination location is not in the distance matrix from the current location
             print(f"Warning: Distance between '{current_location}' and '{dest_city}' not found in distance matrix.")
             return np.inf # Indicate an invalid route

    return total_dist