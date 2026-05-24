import numpy as np, pandas as pd, gurobipy as gp
from gurobipy import GRB, quicksum

m = gp.Model("Flight")

graph = [[0,1,100],[1,2,600],[2,0,100],[1,3,600],[2,3,200]]
depot = 0
destination = 3
stops = 2


r = [(i,j) for i,j,_ in graph]

C = {}
nodes = set()
for i, j, dist in graph:
    nodes.add(i)
    nodes.add(j)
    C[(i,j)] = dist

nodes = list(nodes)
print(nodes)
# C = {(i,j): dist for i, j, dist in graph}

#Decision Variable

x = m.addVars(r, vtype = GRB.BINARY)    #should be accordin to the data

#Objective Function

total_cost = quicksum(x[i,j]*C[(i,j)] for (i,j) in x.keys())
m.setObjective(total_cost, GRB.MINIMIZE)

# Constraints

# one outgoing and one incoming each node (will be helpful in the cycling)
"""
This is wrong thing to do here cause we do not need to visit every node, 
we visit only those node which are contribuiting in the shortest path
so this constraint is not neccessary.
flow constraint will work good here
"""

# for i in nodes:
#     if i != depot and i != destination:
#         m.addConstr(quicksum(x[i,j] for j in nodes if (i,j) in x) == 1)
#         m.addConstr(quicksum(x[j,i] for j in nodes if (j,i) in x) == 1) 

#No. of stops constraints
m.addConstr(quicksum(x[i,j] for (i,j) in x) <= stops+1)

# From depot: exactly 1 outgoing
m.addConstr(quicksum(x[i,j] for (i,j) in r if i == depot) == 1)

# To destination: exactly 1 incoming
m.addConstr(quicksum(x[i,j] for (i,j) in r if j == destination) == 1)

# Flow conservation(for connectivity)
for k in nodes:
    if k != depot and k != destination:
        m.addConstr(quicksum(x[i,k] for (i,k2) in x if k2 == k) == quicksum(x[k,i] for (k2,i) in x if k2 == k))

m.optimize()


# Extract path
path = []
cost = 0
for (i,j) in r:
    if x[i,j].X > 0.5:
        path.append((i,j))
        cost += C[(i,j)]

print("Optimal path:", path)
print("Total cost:", cost)





