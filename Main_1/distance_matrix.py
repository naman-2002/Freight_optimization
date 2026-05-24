
import pandas as pd
import numpy as np
import seaborn as sns

df_l = pd.read_excel("Input_Data\\Loc 3.xlsx")

def haversine(lonlat1, lonlat2):
    """
    Calculate the great circle distance between two points
    on the earth (specified in decimal degrees)
    """
    lat1, lon1 = lonlat1
    lat2, lon2 = lonlat2
    lon1, lat1, lon2, lat2 = map(radians, [lon1, lat1, lon2, lat2])

    dlon = lon2 - lon1
    dlat = lat2 - lat1
    a = sin(dlat/2)**2 + cos(lat1) * cos(lat2) * sin(dlon/2)**2
    c = 2 * asin(sqrt(a))
    r = 3963.1906          # 6371
    return c * r

loc=df_l[["Country","City - State Province","Latitude","Longitude"]].copy()
loc.drop_duplicates(inplace=True,subset=["City - State Province"])
loc.reset_index(drop=True,inplace=True)


from math import radians, cos, sin, asin, sqrt
from scipy.spatial.distance import pdist, squareform
import matplotlib.pyplot as plt

from scipy.spatial.distance import pdist, squareform
distance_matrix = squareform(pdist(loc[["Latitude","Longitude"]], (lambda u,v: haversine(u,v))))

# Distance Matrix is made
dm = pd.DataFrame(distance_matrix,index=loc["City - State Province"].values,columns=loc["City - State Province"].values)
dm.shape
d_mat = dm.to_dict()

