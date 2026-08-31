"""
Generate a road graph CSV from GPS ground truth.

Takes the GPS lat/lon points from an IO-VNBD sequence, converts them to ENU,
downsamples to create road "nodes" every ~50 meters, and writes a CSV
that CsvGraph.kt can load.

Output CSV format: from_id,from_east,from_north,to_id,to_east,to_north
"""

import os
import sys
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, gps_to_enu


def generate_road_graph(input_csv: str, output_csv: str, spacing_meters: float = 50.0):
    """Generate a simplified road graph from GPS ground truth.
    
    Args:
        input_csv: Path to the raw IO-VNBD CSV file.
        output_csv: Path to write the road graph CSV.
        spacing_meters: Minimum distance between consecutive graph nodes.
    """
    data = load_sequence(input_csv, verbose=True)
    if data is None:
        print("ERROR: Could not load sequence.")
        return False

    lat = data['gps_lat']
    lon = data['gps_lon']
    valid = ~np.isnan(lat)

    if not np.any(valid):
        print("ERROR: No valid GPS data.")
        return False

    lat_valid = lat[valid]
    lon_valid = lon[valid]

    ref_lat, ref_lon = lat_valid[0], lon_valid[0]
    east, north = gps_to_enu(lat_valid, lon_valid, ref_lat, ref_lon)

    # Downsample: keep points at least `spacing_meters` apart
    nodes = [(0, east[0], north[0])]  # (id, east, north)
    node_id = 0

    for i in range(1, len(east)):
        last_e, last_n = nodes[-1][1], nodes[-1][2]
        de = east[i] - last_e
        dn = north[i] - last_n
        dist = np.sqrt(de * de + dn * dn)

        if dist >= spacing_meters:
            node_id += 1
            nodes.append((node_id, east[i], north[i]))

    # Always include the last point
    if nodes[-1][0] != node_id or len(nodes) < 2:
        node_id += 1
        nodes.append((node_id, east[-1], north[-1]))

    print(f"Generated road graph: {len(nodes)} nodes, {len(nodes) - 1} edges (spacing ~{spacing_meters}m)")

    # Write CSV
    os.makedirs(os.path.dirname(output_csv), exist_ok=True)
    with open(output_csv, 'w') as f:
        f.write("from_id,from_east,from_north,to_id,to_east,to_north\n")
        for i in range(len(nodes) - 1):
            f0 = nodes[i]
            f1 = nodes[i + 1]
            f.write(f"{f0[0]},{f0[1]:.3f},{f0[2]:.3f},{f1[0]},{f1[1]:.3f},{f1[2]:.3f}\n")

    print(f"Wrote road graph to {output_csv}")
    return True


if __name__ == '__main__':
    if len(sys.argv) < 3:
        print("Usage: python generate_road_graph.py <input_csv> <output_csv> [spacing_m]")
        sys.exit(1)

    spacing = float(sys.argv[3]) if len(sys.argv) > 3 else 50.0
    generate_road_graph(sys.argv[1], sys.argv[2], spacing)
