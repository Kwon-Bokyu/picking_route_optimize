import networkx as nx
import pandas as pd
import matplotlib.pyplot as plt
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from mpl_toolkits.mplot3d import Axes3D

def build_warehouse_graph_compact(rack_rows=12, rack_cols=4, levels=3):
    G = nx.Graph()
    for x in range(rack_cols):
        for y in range(rack_rows):
            aisle = (x, y, 0, 'aisle')
            G.add_node(aisle)
            for z in range(levels):
                shelf = (x, y, z, 'shelf')
                G.add_node(shelf)
                G.add_edge(shelf, aisle, weight=1 + abs(z))
    for x in range(rack_cols):
        for y in range(rack_rows):
            a = (x, y, 0, 'aisle')
            if x < rack_cols - 1:
                G.add_edge(a, (x + 1, y, 0, 'aisle'), weight=1)
            if y < rack_rows - 1:
                G.add_edge(a, (x, y + 1, 0, 'aisle'), weight=1)
    return G

def compute_path_costs(graph, node_list):
    n = len(node_list)
    dist_matrix = [[0]*n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i != j:
                try:
                    dist_matrix[i][j] = nx.dijkstra_path_length(graph, node_list[i], node_list[j], weight='weight')
                except nx.NetworkXNoPath:
                    dist_matrix[i][j] = float('inf')
    return dist_matrix

def solve_tsp(dist_matrix):
    manager = pywrapcp.RoutingIndexManager(len(dist_matrix), 1, 0)
    routing = pywrapcp.RoutingModel(manager)
    def callback(from_idx, to_idx):
        return int(dist_matrix[manager.IndexToNode(from_idx)][manager.IndexToNode(to_idx)] * 1000)
    transit_callback_index = routing.RegisterTransitCallback(callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    params.time_limit.seconds = 3
    solution = routing.SolveWithParameters(params)
    idx = routing.Start(0)
    plan = []
    while not routing.IsEnd(idx):
        plan.append(manager.IndexToNode(idx))
        idx = solution.Value(routing.NextVar(idx))
    plan.append(manager.IndexToNode(idx))
    return plan

def visualize_3d_path(path):
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    xs = [p[0] for p in path]
    ys = [p[1] for p in path]
    zs = [p[2] for p in path]
    ax.plot(xs, ys, zs, marker='o')
    for i, p in enumerate(path):
        ax.text(p[0], p[1], p[2], str(i+1), fontsize=10)
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    plt.title("3D TSP 최적 경로")
    plt.tight_layout()
    plt.show()

def main():
    graph = build_warehouse_graph_compact()
    picking_nodes = [
        (0, 0, 0, 'shelf'),
        (0, 3, 0, 'shelf'),
        (0, 10, 0, 'shelf'),
        (1, 3, 0, 'shelf')
    ]

    dist_matrix = compute_path_costs(graph, picking_nodes)
    order = solve_tsp(dist_matrix)
    ordered_nodes = [picking_nodes[i] for i in order]

    # 전체 경로 및 거리 계산
    full_path = []
    segment_distances = []
    segment_details = []
    for i in range(len(ordered_nodes) - 1):
        a, b = ordered_nodes[i], ordered_nodes[i + 1]
        try:
            path = nx.dijkstra_path(graph, a, b, weight='weight')
            full_path.extend(path)
            segment_details.append(path)
            segment_distances.append(nx.dijkstra_path_length(graph, a, b, weight='weight'))
        except:
            segment_details.append([])
            segment_distances.append(float('inf'))

    # 엑셀 저장
    df = pd.DataFrame([{
        "순번": i+1,
        "X": node[0],
        "Y": node[1],
        "Z": node[2],
        "Type": node[3],
        "세그먼트거리": segment_distances[i] if i < len(segment_distances) else 0,
        "경로": str(segment_details[i]) if i < len(segment_details) else ""
    } for i, node in enumerate(ordered_nodes)])
    df.to_excel("tsp_3d_path_segments.xlsx", index=False)
    print("🟢 Excel 저장 완료: tsp_3d_path_segments.xlsx")

    # 시각화
    visualize_3d_path(ordered_nodes)

if __name__ == "__main__":
    main()
