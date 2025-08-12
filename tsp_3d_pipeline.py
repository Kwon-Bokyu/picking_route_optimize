
import networkx as nx
import matplotlib.pyplot as plt
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import pandas as pd
import matplotlib.font_manager as fm
from mpl_toolkits.mplot3d import Axes3D

# 한글 폰트 설정 (Windows 전용)
plt.rcParams['font.family'] = 'Malgun Gothic'  # 또는 'NanumGothic', 'AppleGothic' (Mac)
plt.rcParams['axes.unicode_minus'] = False     # 음수 부호가 깨지는 문제 방지

# 1. 그래프 생성 함수
def build_warehouse_graph_compact(rack_rows=12, rack_cols=4, levels=3):
    G = nx.Graph()
    shelf_nodes = []
    aisle_nodes = []

    for x in range(rack_cols):
        for y in range(rack_rows):
            aisle = (x, y, 0, 'aisle')
            G.add_node(aisle)
            aisle_nodes.append(aisle)

            for z in range(levels):
                shelf = (x, y, z, 'shelf')
                G.add_node(shelf)
                shelf_nodes.append(shelf)
                G.add_edge(shelf, aisle, weight=1 + abs(z - 0))

    for x in range(rack_cols):
        for y in range(rack_rows):
            a = (x, y, 0, 'aisle')
            if x < rack_cols - 1:
                b = (x + 1, y, 0, 'aisle')
                G.add_edge(a, b, weight=1)
            if y < rack_rows - 1:
                c = (x, y + 1, 0, 'aisle')
                G.add_edge(a, c, weight=1)

    return G, shelf_nodes, aisle_nodes

# 2. 거리 계산 함수
def compute_path_costs(graph, node_list):
    n = len(node_list)
    dist_matrix = [[0]*n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i != j:
                try:
                    length = nx.dijkstra_path_length(graph, node_list[i], node_list[j], weight='weight')
                except nx.NetworkXNoPath:
                    length = float('inf')
                dist_matrix[i][j] = length
    return dist_matrix

# 3. OR-Tools TSP 최적화
def solve_tsp(dist_matrix):
    manager = pywrapcp.RoutingIndexManager(len(dist_matrix), 1, 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        return int(dist_matrix[manager.IndexToNode(from_index)][manager.IndexToNode(to_index)] * 1000)

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    search_params = pywrapcp.DefaultRoutingSearchParameters()
    search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    search_params.time_limit.seconds = 3

    solution = routing.SolveWithParameters(search_params)
    index = routing.Start(0)
    plan = []
    while not routing.IsEnd(index):
        plan.append(manager.IndexToNode(index))
        index = solution.Value(routing.NextVar(index))
    plan.append(manager.IndexToNode(index))
    return plan

# 경로 별 거리 계산
def compute_ordered_path_lengths(graph, ordered_nodes):
    distances = []
    for i in range(len(ordered_nodes) - 1):
        a = ordered_nodes[i]
        b = ordered_nodes[i + 1]
        try:
            path_len = nx.dijkstra_path_length(graph, a, b, weight='weight')
        except nx.NetworkXNoPath:
            path_len = float('inf')
        distances.append(path_len)
    distances.append(0)
    return distances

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

# 4. 실행 파이프라인
def main():
    graph, shelves, aisles = build_warehouse_graph_compact()
    picking_nodes = [
        (0, 0, 0, 'shelf'),
        (0, 3, 0, 'shelf'),
        (0, 10, 0, 'shelf'),
        (1, 3, 0, 'shelf')
    ]
    dist_matrix = compute_path_costs(graph, picking_nodes)
    tsp_order = solve_tsp(dist_matrix)
    ordered_nodes = [picking_nodes[i] for i in tsp_order]
    ordered_distances = compute_ordered_path_lengths(graph, ordered_nodes)
    df = pd.DataFrame([{
        "순번": i+1,
        "X": node[0],
        "Y": node[1],
        "Z": node[2],
        "Type": node[3],
        "이전경로거리": ordered_distances[i]
    } for i, node in enumerate(ordered_nodes)])
    df.to_excel("tsp_3d_path.xlsx", index=False)
    print("tsp_3d_path.xlsx 파일로 저장되었습니다.")

    # 시각화
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection='3d')
    xs = [n[0] for n in ordered_nodes]
    ys = [n[1] for n in ordered_nodes]
    zs = [n[2] for n in ordered_nodes]
    ax.plot(xs, ys, zs, marker='o', color='blue', linewidth=2)
    for i, (x, y, z) in enumerate(zip(xs, ys, zs)):
        ax.text(x, y, z + 0.1, str(i+1), fontsize=10, ha='center', va='bottom')

    ax.set_xlabel('X (열)')
    ax.set_ylabel('Y (행)')
    ax.set_zlabel('Z (층)')
    ax.set_title("3D 피킹 경로 시각화")
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
