import math
import networkx as nx
import pandas as pd
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 1. 피킹 좌표 정의
locations = [
    (0, 0, 0),     # 출발점
    (0, 3, 0),     # 가까운 수직 랙
    (0, 2400, 0),  # 아주 먼 랙
    (1, 3, 0)      # 바로 옆 랙
]

# 지게차 이동 계산
def forklift_cost(a, b, w_z=2.0):
    dx, dy, dz = a[0]-b[0], a[1]-b[1], a[2]-b[2]
    return math.sqrt(dx**2 + dy**2) + w_z * abs(dz)

# 2. 그래프 생성
G = nx.Graph()
for loc in locations:
    G.add_node(loc)


# 엣지 연결 (단순 연결, 통로 기준)
for i in range(len(locations)):
    for j in range(i + 1, len(locations)):
        a, b = locations[i], locations[j]
        cost = forklift_cost(a, b)
        G.add_edge(a, b, weight=cost)

# 3. 거리 행렬 (Dijkstra)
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

dist_matrix = compute_path_costs(G, locations)

# 4. OR-Tools TSP 실행
manager = pywrapcp.RoutingIndexManager(len(dist_matrix), 1, 0)  # 1대의 지게차 / 각 노드(피킹 지점)와 내부 인덱스를 매핑 / 출발점 인덱스 = 0
routing = pywrapcp.RoutingModel(manager) # 모델 생성(실제 경로 최적화 모델)

def distance_callback(from_index, to_index):
    return int(dist_matrix[manager.IndexToNode(from_index)][manager.IndexToNode(to_index)] * 1000)

transit_callback_index = routing.RegisterTransitCallback(distance_callback)
routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

search_params = pywrapcp.DefaultRoutingSearchParameters()
search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
search_params.time_limit.seconds = 5

solution = routing.SolveWithParameters(search_params) # 최적화 모델 실행

# 5. 방문 순서 추출
plan = []
if solution:
    index = routing.Start(0)
    while not routing.IsEnd(index):
        plan.append(manager.IndexToNode(index))
        index = solution.Value(routing.NextVar(index))

# 방문 순서 좌표 출력
visit_order = [locations[i] for i in plan]
print("최적 방문 순서:")
for loc in visit_order:
    print(loc)


# 위치 매핑 (x, y만 사용)
xy_pos = {loc: (loc[0], loc[1]) for loc in locations}

# 방문 순서 좌표 리스트 생성
visit_order = [locations[i] for i in plan]

# 그래프 그리기
plt.figure(figsize=(10, 5))
for loc in locations:
    plt.plot(*xy_pos[loc], 'o', color='skyblue')
    plt.text(*xy_pos[loc], f"{loc}", fontsize=8, ha='center', va='bottom')

# 경로 연결 선 그리기
for i in range(len(visit_order) - 1):
    a = visit_order[i]
    b = visit_order[i + 1]
    x_vals = [xy_pos[a][0], xy_pos[b][0]]
    y_vals = [xy_pos[a][1], xy_pos[b][1]]
    plt.plot(x_vals, y_vals, 'r--')

# 복귀까지 연결하려면 아래 추가
a = visit_order[-1]
b = visit_order[0]
plt.plot([xy_pos[a][0], xy_pos[b][0]], [xy_pos[a][1], xy_pos[b][1]], 'r--')

# 옵션 설정
plt.title("지게차 피킹 최적 경로 (XY 평면)")
plt.xlabel("X (랙 열)")
plt.ylabel("Y (랙 통로 거리)")
plt.grid(True)
plt.axis("equal")
plt.tight_layout()
plt.show()
