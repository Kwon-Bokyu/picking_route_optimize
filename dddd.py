import math
import networkx as nx
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from ortools.constraint_solver import pywrapcp, routing_enums_pb2

# ========================
# 1. 3D 통로 노드 정의
# ========================
locations = [
    # Z = 0층
    (0, 1, 0), (1, 1, 0), (2, 1, 0),
    (0, 3, 0), (1, 3, 0), (2, 3, 0),
    # Z = 1층
    (0, 1, 1), (1, 1, 1), (2, 1, 1),
    (0, 3, 1), (1, 3, 1), (2, 3, 1),
]

W_Z = 2.0  # Z축 이동 가중치 (엘리베이터/리프트)

# ========================
# 2. 그래프 구성
# ========================
def build_3d_grid_graph(locations, w_z=2.0):
    G = nx.Graph()
    loc_set = set(locations)

    for x, y, z in locations:
        current = (x, y, z)
        for dx, dy, dz in [(-1,0,0), (1,0,0), (0,-1,0), (0,1,0), (0,0,-1), (0,0,1)]:
            neighbor = (x + dx, y + dy, z + dz)
            if neighbor in loc_set:
                weight = w_z if dz != 0 else 1
                G.add_edge(current, neighbor, weight=weight)
    return G

G = build_3d_grid_graph(locations, W_Z)

# ========================
# 3. 거리 행렬 계산
# ========================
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

# ========================
# 4. OR-Tools TSP
# ========================
manager = pywrapcp.RoutingIndexManager(len(dist_matrix), 1, 0)
routing = pywrapcp.RoutingModel(manager)

def distance_callback(from_index, to_index):
    return int(dist_matrix[manager.IndexToNode(from_index)][manager.IndexToNode(to_index)] * 1000)

transit_callback_index = routing.RegisterTransitCallback(distance_callback)
routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

search_params = pywrapcp.DefaultRoutingSearchParameters()
search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
search_params.time_limit.seconds = 5

solution = routing.SolveWithParameters(search_params)

# ========================
# 5. 결과 정리 및 저장
# ========================
plan = []
if solution:
    index = routing.Start(0)
    while not routing.IsEnd(index):
        plan.append(manager.IndexToNode(index))
        index = solution.Value(routing.NextVar(index))

visit_order = [locations[i] for i in plan]

# 거리 계산 및 저장용
path_data = []
total_distance = 0

for i in range(len(visit_order) - 1):
    a, b = visit_order[i], visit_order[i + 1]
    try:
        dist = nx.dijkstra_path_length(G, a, b, weight='weight')
    except nx.NetworkXNoPath:
        dist = float('inf')
    total_distance += dist
    path_data.append({
        'from_x': a[0], 'from_y': a[1], 'from_z': a[2],
        'to_x': b[0],   'to_y': b[1],   'to_z': b[2],
        'distance': dist
    })

path_data.append({
    'from_x': 'TOTAL', 'from_y': '', 'from_z': '',
    'to_x': '', 'to_y': '', 'to_z': '',
    'distance': total_distance
})

df = pd.DataFrame(path_data)
df.to_excel("tsp_3d_forklift_path.xlsx", index=False)
print("📁 경로가 'tsp_3d_forklift_path.xlsx'로 저장되었습니다.")

# ========================
# 6. 2D 시각화 (XY 평면)
# ========================
import matplotlib
plt.rcParams['font.family'] = 'Malgun Gothic'  # 한글 폰트
plt.rcParams['axes.unicode_minus'] = False

xy_pos = {loc: (loc[0], loc[1]) for loc in locations}

plt.figure(figsize=(10, 5))
for loc in locations:
    plt.plot(*xy_pos[loc], 'o', color='skyblue')
    plt.text(*xy_pos[loc], f"{loc}", fontsize=8, ha='center', va='bottom')

for i in range(len(visit_order) - 1):
    a, b = visit_order[i], visit_order[i + 1]
    plt.plot([xy_pos[a][0], xy_pos[b][0]], [xy_pos[a][1], xy_pos[b][1]], 'r--')

plt.title("지게차 피킹 최적 경로 (XY 평면)")
plt.xlabel("X (랙)")
plt.ylabel("Y (통로)")
plt.grid(True)
plt.axis("equal")
plt.tight_layout()
plt.show()

# ========================
# 7. 3D 시각화
# ========================
fig = plt.figure(figsize=(10, 6))
ax = fig.add_subplot(111, projection='3d')

for idx, loc in enumerate(locations):
    ax.scatter(loc[0], loc[1], loc[2], color='skyblue', s=50)
    ax.text(loc[0], loc[1], loc[2] + 0.1, f"{idx}", fontsize=8, color='black', weight='bold')

for i in range(len(visit_order) - 1):
    a = visit_order[i]
    b = visit_order[i + 1]
    ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], 'r--')

ax.set_zlim(0, max(loc[2] for loc in locations) + 1)
ax.set_box_aspect([1, 1, 0.5])
ax.view_init(elev=20, azim=-60)
ax.set_xlabel('X (랙 열)')
ax.set_ylabel('Y (통로)')
ax.set_zlabel('Z (층)')
ax.set_title("지게차 피킹 경로 3D 시각화")
plt.tight_layout()
plt.show()
