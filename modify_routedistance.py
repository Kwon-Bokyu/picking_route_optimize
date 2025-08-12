import math
import networkx as nx
import pandas as pd
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from mpl_toolkits.mplot3d import Axes3D



# 1. 피킹 좌표 정의
locations = [
    (0, 0, 0),     # 출발점
    (0, 3, 0),
    (0, 10, 0),
    (1, 3, 0)
]

# 2. 지게차 거리 함수 정의
def forklift_cost(a, b, w_z=2.0):
    dx, dy, dz = a[0] - b[0], a[1] - b[1], a[2] - b[2]
    return math.sqrt(dx**2 + dy**2) + w_z * abs(dz)

# 3. 그래프 구성 (직선 통로로 모두 연결)
G = nx.Graph()
for i in range(len(locations)):
    for j in range(i + 1, len(locations)):
        a, b = locations[i], locations[j]
        cost = forklift_cost(a, b)
        G.add_edge(a, b, weight=cost)

# 4. 거리 행렬 생성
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

# 5. OR-Tools로 TSP 실행
manager = pywrapcp.RoutingIndexManager(len(dist_matrix), 1, 0)
routing = pywrapcp.RoutingModel(manager)

def distance_callback(from_index, to_index):
    return int(dist_matrix[manager.IndexToNode(from_index)][manager.IndexToNode(to_index)] * 1000)

transit_callback_index = routing.RegisterTransitCallback(distance_callback)
routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

search_params = pywrapcp.DefaultRoutingSearchParameters()
search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.AUTOMATIC
search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.TABU_SEARCH
search_params.time_limit.seconds = 10

solution = routing.SolveWithParameters(search_params)

plan = []
if solution:
    index = routing.Start(0)
    while not routing.IsEnd(index):
        plan.append(manager.IndexToNode(index))
        index = solution.Value(routing.NextVar(index))

visit_order = [locations[i] for i in plan]
print("최적 방문 순서:")
for loc in visit_order:
    print(loc)

# 6. 경로별 거리 계산 및 Excel 저장용 데이터 준비
path_data = []
total_distance = 0

for i in range(len(visit_order) - 1):
    a = visit_order[i]
    b = visit_order[i + 1]
    dist = forklift_cost(a, b)
    total_distance += dist
    path_data.append({
        'from_x': a[0], 'from_y': a[1], 'from_z': a[2],
        'to_x': b[0],   'to_y': b[1],   'to_z': b[2],
        'distance': dist
    })

# 총 거리 row 추가
path_data.append({
    'from_x': 'TOTAL', 'from_y': '', 'from_z': '',
    'to_x': '', 'to_y': '', 'to_z': '',
    'distance': total_distance
})

# 7. DataFrame 생성 및 Excel 저장
df = pd.DataFrame(path_data)
df.to_excel("tsp_forklift_path.xlsx", index=False)
print("경로가 tsp_forklift_path.xlsx 파일로 저장되었습니다.")


# # 8. 그래프 그리기

# # 위치 매핑 (x, y만 사용)
# xy_pos = {loc: (loc[0], loc[1]) for loc in locations}

# # 방문 순서 좌표 리스트 생성
# visit_order = [locations[i] for i in plan]

# # 그래프 그리기
# plt.figure(figsize=(10, 5))
# for loc in locations:
#     plt.plot(*xy_pos[loc], 'o', color='skyblue')
#     plt.text(*xy_pos[loc], f"{loc}", fontsize=8, ha='center', va='bottom')

# # 경로 연결 선 그리기
# for i in range(len(visit_order) - 1):
#     a = visit_order[i]
#     b = visit_order[i + 1]
#     x_vals = [xy_pos[a][0], xy_pos[b][0]]
#     y_vals = [xy_pos[a][1], xy_pos[b][1]]
#     plt.plot(x_vals, y_vals, 'r--')

# # 복귀까지 연결하려면 아래 추가
# a = visit_order[-1]
# b = visit_order[0]
# plt.plot([xy_pos[a][0], xy_pos[b][0]], [xy_pos[a][1], xy_pos[b][1]], 'r--')

# # 옵션 설정
# plt.title("지게차 피킹 최적 경로 (XY 평면)")
# plt.xlabel("X (랙 열)")
# plt.ylabel("Y (랙 통로 거리)")
# plt.grid(True)
# plt.axis("equal")
# plt.tight_layout()
# plt.show()

# ------------------------------
# 6. 2D 시각화 (XY 평면)
# ------------------------------
# 한글 폰트 설정 (Windows 전용)
plt.rcParams['font.family'] = 'Malgun Gothic'  # 또는 'NanumGothic', 'AppleGothic' (Mac)
plt.rcParams['axes.unicode_minus'] = False     # 음수 부호가 깨지는 문제 방지

xy_pos = {loc: (loc[0], loc[1]) for loc in locations}

plt.figure(figsize=(10, 5))
for loc in locations:
    plt.plot(*xy_pos[loc], 'o', color='skyblue')
    plt.text(*xy_pos[loc], f"{loc}", fontsize=8, ha='center', va='bottom')

for i in range(len(visit_order) - 1):
    a = visit_order[i]
    b = visit_order[i + 1]
    plt.plot([xy_pos[a][0], xy_pos[b][0]], [xy_pos[a][1], xy_pos[b][1]], 'r--')

plt.title("지게차 피킹 최적 경로 (XY 평면)")
plt.xlabel("X (랙 열)")
plt.ylabel("Y (통로 거리)")
plt.grid(True)
plt.axis("equal")
plt.tight_layout()
plt.show()

# ------------------------------
# 7. 3D 시각화
# ------------------------------
fig = plt.figure(figsize=(10, 6))
ax = fig.add_subplot(111, projection='3d')

# 순번 텍스트와 점 표시
for idx, loc in enumerate(locations):
    ax.scatter(loc[0], loc[1], loc[2], color='skyblue', s=50)
    ax.text(loc[0], loc[1], loc[2] + 0.1, f"{idx}", fontsize=8, color='black', weight='bold')

# 경로 연결
for i in range(len(visit_order) - 1):
    a = visit_order[i]
    b = visit_order[i + 1]
    ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], 'r--')

# 축 개선
ax.set_zlim(0,2)
ax.set_box_aspect([1, 1, 0.5])         # Z축 압축해서 보기 좋게
ax.view_init(elev=20, azim=-60)        # 위에서 사선으로 보는 각도

ax.set_xlabel('X (랙)')
ax.set_ylabel('Y (선반 이동)')
ax.set_zlabel('Z (랙 단 수)')
ax.set_title("지게차 피킹 경로 3D 시각화")
plt.tight_layout()
plt.show()