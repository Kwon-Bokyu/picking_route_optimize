import math
import pandas as pd
import matplotlib.pyplot as plt
from ortools.constraint_solver import routing_enums_pb2, pywrapcp

# -------------------------------
# 1. 거리 계산 (3D 거리: 유클리드 또는 맨해튼 선택 가능)
# -------------------------------
def euclidean_3d(a, b):
    return int(math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2 + (a[2] - b[2])**2))

# -------------------------------
# 2. 위치 데이터 (예시: 8개 로케이션)
# -------------------------------
locations = [
    (0, 0, 0),    # 출발점 (공통)
    (5, 2, 0),
    (4, 8, 0),
    (8, 3, 1),
    (2, 4, 0),
    (6, 9, 1),
    (1, 7, 2),
    (9, 5, 0)
]

# -------------------------------
# 3. 거리 행렬 생성
# -------------------------------
def create_distance_matrix(locations):
    size = len(locations)
    matrix = []
    for from_idx in range(size):
        row = []
        for to_idx in range(size):
            row.append(euclidean_3d(locations[from_idx], locations[to_idx]))
        matrix.append(row)
    return matrix

distance_matrix = create_distance_matrix(locations)

# -------------------------------
# 4. OR-Tools VRP 모델 생성
# -------------------------------
def solve_vrp(distance_matrix, num_vehicles, depot=0):
    manager = pywrapcp.RoutingIndexManager(len(distance_matrix), num_vehicles, depot)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return distance_matrix[from_node][to_node]

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC

    solution = routing.SolveWithParameters(search_parameters)

    routes = []
    if solution:
        for vehicle_id in range(num_vehicles):
            index = routing.Start(vehicle_id)
            route = []
            while not routing.IsEnd(index):
                route.append(manager.IndexToNode(index))
                index = solution.Value(routing.NextVar(index))
            route.append(manager.IndexToNode(index))
            routes.append(route)
    return routes

routes = solve_vrp(distance_matrix, num_vehicles=2)

# -------------------------------
# 5. 결과 Excel로 저장
# -------------------------------
def save_to_excel(routes, locations, filename='vrp_result.xlsx'):
    data = []
    for vehicle_id, route in enumerate(routes):
        for step, node in enumerate(route):
            x, y, z = locations[node]
            data.append({
                '지게차ID': vehicle_id + 1,
                '순서': step,
                '노드번호': node,
                'X': x,
                'Y': y,
                'Z': z
            })
    df = pd.DataFrame(data)
    df.to_excel(filename, index=False)
    print(f'✅ Excel 저장 완료: {filename}')

save_to_excel(routes, locations)

# -------------------------------
# 6. 시각화 (matplotlib 3D)
# -------------------------------
def plot_routes_3d(routes, locations):
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')

    colors = ['r', 'b', 'g', 'c', 'm', 'y']
    for vehicle_id, route in enumerate(routes):
        x, y, z = [], [], []
        for node in route:
            loc = locations[node]
            x.append(loc[0])
            y.append(loc[1])
            z.append(loc[2])
        ax.plot(x, y, z, marker='o', label=f'지게차 {vehicle_id+1}', color=colors[vehicle_id % len(colors)])
    
    ax.set_title('3D 피킹 경로')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    plt.show()

plot_routes_3d(routes, locations)
