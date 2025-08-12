# -*- coding: utf-8 -*-
"""
입력: 선반 좌표들 (x,y,z)만 주면
- 레벨(z)별로 선반 행 좌우 1칸 통로 + 선반행 아래 전폭 통로 줄 자동 생성
- 통로(Edge)만 따라 OR-Tools VRP(차량 용량 제약)
- 층간 연결: vertical_connectors 지정 없으면 같은(x,y) 통로는 자동 연결
- 결과: Excel 저장(route_seq/edge_path), 2D(단층)/3D(복층) 시각화
"""

from math import ceil
from collections import defaultdict, deque
import itertools
import networkx as nx
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from ortools.constraint_solver import pywrapcp, routing_enums_pb2

# =========================
# 0) 입력: 선반 좌표들 (예시: 2층)
# =========================
# z=0: (x=0..2, y=0..1)
shelf_points = [
    (0,0,0),(1,0,0),(2,0,0),
    (0,1,0),(1,1,0),(2,1,0),
    # z=1: 같은 패턴을 한 칸 오른쪽으로 민 예시
    (1,0,1),(2,0,1),(3,0,1),
    (1,1,1),(2,1,1),(3,1,1),
]
demand_each = 1
num_vehicles = 3
# 층간 이동 가능 지점(맵 좌표 기준의 (x,y); 비워두면 자동 연결)
vertical_connectors = []  # 예: [(0,1), (4,3)]


# =========================
# 1) 레벨별 맵 생성 (선반→통로 자동)
# =========================
def build_level_maps_from_shelves(shelf_points, shelf_mark='ㅇ', aisle_mark='ㅁ'):
    """
    선반 좌표들을 z별로 나눠서:
      - 선반 행(y): [ㅁ][선반/빈칸...][ㅁ]
      - 선반 행 아래 줄: 전폭 통로(ㅁ...ㅁ)
    로 문자열 맵을 만들고,
    원래 선반 좌표 → 맵 좌표 변환 함수를 함께 반환
    """
    by_z = defaultdict(list)
    for (x,y,z) in shelf_points:
        by_z[z].append((x,y))

    z_levels = sorted(by_z.keys())
    level_maps = []
    z_to_index = {z:i for i,z in enumerate(z_levels)}
    # 원래 좌표→맵 좌표 변환 기록
    def transform_coord(x,y,z, x0, y0):
        # 맵에서: X는 +1(좌측 통로), Y는 선반행*2 (아래 통로줄 삽입)
        return (x - x0 + 1, (y - y0)*2, z_to_index[z])

    coord_map = {}  # (x,y,z) -> (mx,my,mz)

    # 레벨별 맵 구성
    for z in z_levels:
        pts = by_z[z]
        xs = [x for x,y in pts]; ys=[y for x,y in pts]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        W = max_x - min_x + 1
        H = max_y - min_y + 1

        rows = []
        # 선반 set(정규화)
        shelf_set = {(x - min_x, y - min_y) for (x,y) in pts}

        for y in range(H):
            # 선반 행
            line = [aisle_mark]
            for x in range(W):
                line.append(shelf_mark if (x,y) in shelf_set else ' ')
            line.append(aisle_mark)
            rows.append(''.join(line))
            # 아래 전폭 통로 줄
            rows.append(aisle_mark * (W + 2))

        # 이 레벨의 선반 좌표 변환 기록
        for (x,y) in pts:
            mx,my,mz = transform_coord(x,y,z, min_x, min_y)
            coord_map[(x,y,z)] = (mx,my,mz)

        level_maps.append(rows)

    return level_maps, coord_map, z_to_index

# =========================
# 2) 그래프 빌드
# =========================
def in_bounds(x,y,w,h):
    return 0 <= x < w and 0 <= y < h

def build_graph(level_maps, auto_vertical=True, vertical_connectors=None,
                aisle_mark='ㅁ', move_cost=1, vertical_cost=1):
    """
    통로(ㅁ)만 노드로, 4-이웃 엣지 연결.
    층간 연결:
      - vertical_connectors 지정 시 해당 (x,y)에 대해 인접층들 연결(통로여야 함)
      - auto_vertical=True면 같은 (x,y)가 양 층 모두 통로일 때 자동 연결
    """
    L = len(level_maps)
    H = len(level_maps[0])
    W = len(level_maps[0][0])
    for rows in level_maps:
        assert len(rows)==H and all(len(r)==W for r in rows)

    G = nx.Graph()
    aisles_by_level = [set() for _ in range(L)]

    # 노드
    for z in range(L):
        rows = level_maps[z]
        for y in range(H):
            for x in range(W):
                if rows[y][x] == aisle_mark:
                    G.add_node((x,y,z))
                    aisles_by_level[z].add((x,y))

    # 4-방향 엣지
    dirs = [(1,0),(-1,0),(0,1),(0,-1)]
    for z in range(L):
        rows = level_maps[z]
        for y in range(H):
            for x in range(W):
                if rows[y][x] != aisle_mark:
                    continue
                for dx,dy in dirs:
                    nx_, ny_ = x+dx, y+dy
                    if in_bounds(nx_, ny_, W, H) and rows[ny_][nx_] == aisle_mark:
                        G.add_edge((x,y,z), (nx_,ny_,z), weight=move_cost)

    # 층간 엣지
    if L >= 2:
        if vertical_connectors:  # 명시된 커넥터
            for (vx,vy) in vertical_connectors:
                for z in range(L-1):
                    if (vx,vy) in aisles_by_level[z] and (vx,vy) in aisles_by_level[z+1]:
                        G.add_edge((vx,vy,z), (vx,vy,z+1), weight=vertical_cost)
        if auto_vertical:  # 자동: 같은(x,y) 통로면 연결
            for z in range(L-1):
                inter = aisles_by_level[z].intersection(aisles_by_level[z+1])
                for (vx,vy) in inter:
                    G.add_edge((vx,vy,z), (vx,vy,z+1), weight=vertical_cost)

    return G, (W,H,L)

def nearest_aisle_node(G, level_maps, target, aisle_mark='ㅁ'):
    """
    target: (mx,my,mz) — 맵 좌표에서 가장 가까운 통로 노드(BFS)
    """
    x0,y0,z0 = target
    rows = level_maps[z0]
    H = len(rows); W = len(rows[0])
    if in_bounds(x0,y0,W,H) and rows[y0][x0]==aisle_mark and (x0,y0,z0) in G:
        return (x0,y0,z0)

    q = deque([(x0,y0)])
    seen = {(x0,y0)}
    dirs = [(1,0),(-1,0),(0,1),(0,-1)]
    while q:
        x,y = q.popleft()
        if in_bounds(x,y,W,H) and rows[y][x]==aisle_mark and (x,y,z0) in G:
            return (x,y,z0)
        for dx,dy in dirs:
            nx_, ny_ = x+dx, y+dy
            if in_bounds(nx_, ny_, W, H) and (nx_,ny_) not in seen:
                seen.add((nx_,ny_))
                q.append((nx_,ny_))
    raise ValueError(f"통로 접근 불가: {target}")

def compute_graph_dist_matrix(G, nodes):
    n=len(nodes)
    dist=[[0]*n for _ in range(n)]
    for i,a in enumerate(nodes):
        lengths = nx.single_source_dijkstra_path_length(G, a, weight='weight')
        for j,b in enumerate(nodes):
            dist[i][j] = 0 if i==j else int(lengths.get(b, 10**9))
    return dist

# =========================
# 3) 레벨 맵 생성 + 좌표 변환
# =========================
level_maps, shelf_to_map, z_to_index = build_level_maps_from_shelves(shelf_points)
G, (W,H,L) = build_graph(level_maps, auto_vertical=True, vertical_connectors=vertical_connectors)

# Depot: 기본 (0,0,최하층) 시도 → 통로 아니면 보정
DEPOT = (0,0,0)
if level_maps[DEPOT[2]][DEPOT[1]][DEPOT[0]] != 'ㅁ' or (DEPOT not in G):
    DEPOT = nearest_aisle_node(G, level_maps, DEPOT)

# 피킹 요청: 선반 원좌표 → 맵좌표로 변환 → 가장 가까운 통로에 매핑
pick_requests = [(*p, demand_each) for p in shelf_points]  # (x,y,z,d)
visit_nodes = []
original_points = []  # (orig_shelf_xyz, mapped_aisle_mxyz, demand)
for (x,y,z,d) in pick_requests:
    mx,my,mz = shelf_to_map[(x,y,z)]
    mapped = nearest_aisle_node(G, level_maps, (mx,my,mz))
    visit_nodes.append(mapped)
    original_points.append(((mx,my,mz), mapped, d))

routing_nodes = [DEPOT] + visit_nodes
distance_matrix = compute_graph_dist_matrix(G, routing_nodes)
demands = [0] + [d for (_,_,d) in original_points]

# =========================
# 4) OR-Tools VRP (용량제약)
# =========================
total_demand = sum(demands)
cap = ceil(total_demand / max(1, num_vehicles))
vehicle_capacities = [cap]*num_vehicles

manager = pywrapcp.RoutingIndexManager(len(routing_nodes), num_vehicles, 0)
routing = pywrapcp.RoutingModel(manager)

def distance_cb(from_index, to_index):
    a = manager.IndexToNode(from_index)
    b = manager.IndexToNode(to_index)
    return distance_matrix[a][b]
transit_cb = routing.RegisterTransitCallback(distance_cb)
routing.SetArcCostEvaluatorOfAllVehicles(transit_cb)

def demand_cb(from_index):
    node = manager.IndexToNode(from_index)
    return demands[node]
demand_cb_idx = routing.RegisterUnaryTransitCallback(demand_cb)

routing.AddDimensionWithVehicleCapacity(
    demand_cb_idx, 0, vehicle_capacities, True, "Capacity"
)

params = pywrapcp.DefaultRoutingSearchParameters()
params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
params.time_limit.FromSeconds(5)

solution = routing.SolveWithParameters(params)
assert solution, "해 해결 불가 (지도/수요/용량/차량 수/층간 연결을 점검)."

# =========================
# 5) 경로 복원 & 그래프 경로 확장
# =========================
def extract_vehicle_routes():
    routes=[]
    for v in range(num_vehicles):
        index = routing.Start(v)
        seq=[]
        while not routing.IsEnd(index):
            seq.append(manager.IndexToNode(index))
            index = solution.Value(routing.NextVar(index))
        seq.append(manager.IndexToNode(index))
        if not (len(seq)==2 and seq[0]==0 and seq[1]==0):
            routes.append((v,seq))
    return routes

vehicle_routes = extract_vehicle_routes()

def expand_to_graph_paths(G, seq, nodes):
    real_path=[]; total_len=0
    for a_idx,b_idx in zip(seq[:-1], seq[1:]):
        a = nodes[a_idx]; b = nodes[b_idx]
        sp = nx.shortest_path(G, a, b, weight='weight')
        if real_path and sp and real_path[-1]==sp[0]:
            real_path.extend(sp[1:])
        else:
            real_path.extend(sp)
        total_len += nx.shortest_path_length(G, a, b, weight='weight')
    return real_path, total_len

expanded_routes=[]
for v,seq in vehicle_routes:
    path, path_len = expand_to_graph_paths(G, seq, routing_nodes)
    expanded_routes.append((v, seq, path, path_len))

# =========================
# 6) 엑셀 저장
# =========================
def save_excel(expanded_routes, routing_nodes, original_points, filename="vrp_result.xlsx"):
    rows=[]
    orig_by_mapped = {mapped:(orig,d) for (orig,mapped,d) in original_points}
    for (v,seq,path,path_len) in expanded_routes:
        # 라우팅 순서
        for order,node_idx in enumerate(seq):
            pt = routing_nodes[node_idx]
            if node_idx==0:
                orig=("DEPOT",-1)
            else:
                orig = orig_by_mapped.get(pt,(("UNKNOWN",),0))
            rows.append({
                "vehicle_id": v+1,
                "section": "route_seq",
                "order": order,
                "routing_node_idx": node_idx,
                "x": pt[0], "y": pt[1], "z": pt[2],
                "origin": orig[0], "demand": orig[1],
                "cumulative_len": None
            })
        # 실제 엣지 경로
        cum=0
        for i in range(len(path)-1):
            a,b = path[i], path[i+1]
            w = G[a][b]["weight"]; cum += w
            rows.append({
                "vehicle_id": v+1,
                "section": "edge_path",
                "order": i,
                "routing_node_idx": None,
                "x": b[0], "y": b[1], "z": b[2],
                "origin": None, "demand": None,
                "cumulative_len": cum
            })
    pd.DataFrame(rows).to_excel("vrp_result.xlsx", index=False)
    print("✅ Excel 저장: vrp_result.xlsx")

save_excel(expanded_routes, routing_nodes, original_points)

# =========================
# 7) 시각화
# =========================
def plot_2d(level_maps, expanded_routes, G, DEPOT, original_points):
    rows = level_maps[0]
    H=len(rows); W=len(rows[0])
    fig,ax = plt.subplots(figsize=(max(6,W*0.6), max(4,H*0.6)))
    # 선반(ㅇ)
    for y in range(H):
        for x in range(W):
            if rows[y][x] == "ㅇ":
                ax.add_patch(plt.Rectangle((x-0.5,y-0.5),1,1,fc="#d9d9d9",ec="#bfbfbf",lw=0.5,zorder=1))
    # 통로 엣지 배경망
    edges=[]
    for a,b,data in G.edges(data=True):
        x1,y1,z1 = a; x2,y2,z2 = b
        if z1==0 and z2==0:
            edges.append([(x1,y1),(x2,y2)])
    if edges:
        ax.add_collection(LineCollection(edges, linewidths=0.8, alpha=0.35, zorder=2))
    # 경로
    for v,seq,path,path_len in expanded_routes:
        xs=[p[0] for p in path if p[2]==0]; ys=[p[1] for p in path if p[2]==0]
        ax.plot(xs,ys, linewidth=2.2, marker="o", zorder=4, label=f"V{v+1} len={path_len}")
    ax.scatter([DEPOT[0]],[DEPOT[1]], s=120, marker="s", edgecolor="k", facecolor="white", zorder=6, label="Depot")
    ax.set_xlim(-0.5,W-0.5); ax.set_ylim(H-0.5,-0.5); ax.set_aspect("equal"); ax.grid(True,linestyle=":",lw=0.5)
    ax.set_title("Layer 0 (2D)")
    ax.legend(); plt.show()

def plot_3d(level_maps, expanded_routes):
    from mpl_toolkits.mplot3d import Axes3D  # noqa
    L=len(level_maps); H=len(level_maps[0]); W=len(level_maps[0][0])
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    # 선반 포인트 산점
    for z in range(L):
        rows = level_maps[z]
        xs=[]; ys=[]; zs=[]
        for y in range(H):
            for x in range(W):
                if rows[y][x]=="ㅇ":
                    xs.append(x); ys.append(y); zs.append(z)
        ax.scatter(xs,ys,zs,s=8,alpha=0.3)
    # 경로
    for v,seq,path,path_len in expanded_routes:
        xs=[p[0] for p in path]; ys=[p[1] for p in path]; zs=[p[2] for p in path]
        ax.plot(xs,ys,zs, marker="o")
    ax.set_title("3D Routes"); ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z"); plt.show()

if L==1:
    plot_2d(level_maps, expanded_routes, G, DEPOT, original_points)
else:
    plot_3d(level_maps, expanded_routes)

print("✅ Done.")
