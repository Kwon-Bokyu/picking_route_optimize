# -*- coding: utf-8 -*-
"""
OR-Tools VRP + 차량 용량 제약 + 통로(Edge) 기반 최단경로 + 엑셀 저장 + 시각화(개선)
- 지도: 'ㅁ' = 통로(이동 가능), 'ㅇ' = 선반(이동 불가)
- 거리: 그래프 최단거리 (직선거리 X)
- 수요: 각 피킹 지점의 demand, 차량 용량(capacity)으로 분산 강제
- 2D/멀티층(3D) 모두 지원: level_maps 여러 층 넣고 vertical_connectors 지정하면 층간 이동
"""

import math
from collections import deque
import networkx as nx
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

from ortools.constraint_solver import pywrapcp, routing_enums_pb2

# -----------------------------
# 1) 지도 정의(예시)
# -----------------------------
# 단층 예시 (의미):
# 랙1   ㅁㅇㅇㅇㅇㅁ
# 통로  ㅁㅁㅁㅁㅁㅁ
# 랙2   ㅁㅇㅇㅇㅇㅁ
# 좌표계: (x=열 index, y=행 index), 좌상단이 (0,0)
level0_rows = [
    "ㅁㅇㅇㅇㅇㅁ",
    "ㅁㅁㅁㅁㅁㅁ",
    "ㅁㅇㅇㅇㅇㅁ",
]

# 멀티층 필요 시 level_maps = [level0_rows, level1_rows, ...]
level_maps = [level0_rows]   # 단층
vertical_connectors = []     # 예: [(x,y), ...] 층간 이동 가능한 통로 좌표(모든 층 동일 좌표에 연결)

# -----------------------------
# 2) 유틸: 맵 파싱 & 그래프 빌드
# -----------------------------
def is_aisle(ch: str) -> bool:
    return ch == "ㅁ"

def in_bounds(x, y, w, h):
    return 0 <= x < w and 0 <= y < h

def build_graph(level_maps, vertical_connectors=None, move_cost=1, vertical_cost=1):
    """
    level_maps: [ [str,str,...], [str,str,...], ... ]
    returns: G (nx.Graph), aisle_set: set of traversable nodes (x,y,z)
    """
    if vertical_connectors is None:
        vertical_connectors = []
    G = nx.Graph()
    aisle_set = set()

    L = len(level_maps)
    H = len(level_maps[0])      # rows
    W = len(level_maps[0][0])   # cols

    # sanity: all levels same size
    for rows in level_maps:
        assert len(rows) == H
        for row in rows:
            assert len(row) == W

    # add nodes for aisles only
    for z in range(L):
        rows = level_maps[z]
        for y in range(H):
            for x in range(W):
                if is_aisle(rows[y][x]):
                    G.add_node((x, y, z))
                    aisle_set.add((x, y, z))

    # add edges 4-방향
    dirs = [(1,0),(-1,0),(0,1),(0,-1)]
    for z in range(L):
        rows = level_maps[z]
        for y in range(H):
            for x in range(W):
                if not is_aisle(rows[y][x]):
                    continue
                for dx, dy in dirs:
                    nx_, ny_ = x+dx, y+dy
                    # ✅ FIX #1: 이웃 칸 체크 시 index 순서 오류 수정
                    if in_bounds(nx_, ny_, W, H) and is_aisle(rows[ny_][nx_]):
                        G.add_edge((x,y,z), (nx_,ny_,z), weight=move_cost)

    # vertical connectors (층간 통로)
    if L > 1:
        for (vx, vy) in vertical_connectors:
            for z in range(L-1):
                if ((vx,vy,z) in aisle_set) and ((vx,vy,z+1) in aisle_set):
                    G.add_edge((vx,vy,z), (vx,vy,z+1), weight=vertical_cost)

    return G, aisle_set, (W,H,L)

# -----------------------------
# 3) 선반 좌표를 가장 가까운 통로 노드로 매핑
# -----------------------------
def nearest_aisle_node_from_blocked(G, level_maps, target, max_search=10**6):
    """
    target: (x,y,z) 가 선반(이동불가) 칸일 때, BFS로 가장 가까운 통로(그래프 존재 노드) 찾기
    """
    x0,y0,z0 = target
    rows = level_maps[z0]
    H = len(rows)
    W = len(rows[0])
    if is_aisle(rows[y0][x0]):
        # 이미 통로라면 그대로
        return (x0,y0,z0)

    visited = set()
    q = deque([(x0,y0,0)])
    visited.add((x0,y0))
    dirs = [(1,0),(-1,0),(0,1),(0,-1)]
    while q:
        x,y,d = q.popleft()
        if d > max_search:
            break
        # 통로면, 이 좌표(z0 레벨)의 노드가 그래프에 있나 확인
        if is_aisle(rows[y][x]) and ((x,y,z0) in G):
            return (x,y,z0)
        for dx,dy in dirs:
            nx_, ny_ = x+dx, y+dy
            if in_bounds(nx_, ny_, W, H) and (nx_,ny_) not in visited:
                visited.add((nx_,ny_))
                q.append((nx_,ny_, d+1))
    raise ValueError(f"통로 접근 불가: target={target}")

# -----------------------------
# 4) 문제 데이터 (Depot, 피킹지, 수요, 용량)
# -----------------------------
# depot 은 통로 좌표여야 함 (x,y,z)
DEPOT = (0,0,0)

# 피킹 대상 (선반 좌표일 수 있음). (x,y,z,demand)
# 예: 랙 내부 같은 'ㅇ' 위치들로 지정 → 실제 방문 노드는 해당 선반과 인접/근접 통로로 매핑됨
pick_requests = [
    (2, 0, 0, 1),
    (3, 0, 0, 1),
    (4, 0, 0, 1),
    (2, 2, 0, 1),
    (3, 2, 0, 1),
    (4, 2, 0, 1),
]

num_vehicles = 2
vehicle_capacities = [3, 3]  # 예시: 각 지게차 3건씩 (용량 제약)

# -----------------------------
# 5) 그래프 빌드 & 노드 맵핑
# -----------------------------
G, aisle_set, shape = build_graph(level_maps, vertical_connectors)

if DEPOT not in G:
    # depot이 선반이면 통로로 매핑
    DEPOT = nearest_aisle_node_from_blocked(G, level_maps, DEPOT)

# 각 피킹지 → 실제 방문 노드(통로)로 매핑
visit_nodes = []      # 실제 방문할 통로 노드
original_points = []  # (원본 좌표, 매핑된 통로 좌표, demand)
for (x,y,z,d) in pick_requests:
    mapped = (x,y,z)
    if mapped not in G:
        mapped = nearest_aisle_node_from_blocked(G, level_maps, (x,y,z))
    visit_nodes.append(mapped)
    original_points.append(((x,y,z), mapped, d))

# 라우팅 노드 목록: [depot] + visit_nodes
routing_nodes = [DEPOT] + visit_nodes

# -----------------------------
# 6) 거리 행렬 (그래프 최단거리)
# -----------------------------
def compute_graph_dist_matrix(G, nodes):
    n = len(nodes)
    dist = [[0]*n for _ in range(n)]
    for i, a in enumerate(nodes):
        lengths = nx.single_source_dijkstra_path_length(G, a, weight='weight')
        for j, b in enumerate(nodes):
            if i == j:
                dist[i][j] = 0
            else:
                if b in lengths:
                    dist[i][j] = int(lengths[b])
                else:
                    dist[i][j] = 10**9  # unreachable 방지용 큰값
    return dist

distance_matrix = compute_graph_dist_matrix(G, routing_nodes)

# demands: depot=0, 이후는 original_points에서 demand 사용
demands = [0] + [d for (_, _, d) in original_points]

# -----------------------------
# 7) OR-Tools VRP (Capacity)
# -----------------------------
manager = pywrapcp.RoutingIndexManager(len(routing_nodes), num_vehicles, 0)  # depot index=0
routing = pywrapcp.RoutingModel(manager)

# 비용 콜백(그래프 최단거리)
def distance_cb(from_index, to_index):
    a = manager.IndexToNode(from_index)
    b = manager.IndexToNode(to_index)
    return distance_matrix[a][b]

transit_cb = routing.RegisterTransitCallback(distance_cb)
routing.SetArcCostEvaluatorOfAllVehicles(transit_cb)

# 수요 콜백(노드별 demand)
def demand_cb(from_index):
    node = manager.IndexToNode(from_index)
    return demands[node]

demand_cb_idx = routing.RegisterUnaryTransitCallback(demand_cb)

routing.AddDimensionWithVehicleCapacity(
    demand_cb_idx,
    0,  # slack
    vehicle_capacities,
    True,
    "Capacity"
)

# 탐색 파라미터
params = pywrapcp.DefaultRoutingSearchParameters()
params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
params.time_limit.FromSeconds(3)

solution = routing.SolveWithParameters(params)
assert solution, "해 해결 불가 (지도/수요/용량/차량 수를 점검하세요)."

# -----------------------------
# 8) 경로 복원(통로 엣지 기반 실제 이동 경로)
# -----------------------------
def extract_vehicle_routes():
    routes = []
    for v in range(num_vehicles):
        index = routing.Start(v)
        seq = []
        while not routing.IsEnd(index):
            node_idx = manager.IndexToNode(index)
            seq.append(node_idx)
            index = solution.Value(routing.NextVar(index))
        seq.append(manager.IndexToNode(index))
        # depot→depot(미사용 차량) 제외
        if not (len(seq) == 2 and seq[0] == 0 and seq[1] == 0):
            routes.append((v, seq))
    return routes

vehicle_routes = extract_vehicle_routes()

# 실제 이동 경로(그래프 경로)로 확장
def expand_to_graph_paths(G, seq, routing_nodes):
    """ seq는 routing 노드 인덱스들의 리스트. 각 구간을 그래프 최단경로로 풀어 연결. """
    real_path = []
    total_len = 0
    for a_idx, b_idx in zip(seq[:-1], seq[1:]):
        a = routing_nodes[a_idx]
        b = routing_nodes[b_idx]
        sp = nx.shortest_path(G, a, b, weight='weight')  # [(x,y,z), ...]
        # 이어붙일 때 중복 노드 하나 제거
        if real_path and sp and real_path[-1] == sp[0]:
            real_path.extend(sp[1:])
        else:
            real_path.extend(sp)
        total_len += nx.shortest_path_length(G, a, b, weight='weight')
    return real_path, total_len

expanded_routes = []
for v, seq in vehicle_routes:
    path, path_len = expand_to_graph_paths(G, seq, routing_nodes)
    expanded_routes.append((v, seq, path, path_len))

# -----------------------------
# 9) 엑셀 저장
# -----------------------------
def save_excel(expanded_routes, routing_nodes, original_points, filename="vrp_result.xlsx"):
    rows = []
    # 방문 노드의 원본 좌표/매핑 정보 lookup
    orig_by_mapped = {}
    for (orig, mapped, d) in original_points:
        orig_by_mapped[mapped] = (orig, d)

    for (v, seq, path, path_len) in expanded_routes:
        # 라우팅 순서 테이블
        for order, node_idx in enumerate(seq):
            pt = routing_nodes[node_idx]
            if node_idx == 0:
                orig = ("DEPOT", -1)
            else:
                orig = orig_by_mapped.get(pt, (("UNKNOWN",), 0))
            rows.append({
                "vehicle_id": v+1,
                "section": "route_seq",
                "order": order,
                "routing_node_idx": node_idx,
                "x": pt[0], "y": pt[1], "z": pt[2],
                "origin": orig[0],
                "demand": orig[1],
                "cumulative_len": None
            })
        # 실제 이동 경로 테이블
        cum = 0
        for i in range(len(path)-1):
            a, b = path[i], path[i+1]
            w = G[a][b]["weight"]
            cum += w
            rows.append({
                "vehicle_id": v+1,
                "section": "edge_path",
                "order": i,
                "routing_node_idx": None,
                "x": b[0], "y": b[1], "z": b[2],
                "origin": None,
                "demand": None,
                "cumulative_len": cum
            })

    df = pd.DataFrame(rows)
    with pd.ExcelWriter(filename) as writer:
        df[df["section"]=="route_seq"].to_excel(writer, sheet_name="route_seq", index=False)
        df[df["section"]=="edge_path"].to_excel(writer, sheet_name="edge_path", index=False)
    print(f"✅ Excel 저장: {filename}")

save_excel(expanded_routes, routing_nodes, original_points)

# -----------------------------
# 10) 시각화 (2D 또는 3D) — 개선 버전
# -----------------------------
def plot_2d(level_maps, expanded_routes, G, DEPOT, original_points):
    rows = level_maps[0]
    H = len(rows); W = len(rows[0])

    fig, ax = plt.subplots()

    # (A) 선반(ㅇ) 칸을 회색 블록으로
    for y in range(H):
        for x in range(W):
            if rows[y][x] == "ㅇ":
                ax.add_patch(plt.Rectangle((x-0.5, y-0.5), 1, 1,
                                           fc="#d9d9d9", ec="#bfbfbf", lw=0.5, zorder=1))

    # (B) 통로 그래프 엣지를 얇은 회색 선으로 전부 그림(배경망)
    edge_segs = []
    for (a, b, data) in G.edges(data=True):
        x1,y1,z1 = a
        x2,y2,z2 = b
        if z1 == 0 and z2 == 0:  # 단층만 표시
            edge_segs.append([(x1, y1), (x2, y2)])
    if edge_segs:
        lc = LineCollection(edge_segs, linewidths=0.8, alpha=0.35, zorder=2)
        ax.add_collection(lc)

    # (C) 경로: 통로 노드들을 그대로 연결(=통로만)
    colors = ["tab:blue","tab:orange","tab:green","tab:red","tab:purple","tab:brown"]
    for idx, (v, seq, path, path_len) in enumerate(expanded_routes):
        xs = [p[0] for p in path if p[2]==0]
        ys = [p[1] for p in path if p[2]==0]
        ax.plot(xs, ys, linewidth=2.2, marker="o",
                label=f"Vehicle {v+1} (len={path_len})",
                color=colors[idx % len(colors)], zorder=4)

        # (C-1) 구간별 방향 화살표(중간점 기준 작은 화살표)
        for i in range(len(xs)-1):
            mx = (xs[i] + xs[i+1]) / 2
            my = (ys[i] + ys[i+1]) / 2
            dx = xs[i+1] - xs[i]
            dy = ys[i+1] - ys[i]
            ax.annotate("",
                        xy=(mx+0.001*dx, my+0.001*dy),
                        xytext=(mx-0.001*dx, my-0.001*dy),
                        arrowprops=dict(arrowstyle="->", lw=1, alpha=0.7,
                                        shrinkA=0, shrinkB=0),
                        zorder=5)

    # (D) 디포 및 주문 포인트(원본/매핑) 표시
    ax.scatter([DEPOT[0]], [DEPOT[1]], s=120, marker="s",
               edgecolor="k", facecolor="white", zorder=6, label="Depot")

    # original_points: ((orig_x,y,z), mapped_aisle, demand)
    for (orig, mapped, d) in original_points:
        # 선반 원본(X), 매핑된 통로(○)를 구분 표시
        if orig[2] == 0:
            if rows[orig[1]][orig[0]] == "ㅇ":
                ax.scatter([orig[0]], [orig[1]], s=80, marker="x", color="red", zorder=7)
        if mapped[2] == 0:
            ax.scatter([mapped[0]], [mapped[1]], s=60, marker="o",
                       edgecolor="red", facecolor="none", zorder=7)

    # 축/격자
    ax.set_xlim(-0.5, W-0.5); ax.set_ylim(H-0.5, -0.5)
    ax.set_aspect("equal")
    ax.grid(True, which="both", linestyle=":", linewidth=0.5, zorder=0)
    ax.set_title("통로(Edge) 기반 경로 – 선반 관통 없음")
    ax.set_xlabel("X"); ax.set_ylabel("Y")
    ax.legend()
    plt.show()

def plot_3d(level_maps, expanded_routes):
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    L = len(level_maps)
    H = len(level_maps[0]); W = len(level_maps[0][0])

    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")

    # 선반 블록 표시(간단 점)
    for z in range(L):
        rows = level_maps[z]
        xs=[]; ys=[]; zs=[]
        for y in range(H):
            for x in range(W):
                if rows[y][x] == "ㅇ":
                    xs.append(x); ys.append(y); zs.append(z)
        ax.scatter(xs, ys, zs, s=8, alpha=0.3)

    colors = ["tab:blue","tab:orange","tab:green","tab:red","tab:purple","tab:brown"]
    for idx, (v, seq, path, path_len) in enumerate(expanded_routes):
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        zs = [p[2] for p in path]
        ax.plot(xs, ys, zs, marker="o", label=f"Vehicle {v+1} (len={path_len})",
                color=colors[idx%len(colors)])

    ax.set_title("VRP 경로(통로 기반, 3D)")
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.legend()
    plt.show()

# 단층이면 2D, 다층이면 3D 플롯
if len(level_maps) == 1:
    plot_2d(level_maps, expanded_routes, G, DEPOT, original_points)
else:
    plot_3d(level_maps, expanded_routes)

print("✅ Done.")
