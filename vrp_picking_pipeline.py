#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Integrated OR-Tools VRP pipeline for multi-forklift picking with 3D coordinates.
- Reads CSV templates:
    * locations_master.csv (must include a "DEPOT" location_id)
    * pick_list.csv
    * forklifts.csv (optional; defaults to 3 forklifts at DEPOT with large capacities)
- Builds a VRP (capacity) with a single common depot
- Solves with OR-Tools
- Exports route steps to Excel and shows a 3D plot

Run:
  python vrp_picking_pipeline.py \
    --locations locations_master.csv \
    --picks pick_list.csv \
    --forklifts forklifts.csv \
    --out vrp_result.xlsx
"""
import math
import argparse
import pandas as pd
from pathlib import Path
import statistics
try:
    from ortools.constraint_solver import pywrapcp, routing_enums_pb2
except Exception as e:
    raise SystemExit("OR-Tools가 설치되어 있어야 합니다. `pip install ortools`로 설치하세요.") from e

# Optional plotting (matplotlib)
try:
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    HAS_MPL = True
except Exception:
    HAS_MPL = False

# network
import csv
import copy
import networkx as nx

# ----- utilities -------
def dist_euclid_3d(a, b):
    # integer cost for OR-Tools
    return int(round(math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)))


def dist_manhattan_3d(a, b):
    return int(round(abs(a[0]-b[0]) + abs(a[1]-b[1]) + abs(a[2]-b[2])))


def build_distance_matrix(nodes, metric="euclid"):
    coords = [(n["x"], n["y"], n["z"]) for n in nodes]
    n = len(nodes)
    mat = [[0]*n for _ in range(n)]
    if metric == "manhattan":
        fn = dist_manhattan_3d
    else:
        fn = dist_euclid_3d
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            mat[i][j] = fn(coords[i], coords[j])
    return mat

def infer_step(values: list[float]) -> float:
    """서로 다른 좌표들의 간격 중앙값(없으면 평균/기본값 1.0)."""
    uniq = sorted(set(values))
    diffs = [b-a for a,b in zip(uniq, uniq[1:]) if b>a]
    if len(diffs) >= 1:
        try:
            return statistics.median(diffs)
        except statistics.StatisticsError:
            return sum(diffs)/len(diffs)
    return 1.0

def auto_build_aisle_segments_from_locations(loc_df):
    """
    locations_master.csv만 보고 축정렬 통로 센터라인 생성.
    - 세로 통로: 인접 열 사이 중점, 그리고 좌/우 바깥 1칸
    - 가로 통로: 아래/위 바깥 1칸
    중간 가로통로는 만들지 않음(선반 관통 방지 원칙 유지)
    """
    # DEPOT 제외(원하면 포함해도 무방) 후, 유니크 X/Y
    pick_xy = loc_df[loc_df["location_id"]!="DEPOT"][["x","y"]].astype(float)
    xs = sorted(set(pick_xy["x"].tolist()))
    ys = sorted(set(pick_xy["y"].tolist()))
    if len(xs) < 1 or len(ys) < 1:
        raise SystemExit("auto aisles 생성 실패: 로케이션 좌표가 부족합니다.")

    dx = infer_step(xs)
    dy = infer_step(ys)

    # 세로 통로 X들: 인접 열 사이 중점 + 좌/우 외곽
    vxs = []
    vxs.append(xs[0] - dx)                 # 왼쪽 외곽
    for a,b in zip(xs, xs[1:]):            # 중간(열 사이)
        vxs.append((a+b)/2.0)
    vxs.append(xs[-1] + dx)                # 오른쪽 외곽
    vxs = sorted(set(round(x,6) for x in vxs))

    # 가로 통로 Y들: 아래/위 외곽만
    y_bottom = ys[0] - dy
    y_top    = ys[-1] + dy

    # 세그먼트 생성
    segs = []
    x_left, x_right = vxs[0], vxs[-1]
    # 수평(외곽) 두 줄
    segs.append(("hB", x_left, y_bottom, x_right, y_bottom))
    segs.append(("hT", x_left, y_top,    x_right, y_top))
    # 수직(모든 vxs) 줄
    for i, xv in enumerate(vxs):
        segs.append((f"v{i}", xv, y_bottom, xv, y_top))
    return segs  # [(segment_id,x1,y1,x2,y2), ...]

def build_pd_problem(targets_df, depot_coord, vehicle_caps, use_aisle_cost, aisle_G, aisle_segments):
    """
    qty를 vehicle capacity 이하 청크로 쪼개서 (pickup->DEPOT delivery) 쌍을 만든다.
    coords: [ (x,y,z) ... ]  (index 0은 DEPOT)
    pd_pairs: [(pickup_index, delivery_index), ...]
    """
    # 좌표 배열 ( 0 = DEPOT)
    coords = [(float(depot_coord[0]), float(depot_coord[1]), float(depot_coord[2]))]
    # P&D 페어 목록
    pd_pairs = []
    # 각 노드 타입/메타
    node_meta = [{"type":"depot","location_id":"DEPOT"}]

    def add_pd_chunk(loc_id, x, y, z, chunk):
        # pickup
        p_idx = len(coords)
        coords.append((x,y,z))
        node_meta.append({"type":"pickup","location_id":loc_id,"chunk":int(chunk)})
        # delivery ( at depot, 별도 노드)
        d_idx = len(coords)
        coords.append((depot_coord[0], depot_coord[1], depot_coord[2]))
        node_meta.append({"type":"delivery", "location_id":"DEPOT","chunk":int(chunk)})
        pd_pairs.append((p_idx, d_idx))

    max_cap = max(int(c) for c in vehicle_caps) if vehicle_caps else 1

    for _, r in targets_df.iterrows():
        loc_id = r["location_id"]
        x, y, z = float(r["x"]), float(r["y"]), float(r["z"])
        demand = int(r["demand"])
        # capacity보다 큰 수요는 청크로 분할 (예: demand=5, cap=2 -> 2,2,1)
        q = demand
        while q > 0:
            take = min(q, max_cap)
            add_pd_chunk(loc_id, x, y, z, take)
            q -= take

    # 거리행렬 (유클리드/맨해튼 대신 통로 최단거리도 지원)
    # 기존 헬퍼 재사용을 위해 nodes 모양으로 임시 변환
    nodes_tmp = [{"x":coords[i][0], "y":coords[i][1], "z":coords[i][2]} for i in range(len(coords))]
    if use_aisle_cost and aisle_G is not None:
        dist_mat = build_distance_matrix_aisles(nodes_tmp, aisle_G, aisle_segments)
    else:
        # 간단히 유클리드/맨해튼 중 하나를 쓰고 싶다면 build_distance_matrix 재사용
        dist_mat = build_distance_matrix(
            [{"x":c[0],"y":c[1],"z":c[2]} for c in coords], metric="euclid"
        )

    return coords, pd_pairs, node_meta, dist_mat

def solve_shuttle_pd(coords, pd_pairs, vehicle_caps, dist_mat, time_limit_sec=10):
    """
    P&D 왕복 모드 풀이.
    - depot index = 0
    - pickup에서 capacity 증가(+chunk), delivery에서 감소(-chunk)하도록 Capacity dimension 구성
      (여기서는 각 노드의 '수요'를 따로 두지 않고, P&D 순서 제약만 씀)
      ※ OR-Tools는 AddPickupAndDelivery 호출 시 capacity 누적은 CumulVar을 통해 관리되므로,
        실제 적재량 증감은 CumulVar 불변식을 통해 강제된다. (Arc cost와 무관)
    """
    from ortools.constraint_solver import pywrapcp, routing_enums_pb2

    num_vehicles = len(vehicle_caps)
    manager = pywrapcp.RoutingIndexManager(len(coords), num_vehicles, 0)
    routing = pywrapcp.RoutingModel(manager)

    # 거리 콜백
    def dist_cb(from_index, to_index):
        a = manager.IndexToNode(from_index)
        b = manager.IndexToNode(to_index)
        return dist_mat[a][b]
    transit = routing.RegisterTransitCallback(dist_cb)
    routing.SetArcCostEvaluatorOfAllVehicles(transit)

    # Capacity dimension: pickup에서 +1~chunk, delivery에서 -1~-chunk가 되도록
    # 간단한 방법: 각 노드 수요를 0으로 두고, pickup/delivery 쌍에서 CumulVar 제약으로 순서/용량을 제어
    # -> OR-Tools의 표준 방식: AddPickupAndDelivery는 CumulVar(capacity) 순서를 강제.
    # 다만 "청크 크기"를 반영하려면, 각 pickup/delivery 쌍에 demand를 부여해야함.
    # => 여기서는 Demand 배열을 만들어 Capacity dimension에 반영.
    demands = [0]*len(coords)
    # pd_pairs의 pickup,delivery를 알 수 있으므로, pickup에 +chunk, delivery에 -chunk 설정
    # 다만 AddDimensionWithVehicleCapacity는 음수 수요를 직접 받지 않으므로,
    # 일반 패턴은 "pickup에서 +chunk"만 demand로 두고, delivery는 0으로 두되,
    # CumulVar(p) <= CumulVar(d) 로 pickup-then-delivery 순서를 강제.
    # 실제 언로드는 depot 방문으로 표현되고, capacity는 pickup에서만 증가하는 식으로 운용.
    # -> 이 방식이면 'depot에서 용량이 다시 0'이 되는 모델은 아니지만, 경로가 depot으로 돌아가는 동기를 Arc 비용이 만든다.
    #
    # 더 엄밀히 "delivery에서 줄어든다" 모델을 원하면,
    # OR-Tools의 예제처럼 '수요=0'로 두고, AddPickupAndDelivery + capacity cumul relation으로 처리하는게 보편적이다.
    # 여기서는 간단/안정성을 위해 '수요=1' (chunk 수만큼 동일 좌표 pickup이 생김) 모델을 권장.
    #
    # => 우리는 이미 chunk 단위로 pickup 노드를 "여러 개" 만들었음(청크 분할).
    #    따라서 각 pickup의 demand=1, delivery 노드는 demand=0 으로 두면 충분.
    #    (delivery는 단지 순서와 동일 차량 제약을 강제하는 용도)
    #    이렇게 하면 Capacity dimension은 "한 번에 실을 수 있는 단위 수"를 강제하고,
    #    depot 왕복은 비용/경로 최적화에서 스스로 선택(보통 돌아감).
    is_pick = [False]*len(coords)
    for (p_idx, d_idx) in pd_pairs:
        is_pick[p_idx] = True
    for i in range(len(coords)):
        demands[i] = 1 if is_pick[i] else 0

    def demand_cb(from_index):
        node = manager.IndexToNode(from_index)
        return demands[node]
    dem_idx = routing.RegisterUnaryTransitCallback(demand_cb)
    routing.AddDimensionWithVehicleCapacity(
        dem_idx, 0, list(map(int, vehicle_caps)), True, "Capacity"
    )

    # P&D 제약
    cap = routing.GetDimensionOrDie("Capacity")
    for (p_idx, d_idx) in pd_pairs:
        p = manager.NodeToIndex(p_idx)
        d = manager.NodeToIndex(d_idx)
        routing.AddPickupAndDelivery(p, d)
        routing.solver().Add(routing.VehicleVar(p) == routing.VehicleVar(d)) # 동일 차량
        routing.solver().Add(cap.CumulVar(p) <= cap.CumulVar(d))  # 픽업 -> 딜리버리 순서

    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    params.time_limit.seconds = int(time_limit_sec)

    solution = routing.SolveWithParameters(params)
    if not solution:
        return None, None

    routes, total_cost = [], 0
    for v in range(num_vehicles):
        index = routing.Start(v)
        seq, cost = [], 0
        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            seq.append(node)
            nxt = solution.Value(routing.NextVar(index))
            cost += routing.GetArcCostForVehicle(index, nxt, v)
            index = nxt
        seq.append(manager.IndexToNode(index))
        routes.append({"vehicle_id": v, "node_seq": seq, "cost": cost})
        total_cost += cost
    return routes, total_cost


# ---------- aisle centerline loader / graph ----------
def _normalize_seg(x1,y1,x2,y2):
    # order endpoints for stable splitting (axis-aligned only)
    if x1 == x2:
        if y1 > y2: y1, y2 = y2, y1
    else:
        if x1 > x2: x1, x2 = x2, x1
    return float(x1), float(y1), float(x2), float(y2)

def load_axis_aligned_segments(csv_path):
    segs = []
    with open(csv_path, "r", encoding="utf-8") as f:
        rdr = csv.DictReader(f)
        for r in rdr:
            x1, y1 = float(r["x1"]), float(r["y1"])
            x2, y2 = float(r["x2"]), float(r["y2"])
            if not (x1 == x2 or y1 == y2):
                raise SystemExit("aisles.csv의 모든 선분은 축정렬(x1==x2 또는 y1==y2)이어야 합니다.")
            segs.append((r.get("segment_id", ""), x1, y1, x2, y2))
    return segs

def build_aisle_graph_axis_aligned(segments):
    """
    - 모든 선분의 끝점 노드 추가
    - 세로-가로 교차점 노드 추가
    - 교차/끝점을 기준으로 선분을 조각으로 나눠 엣지 생성
    """
    norm = []
    for sid,x1,y1,x2,y2 in segments:
        x1,y1,x2,y2 = _normalize_seg(x1,y1,x2,y2)
        norm.append((sid,x1,y1,x2,y2))

    nodes = set()
    for _,x1,y1,x2,y2 in norm:
        nodes.add((x1,y1)); nodes.add((x2,y2))

    verts = [s for s in norm if s[1]==s[3]]
    horzs = [s for s in norm if s[2]==s[4]]
    # intersections
    for _, xv, y1, _, y2 in verts:
        for _, x1, yh, x2, _ in horzs:
            if (x1 <= xv <= x2) and (y1 <= yh <= y2):
                nodes.add((xv, yh))

    G = nx.Graph()
    for (x,y) in nodes:
        G.add_node((x,y), pos=(x,y))

    # vertical pieces
    for _, x, y1, _, y2 in verts:
        cuts = sorted([y for (xx,y) in nodes if xx==x and y1 <= y <= y2])
        for a,b in zip(cuts, cuts[1:]):
            w = abs(b-a)
            if w>0: G.add_edge((x,a),(x,b), weight=w)
    # horizontal pieces
    for _, x1, y, x2, _ in horzs:
        cuts = sorted([x for (x,yy) in nodes if yy==y and x1 <= x <= x2])
        for a,b in zip(cuts, cuts[1:]):
            w = abs(b-a)
            if w>0: G.add_edge((a,y),(b,y), weight=w)

    return G

def project_point_to_segments(x, y, segments):
    """
    모든 선분 후보에 대해 수직(클램프) 투영 → 최단을 반환
    """
    best = None
    best_d2 = float("inf")
    for sid,x1,y1,x2,y2 in segments:
        x1,y1,x2,y2 = _normalize_seg(x1,y1,x2,y2)
        if x1 == x2:       # vertical
            px = x1; py = min(max(y, y1), y2)
        else:              # horizontal
            py = y1; px = min(max(x, x1), x2)
        d2 = (px-x)**2 + (py-y)**2
        if d2 < best_d2:
            best_d2 = d2
            best = (sid, (px, py))
    return best  # (segment_id, (px,py))

def insert_projection_node(G, proj_xy):
    """
    proj_xy가 중간점이면 해당 엣지를 두 조각으로 분할하여 노드 삽입.
    이미 동일 좌표 노드가 있으면 재사용.
    """
    px, py = proj_xy
    key = (float(px), float(py))
    if key in G:
        return key

    # 찾아서 분할
    for u,v,data in list(G.edges(data=True)):
        x1,y1 = G.nodes[u]["pos"]; x2,y2 = G.nodes[v]["pos"]
        # vertical edge
        if x1 == x2 == px and min(y1,y2) < py < max(y1,y2):
            w1, w2 = abs(py - y1), abs(y2 - py)
            G.remove_edge(u,v)
            G.add_node(key, pos=(px,py))
            G.add_edge(u, key, weight=w1)
            G.add_edge(key, v, weight=w2)
            return key
        # horizontal edge
        if y1 == y2 == py and min(x1,x2) < px < max(x1,x2):
            w1, w2 = abs(px - x1), abs(x2 - px)
            G.remove_edge(u,v)
            G.add_node(key, pos=(px,py))
            G.add_edge(u, key, weight=w1)
            G.add_edge(key, v, weight=w2)
            return key

    # 안전장치: 정확히 엣지를 못 찾은 경우, 가장 가까운 노드와 연결
    G.add_node(key, pos=(px,py))
    nodes = list(G.nodes())
    nodes.sort(key=lambda n: (n[0]-px)**2 + (n[1]-py)**2)
    for n in nodes[:2]:
        dist = ((n[0]-px)**2 + (n[1]-py)**2) ** 0.5
        G.add_edge(key, n, weight=dist)
    return key

# ---------- distance via aisles ----------
def build_distance_matrix_aisles(nodes, aisle_graph, aisle_segments):
    """
    - 각 노드를 통로에 투영 후 그래프에 삽입 (캐시)
    - planar = aisle shortest path length
    - cost = planar + |Δz|
    """
    G = aisle_graph  # mutate ok
    n = len(nodes)
    mat = [[0]*n for _ in range(n)]

    # cache: node_index -> projected node key in G
    proj_cache = {}

    def get_proj(idx):
        if idx in proj_cache:
            return proj_cache[idx]
        x, y = nodes[idx]["x"], nodes[idx]["y"]
        _, (px,py) = project_point_to_segments(x, y, aisle_segments)
        key = insert_projection_node(G, (px,py))
        proj_cache[idx] = key
        return key

    for i in range(n):
        for j in range(n):
            if i == j: continue
            ni = get_proj(i); nj = get_proj(j)
            zi, zj = nodes[i]["z"], nodes[j]["z"]
            try:
                planar = nx.dijkstra_path_length(G, ni, nj, weight="weight")
            except nx.NetworkXNoPath:
                planar = float("inf")
            if planar == float("inf"):
                mat[i][j] = int(1e9)  # 금지
            else:
                mat[i][j] = int(round(planar + abs(zj - zi)))
    return mat

# ------OR-Tools VRP--------
def solve_vrp(nodes, distance_matrix, vehicle_caps, time_limit_sec=10):
    # Single depot at index 0
    num_vehicles = len(vehicle_caps)
    manager = pywrapcp.RoutingIndexManager(len(nodes), num_vehicles, 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_cb(from_index, to_index):
        a = manager.IndexToNode(from_index)
        b = manager.IndexToNode(to_index)
        return distance_matrix[a][b]

    transit_idx = routing.RegisterTransitCallback(distance_cb)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_idx)

    demands = [n["demand"] for n in nodes]

    def demand_cb(from_index):
        node = manager.IndexToNode(from_index)
        return demands[node]

    demand_idx = routing.RegisterUnaryTransitCallback(demand_cb)
    routing.AddDimensionWithVehicleCapacity(
        demand_idx,
        0,  # slack
        list(map(int, vehicle_caps)),
        True,
        "Capacity"
    )

    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    params.time_limit.seconds = int(time_limit_sec)

    solution = routing.SolveWithParameters(params)
    if not solution:
        return None, None

    routes = []
    total_cost = 0
    for v in range(num_vehicles):
        index = routing.Start(v)
        seq = []
        route_cost = 0
        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            seq.append(node)
            nxt = solution.Value(routing.NextVar(index))
            route_cost += routing.GetArcCostForVehicle(index, nxt, v)
            index = nxt
        seq.append(manager.IndexToNode(index))
        total_cost += route_cost
        routes.append({"vehicle_id": v, "node_seq": seq, "cost": route_cost})

    return routes, total_cost

# -------- output helpers ------------
def compute_cum_cost(out_df, distance_matrix):
    out_df = out_df.sort_values(["vehicle_id", "step"]).copy()
    cum = []
    prev = []
    for v, g in out_df.groupby("vehicle_id"):
        c = 0
        prev_node = None
        for _, row in g.iterrows():
            if prev_node is not None:
                c += distance_matrix[prev_node][row["node_index"]]
            cum.append(c)
            prev_node = row["node_index"]
    out_df["route_cost_cum"] = cum
    return out_df

def add_visit_order(out_df):
    # vehicle_id 별로 방문 순서 추가
    out_df = out_df.sort_values(["vehicle_id", "step"]).copy()
    visit_order = []
    for v, g in out_df.groupby("vehicle_id"):
        order = 0
        for _, row in g.iterrows():
            if row["location_id"] == "DEPOT":
                visit_order.append(None) # depot은 방문 순서 제외
            else:
                order += 1
                visit_order.append(order)
        # visit_order.extend(g["node_index"].tolist())
    out_df["visit_order"] = visit_order
    return out_df

def polyline_between(aisle_graph, a_xy, b_xy, aisle_segments):
    # a_xy, b_xy: (x,y)
    G = aisle_graph
    _, a_proj = project_point_to_segments(a_xy[0], a_xy[1], aisle_segments)
    na = insert_projection_node(G, a_proj)
    _, b_proj = project_point_to_segments(b_xy[0], b_xy[1], aisle_segments)
    nb = insert_projection_node(G, b_proj)
    try:
        path = nx.dijkstra_path(G, na, nb, weight="weight")
    except nx.NetworkXNoPath:
        return [a_xy, b_xy]
    pts = [G.nodes[p]["pos"] for p in path]
    # 중복 좌표 제거
    dedup = [pts[0]]
    for p in pts[1:]:
        if p != dedup[-1]:
            dedup.append(p)
    return dedup

def save_2d_plots(out_df, aisle_G, aisle_segments, out_path, title="2D Picking Routes"):
    """통합 2D 플롯 + 차량별 2D 플롯 저장."""
    import matplotlib.pyplot as plt

    # --- 통합 2D ---
    fig, ax = plt.subplots(figsize=(8, 7))

    # 통로(연한 회색)
    if aisle_G is not None:
        for u, v in aisle_G.edges():
            x1, y1 = aisle_G.nodes[u]["pos"]; x2, y2 = aisle_G.nodes[v]["pos"]
            ax.plot([x1, x2], [y1, y2], linewidth=0.8, color="#BBBBBB", zorder=1)

    # 선반(피킹 좌표) = 검은 점 (중복 제거)
    picks = out_df[out_df["location_id"] != "DEPOT"][["x","y"]].drop_duplicates()
    if len(picks):
        ax.scatter(picks["x"], picks["y"], s=14, color="black", alpha=0.7, label="Shelves", zorder=2)

    # DEPOT = 삼각형
    dep = out_df[out_df["location_id"] == "DEPOT"][["x","y"]].drop_duplicates().head(1)
    if len(dep):
        ax.scatter(dep["x"], dep["y"], s=70, marker="^", label="DEPOT", zorder=3)

    # 차량 경로(차량별 1색, 통로 폴리라인 사용)
    for v, g in out_df.groupby("vehicle_id"):
        g = g.sort_values("step").reset_index(drop=True)
        first = True
        for i in range(len(g) - 1):
            a = (g.loc[i, "x"], g.loc[i, "y"])
            b = (g.loc[i+1, "x"], g.loc[i+1, "y"])
            if aisle_G is not None:
                pts = polyline_between(aisle_G, a, b, aisle_segments)
                xs, ys = zip(*pts)
            else:
                xs, ys = (a[0], b[0]), (a[1], b[1])
            ax.plot(xs, ys, linewidth=2.0,
                    label=f"Forklift {int(v+1)}" if first else None, zorder=4)
            first = False

        # 방문순서(DEPOT 제외)
        gp = g[g["location_id"] != "DEPOT"]
        for _, row in gp.iterrows():
            if pd.notna(row.get("visit_order", None)):
                ax.text(row["x"], row["y"], str(int(row["visit_order"])),
                        fontsize=9, ha="center", va="center", zorder=5)

    ax.set_title(title)
    ax.set_xlabel("X"); ax.set_ylabel("Y")
    ax.set_aspect("equal", adjustable="box")
    ax.legend(loc="upper right", frameon=False)
    fig.tight_layout()
    fig.savefig(out_path.with_name("picking_routes_2d.png"), dpi=200)
    plt.close(fig)

    # --- 차량별 2D ---
    for v, g in out_df.groupby("vehicle_id"):
        g = g.sort_values("step").reset_index(drop=True)
        fig_v, ax_v = plt.subplots(figsize=(6, 5))

        # 통로
        if aisle_G is not None:
            for u, w in aisle_G.edges():
                x1, y1 = aisle_G.nodes[u]["pos"]; x2, y2 = aisle_G.nodes[w]["pos"]
                ax_v.plot([x1, x2], [y1, y2], linewidth=0.8, color="#BBBBBB", zorder=1)

        # 선반
        picks_v = g[g["location_id"] != "DEPOT"][["x","y"]].drop_duplicates()
        if len(picks_v):
            ax_v.scatter(picks_v["x"], picks_v["y"], s=14, color="black", alpha=0.7, label="Shelves", zorder=2)

        # DEPOT
        dep_v = g[g["location_id"] == "DEPOT"][["x","y"]].drop_duplicates().head(1)
        if len(dep_v):
            ax_v.scatter(dep_v["x"], dep_v["y"], s=70, marker="^", label="DEPOT", zorder=3)

        # 경로
        for i in range(len(g) - 1):
            a = (g.loc[i, "x"], g.loc[i, "y"])
            b = (g.loc[i+1, "x"], g.loc[i+1, "y"])
            if aisle_G is not None:
                pts = polyline_between(aisle_G, a, b, aisle_segments)
                xs, ys = zip(*pts)
            else:
                xs, ys = (a[0], b[0]), (a[1], b[1])
            ax_v.plot(xs, ys, linewidth=2.2, zorder=4)

        # 방문순서
        gp_v = g[g["location_id"] != "DEPOT"]
        for _, row in gp_v.iterrows():
            if pd.notna(row.get("visit_order", None)):
                ax_v.text(row["x"], row["y"], str(int(row["visit_order"])),
                          fontsize=9, ha="center", va="center", zorder=5)

        ax_v.set_title(f"Forklift {int(v+1)} — 2D Aisle Path")
        ax_v.set_xlabel("X"); ax_v.set_ylabel("Y")
        ax_v.set_aspect("equal", adjustable="box")
        ax_v.legend(loc="upper right", frameon=False)
        fig_v.tight_layout()
        png_path = out_path.with_name(f"route_vehicle_{int(v+1)}_2d.png")
        fig_v.savefig(png_path, dpi=200)
        plt.close(fig_v)
        print(f"[OK] vehicle {int(v+1)} 2D PNG 저장: {png_path.name}")


# ---------main -----------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--locations", default="./input/locations_master_sample.csv", help="locations_master.csv path")
    ap.add_argument("--picks", default="./input/pick_list_sample.csv", help="pick_list.csv path")
    ap.add_argument("--forklifts", default="./input/forklifts_sample.csv", help="forklifts.csv path (optional)")
    ap.add_argument("--out", default="./output/vrp_result.xlsx", help="Output Excel filename")
    ap.add_argument("--metric", choices=["euclid", "manhattan"], default="euclid", help="Distance metric")
    ap.add_argument("--time_limit", type=int, default=10, help="Solver time limit (seconds)")
    ap.add_argument("--no_plot", action="store_true", help="Disable 3D plotting")

    # ap.add_argument("--arrows", action="store_true", help="Draw arrow heads on route edges")
    # ap.add_argument("--aisle_x", type=str, default="", help="세로 통로의 x 좌표들, 예: '2,6,10,14'")
    # ap.add_argument("--crossings_y", type=str, default="", help="가로 통로(y축 교차 허용) y 좌표들, 예: '0,30,60,90'")
    # ap.add_argument("--y_min", type=float, default=None, help="세로 통로의 시작 y (없으면 데이터로 추정)")
    # ap.add_argument("--y_max", type=float, default=None, help="세로 통로의 끝 y (없으면 데이터로 추정)")
    # ap.add_argument("--use_corridor_cost", action="store_true", help="거리행렬을 통로 최단거리로 계산")

    # NEW: aisle network
    ap.add_argument("--aisles", type=str, default="", help="축정렬 통로 CSV (segment_id,x1,y1,x2,y2)")
    ap.add_argument("--use_aisle_cost", action="store_true", help="VRP 비용을 통로 최단거리로 사용")
    ap.add_argument("--arrows", action="store_true", help="플롯에 방향 화살표")

    ap.add_argument("--auto_aisles", action="store_true", help="로케이션 좌표로 통로를 자동 생성")
    ap.add_argument("--aisles_out", type=str, default="", help="자동 생성 통로를 csv로 저장할 경로(옵션)")
    ap.add_argument("--plot2d", action="store_true", help="2D 통로 기반 플롯(통합+차량별) PNG로 저장")

    # p&d(pick-up and delivery)
    ap.add_argument("--shuttle", action="store_true", help="P&D 왕복 모드: qty를 capacity 이하 청크로 쪼개 (픽업, DEPOT 딜리버리) 쌍으로 모델링")

    args = ap.parse_args()

    loc_path = Path(args.locations)
    pick_path = Path(args.picks)
    fk_path = Path(args.forklifts)

    if not loc_path.exists():
        raise SystemExit(f"locations 파일이 없습니다: {loc_path}")
    if not pick_path.exists():
        raise SystemExit(f"picks 파일이 없습니다: {pick_path}")

    loc_df = pd.read_csv(loc_path)
    req_df = pd.read_csv(pick_path)

    if "qty" not in req_df.columns:
        req_df["qty"] = 1

    # Aggregate duplicate pick lines by location_id
    demand_df = req_df.groupby("location_id", as_index=False)["qty"].sum().rename(columns={"qty": "demand"})

    # Must have a DEPOT location
    if "DEPOT" not in set(loc_df["location_id"]):
        raise SystemExit("locations_master.csv에 'DEPOT' location_id가 필요합니다.")

    # Join to get coordinates
    targets_df = demand_df.merge(loc_df, on="location_id", how="inner")
    missing = set(demand_df["location_id"]) - set(targets_df["location_id"])
    if missing:
        raise SystemExit(f"로케이션 마스터에 없는 피킹 위치: {sorted(list(missing))[:5]} ... 총 {len(missing)}개")

    # Build node list: depot first, then pick nodes
    depot_row = loc_df[loc_df["location_id"] == "DEPOT"].iloc[0]
    nodes = [{
        "type": "depot",
        "location_id": "DEPOT",
        "x": float(depot_row["x"]), "y": float(depot_row["y"]), "z": float(depot_row["z"]),
        "demand": 0
    }]
    for _, r in targets_df.iterrows():
        nodes.append({
            "type": "pick",
            "location_id": r["location_id"],
            "x": float(r["x"]), "y": float(r["y"]), "z": float(r["z"]),
            "demand": int(r["demand"]),
        })

    # forklifts
    if fk_path.exists():
        fk_df = pd.read_csv(fk_path)
        if "capacity" not in fk_df.columns:
            fk_df["capacity"] = targets_df["demand"].sum()
        vehicle_caps = fk_df["capacity"].tolist()
    else:
        # default: 3 forklifts with large capacity
        vehicle_caps = [10**9, 10**9, 10**9]

    # aisles
    aisle_segments = None
    aisle_G = None
    if args.auto_aisles:
        # locations 기반 자동 생성
        # loc_df는 이미 읽혀 있음
        auto_segs = auto_build_aisle_segments_from_locations(loc_df)
        aisle_segments = auto_segs
        if args.aisles_out:
            import csv, pathlib
            pathlib.Path(args.aisles_out).parent.mkdir(parents=True, exist_ok=True)
            with open(args.aisles_out, "w", encoding="utf-8-sig", newline="") as f:
                w = csv.writer(f)
                w.writerow(["segment_id","x1","y1","x2","y2"])
                for sid,x1,y1,x2,y2 in auto_segs:
                    w.writerow([sid,x1,y1,x2,y2])
            print(f"[OK] 자동 생성 통로 CSV 저장: {Path(args.aisles_out).resolve()}")
        aisle_G = build_aisle_graph_axis_aligned(aisle_segments)

    elif args.aisles:
        aisle_segments = load_axis_aligned_segments(args.aisles)
        aisle_G = build_aisle_graph_axis_aligned(aisle_segments)

    # aisles 생성 직후에 임시 로그 추가
    if aisle_G is not None:
        print(f"[Aisles] segments={len(aisle_segments)}, nodes={aisle_G.number_of_nodes()}, edges={aisle_G.number_of_edges()}")

    # ---- SHUTTLE 분기 (P&D 왕복) -----
    if args.shuttle:
        depot_coord = (float(depot_row["x"]), float(depot_row["y"]), float(depot_row["z"]))
        # targets_df: location_id,x,y,z,demand 가 이미 있음
        coords, pd_pairs, node_meta, dist_mat = build_pd_problem(
            targets_df, depot_coord, vehicle_caps,
            use_aisle_cost=args.use_aisle_cost, aisle_G=aisle_G, aisle_segments=aisle_segments
        )
        # 푼다
        routes, total_cost = solve_shuttle_pd(coords, pd_pairs, vehicle_caps, dist_mat, time_limit_sec=args.time_limit)
        if routes is None:
            raise SystemExit("해결 불가(Shuttle P&D). capacity/시간 제한/통로 연결을 확인하세요.")

        # 출력 테이블 구성 (coords / node_meta 기반)
        rows = []
        for r in routes:
            for step, node_idx in enumerate(r["node_seq"]):
                loc_id = node_meta[node_idx]["location_id"] if node_idx < len(node_meta) else "UNK"
                x,y,z = coords[node_idx]
                rows.append({
                    "vehicle_id": r["vehicle_id"] + 1,
                    "step": step,
                    "node_index": node_idx,
                    "location_id": loc_id,
                    "x": x, "y": y, "z": z,
                    "demand": 1 if node_meta[node_idx].get("type")=="pickup" else 0,
                })
        out_df = pd.DataFrame(rows).sort_values(["vehicle_id","step"]).reset_index(drop=True)
        # 누적비용/방문순서
        # Shuttle용 compute는 간단히 인접 간선으로 누적합
        cum = []
        for v, g in out_df.groupby("vehicle_id"):
            c=0; prev=None
            for i, row in g.iterrows():
                if prev is not None:
                    c += dist_mat[prev][row["node_index"]]
                cum.append(c); prev=row["node_index"]
        out_df["route_cost_cum"] = cum
        out_df = add_visit_order(out_df)

        # Summary
        summary_rows = [{"vehicle_id": r["vehicle_id"]+1,
                        "stops_including_depot": len(r["node_seq"]),
                        "route_cost": r["cost"]} for r in routes]
        summary_df = pd.DataFrame(summary_rows)
        summary_df.loc["TOTAL","route_cost"] = summary_df["route_cost"].sum()

        # Save & Plot
        out_path = Path(args.out); out_path.parent.mkdir(parents=True, exist_ok=True)
        with pd.ExcelWriter(out_path, engine="xlsxwriter") as w:
            out_df.to_excel(w, index=False, sheet_name="routes")
            summary_df.to_excel(w, index=True, sheet_name="summary")
        print(f"[OK] (Shuttle) Excel 저장: {out_path.resolve()}")
        print(f"[OK] (Shuttle) 총 비용: {int(total_cost)}")

        # 2D 플롯 저장 (통합 + 차량별)
        if args.plot2d:
            try:
                save_2d_plots(out_df, aisle_G, aisle_segments, out_path, title="2D Picking Routes (Shuttle)")
            except Exception as e:
                print(f"[WARN] 2D 플롯 저장 중 오류: {e}")


        # 지게차별 경로 CSV 자동 저장
        for v, g in out_df.groupby("vehicle_id"):
            g_sorted = g.sort_values("step")
            path_csv = out_path.with_name(f"route_vehicle_{int(v+1)}.csv")
            g_sorted[["step","location_id","x","y","z","route_cost_cum"]].to_csv(path_csv, index=False)
            print(f"[OK] vehicle {int(v+1)} 경로 CSV: {path_csv.name}")

        # 기존 플롯 블록 재사용하려면, 아래처럼 간단히 coords/out_df로 그리면 됨
        if HAS_MPL and not args.no_plot:
            # ----메인 3D 플롯 (통로기반) ---------
            fig = plt.figure()
            ax = fig.add_subplot(111, projection="3d")

            # 통로 센터라인 (z=0 표시)
            if aisle_G is not None:
                for u,v in aisle_G.edges():
                    x1,y1 = aisle_G.nodes[u]["pos"]; x2,y2 = aisle_G.nodes[v]["pos"]
                    ax.plot([x1,x2],[y1,y2],[0,0], linewidth=0.7)
            # 노드 산점
            depot_mask = out_df["location_id"]=="DEPOT"
            ax.scatter(out_df.loc[~depot_mask,"x"], out_df.loc[~depot_mask,"y"], out_df.loc[~depot_mask,"z"], s=18, label="Nodes")
            ax.scatter(out_df.loc[depot_mask,"x"],  out_df.loc[depot_mask,"y"],  out_df.loc[depot_mask,"z"],  s=80, marker="^", label="DEPOT")
            
            # 차량별 경로(통로 따라 굽이치도록)
            for v, g in out_df.groupby("vehicle_id"):
                g = g.sort_values("step").reset_index(drop=True)
                for i in range(len(g)-1):
                    a = (g.loc[i,"x"], g.loc[i,"y"], g.loc[i,"z"])
                    b = (g.loc[i+1,"x"], g.loc[i+1,"y"], g.loc[i+1,"z"])

                    # 통로 센터라인(바닥z=0레이어)
                    if aisle_G is not None:
                        pts = polyline_between(aisle_G, (a[0],a[1]), (b[0],b[1]), aisle_segments)
                        xs, ys = zip(*pts); zs = [a[2]]*len(xs)
                        ax.plot(xs, ys, zs, linewidth=1.6, label=None if i>0 else f"Forklift {v}")
                        # 총 이동(도착점에서 수직선)
                        if b[2] != a[2]:
                            ax.plot([b[0],b[0]],[b[1],b[1]],[a[2],b[2]], linewidth=1.0)
                    else:
                        ax.plot([a[0],b[0]],[a[1],b[1]],[a[2],b[2]], linewidth=1.6, label=None if i>0 else f"Forklift {v}")

            # 방문 순서 라벨 (DEPOT 제외)
            gp = out_df[out_df["location_id"] != "DEPOT"]
            for _, row in gp.iterrows():
                if pd.notna(row.get("visit_order", None)):
                    ax.text(row["x"], row["y"], row["z"], str(int(row["visit_order"])),
                            fontsize=9, ha="center", va="center")
                    
            ax.set_title("3D Picking Routes (Shuttle P&D)")
            ax.set_xlabel("X")
            ax.set_ylabel("Y")
            ax.set_zlabel("Z")
            ax.legend()
            plt.tight_layout()
            # plt.show()

            # ----------- (1) 지게차별 개별 PNG 저장 ------------------
            for v, g in out_df.groupby("vehicle_id"):
                g = g.sort_values("step").reset_index(drop=True)
                
                fig_v = plt.figure(figsize=(6,5))
                ax_v = fig.add_subplot(111, projection = "3d")

                # 통로 센터라인
                if aisle_G is not None:
                    for u, w in aisle_G.edges():
                        x1, y1 = aisle_G.nodes[u]["pos"]
                        x1, y2 = aisle_G.nodes[w]["pos"]
                        ax_v.plot([x1,x2], [y1,y2],[0, 0], linewidth=0.7)
                
                # 경로 (통로 기반 폴리라인)
                for i in range(len(g) - 1):
                    a = (g.loc[i, "x"],   g.loc[i, "y"],   g.loc[i, "z"])
                    b = (g.loc[i+1, "x"], g.loc[i+1, "y"], g.loc[i+1, "z"])
                    if aisle_G is not None:
                        pts = polyline_between(aisle_G, (a[0], a[1]), (b[0], b[1]), aisle_segments)
                        xs, ys = zip(*pts); zs = [a[2]] * len(xs)
                        ax_v.plot(xs, ys, zs, linewidth=1.8)
                        if b[2] != a[2]:
                            ax_v.plot([b[0], b[0]], [b[1], b[1]], [a[2], b[2]], linewidth=1.2)
                    else:
                        ax_v.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], linewidth=1.8)

                # 노드/DEPOT 점
                depot_mask_v = g["location_id"] == "DEPOT"
                ax_v.scatter(g.loc[~depot_mask_v, "x"], g.loc[~depot_mask_v, "y"], g.loc[~depot_mask_v, "z"], s=20, label="Nodes")
                ax_v.scatter(g.loc[depot_mask_v,  "x"], g.loc[depot_mask_v,  "y"], g.loc[depot_mask_v,  "z"], s=80, marker="^", label="DEPOT")

                ax_v.set_title(f"Forklift {int(v+1)} (Aisle Path)")
                ax_v.set_xlabel("X"); ax_v.set_ylabel("Y"); ax_v.set_zlabel("Z")

                png_path = out_path.with_name(f"route_vehicle_{int(v+1)}.png")
                fig_v.savefig(png_path, dpi=150)
                plt.close(fig_v)
                print(f"[OK] vehicle {int(v+1)} PNG 저장: {png_path.name}")

            # 통로 그래프 csv 저장(out_df 기반)
            """
            vehicle_id별로 노드 인덱스 시퀀스를 꺼내 dist_mat로 총거리 합산
            """
            stats_rows = []
            for v, g in out_df.groupby("vehicle_id"):
                g_sorted = g.sort_values("step")
                seq = g_sorted["node_index"].tolist()  # 정수 노드 인덱스 목록
                total_dist = sum(dist_mat[seq[i]][seq[i+1]] for i in range(len(seq)-1))
                stops_non_depot = int((g_sorted["location_id"] != "DEPOT").sum())
                stats_rows.append({
                    "vehicle_id": int(v+1),
                    "stops_non_depot": stops_non_depot,
                    "total_distance": int(total_dist)
                })

            stats_df = pd.DataFrame(stats_rows).sort_values("vehicle_id")

            # 저장 경로
            stats_path = Path(args.out).with_name("aisle_graph_stats.csv")
            stats_df.to_csv(stats_path, index=False, encoding="utf-8-sig")
            print(f"[INFO] 통로 그래프 통계 저장 완료 -> {stats_path.name}")

            # 메인 그림 PNG 저장
            img_path = Path(args.out).with_name("picking_routes.png")
            plt.savefig(img_path, dpi=300)
            print(f"[INFO] 경로 이미지 저장 완료 -> {img_path.name}")

            plt.show()
     


        else:
            if not HAS_MPL: print("[INFO] matplotlib 미설치로 플롯 생략")
            if args.no_plot: print("[INFO] --no_plot 옵션으로 플롯 생략")

        return  # shuttle 모드 끝

    # distance matrix
    # dist_mat = build_distance_matrix(nodes, metric=args.metric)
    if args.use_aisle_cost and aisle_G is not None:
        dist_mat = build_distance_matrix_aisles(nodes, aisle_G, aisle_segments)
    else:
        dist_mat = build_distance_matrix(nodes, metric=args.metric)

    # solve
    routes, total_cost = solve_vrp(nodes, dist_mat, vehicle_caps, time_limit_sec=args.time_limit)
    if routes is None:
        raise SystemExit("해결 불가(Feasible solution not found). 제약 조건을 확인하세요.")
    
    
    # Build output rows
    rows = []
    for r in routes:
        seq = r["node_seq"]
        for step, node_idx in enumerate(seq):
            n = nodes[node_idx]
            rows.append({
                "vehicle_id": r["vehicle_id"] + 1,
                "step": step,
                "node_index": node_idx,
                "location_id": n["location_id"],
                "x": n["x"], "y": n["y"], "z": n["z"],
                "demand": n["demand"],
            })
    out_df = pd.DataFrame(rows)
    out_df = compute_cum_cost(out_df, dist_mat)
    out_df = add_visit_order(out_df)

    # Summary sheet
    summary_rows = []
    for r in routes:
        summary_rows.append({
            "vehicle_id": r["vehicle_id"] + 1,
            "stops_including_depot": len(r["node_seq"]),
            "route_cost": r["cost"]
        })
    summary_df = pd.DataFrame(summary_rows)
    summary_df.loc["TOTAL", "route_cost"] = summary_df["route_cost"].sum()

    # Save to Excel
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with pd.ExcelWriter(out_path, engine="xlsxwriter") as writer:
        out_df.to_excel(writer, index=False, sheet_name="routes")
        summary_df.to_excel(writer, index=True, sheet_name="summary")
    print(f"[OK] Excel 저장: {out_path.resolve()}")
    print(f"[OK] 총 비용: {int(total_cost)}")


    # 2D 플롯 저장 (통합 + 차량별)
    if args.plot2d:
        try:
            save_2d_plots(out_df, aisle_G, aisle_segments, out_path, title="2D Picking Routes")
        except Exception as e:
            print(f"[WARN] 2D 플롯 저장 중 오류: {e}")


    # Plot 3D
    if HAS_MPL and not args.no_plot:
        fig = plt.figure()
        ax = fig.add_subplot(111, projection="3d")

    #     # 1) 모든 노드 산점도 (depot은 크게, 픽킹 포인트는 작게)
    #     depot_mask = out_df["location_id"] == "DEPOT"
    #     picks_mask = ~depot_mask

    #     ax.scatter(out_df.loc[picks_mask, "x"],
    #                out_df.loc[picks_mask, "y"],
    #                out_df.loc[picks_mask, "z"],
    #                marker="o", s=20, label="Pick nodes")

    #     ax.scatter(out_df.loc[depot_mask, "x"],
    #                out_df.loc[depot_mask, "y"],
    #                out_df.loc[depot_mask, "z"],
    #                marker="^", s=80, label="DEPOT")

    #     # 차량별 경로 엣지(선) + (옵션) 화살표 + 방문 순서 라벨링
    #     for v, g in out_df.groupby("vehicle_id"):
    #         g = g.sort_values("step").reset_index(drop=True)

    #         # 엣지(선)으로 연결
    #         ax.plot(g["x"], g["y"], g["z"], marker="None", linewidth=1.5, label=f"Forklift {v}")

    #         # (옵션) 화살표: 연속 두 점 사이에 quiver로 방향 표시
    #         if args.arrows and len(g) > 1:
    #             for i in range(len(g) -1):
    #                 x0, y0, z0 = g.loc[i, ["x", "y", "z"]]
    #                 x1, y1, z1 = g.loc[i+1, ["x", "y", "z"]]
    #                 dx, dy, dz = (x1 - x0), (y1 - y0), (z1 - z0)
    #                 ax.quiver(x0, y0, z0, dx, dy, dz, length=1.0, arrow_length_ratio=0.1, normalize=False)

    #     ax.set_title("3D Picking Routes (OR-Tools VRP)")
    #     ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    #     ax.legend()
    #     plt.tight_layout()
    #     plt.show()
    # else:
    #     if not HAS_MPL:
    #         print("[INFO] matplotlib 미설치로 플롯을 건너뜁니다. `pip install matplotlib` 후 사용 가능.")
    #     if args.no_plot:
    #         print("[INFO] --no_plot 옵션으로 플롯을 건너뜁니다.")

        # draw aisle centerlines (z=0 레이어로 얇게)
        if aisle_G is not None:
            for u,v in aisle_G.edges():
                x1,y1 = aisle_G.nodes[u]["pos"]; x2,y2 = aisle_G.nodes[v]["pos"]
                ax.plot([x1,x2],[y1,y2],[0,0], linewidth=0.7)

        # scatter nodes
        depot_mask = out_df["location_id"] == "DEPOT"
        picks_mask = ~depot_mask
        ax.scatter(out_df.loc[picks_mask,"x"], out_df.loc[picks_mask,"y"], out_df.loc[picks_mask,"z"], s=18, label="Pick")
        ax.scatter(out_df.loc[depot_mask,"x"],  out_df.loc[depot_mask,"y"],  out_df.loc[depot_mask,"z"],  s=80, marker="^", label="DEPOT")

        # per-vehicle polylines
        for v, g in out_df.groupby("vehicle_id"):
            g = g.sort_values("step").reset_index(drop=True)
            for i in range(len(g)-1):
                a = (g.loc[i,"x"], g.loc[i,"y"], g.loc[i,"z"])
                b = (g.loc[i+1,"x"], g.loc[i+1,"y"], g.loc[i+1,"z"])
                if aisle_G is not None:
                    pts = polyline_between(aisle_G, (a[0],a[1]), (b[0],b[1]), aisle_segments)
                    xs, ys = zip(*pts); zs = [a[2]]*len(xs)
                    ax.plot(xs, ys, zs, linewidth=1.6, label=None if i>0 else f"Forklift {v}")
                    # vertical at destination if z changes
                    if b[2] != a[2]:
                        ax.plot([b[0],b[0]],[b[1],b[1]],[a[2],b[2]], linewidth=1.0)
                    # optional arrows
                    if args.arrows and len(xs) >= 2:
                        for k in range(len(xs)-1):
                            ax.quiver(xs[k], ys[k], zs[k], xs[k+1]-xs[k], ys[k+1]-ys[k], 0,
                                      length=1.0, arrow_length_ratio=0.1, normalize=False)
                else:
                    ax.plot([a[0],b[0]],[a[1],b[1]],[a[2],b[2]], linewidth=1.6, label=None if i>0 else f"Forklift {v}")

            # visit order labels
            gp = g[g["location_id"]!="DEPOT"]
            for _, row in gp.iterrows():
                if pd.notna(row.get("visit_order", None)):
                    ax.text(row["x"], row["y"], row["z"], str(int(row["visit_order"])),
                            fontsize=9, ha="center", va="center")

        ax.set_title("3D Picking Routes (Aisle-constrained)")
        ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
        ax.legend()
        plt.tight_layout()        
        plt.show()
    else:
        if not HAS_MPL:
            print("[INFO] matplotlib 미설치로 플롯을 건너뜁니다. `pip install matplotlib`")
        if args.no_plot:
            print("[INFO] --no_plot 옵션으로 플롯을 건너뜁니다.")

if __name__ == "__main__":
    main()
