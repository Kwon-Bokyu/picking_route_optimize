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
                    ax.plot(xs, ys, zs, linewidth=1.6, label=None if i>0 else f"Forklift {v+1}")
                    # vertical at destination if z changes
                    if b[2] != a[2]:
                        ax.plot([b[0],b[0]],[b[1],b[1]],[a[2],b[2]], linewidth=1.0)
                    # optional arrows
                    if args.arrows and len(xs) >= 2:
                        for k in range(len(xs)-1):
                            ax.quiver(xs[k], ys[k], zs[k], xs[k+1]-xs[k], ys[k+1]-ys[k], 0,
                                      length=1.0, arrow_length_ratio=0.1, normalize=False)
                else:
                    ax.plot([a[0],b[0]],[a[1],b[1]],[a[2],b[2]], linewidth=1.6, label=None if i>0 else f"Forklift {v+1}")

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
