import math
import pandas as pd
from pathlib import Path
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (needed for 3D)

# ------------------------------------------------
# 0) 파일 경로
# ------------------------------------------------
LOC_PATH = "./input/locations_master_csv__sample_.csv"   # location_id,x,y,z
PICK_PATH = "./input/pick_list_csv__sample_.csv"         # line_id,location_id,qty
FORKLIFT_PATH = None                # 없으면 None. 예: "forklifts.csv"
OUTPUT_XLSX = "./output/vrp_result.xlsx"

# ------------------------------------------------
# 1) 거리 함수 (필요 시 교체)
# ------------------------------------------------
def dist_euclid_3d(a, b):
    # a,b: (x,y,z)
    return int(round(math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)))

def dist_manhattan_3d(a, b):
    return int(round(abs(a[0]-b[0]) + abs(a[1]-b[1]) + abs(a[2]-b[2])))

# 필요하면 여기서 통로기반 거리로 바꿔치기
DIST_FN = dist_euclid_3d

# ------------------------------------------------
# 2) 데이터 로드 & 전처리
# ------------------------------------------------
loc_df = pd.read_csv(LOC_PATH)  # columns: location_id,x,y,z
req_df = pd.read_csv(PICK_PATH) # columns: line_id,location_id,qty

# qty 없는 경우 1로 처리
if "qty" not in req_df.columns:
    req_df["qty"] = 1

# 피킹 대상 로케이션 집계 (같은 위치 여러 줄이면 qty 합산)
demand_df = (
    req_df.groupby("location_id", as_index=False)["qty"]
    .sum()
    .rename(columns={"qty": "demand"})
)

# 좌표 조인
targets_df = demand_df.merge(loc_df, on="location_id", how="inner")
if len(targets_df) != len(demand_df):
    missing = set(demand_df["location_id"]) - set(targets_df["location_id"])
    if missing:
        raise ValueError(f"[에러] 로케이션 마스터에 없는 피킹 위치 존재: {list(missing)[:5]}... (총 {len(missing)}개)")

# ------------------------------------------------
# 3) 지게차(차량) 정의
# ------------------------------------------------
if FORKLIFT_PATH and Path(FORKLIFT_PATH).exists():
    fk_df = pd.read_csv(FORKLIFT_PATH)  # vehicle_id,start_location_id[,end_location_id,capacity]
    # start/end 좌표 붙이기
    fk_df = fk_df.merge(loc_df.add_prefix("start_"), left_on="start_location_id", right_on="start_location_id", how="left")
    if "end_location_id" in fk_df.columns:
        fk_df = fk_df.merge(loc_df.add_prefix("end_"), left_on="end_location_id", right_on="end_location_id", how="left")
    else:
        fk_df["end_location_id"] = fk_df["start_location_id"]
        fk_df["end_x"] = fk_df["start_x"]; fk_df["end_y"] = fk_df["start_y"]; fk_df["end_z"] = fk_df["start_z"]
    if "capacity" not in fk_df.columns:
        fk_df["capacity"] = targets_df["demand"].sum()  # 사실상 무제한
else:
    # 모든 지게차 공통 DEPOT 좌표를 강제로 넣고, 개수만 지정
    NUM_VEHICLES = 2
    DEPOT = {"x": 0, "y": 0, "z": 0}
    fk_df = pd.DataFrame({
        "vehicle_id": list(range(NUM_VEHICLES)),
        "start_location_id": ["DEPOT"]*NUM_VEHICLES,
        "end_location_id":   ["DEPOT"]*NUM_VEHICLES,
        "capacity":          [targets_df["demand"].sum()]*NUM_VEHICLES,
        "start_x": [DEPOT["x"]]*NUM_VEHICLES, "start_y": [DEPOT["y"]]*NUM_VEHICLES, "start_z": [DEPOT["z"]]*NUM_VEHICLES,
        "end_x":   [DEPOT["x"]]*NUM_VEHICLES, "end_y":   [DEPOT["y"]]*NUM_VEHICLES, "end_z":   [DEPOT["z"]]*NUM_VEHICLES,
    })

num_vehicles = len(fk_df)

# ------------------------------------------------
# 4) 노드 인덱싱
#    노드 0..(V-1) : 각 지게차의 시작(디포트) 노드 (OR-Tools는 차량별 depot 지원 방식에 따라 다룸)
#    이후  피킹 노드들
# ------------------------------------------------
# OR-Tools에서 차량별 서로 다른 depot/끝점을 쓰려면
# - IndexManager에 "depot" 하나만 주고, Start/End를 per-vehicle로 설정하는 방식을 사용할 수 없으므로
#   모델 생성 후 SetStart/SetEnd로 개별 지정하거나,
# - 더 간단히는 단일 depot로 만들고 차량별 start/end를 동일하게 맞추는 전략을 쓴다.
# 여기서는 "단일 depot 노드(0)"로 하고, 각 차량의 Start/End를 depot로 통일(일반적인 창고 시나리오)한다.
# 만약 차량별 상이한 start/end가 필요하면, dummy arcs/penalty 또는 Multi-depot 패턴으로 확장 필요.

# 단일 depot = 공통 출발점(첫 지게차의 start 좌표 사용) — 필요시 평균값/지정 좌표로 교체
depot_coord = (fk_df.iloc[0]["start_x"], fk_df.iloc[0]["start_y"], fk_df.iloc[0]["start_z"])

# 노드 리스트: [depot] + unique pick nodes
nodes = [{"type":"depot","location_id":"DEPOT","x":depot_coord[0],"y":depot_coord[1],"z":depot_coord[2],"demand":0}]
for _, r in targets_df.iterrows():
    nodes.append({
        "type": "pick",
        "location_id": r["location_id"],
        "x": r["x"], "y": r["y"], "z": r["z"],
        "demand": int(r["demand"])
    })

# ------------------------------------------------
# 5) 거리 행렬
# ------------------------------------------------
def build_distance_matrix(nodes):
    n = len(nodes)
    mat = [[0]*n for _ in range(n)]
    coords = [(n["x"], n["y"], n["z"]) for n in nodes]
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            mat[i][j] = DIST_FN(coords[i], coords[j])
    return mat

distance_matrix = build_distance_matrix(nodes)

# ------------------------------------------------
# 6) VRP 모델
# ------------------------------------------------
manager = pywrapcp.RoutingIndexManager(len(nodes), num_vehicles, 0)  # depot index = 0
routing = pywrapcp.RoutingModel(manager)

# 거리 콜백
def distance_cb(from_index, to_index):
    a = manager.IndexToNode(from_index)
    b = manager.IndexToNode(to_index)
    return distance_matrix[a][b]

transit_index = routing.RegisterTransitCallback(distance_cb)
routing.SetArcCostEvaluatorOfAllVehicles(transit_index)

# 수요(피스 수) -> Capacity Dimension
demands = [n["demand"] for n in nodes]
def demand_cb(from_index):
    node = manager.IndexToNode(from_index)
    return demands[node]
demand_index = routing.RegisterUnaryTransitCallback(demand_cb)
routing.AddDimensionWithVehicleCapacity(
    demand_index,
    0,  # slack
    list(map(int, fk_df["capacity"].tolist())),
    True,
    "Capacity"
)

# (원하면) 이동거리 제한도 추가 가능
# routing.AddDimension(transit_index, 0, 999999, True, "Distance")

# 탐색 파라미터
params = pywrapcp.DefaultRoutingSearchParameters()
params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
params.time_limit.seconds = 10  # 시간 제한 적당히

solution = routing.SolveWithParameters(params)
if not solution:
    raise RuntimeError("해결 불가(Feasible solution not found). 용량/노드/거리 제약을 점검하세요.")

# ------------------------------------------------
# 7) 해석 & 저장
# ------------------------------------------------
routes = []
for v in range(num_vehicles):
    index = routing.Start(v)
    path = []
    total_cost = 0
    carried = 0
    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        path.append(node)
        nxt = solution.Value(routing.NextVar(index))
        total_cost += routing.GetArcCostForVehicle(index, nxt, v)
        carried += demands[node]
        index = nxt
    path.append(manager.IndexToNode(index))
    routes.append({
        "vehicle_id": v,
        "node_seq": path,
        "cost": total_cost,
    })

# Excel 출력 테이블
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
            "route_cost_cum": None  # 아래에서 누적 계산 가능
        })

out_df = pd.DataFrame(rows)

# 각 차량별 누적 이동거리 계산(편의상 인접 간선 비용 합산)
def compute_cum_cost(df):
    df = df.sort_values(["vehicle_id", "step"]).copy()
    cum = []
    for v, g in df.groupby("vehicle_id"):
        c = 0
        prev_node = None
        for _, row in g.iterrows():
            if prev_node is not None:
                c += distance_matrix[prev_node][row["node_index"]]
            cum.append(c)
            prev_node = row["node_index"]
    df["route_cost_cum"] = cum
    return df

out_df = compute_cum_cost(out_df)
out_df.to_excel(OUTPUT_XLSX, index=False)
print(f"✅ Excel 저장 완료: {OUTPUT_XLSX}")

# ------------------------------------------------
# 8) 3D 시각화
# ------------------------------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection="3d")
# 전체 노드 산점
ax.scatter(out_df["x"], out_df["y"], out_df["z"], marker="o")

# 차량별 경로 선 그리기
for v, g in out_df.groupby("vehicle_id"):
    g = g.sort_values("step")
    ax.plot(g["x"], g["y"], g["z"], marker="o", label=f"Forklift {v}")

ax.set_title("3D Picking Routes (OR-Tools VRP)")
ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
ax.legend()
plt.tight_layout()
plt.show()
