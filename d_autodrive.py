# CARLA 0.9.15 / Town03
# - Stanley lane keeping (heading + cross-track error)
# - Steering rate limit for stability
# - Pedestrian stop/go + traffic light stop/go
# - Follow camera + route length exit

import carla
import math, random

# ======= Sim params =======
DT = 0.05
STEPS = 2500
TARGET_SPEED = 2.0         # m/s (안정성 위해 4~7 권장)
ROUTE_LEN = 260.0          # m

# ======= Stanley params =======
STANLEY_K = 1.0            # cross-track gain k (0.5~2.0)
LOOK_AHEAD_PATH = 25.0     # 경로 생성 길이(m)
PATH_STEP = 2.0            # 웨이포인트 간격(m)
MAX_STEER = 0.65           # 최대 조향
MAX_STEER_RATE = 0.08      # 틱당 조향 변화 제한(라디안이 아닌 [-1,1] 입력 값 기준)

# ======= Pedestrian scenario =======
CROSS_AHEAD = 70.0
SIDE_OFFSET = 3.0
TRIGGER_DIST = 8.0
WALKER_SPEED = 1.6
LONG_WINDOW = 25.0
LAT_THRESH = 2.0
STOP_DIST_FRONT = 12.0
CLEAR_TICKS = int(1.0/DT)

# ======= Traffic light =======
TL_CHECK_DIST = 22.0
TL_STOP_STATES = {"Red", "Yellow"}

def clamp(x, lo, hi): return max(lo, min(hi, x))

def speed(a):
    v = a.get_velocity()
    return math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)

def ang_diff(a, b):
    # degrees -> [-180,180]
    return (a - b + 180.0) % 360.0 - 180.0

def yaw_to_vec(yaw_deg):
    r = math.radians(yaw_deg)
    return carla.Vector3D(math.cos(r), math.sin(r), 0.0)

def follow_cam(spectator, vehicle, back=7.5, up=3.0, pitch=-12.0):
    vt = vehicle.get_transform()
    f = vt.rotation.get_forward_vector()
    cam = vt.location - carla.Location(f.x*back, f.y*back, 0.0) + carla.Location(z=up)
    spectator.set_transform(carla.Transform(cam, carla.Rotation(pitch=pitch, yaw=vt.rotation.yaw)))

def generate_path(mapobj, start_wp, length=LOOK_AHEAD_PATH, step=PATH_STEP):
    # 앞쪽으로 일정 길이의 경로(waypoints)를 생성
    pts = [start_wp]
    dist = 0.0
    cur = start_wp
    while dist < length:
        nxts = cur.next(step)
        if not nxts:
            break
        cur = nxts[0]
        pts.append(cur)
        dist += step
    return pts

def nearest_point_on_path(loc, path):
    # path 중 가장 가까운 웨이포인트와 그 인덱스 반환
    min_d, min_i = 1e9, 0
    for i, wp in enumerate(path):
        d = wp.transform.location.distance(loc)
        if d < min_d:
            min_d, min_i = d, i
    return path[min_i], min_i, min_d

def stanley_steer(vehicle, path, prev_steer):
    """
    Stanley controller:
    steer = heading_term + atan2(k * cross_track, v + eps)
    heading_term = yaw_err(= path_yaw - vehicle_yaw) scaled to [-1,1]
    cross_track = sign * lateral distance to path (차량 좌표계 기준)
    """
    vt = vehicle.get_transform()
    v  = speed(vehicle) + 1e-3  # 0 division 방지
    # 1) path 상의 최근접점 및 그 다음 목표점
    near_wp, idx, _ = nearest_point_on_path(vt.location, path)
    tgt_idx = min(idx + 1, len(path) - 1)
    tgt_wp = path[tgt_idx]
    path_yaw = tgt_wp.transform.rotation.yaw

    # 2) heading error
    yaw_err = math.radians(ang_diff(path_yaw, vt.rotation.yaw))  # rad

    # 3) cross-track error (차량 좌표계에서 좌(+)/우(-) 부호)
    f = vt.rotation.get_forward_vector()
    r = vt.rotation.get_right_vector()
    rel = tgt_wp.transform.location - vt.location
    # 좌표 성분
    d_lat = rel.x * r.x + rel.y * r.y  # 오른쪽(+), 왼쪽(-)
    # Stanley term
    cte_term = math.atan2(STANLEY_K * d_lat, v)

    # 4) steer = heading + cte
    steer = yaw_err + cte_term

    # 5) [-MAX_STEER, MAX_STEER] 클램프 + 조향 속도 제한
    steer = clamp(steer, -MAX_STEER, MAX_STEER)
    dsteer = clamp(steer - prev_steer, -MAX_STEER_RATE, MAX_STEER_RATE)
    steer_limited = clamp(prev_steer + dsteer, -MAX_STEER, MAX_STEER)
    return steer_limited

def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    world = client.load_world("Town03")

    # 동기 모드
    sets = world.get_settings()
    sets.synchronous_mode = True
    sets.fixed_delta_seconds = DT
    world.apply_settings(sets)

    dbg = world.debug
    bp  = world.get_blueprint_library()
    m   = world.get_map()

    # 차량 스폰
    sps = m.get_spawn_points()
    sp_idx = 70 if len(sps) > 70 else 0
    veh_bp = bp.find("vehicle.tesla.model3")
    vehicle = world.try_spawn_actor(veh_bp, sps[sp_idx]) or world.spawn_actor(veh_bp, sps[0])
    world.tick()
    print("✅ Vehicle spawned @", vehicle.get_location())

    spectator = world.get_spectator()
    follow_cam(spectator, vehicle)

    # 경로 초기 생성
    vt = vehicle.get_transform()
    wp0 = m.get_waypoint(vt.location, project_to_road=True, lane_type=carla.LaneType.Driving)
    path = generate_path(m, wp0, length=LOOK_AHEAD_PATH, step=PATH_STEP)

    # 보행자 세팅 (늦게 만나기 + 반드시 교차)
    ahead_wp = wp0.next(CROSS_AHEAD)[0] if wp0.next(CROSS_AHEAD) else wp0
    cross_center = ahead_wp.transform.location
    right_vec = yaw_to_vec(ahead_wp.transform.rotation.yaw + 90.0)
    start_ped = cross_center + carla.Location(right_vec.x*SIDE_OFFSET, right_vec.y*SIDE_OFFSET, 1.0)
    goal_ped  = cross_center - carla.Location(right_vec.x*SIDE_OFFSET, right_vec.y*SIDE_OFFSET, -0.0) + carla.Location(z=1.0)

    dbg.draw_string(cross_center + carla.Location(z=0.5), "CROSS", False, carla.Color(255,255,0), 15.0)
    dbg.draw_string(start_ped, "PED START", False, carla.Color(0,255,0), 15.0)
    dbg.draw_string(goal_ped,  "PED GOAL",  False, carla.Color(255,0,0), 15.0)
    dbg.draw_line(start_ped, goal_ped, 0.1, carla.Color(255,255,0), 15.0)

    walker_bp = random.choice(bp.filter("walker.pedestrian.*"))
    walker = None
    for _ in range(12):
        jitter = carla.Location(x=random.uniform(-0.4,0.4), y=random.uniform(-0.4,0.4))
        walker = world.try_spawn_actor(walker_bp, carla.Transform(start_ped + jitter))
        world.tick()
        if walker: break
    if not walker:
        raise RuntimeError("❌ Walker spawn failed")

    walker_started = False

    state = "CRUISE"        # CRUISE / STOPPED
    stop_reason = "none"    # ped / tl / none
    clear_cnt = 0
    traveled = 0.0
    prev_steer = 0.0
    Kp_v = 0.8

    try:
        for step in range(STEPS):
            prev_loc = vehicle.get_location()

            vt = vehicle.get_transform()
            # 1) 경로 갱신 (항상 앞쪽으로 재생성)
            cur_wp = m.get_waypoint(vt.location, project_to_road=True, lane_type=carla.LaneType.Driving)
            path = generate_path(m, cur_wp, length=LOOK_AHEAD_PATH, step=PATH_STEP)

            # 2) 보행자 트리거 & 이동 (직선 횡단)
            dist_to_cross = vt.location.distance(cross_center)
            if (not walker_started) and dist_to_cross <= TRIGGER_DIST:
                walker_started = True
                print(f"🚶 Walker START crossing @ step {step}, dist={dist_to_cross:.1f}")
            if walker_started:
                wt = walker.get_transform()
                dir_vec = carla.Vector3D(goal_ped.x - wt.location.x, goal_ped.y - wt.location.y, 0.0)
                mag = math.sqrt(dir_vec.x**2 + dir_vec.y**2) + 1e-6
                dir_unit = carla.Vector3D(dir_vec.x/mag, dir_vec.y/mag, 0.0)
                step_len = WALKER_SPEED * DT
                nxt = carla.Location(wt.location.x + dir_unit.x*step_len,
                                     wt.location.y + dir_unit.y*step_len,
                                     1.0)
                walker.set_transform(carla.Transform(nxt, wt.rotation))

            # 3) 위험 판단(보행자)
            f = vt.rotation.get_forward_vector()
            r = vt.rotation.get_right_vector()
            wloc = walker.get_location()
            rel = carla.Vector3D(wloc.x - vt.location.x, wloc.y - vt.location.y, 0.0)
            s = rel.x * f.x + rel.y * f.y
            d = rel.x * r.x + rel.y * r.y
            ped_hazard = (0.0 < s < LONG_WINDOW) and (abs(d) <= LAT_THRESH) and (s <= STOP_DIST_FRONT)

            # 4) 위험 판단(신호등)
            tl_hazard = False
            tl = vehicle.get_traffic_light()
            if tl is not None:
                tl_dist = vt.location.distance(tl.get_location())
                try:
                    tl_state = tl.get_state().name
                except Exception:
                    tl_state = str(tl.get_state())
                if tl_dist <= TL_CHECK_DIST and tl_state in TL_STOP_STATES:
                    tl_hazard = True

            # 5) 상태 전이
            if state == "CRUISE":
                if ped_hazard:
                    state, stop_reason, clear_cnt = "STOPPED", "ped", 0
                    print(f"⚠️ STOP (ped) s={s:.1f}, d={d:.1f} @ step {step}")
                elif tl_hazard:
                    state, stop_reason, clear_cnt = "STOPPED", "tl", 0
                    print(f"⚠️ STOP (traffic light) @ step {step}")
            else:  # STOPPED
                if stop_reason == "ped":
                    if not ((0.0 < s < LONG_WINDOW) and (abs(d) <= LAT_THRESH) and (s <= STOP_DIST_FRONT)):
                        clear_cnt += 1
                    else:
                        clear_cnt = 0
                else:  # tl
                    tl_now = vehicle.get_traffic_light()
                    state_now = tl_now.get_state().name if tl_now else "Green"
                    if (tl_now is None) or (state_now == "Green"):
                        clear_cnt += 1
                    else:
                        clear_cnt = 0
                if clear_cnt >= CLEAR_TICKS:
                    state, stop_reason, clear_cnt = "CRUISE", "none", 0
                    print(f"✅ CLEAR → RESUME @ step {step}")

            # 6) Stanley 조향 + 속도 제어 + 조향 속도 제한
            if state == "STOPPED":
                throttle, brake = 0.0, 1.0
                steer_cmd = 0.0
            else:
                steer_cmd = stanley_steer(vehicle, path, prev_steer)
                v = speed(vehicle)
                throttle = clamp(0.8 * (TARGET_SPEED - v), 0.0, 0.7)
                brake = 0.0

            prev_steer = steer_cmd
            vehicle.apply_control(carla.VehicleControl(throttle=throttle, steer=steer_cmd, brake=brake))
            world.tick()
            follow_cam(spectator, vehicle)

            # 주행거리
            cur_loc = vehicle.get_location()
            traveled += cur_loc.distance(prev_loc)

            # 로그
            if step % 20 == 0:
                vnow = speed(vehicle)
                print(f"[{step}] st={state} v={vnow:4.2f} thr={throttle:.2f} brk={brake:.1f} "
                      f"steer={steer_cmd:+.2f} s={s:5.1f} d={d:5.1f} tl={tl_hazard} traveled={traveled:.1f}")

            # 종료
            if traveled >= ROUTE_LEN:
                print(f"🏁 구간 주행 완료 ({traveled:.1f} m)")
                break

        print("끝.")

    finally:
        for a in [walker, vehicle]:
            try:
                if a and getattr(a, "is_alive", True):
                    a.destroy()
            except:
                pass
        sets.synchronous_mode = False
        world.apply_settings(sets)
        print("🧹 cleanup done")

if __name__ == "__main__":
    main()
