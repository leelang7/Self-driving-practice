# follow_cam_trafficlight.py
# Town03: 교차로 앞 스폰 → 신호등 반응(빨/노=정지) + 시점 따라가기(Chase / Topdown)

import carla
import math

DT = 0.05
TARGET_SPEED = 1.0
STEPS = 2000
VIEW_MODE = "chase"   # "chase" 또는 "topdown"

def speed(a):
    v = a.get_velocity()
    return math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)

def clamp(x, lo, hi): return max(lo, min(hi, x))

def chase_cam_transform(vehicle, back=7.0, up=3.0, pitch_deg=-10.0, yaw_offset_deg=0.0):
    """차량 뒤(back)·위(up)에서 따라가는 카메라 Transform 계산"""
    vt = vehicle.get_transform()
    r = vt.rotation
    fwd = r.get_forward_vector()    # 차량 앞 방향 벡터(Vector3D)
    # 목표 위치 = 차량 위치 - 앞방향*거리 + 위로 올림
    target_loc = carla.Location(
        vt.location.x - fwd.x * back,
        vt.location.y - fwd.y * back,
        vt.location.z - fwd.z * 0.0 + up,
    )
    target_rot = carla.Rotation(
        pitch=pitch_deg,
        yaw=r.yaw + yaw_offset_deg,
        roll=0.0
    )
    return carla.Transform(target_loc, target_rot)

def topdown_transform(vehicle, height=50.0):
    vt = vehicle.get_transform()
    return carla.Transform(
        carla.Location(vt.location.x, vt.location.y, vt.location.z + height),
        carla.Rotation(pitch=-90.0)
    )

def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    world = client.load_world("Town03")

    # 동기 모드
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)

    bp = world.get_blueprint_library()
    veh_bp = bp.find("vehicle.tesla.model3")

    # 교차로 방향 스폰 포인트(70번 근처가 보통 교차로 쪽)
    sps = world.get_map().get_spawn_points()
    idx = 70 if len(sps) > 70 else 0
    spawn = sps[idx]
    vehicle = world.spawn_actor(veh_bp, spawn)
    print(f"✅ 차량 스폰 @ idx {idx} / {spawn.location}")

    spectator = world.get_spectator()
    # 초기 시점
    if VIEW_MODE == "chase":
        spectator.set_transform(chase_cam_transform(vehicle))
    else:
        spectator.set_transform(topdown_transform(vehicle))

    # 간단 PID
    Kp, Ki, Kd = 0.30, 0.01, 0.0
    integ, prev_e = 0.0, 0.0

    try:
        for step in range(STEPS):
            # 신호등 체크
            red_like_stop = False
            tl = vehicle.get_traffic_light()
            if tl is not None:
                st = tl.get_state()
                # 0.9.15: Red/Yellow/Green/Off/Unknown
                if st == carla.TrafficLightState.Red:
                    red_like_stop = True
                elif st == carla.TrafficLightState.Yellow:
                    # 노란불도 멈추고 싶으면 True
                    red_like_stop = True

            # 속도 제어
            v = speed(vehicle)
            if red_like_stop:
                throttle, brake = 0.0, 1.0
            else:
                err = TARGET_SPEED - v
                integ += err * DT
                deriv = (err - prev_e) / DT
                prev_e = err
                throttle = clamp(Kp*err + Ki*integ + Kd*deriv, 0.0, 1.0)
                brake = 0.0

            vehicle.apply_control(carla.VehicleControl(throttle=throttle, steer=0.0, brake=brake))

            # 한 틱 진행
            world.tick()

            # 👉 시점 따라가기 (매 프레임 갱신)
            if VIEW_MODE == "chase":
                spectator.set_transform(chase_cam_transform(vehicle, back=7.0, up=3.0, pitch_deg=-10.0))
            else:
                spectator.set_transform(topdown_transform(vehicle, height=50.0))

            if step % 20 == 0:
                print(f"[{step:03d}] v={v:5.2f} m/s | red_or_yellow={red_like_stop} | thr={throttle:.2f} | brk={brake:.1f}")

        print("🏁 시나리오 종료")

    finally:
        vehicle.destroy()
        settings.synchronous_mode = False
        world.apply_settings(settings)
        print("🧹 정리 완료")

if __name__ == "__main__":
    main()
