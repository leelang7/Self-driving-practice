import carla
import math
import random

DT = 0.05
STEPS = 2000
TARGET_SPEED = 2.0
STOP_DIST = 10.0
CLEAR_TICKS = int(1.0 / DT)

def speed(actor):
    v = actor.get_velocity()
    return math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)

def clamp(x, lo, hi): return max(lo, min(hi, x))

def follow_cam(spectator, vehicle, back=7.0, up=3.0, pitch=-12.0):
    vt = vehicle.get_transform()
    f = vt.rotation.get_forward_vector()
    cam_loc = vt.location - carla.Location(f.x*back, f.y*back, 0) + carla.Location(z=up)
    spectator.set_transform(carla.Transform(cam_loc, carla.Rotation(pitch=pitch, yaw=vt.rotation.yaw)))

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
    spawn_points = world.get_map().get_spawn_points()

    # 차량 스폰
    vehicle_bp = bp.find("vehicle.tesla.model3")
    vehicle = world.try_spawn_actor(vehicle_bp, spawn_points[0])
    world.tick()
    print("✅ Vehicle spawned @", vehicle.get_location())

    spectator = world.get_spectator()

    # 보행자 스폰 (차량 앞 30m)
    vt = vehicle.get_transform()
    fwd = vt.rotation.get_forward_vector()
    ped_loc = vt.location + fwd * 30 + carla.Location(z=1.0)
    walker_bp = random.choice(bp.filter("walker.pedestrian.*"))
    walker = world.try_spawn_actor(walker_bp, carla.Transform(ped_loc))
    world.tick()
    print("🚶 Walker spawned @", ped_loc)

    # 상태
    state = "CRUISE"
    clear_cnt = 0
    Kp_v = 0.8

    try:
        for step in range(STEPS):
            v = speed(vehicle)
            vt = vehicle.get_transform()
            wt = walker.get_transform()

            dist = vt.location.distance(wt.location)

            # 상태 전환
            if state == "CRUISE":
                if dist <= STOP_DIST:
                    state = "STOP"
                    clear_cnt = 0
                    print(f"⚠️ STOP at step {step} dist={dist:.1f}")
            elif state == "STOP":
                if dist <= STOP_DIST:
                    clear_cnt = 0
                else:
                    clear_cnt += 1
                    if clear_cnt >= CLEAR_TICKS:
                        state = "CRUISE"
                        print(f"✅ CLEAR → RESUME at step {step}")

            # 차량 제어
            if state == "STOP":
                throttle, brake = 0.0, 1.0
            else:
                err = TARGET_SPEED - v
                throttle = clamp(Kp_v * err, 0.0, 0.5)
                brake = 0.0
            vehicle.apply_control(carla.VehicleControl(throttle=throttle, brake=brake))

            # 보행자 이동 (옆으로 천천히)
            wt.location.x += 0.005  # ≈ 1m/s 옆으로
            walker.set_transform(carla.Transform(wt.location, wt.rotation))

            world.tick()
            follow_cam(spectator, vehicle)   # 👈 매 tick 시점 차량 따라가게 업데이트

            if step % 20 == 0:
                print(f"[{step}] state={state} v={v:.2f} dist={dist:.1f}")

        print("🏁 시나리오 종료")

    finally:
        for a in [walker, vehicle]:
            try:
                if a and getattr(a, "is_alive", True):
                    a.destroy()
            except:
                pass
        settings.synchronous_mode = False
        world.apply_settings(settings)
        print("🧹 cleanup done")

if __name__ == "__main__":
    main()
