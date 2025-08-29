import carla
import time

def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)

    # 맵 로드
    world = client.load_world("Town03")
    blueprint_library = world.get_blueprint_library()

    # 차량 blueprint
    vehicle_bp = blueprint_library.find("vehicle.tesla.model3")

    # 스폰
    spawn_points = world.get_map().get_spawn_points()
    vehicle = None
    for sp in spawn_points:
        vehicle = world.try_spawn_actor(vehicle_bp, sp)
        if vehicle:
            spawn_point = sp
            break

    if not vehicle:
        print("❌ 차량 spawn 실패")
        return

    print("✅ 차량 스폰 완료")

    # spectator 위치
    spectator = world.get_spectator()
    spectator.set_transform(carla.Transform(
        spawn_point.location + carla.Location(z=30),
        carla.Rotation(pitch=-90)
    ))

    # Traffic Manager 포트 지정
    tm_port = 8001
    traffic_manager = client.get_trafficmanager(tm_port)
    traffic_manager.set_synchronous_mode(False)   # tick 모드 쓰고 있으면 True
    traffic_manager.set_global_distance_to_leading_vehicle(2.5)

    # 오토파일럿 활성화 (반드시 같은 tm_port 넣어야 함)
    vehicle.set_autopilot(True, tm_port)
    print(f"🚗 Autopilot ON via TM@{tm_port}")

    try:
        for step in range(300):
            # autopilot 상태에서는 따로 control 안 줘도 됨
            vel = vehicle.get_velocity()
            speed = (vel.x**2 + vel.y**2 + vel.z**2) ** 0.5
            print(f"[Step {step}] Speed: {speed:.2f} m/s")

            time.sleep(0.1)

    finally:
        print("🧹 차량 제거")
        vehicle.destroy()

if __name__ == "__main__":
    main()
