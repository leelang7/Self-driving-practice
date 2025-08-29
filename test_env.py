import carla
import time

def get_vehicle_speed(vehicle):
    v = vehicle.get_velocity()
    return (v.x**2 + v.y**2 + v.z**2) ** 0.5

def compute_reward(speed):
    return speed / 10.0

def main():
    # CARLA 서버 접속
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    
    # 맵 로드
    world = client.load_world("Town03")
    blueprint_library = world.get_blueprint_library()

    # 차량 blueprint 선택
    vehicle_bp = blueprint_library.find("vehicle.tesla.model3")

    # 스폰 포인트 선택
    spawn_points = world.get_map().get_spawn_points()
    vehicle = None
    for spawn_point in spawn_points:
        vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)
        if vehicle:
            break

    if not vehicle:
        print("❌ 차량 spawn 실패")
        return

    print("✅ 차량 스폰 완료")

    # spectator 위치 고정 (위에서 내려다보는 시점)
    spectator = world.get_spectator()
    spectator.set_transform(carla.Transform(
        spawn_point.location + carla.Location(z=30),
        carla.Rotation(pitch=-90)
    ))

    print("⌛ 안정화 대기 중...")
    time.sleep(1.5)

    try:
        for step in range(100):
            # 🚗 차량을 수동 제어
            control = carla.VehicleControl(
                throttle=0.6,
                steer=0.0,
                brake=0.0,
                manual_gear_shift=False
            )
            vehicle.apply_control(control)

            speed = get_vehicle_speed(vehicle)
            reward = compute_reward(speed)

            print(f"[Step {step}] Speed: {speed:.2f} m/s | Reward: {reward:.2f}")

            if speed < 0.1 and step > 5:
                print(f"[Step {step}] 차량 정지 상태 → 종료")
                break

            time.sleep(0.1)

    finally:
        print("🧹 차량 제거")
        vehicle.destroy()

if __name__ == "__main__":
    main()
