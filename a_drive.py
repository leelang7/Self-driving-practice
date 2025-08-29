# a_drive.py
# CARLA 0.9.15 기준: 차량 생성 → 일정 속도로 직진 주행 → for문 반복
import carla
import time
import math

TARGET_SPEED = 1.0  # 1m/s=3.6km/h, 12이면 (약 43 km/h)
DT = 0.05            # 고정 타임스텝 (s)
STEPS = 1000          # 몇 스텝 달릴지

def speed_mps(actor):
    v = actor.get_velocity()
    return math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)

def clamp(x, lo, hi): return max(lo, min(hi, x))

def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)

    # 맵 로드
    world = client.load_world("Town03")

    # 동기 모드로 안정적 실행
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)

    bp = world.get_blueprint_library()
    veh_bp = bp.find("vehicle.tesla.model3")

    # 스폰
    spawn = world.get_map().get_spawn_points()[0]
    vehicle = world.spawn_actor(veh_bp, spawn)
    print("✅ 차량 스폰 완료")

    # 위에서 내려다보는 시점
    spectator = world.get_spectator()
    spectator.set_transform(carla.Transform(
        spawn.location + carla.Location(z=30),
        carla.Rotation(pitch=-90)
    ))

    # 간단 속도 PID (직진이므로 steer=0 고정)
    Kp, Ki, Kd = 0.25, 0.02, 0.00
    integ = 0.0
    prev_err = 0.0

    try:
        for step in range(STEPS):
            v = speed_mps(vehicle)
            err = TARGET_SPEED - v
            integ += err * DT
            deriv = (err - prev_err) / DT
            prev_err = err

            throttle = clamp(Kp*err + Ki*integ + Kd*deriv, 0.0, 1.0)

            control = carla.VehicleControl(
                throttle=throttle,
                steer=0.0,   # 직진
                brake=0.0,
                manual_gear_shift=False
            )
            vehicle.apply_control(control)

            world.tick()   # 동기 모드 진행

            if step % 10 == 0:
                print(f"[{step:03d}] v={v:5.2f} m/s  throttle={throttle:.2f}")

        print("🏁 직진 주행 종료")

    finally:
        print("🧹 정리 중")
        vehicle.destroy()
        # 동기 모드 해제
        settings.synchronous_mode = False
        world.apply_settings(settings)

if __name__ == "__main__":
    main()
