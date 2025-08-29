import carla
import time
import random

client = carla.Client("localhost", 2000)
client.set_timeout(10.0)

world = client.get_world()
blueprint_library = world.get_blueprint_library()
vehicle_bp = blueprint_library.filter("model3")[0]
spawn_point = random.choice(world.get_map().get_spawn_points())
vehicle = world.spawn_actor(vehicle_bp, spawn_point)

vehicle.set_autopilot(True)
print("🚗 차량 생성 위치:", vehicle.get_location())

# 카메라 시점 따라가도록 설정
spectator = world.get_spectator()
transform = vehicle.get_transform()
spectator.set_transform(carla.Transform(
    transform.location + carla.Location(x=-6, z=2.5),
    transform.rotation))

print("🚗 자율주행 시작")
time.sleep(30)
vehicle.destroy()
