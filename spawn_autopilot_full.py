import carla
import time
import random
import os

# 1️⃣ 클라이언트 연결
client = carla.Client("localhost", 2000)
client.set_timeout(10.0)

# 2️⃣ 월드 및 블루프린트 로딩
world = client.get_world()
blueprint_library = world.get_blueprint_library()

# 3️⃣ 차량 블루프린트 선택 및 생성
vehicle_bp = blueprint_library.filter("model3")[0]
spawn_point = random.choice(world.get_map().get_spawn_points())
vehicle = world.spawn_actor(vehicle_bp, spawn_point)

# 4️⃣ 자율주행 활성화
vehicle.set_autopilot(True)
print("🚗 차량 생성 위치:", vehicle.get_location())

# 5️⃣ 시점(Spectator)을 차량 뒤에서 따라가게 설정
spectator = world.get_spectator()
transform = vehicle.get_transform()
spectator.set_transform(carla.Transform(
    transform.location + carla.Location(x=-6, z=2.5),
    transform.rotation))

# 6️⃣ RGB 카메라 센서 부착
camera_bp = blueprint_library.find('sensor.camera.rgb')
camera_bp.set_attribute('image_size_x', '800')
camera_bp.set_attribute('image_size_y', '600')
camera_bp.set_attribute('fov', '90')

camera_transform = carla.Transform(carla.Location(x=1.5, z=2.4))
camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)

# 7️⃣ 이미지 저장 경로 설정
save_dir = "_out"
os.makedirs(save_dir, exist_ok=True)

def save_image(image):
    image.save_to_disk(f"{save_dir}/{image.frame:06d}.png")

camera.listen(lambda image: save_image(image))

# 8️⃣ 실행 시간 설정
print("🎬 자율주행 및 이미지 저장 시작...")
time.sleep(30)

# 9️⃣ 종료 처리
camera.stop()
camera.destroy()
vehicle.destroy()
print("✅ 종료 및 차량 제거 완료")
