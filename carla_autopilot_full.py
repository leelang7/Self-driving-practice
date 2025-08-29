import carla
import time
import random
import os
import csv

# 1. CARLA 클라이언트 연결
client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world = client.get_world()
blueprint_library = world.get_blueprint_library()

# 2. 맵 설정 (Town03)
try:
    world = client.load_world("Town03")
    time.sleep(2)
except:
    print("⚠️ 맵 로딩 실패, 현재 맵 유지")

# 3. 차량 생성
vehicle_bp = blueprint_library.filter("model3")[0]
spawn_point = random.choice(world.get_map().get_spawn_points())
vehicle = world.spawn_actor(vehicle_bp, spawn_point)
vehicle.set_autopilot(True)
print("🚗 차량 생성 위치:", vehicle.get_location())

# 4. 시점(Spectator)을 차량 뒤에 고정
spectator = world.get_spectator()
def update_camera():
    transform = vehicle.get_transform()
    spectator.set_transform(carla.Transform(
        transform.location + carla.Location(x=-6, z=2.5),
        transform.rotation))

update_camera()

# 5. RGB 카메라 부착
camera_bp = blueprint_library.find('sensor.camera.rgb')
camera_bp.set_attribute('image_size_x', '800')
camera_bp.set_attribute('image_size_y', '600')
camera_bp.set_attribute('fov', '90')
camera_transform = carla.Transform(carla.Location(x=1.5, z=2.4))
camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)

# 6. 기타 센서 부착
lidar_bp = blueprint_library.find('sensor.lidar.ray_cast')
lidar_bp.set_attribute("range", "50")
lidar_transform = carla.Transform(carla.Location(x=0, z=2.5))
lidar = world.spawn_actor(lidar_bp, lidar_transform, attach_to=vehicle)

imu_bp = blueprint_library.find('sensor.other.imu')
imu = world.spawn_actor(imu_bp, carla.Transform(), attach_to=vehicle)

gps_bp = blueprint_library.find('sensor.other.gnss')
gps = world.spawn_actor(gps_bp, carla.Transform(), attach_to=vehicle)

# 7. 이미지 저장 설정
save_dir = "_out"
os.makedirs(save_dir, exist_ok=True)
csv_path = os.path.join(save_dir, "labels.csv")
header_written = False
f = open(csv_path, "w", newline="")
writer = csv.writer(f)

def save_image(image):
    global header_written
    image_filename = f"{image.frame:06d}.png"
    if image.frame % 10 == 0:
        image.save_to_disk(os.path.join(save_dir, image_filename))

    transform = vehicle.get_transform()
    velocity = vehicle.get_velocity()
    row = [
        image.frame,
        image_filename,
        transform.location.x,
        transform.location.y,
        transform.location.z,
        transform.rotation.yaw,
        velocity.x,
        velocity.y,
        velocity.z
    ]
    if not header_written:
        writer.writerow(["frame", "filename", "x", "y", "z", "yaw", "vx", "vy", "vz"])
        header_written = True
    writer.writerow(row)

# 8. 센서 수신 시작
camera.listen(lambda image: save_image(image))
lidar.listen(lambda data: None)
imu.listen(lambda data: None)
gps.listen(lambda data: None)

print("📸 자율주행 + 센서 데이터 저장 시작...")
for i in range(60):
    if i % 5 == 0:
        update_camera()
    time.sleep(0.5)

# 9. 종료 및 정리
camera.stop()
lidar.stop()
imu.stop()
gps.stop()

camera.destroy()
lidar.destroy()
imu.destroy()
gps.destroy()
vehicle.destroy()
f.close()

print("✅ 모든 센서 및 차량 제거 완료")
