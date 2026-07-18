import airsim
import time
import cv2
import numpy as np
from pynput import keyboard
import threading

# Initialize client
client = airsim.MultirotorClient()
client.confirmConnection()

# Set thermal camera pose (new in v1.8+)
thermal_camera = "Thermal"
pose = airsim.Pose(
    position_val=airsim.Vector3r(0.5, 0, -0.3),  # X,Y,Z offsets
    orientation_val=airsim.to_quaternion(-5 * 3.14159/180, 0, 0)  # Pitch in radians
)
client.simSetCameraPose(thermal_camera, pose)

# Existing setup code (GPS check, takeoff, etc.)...
print("Waiting for PX4 connection...")
time.sleep(5) 

print("Checking GPS lock...")
while True:
    gps_data = client.getGpsData()
    home_pos = client.getMultirotorState().gps_location

    if gps_data.gnss.geo_point.altitude > 1:
        print(f"✅ GPS lock acquired! Home location: {gps_data.gnss.geo_point}")
        break
    print("⏳ Waiting for PX4 to register home location...")
    time.sleep(1)


client.enableApiControl(True)
time.sleep(2)
client.armDisarm(True)
print("🚁 PX4 Drone is ready!")
client.takeoffAsync().join()

SPEED = 5.0
ALTITUDE_SPEED = 2.0
YAW_RATE = 30.0  # degrees per second

velocity_x, velocity_y, velocity_z = 0, 0, 0
yaw = 0  # yaw rate in degrees per second
running = True

def on_press(key):
    global velocity_x, velocity_y, velocity_z, yaw, running
    try:
        if key.char == 'w': velocity_x = SPEED
        elif key.char == 's': velocity_x = -SPEED
        elif key.char == 'a': velocity_y = -SPEED
        elif key.char == 'd': velocity_y = SPEED
        elif key.char == 'q': yaw = -YAW_RATE
        elif key.char == 'e': yaw = YAW_RATE
    except AttributeError:
        if key == keyboard.Key.space: velocity_z = -ALTITUDE_SPEED
        elif key == keyboard.Key.shift: velocity_z = ALTITUDE_SPEED
        elif key == keyboard.Key.esc:
            running = False
            return False  # Stop listener
    client.moveByVelocityZAsync(velocity_x, velocity_y, velocity_z, 0.1, yaw_mode=airsim.YawMode(True, yaw))

def on_release(key):
    global velocity_x, velocity_y, velocity_z, yaw
    try:
        if key.char in ['w', 's']: velocity_x = 0
        elif key.char in ['a', 'd']: velocity_y = 0
        elif key.char in ['q', 'e']: yaw = 0
    except AttributeError:
        if key in [keyboard.Key.space, keyboard.Key.shift]: velocity_z = 0
    client.moveByVelocityZAsync(velocity_x, velocity_y, velocity_z, 0.1, yaw_mode=airsim.YawMode(True, yaw))

# Start keyboard listener in a separate thread
listener = keyboard.Listener(on_press=on_press, on_release=on_release)
listener_thread = threading.Thread(target=listener.start, daemon=True)
listener_thread.start()

def display_thermal_image():
    try:
        responses = client.simGetImages([
            airsim.ImageRequest(thermal_camera, airsim.ImageType.Infrared, pixels_as_float=False, compress=False)
        ])
        
        if responses and responses[0].height > 0 and responses[0].width > 0:
            img1d = np.frombuffer(responses[0].image_data_uint8, dtype=np.uint8)
            img_rgb = img1d.reshape(responses[0].height, responses[0].width, 3)
            
            thermal_img = cv2.cvtColor(img_rgb, cv2.COLOR_BGR2GRAY)
            thermal_img = cv2.applyColorMap(thermal_img, cv2.COLORMAP_HOT)
            
            cv2.imshow("Thermal View", thermal_img)
            cv2.waitKey(1)
    except Exception as e:
        if "IOLoop" not in str(e):
            print(f"Error getting thermal image: {e}")

# Main loop
print("🚀 Use W/A/S/D to move, Q/E to yaw, SPACE to go up, SHIFT to go down, ESC to exit.")
print("Thermal view will appear in a separate window.")

try:
    while running:
        display_thermal_image()
        time.sleep(0.1)
except KeyboardInterrupt:
    running = False
finally:
    cv2.destroyAllWindows()
    print("🛬 Landing...")
    client.landAsync().join()
    client.armDisarm(False)
    client.enableApiControl(False)
    print("🔴 Drone disarmed. Exiting.")
    listener.stop()
    listener_thread.join()