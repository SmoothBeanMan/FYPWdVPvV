import serial
import pynmea2
import sys
import time
import asyncio
import termios
import tty
import math

from MPU_ACC import MPU6050
from datetime import datetime
from filterFunctions import LowPassFilter
import os
import csv

is_logging = False
log_data = []
log_counter = 0

ser = serial.Serial("/dev/serial0", 9600, timeout=1)
addr = int(sys.argv[1], 0) if len(sys.argv) > 1 else 0x68
mpu = MPU6050(bus=1, address=addr, accel_range=2, gyro_range=250, dlpf=3, sample_rate_div=19)

imu_x_offset = -0.104
imu_y_offset = 0.0042
imu_z_offset = 0.0716 - 1

lpf_x = LowPassFilter(alpha = 0.2, initial_value = 0.0)
lpf_y = LowPassFilter(alpha = 0.2, initial_value = 0.0)
lpf_z = LowPassFilter(alpha = 0.2, initial_value = 0.0)

imu_x_buffer = [0]*100
imu_y_buffer = [0]*100
imu_z_buffer = [0]*100

gps_lat_buffer = [0]*10
gps_lon_buffer = [0]*10
gps_history = []
velocity_buffer = [0] * 10  # Global buffer

async def plotter():
    loop = asyncio.get_event_loop()
    await loop.run_in_executor(None, live_plot_imu)

def getch():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch

async def keyboard_listener():
    global is_logging, log_data, log_counter

    print("🔑 Press 's' to start/stop logging.")
    loop = asyncio.get_event_loop()

    while True:
        ch = await loop.run_in_executor(None, getch)

        if ch.lower() == 's':
            is_logging = not is_logging
            if is_logging:
                print("🟢 Logging started.")
                log_data = []
            else:
                print("🛑 Logging stopped. Saving data...")

                if not os.path.exists('./datalogging'):
                    os.makedirs('./datalogging')

                filename = f"./datalogging/log_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{log_counter}.csv"
                with open(filename, mode='w', newline='') as file:
                    writer = csv.writer(file)
                    writer.writerow(['Timestamp', 'Accel_X', 'Accel_Y', 'Accel_Z', 'Latitude', 'Longitude', 'Velocity_kmph'])
                    writer.writerows(log_data)

                print(f"✅ Data saved to {filename}")
                log_counter += 1

        await asyncio.sleep(0.1)

async def imu_fetch_filter_and_buffer():
	while True:
		d = mpu.read()
		ax, ay, az = d['accel']

		ax_filtered = lpf_x.update(ax + imu_x_offset)
		imu_x_buffer.insert(0, ax_filtered)
		imu_x_buffer.pop()

		ay_filtered = lpf_y.update(ay + imu_y_offset)
		imu_y_buffer.insert(0, ay_filtered)
		imu_y_buffer.pop()

		az_filtered = lpf_z.update(az + imu_z_offset)
		imu_z_buffer.insert(0, az_filtered)
		imu_z_buffer.pop()

		await asyncio.sleep(0.1)

async def gps_fetch_and_velocity_calcs():
    global gps_history

    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue

        try:
            msg = pynmea2.parse(line)
        except pynmea2.ParseError:
            continue

        if isinstance(msg, pynmea2.types.talker.GGA) or isinstance(msg, pynmea2.types.talker.RMC):
            lat = msg.latitude * (-1 if msg.lat_dir == "S" else 1)
            lon = msg.longitude * (-1 if msg.lon_dir == "W" else 1)
            timestamp = datetime.now()

            gps_lat_buffer.insert(0, lat)
            gps_lat_buffer.pop()

            gps_lon_buffer.insert(0, lon)
            gps_lon_buffer.pop()

            gps_history.insert(0, (lat, lon, timestamp))
            if len(gps_history) > 2:
                gps_history = gps_history[:2]

            if len(gps_history) == 2:
                lat1, lon1, t1 = gps_history[1]
                lat2, lon2, t2 = gps_history[0]
                velocity = calculate_velocity(lat1, lon1, t1, lat2, lon2, t2)

                velocity_buffer.insert(0, velocity)
                velocity_buffer.pop()

                print(f"🚗 GPS Velocity: {velocity:.2f} km/h")
        else:
            gps_lat_buffer.insert(0, 0)
            gps_lat_buffer.pop()

            gps_lon_buffer.insert(0, 0)
            gps_lon_buffer.pop()

        await asyncio.sleep(0.5)

async def datalogger():
    while True:
        now = datetime.now()
        imu_x = imu_x_buffer[0]
        imu_y = imu_y_buffer[0]
        imu_z = imu_z_buffer[0]
        lat = gps_lat_buffer[0]
        lon = gps_lon_buffer[0]
        velocity = velocity_buffer[0]

        print(now, f"{imu_x:.6f}", f"{imu_y:.6f}", f"{imu_z:.6f}", lat, lon, f"{velocity:.2f} km/h")

        if is_logging:
            log_data.append([now.isoformat(), imu_x, imu_y, imu_z, lat, lon, velocity])

        await asyncio.sleep(0.1)

def haversine(lat1, lon1, lat2, lon2):
    R = 6371000  # Earth radius in meters
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)

    a = math.sin(d_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    return R * c

def calculate_velocity(lat1, lon1, t1, lat2, lon2, t2):
    if None in (lat1, lon1, t1, lat2, lon2, t2):
        return 0.0

    time_delta = (t2 - t1).total_seconds()
    if time_delta <= 0:
        return 0.0

    distance = haversine(lat1, lon1, lat2, lon2)  # meters
    velocity_mps = distance / time_delta
    velocity_kmph = velocity_mps * 3.6

    return velocity_kmph

async def main():
    await asyncio.gather(
        imu_fetch_filter_and_buffer(),
        gps_fetch_and_velocity_calcs(),
        datalogger(),
        keyboard_listener(),
    )


try:
	asyncio.run(main())
except KeyboardInterrupt:
	print("\n\n\nUser ended session\n\n\n")
