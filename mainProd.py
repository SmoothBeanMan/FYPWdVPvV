import serial
import pynmea2
import sys, time
from MPU_ACC import MPU6050 
from datetime import datetime
from helperFunction import LowPassFilter

ser = serial.Serial("/dev/serial0", 9600, timeout=1)
addr = int(sys.argv[1], 0) if len(sys.argv) > 1 else 0x68
mpu = MPU6050(bus=1, address=addr, accel_range=2, gyro_range=250, dlpf=3, sample_rate_div=19)


print("Calibrating gyro... keep the sensor still.")
bias = mpu.calibrate_gyro(samples=500, delay=0.002)
print("Gyro bias:", bias)

#init filters
alphaVal_Q1 = 0.25
alphaVal_Q2 = 0.5
alphaVal_Q3 = 0.75

lpf_x_Q1 = LowPassFilter(alpha = alphaVal_Q1, initial_value = 0.0)
lpf_y_Q1 = LowPassFilter(alpha = alphaVal_Q1, initial_value = 0.0)
lpf_z_Q1 = LowPassFilter(alpha = alphaVal_Q1, initial_value = 1)

lpf_x_Q2 = LowPassFilter(alpha = alphaVal_Q2, initial_value = 0.0)
lpf_y_Q2 = LowPassFilter(alpha = alphaVal_Q2, initial_value = 0.0)
lpf_z_Q2 = LowPassFilter(alpha = alphaVal_Q2, initial_value = 1)

lpf_x_Q3 = LowPassFilter(alpha = alphaVal_Q3, initial_value = 0.0)
lpf_y_Q3 = LowPassFilter(alpha = alphaVal_Q3, initial_value = 0.0)
lpf_z_Q3 = LowPassFilter(alpha = alphaVal_Q3, initial_value = 1)

print("Timestamp, ax, ay, az, lat, lng")
for i in range(600):
	line = ser.readline().decode(errors="ignore").strip()
	d = mpu.read()

	# Get IMU data
	ax, ay, az = d['accel']

	# Apply calculated offset and filtering
	ax_filtered_Q1 = lpf_x_Q1.update(ax) - 0.104
	ay_filtered_Q1 = lpf_y_Q1.update(ay) + 0.0042
	az_filtered_Q1 = lpf_z_Q1.update(az) + 0.0716

	ax_filtered_Q2 = lpf_x_Q2.update(ax) - 0.104
	ay_filtered_Q2 = lpf_y_Q2.update(ay) + 0.0042
	az_filtered_Q2 = lpf_z_Q2.update(az) + 0.0716

	ax_filtered_Q3 = lpf_x_Q3.update(ax) - 0.104
	ay_filtered_Q3 = lpf_y_Q3.update(ay) + 0.0042
	az_filtered_Q3 = lpf_z_Q3.update(az) + 0.0716

	if not line:
		continue
	try:
		msg = pynmea2.parse(line)
	except pynmea2.ParseError:
		continue

	if isinstance(msg, pynmea2.types.talker.GGA) or isinstance(msg, pynmea2.types.talker.RMC):
		print(datetime.now(), ax, ay, az, ax_filtered_Q1, ay_filtered_Q1, az_filtered_Q1, ax_filtered_Q2, ay_filtered_Q2, az_filtered_Q2, ax_filtered_Q3, ay_filtered_Q3, az_filtered_Q3)
	else:
		print(datetime.now(), ax, ay, az, ax_filtered_Q1, ay_filtered_Q1, az_filtered_Q1, ax_filtered_Q2, ay_filtered_Q2, az_filtered_Q2, ax_filtered_Q3, ay_filtered_Q3, az_filtered_Q3)
