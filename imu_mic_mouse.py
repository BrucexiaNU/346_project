import serial
import struct
import time
from collections import deque
from pynput.mouse import Controller, Button

# ===================== serial config =====================
PORT = 'COM7'          
BAUDRATE = 921600
TIMEOUT = 1

# ===================== packet format =====================
HEADER = b'\xAA\x55'

# packet:
# header(2) + packet_id(uint16) + imu(6*int16) + mic(80*int16)
PAYLOAD_SIZE = 2 + 12 + 160   # after header
PACKETS_PER_SECOND = 100
MIC_SAMPLES_PER_PACKET = 80

# ===================== MPU6500 config =====================
GYRO_LSB_PER_DPS = 131.0

# ===================== mouse movement config =====================
SENSITIVITY_X = 0.45   # gy -> mouse x
SENSITIVITY_Y = 0.45   # gx -> mouse y

DEADZONE_DPS_X = 2.0
DEADZONE_DPS_Y = 2.0

INVERT_HORIZONTAL = 1
INVERT_VERTICAL = 1

SMOOTH_WINDOW = 5
CALIBRATION_SECONDS = 2.0

# ===================== audio click config =====================
# (10ms)
AUDIO_TRIGGER_THRESHOLD = 500

AUDIO_REFRACTORY_SEC = 0.15

DOUBLE_CLICK_WINDOW_SEC = 0.35

# DOUBLE_CLICK_WINDOW_SEC
SINGLE_CLICK_DELAY_SEC = DOUBLE_CLICK_WINDOW_SEC

# ===================== global =====================
mouse = Controller()
ser = serial.Serial(PORT, BAUDRATE, timeout=TIMEOUT)

gx_bias = 0.0
gy_bias = 0.0
gz_bias = 0.0

gx_hist = deque(maxlen=SMOOTH_WINDOW)
gy_hist = deque(maxlen=SMOOTH_WINDOW)

last_packet_id = None

# audio state
last_audio_trigger_time = -999.0
pending_single_click_time = None


def read_one_packet():
    while True:
        b1 = ser.read(1)
        if b1 != b'\xAA':
            continue

        b2 = ser.read(1)
        if b2 != b'\x55':
            continue

        payload = ser.read(PAYLOAD_SIZE)
        if len(payload) != PAYLOAD_SIZE:
            continue

        packet_id = struct.unpack('<H', payload[:2])[0]
        ax, ay, az, gx, gy, gz = struct.unpack('<6h', payload[2:14])
        mic = struct.unpack('<80h', payload[14:14 + 160])

        return packet_id, ax, ay, az, gx, gy, gz, mic


def calibrate_gyro_bias():
    global gx_bias, gy_bias, gz_bias

    print("Keep the board still for calibration...")

    gx_vals = []
    gy_vals = []
    gz_vals = []

    start = time.time()
    while time.time() - start < CALIBRATION_SECONDS:
        _, _, _, _, gx, gy, gz, _ = read_one_packet()
        gx_vals.append(gx)
        gy_vals.append(gy)
        gz_vals.append(gz)

    gx_bias = sum(gx_vals) / len(gx_vals)
    gy_bias = sum(gy_vals) / len(gy_vals)
    gz_bias = sum(gz_vals) / len(gz_vals)

    print("Calibration done:")
    print(f"gx_bias={gx_bias:.2f}, gy_bias={gy_bias:.2f}, gz_bias={gz_bias:.2f}")


def apply_deadzone(value_dps, deadzone_dps):
    if abs(value_dps) < deadzone_dps:
        return 0.0
    return value_dps


def compute_audio_level(mic_samples):
    """
    mic_samples: 80 int16 values
    """
    mean_val = sum(mic_samples) / len(mic_samples)
    centered = [s - mean_val for s in mic_samples]
    level = sum(abs(x) for x in centered) / len(centered)
    return level


def process_audio_click(audio_level, now_time):

    global last_audio_trigger_time, pending_single_click_time


    if pending_single_click_time is not None:
        if now_time - pending_single_click_time > SINGLE_CLICK_DELAY_SEC:
            mouse.click(Button.left, 2)
            print("LEFT CLICK")
            pending_single_click_time = None


    if audio_level > AUDIO_TRIGGER_THRESHOLD:
        # refractory
        if now_time - last_audio_trigger_time < AUDIO_REFRACTORY_SEC:
            return

        last_audio_trigger_time = now_time


        if pending_single_click_time is not None:
            dt = now_time - pending_single_click_time
            if dt <= DOUBLE_CLICK_WINDOW_SEC:
                mouse.click(Button.right, 1)
                print("RIGHT CLICK")
                pending_single_click_time = None
                return


        pending_single_click_time = now_time


def main():
    global last_packet_id

    calibrate_gyro_bias()

    print("Mouse control started. Press Ctrl+C to stop.")

    try:
        while True:
            packet_id, ax, ay, az, gx_raw, gy_raw, gz_raw, mic = read_one_packet()

            # packet continuity check
            if last_packet_id is not None:
                expected = (last_packet_id + 1) & 0xFFFF
                if packet_id != expected:
                    print(f"Packet jump: expected {expected}, got {packet_id}")
            last_packet_id = packet_id

            # ===================== IMU -> mouse move =====================
            gx_dps = (gx_raw - gx_bias) / GYRO_LSB_PER_DPS
            gy_dps = (gy_raw - gy_bias) / GYRO_LSB_PER_DPS
            gz_dps = (gz_raw - gz_bias) / GYRO_LSB_PER_DPS

            gx_hist.append(gx_dps)
            gy_hist.append(gy_dps)

            gx_smooth = sum(gx_hist) / len(gx_hist)
            gy_smooth = sum(gy_hist) / len(gy_hist)

            gx_smooth = apply_deadzone(gx_smooth, DEADZONE_DPS_Y)
            gy_smooth = apply_deadzone(gy_smooth, DEADZONE_DPS_X)

            dx = INVERT_HORIZONTAL * gy_smooth * SENSITIVITY_X
            dy = -INVERT_VERTICAL * gx_smooth * SENSITIVITY_Y

            dx_int = int(dx)
            dy_int = int(dy)

            if dx_int != 0 or dy_int != 0:
                mouse.move(dx_int, dy_int)

            # ===================== MIC -> click detect =====================
            audio_level = compute_audio_level(mic)
            now_time = time.time()
            process_audio_click(audio_level, now_time)

    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()