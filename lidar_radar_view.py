"""
LDS-007 LiDAR 360 Real-Time Radar Viewer
Giao diện hiển thị Radar thời gian thực cho cảm biến Ecovacs LDS-007 trên COM3
"""

import sys
import time
import math
import threading
import warnings
import numpy as np
import serial
import serial.tools.list_ports
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Tắt cảnh báo font glyph
warnings.filterwarnings("ignore", category=UserWarning)

# Cấu hình font hệ thống hỗ trợ tiếng Việt
matplotlib.rcParams['font.sans-serif'] = ['Segoe UI', 'Arial', 'Tahoma', 'DejaVu Sans']
matplotlib.rcParams['font.family'] = 'sans-serif'

# ================= CẤU HÌNH =================
PORT = "COM3"
BAUDRATE = 115200
MAX_RANGE_METERS = 5.0   # Tầm nhìn hiển thị tối đa (mét)
DECAY_TIME = 0.5         # Thời gian làm mờ điểm cũ (giây)

# Bộ đệm dữ liệu chia sẻ
data_lock = threading.Lock()
ranges = np.zeros(360, dtype=np.float32)       # Khoảng cách (mét)
intensities = np.zeros(360, dtype=np.float32)  # Cường độ tín hiệu
timestamps = np.zeros(360, dtype=np.float64)   # Thời điểm cập nhật
current_rpm = 0.0
running = True

def serial_reader_thread():
    global ranges, intensities, timestamps, current_rpm, running
    
    try:
        ser = serial.Serial(PORT, BAUDRATE, timeout=1.0)
    except Exception as e:
        print(f"[LOI] Khong the mo cong {PORT}: {e}")
        running = False
        return

    print(f"[KET NOI] Da mo thanh cong {PORT} @ {BAUDRATE}")
    print("[KHOI DONG] Gui lenh startlds$ kich hoat quay...")
    ser.write(b"startlds$startlds$")
    time.sleep(0.1)

    while running:
        try:
            b = ser.read(1)
            if not b:
                continue
            if b[0] != 0xFA:
                continue

            packet_rest = ser.read(21)
            if len(packet_rest) < 21:
                continue

            packet = bytes([0xFA]) + packet_rest
            index = packet[1]

            if 0xA0 <= index <= 0xF9:
                base_angle = (index - 0xA0) * 4
                raw_speed = packet[2] | (packet[3] << 8)
                rpm = raw_speed / 64.0

                now = time.time()
                with data_lock:
                    current_rpm = rpm
                    for i in range(4):
                        offset = 4 + i * 4
                        dist_raw = packet[offset] | (packet[offset + 1] << 8)
                        signal = packet[offset + 2] | (packet[offset + 3] << 8)

                        invalid = bool(dist_raw & 0x8000)
                        dist_mm = dist_raw & 0x3FFF
                        angle = (base_angle + i) % 360

                        if not invalid and 50 < dist_mm < 8000:
                            ranges[angle] = dist_mm / 1000.0
                            intensities[angle] = min(signal, 1000.0)
                            timestamps[angle] = now

        except Exception as ex:
            if running:
                print(f"[CANH BAO] Loi UART: {ex}")
            break

    try:
        print("[DUNG] Gui lenh holdlds$...")
        ser.write(b"holdlds$")
        time.sleep(0.1)
        ser.close()
    except Exception:
        pass
    print("[THOAT] Serial thread da dong.")

def main():
    global running

    reader = threading.Thread(target=serial_reader_thread, daemon=True)
    reader.start()

    plt.style.use('dark_background')
    fig = plt.figure("LDS-007 LiDAR 360 Real-Time Radar", figsize=(9, 8.5), facecolor='#090d16')
    ax = fig.add_subplot(111, projection='polar', facecolor='#0d1322')

    ax.set_theta_zero_location('N')        # 0 do o huong Bac (truoc mat)
    ax.set_theta_direction(-1)             # Chieu kim dong ho
    ax.set_ylim(0, MAX_RANGE_METERS)
    ax.set_yticklabels([])
    ax.grid(color='#1e293b', linestyle='--', linewidth=0.9)
    ax.tick_params(colors='#64748b', labelsize=10)

    # Vong tron khoang cach
    ring_radii = [0.5, 1.0, 2.0, 3.0, 4.0, 5.0]
    for r in ring_radii:
        if r <= MAX_RANGE_METERS:
            circle = plt.Circle((0, 0), r, transform=ax.transData._b, 
                                fill=False, edgecolor='#1e3a5f', linestyle=':', linewidth=0.8, alpha=0.7)
            ax.add_patch(circle)
            ax.text(math.radians(45), r, f" {r:.1f}m", color='#38bdf8', fontsize=8, 
                    ha='left', va='center', alpha=0.7)

    # Dinh dang cac diem do tren Radar
    angles_rad = np.deg2rad(np.arange(360))
    scatter = ax.scatter(angles_rad, np.zeros(360), 
                         c=np.zeros(360), cmap='plasma', 
                         s=24, alpha=0.95, edgecolors='none', vmin=0, vmax=800)

    # Tia quet gia lap radar
    sweep_line, = ax.plot([0, 0], [0, MAX_RANGE_METERS], color='#38bdf8', linewidth=1.5, alpha=0.5)

    # Thong tin HUD
    fig.text(0.5, 0.95, "LDS-007 360° LiDAR Real-time Radar", 
             ha='center', va='top', fontsize=14, fontweight='bold', color='#f8fafc')
    hud_text = fig.text(0.5, 0.03, "Connecting to COM3...", 
                        ha='center', va='bottom', fontsize=10, fontfamily='monospace', color='#38bdf8')

    def on_close(event):
        global running
        running = False
    fig.canvas.mpl_connect('close_event', on_close)

    sweep_angle = [0.0]
    def update(frame):
        now = time.time()
        with data_lock:
            active_mask = (now - timestamps) < DECAY_TIME
            current_r = np.where(active_mask, ranges, 0.0)
            current_int = np.where(active_mask, intensities, 0.0)
            rpm = current_rpm
            valid_pts = int(np.sum(active_mask))

        offsets = np.column_stack((angles_rad, current_r))
        scatter.set_offsets(offsets)
        scatter.set_array(current_int)

        sweep_angle[0] = (sweep_angle[0] + 0.18) % (2 * math.pi)
        sweep_line.set_data([sweep_angle[0], sweep_angle[0]], [0, MAX_RANGE_METERS])

        hud_str = f"Port: {PORT} (115200) | Speed: {rpm:5.1f} RPM | Active Points: {valid_pts:3d}/360 | Range: {MAX_RANGE_METERS:.1f}m"
        hud_text.set_text(hud_str)

        return scatter, sweep_line, hud_text

    ani = FuncAnimation(fig, update, interval=40, blit=False, cache_frame_data=False)
    plt.tight_layout()
    plt.show()

    running = False

if __name__ == "__main__":
    main()
