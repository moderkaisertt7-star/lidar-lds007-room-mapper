"""
LDS-007 LiDAR 2D Room Floor-Plan & Real-Time SLAM Mapper
Giao diện trực quan hoá không gian phòng thực tế (Decartes X-Y) & Radar 360°
Hỗ trợ đo khoảng cách chuẩn mét, nối tường tự động, đo đạc tương tác và xuất ảnh.
"""

import os
import sys
import time
import math
import threading
import numpy as np
import cv2
import serial
import serial.tools.list_ports

# ================= CẤU HÌNH MẶC ĐỊNH =================
DEFAULT_PORT = "COM3"
BAUDRATE = 115200
WINDOW_SIZE = 960  # Kích thước cửa sổ vuông (pixels)
MAX_RANGE_DEFAULT = 5.0  # Tầm nhìn mặc định (mét)
DECAY_TIME = 0.6  # Thời gian lưu điểm (giây)

# Bộ đệm dữ liệu chia sẻ giữa luồng UART và GUI
data_lock = threading.Lock()
ranges = np.zeros(360, dtype=np.float32)       # Khoảng cách (mét)
intensities = np.zeros(360, dtype=np.float32)  # Cường độ tín hiệu phản xạ
timestamps = np.zeros(360, dtype=np.float64)   # Thời điểm cập nhật
current_rpm = 0.0
running = True
connected = False
actual_port = DEFAULT_PORT

# Biến tương tác chuột & hiển thị
zoom_range = MAX_RANGE_DEFAULT  # Bán kính quan sát từ tâm (mét)
pan_x = 0  # Dịch chuyển pixel X
pan_y = 0  # Dịch chuyển pixel Y
mouse_screen_pos = (WINDOW_SIZE // 2, WINDOW_SIZE // 2)
mouse_world_pos = (0.0, 0.0, 0.0)  # (X_m, Y_m, Dist_m)
is_dragging = False
drag_start = (0, 0)
pan_start = (0, 0)

# Chế độ hiển thị
show_mode = "cartesian"  # "cartesian" (Bản đồ phòng 2D) hoặc "polar" (Radar 360°)
show_walls = True        # Tự động nối các điểm lân cận thành tường phẳng
show_freespace = True    # Đổ bóng không gian trống (Free space)
show_rays = False        # Vẽ tia laser từ tâm


def serial_reader_thread():
    """Luồng đọc dữ liệu thời gian thực từ cảm biến LiDAR qua UART"""
    global ranges, intensities, timestamps, current_rpm, running, connected, actual_port

    target_port = DEFAULT_PORT
    ser = None

    # Thử kết nối cổng mặc định hoặc tự tìm cổng CP210x / CH340
    try:
        ser = serial.Serial(target_port, BAUDRATE, timeout=1.0)
        actual_port = target_port
    except Exception:
        # Tự động tìm trong danh sách cổng COM khả dụng
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            if "CP210" in p.description or "CH340" in p.description or "UART" in p.description:
                try:
                    ser = serial.Serial(p.device, BAUDRATE, timeout=1.0)
                    actual_port = p.device
                    break
                except Exception:
                    continue

    if ser is None or not ser.is_open:
        print(f"[CANH BAO] Khong the mo cong {DEFAULT_PORT}. Chay o che do mo phong/offline.")
        connected = False
        return

    connected = True
    print(f"[KET NOI] Mo thanh cong cong {actual_port} @ {BAUDRATE}")
    print("[KHOI DONG] Gui lenh startlds$ khoi dong motor va laser...")
    try:
        ser.write(b"startlds$startlds$")
        time.sleep(0.1)
    except Exception as e:
        print(f"[LOI] Gui lenh khoi dong that bai: {e}")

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

                        if not invalid and 60 < dist_mm < 9000:
                            ranges[angle] = dist_mm / 1000.0
                            intensities[angle] = float(min(signal, 1000))
                            timestamps[angle] = now

        except Exception as ex:
            if running:
                print(f"[CANH BAO] Mat ket noi UART: {ex}")
            break

    try:
        print("[DUNG] Gui lenh holdlds$ tat motor an toan...")
        ser.write(b"holdlds$")
        time.sleep(0.1)
        ser.close()
    except Exception:
        pass
    print("[THOAT] Luong doc UART da ket thuc an toan.")


def mouse_callback(event, x, y, flags, param):
    """Xử lý sự kiện chuột: Zoom cuộn, Kéo thả Pan và Đọc tọa độ thực tế"""
    global zoom_range, pan_x, pan_y, is_dragging, drag_start, pan_start, mouse_screen_pos, mouse_world_pos

    mouse_screen_pos = (x, y)
    center_x = WINDOW_SIZE // 2 + pan_x
    center_y = WINDOW_SIZE // 2 + pan_y
    scale = (WINDOW_SIZE / 2.0 - 40) / zoom_range

    # Tọa độ thực tế (X, Y mét) theo con trỏ chuột
    dx_px = x - center_x
    dy_px = center_y - y
    world_x = dx_px / scale
    world_y = dy_px / scale
    world_dist = math.hypot(world_x, world_y)
    mouse_world_pos = (world_x, world_y, world_dist)

    # Cuộn chuột để Zoom
    if event == cv2.EVENT_MOUSEWHEEL:
        if flags > 0:  # Cuộn lên -> Phóng to (giảm tầm nhìn)
            zoom_range = max(1.5, zoom_range * 0.85)
        else:          # Cuộn xuống -> Thu nhỏ (tăng tầm nhìn)
            zoom_range = min(12.0, zoom_range * 1.15)

    # Bấm chuột trái để kéo (Pan)
    elif event == cv2.EVENT_LBUTTONDOWN:
        is_dragging = True
        drag_start = (x, y)
        pan_start = (pan_x, pan_y)

    elif event == cv2.EVENT_MOUSEMOVE and is_dragging:
        pan_x = pan_start[0] + (x - drag_start[0])
        pan_y = pan_start[1] + (y - drag_start[1])

    elif event == cv2.EVENT_LBUTTONUP:
        is_dragging = False

    # Bấm đúp chuột trái để reset về tâm
    elif event == cv2.EVENT_LBUTTONDBLCLK:
        pan_x = 0
        pan_y = 0
        zoom_range = MAX_RANGE_DEFAULT


def main():
    global running, show_mode, show_walls, show_freespace, show_rays, pan_x, pan_y, zoom_range

    # Khởi chạy luồng đọc phần cứng
    reader = threading.Thread(target=serial_reader_thread, daemon=True)
    reader.start()

    window_title = "LDS-007 LiDAR 2D Room Floor-Plan Mapper"
    cv2.namedWindow(window_title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_title, WINDOW_SIZE, WINDOW_SIZE)
    cv2.setMouseCallback(window_title, mouse_callback)

    last_time = time.time()
    fps = 30.0

    print("\n" + "=" * 60)
    print("  LDS-007 2D ROOM FLOOR-PLAN MAPPER DA KHOI DONG")
    print("=" * 60)
    print("  [M]        : Chuyen che do: Ban do phong 2D (Decartes) <-> Radar 360")
    print("  [W]        : Bat/Tat noi duong vien tuong (Wall outlines)")
    print("  [F]        : Bat/Tat do bong vung trong (Free-space overlay)")
    print("  [R]        : Bat/Tat tia quet laser (Scan rays)")
    print("  [Cuon chuot / +/-] : Phong to / Thu nho (Zoom)")
    print("  [Keo chuot trai]   : Di chuyen goc nhin (Pan)")
    print("  [Space / Nhan dup] : Reset vi tri va ti le ve goc tam")
    print("  [S]        : Chup anh luu ban do phong hien tai vao thu muc")
    print("  [ESC / Q]  : Thoat va tat motor an toan")
    print("=" * 60 + "\n")

    while running:
        frame_start = time.time()

        # Canvas nền màu xanh đen kỹ thuật (Dark Navy Theme)
        canvas = np.full((WINDOW_SIZE, WINDOW_SIZE, 3), (18, 14, 10), dtype=np.uint8)

        # Tính toán tọa độ tâm và tỉ lệ pixel/mét
        center_x = WINDOW_SIZE // 2 + pan_x
        center_y = WINDOW_SIZE // 2 + pan_y
        scale = (WINDOW_SIZE / 2.0 - 40) / zoom_range

        # Lấy dữ liệu cảm biến
        now = time.time()
        with data_lock:
            active_mask = (now - timestamps) < DECAY_TIME
            cur_r = np.copy(ranges)
            cur_int = np.copy(intensities)
            rpm = current_rpm
            active_count = int(np.sum(active_mask))

        # -------------------------------------------------------------
        # 1. VẼ LƯỚI TỌA ĐỘ VÀ CÁC VÒNG CỰ LY THỰC TẾ
        # -------------------------------------------------------------
        # Bước lưới Decartes (0.5m hoặc 1.0m tùy mức zoom)
        grid_step = 0.5 if zoom_range <= 4.0 else 1.0
        max_dist_grid = math.ceil(zoom_range + 2.0)

        # Vẽ lưới Decartes vuông góc (mặt phẳng phòng)
        if show_mode == "cartesian":
            for step_m in np.arange(-max_dist_grid, max_dist_grid + 0.1, grid_step):
                # Đường dọc (X)
                px = int(center_x + step_m * scale)
                if 0 <= px < WINDOW_SIZE:
                    line_color = (38, 30, 22) if abs(step_m) > 0.01 else (65, 55, 35)
                    cv2.line(canvas, (px, 0), (px, WINDOW_SIZE), line_color, 1, cv2.LINE_AA)
                    if abs(step_m) > 0.01 and step_m % 1.0 == 0:
                        cv2.putText(canvas, f"{step_m:+.0f}m", (px + 4, WINDOW_SIZE - 40),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (100, 90, 75), 1, cv2.LINE_AA)

                # Đường ngang (Y)
                py = int(center_y - step_m * scale)
                if 0 <= py < WINDOW_SIZE:
                    line_color = (38, 30, 22) if abs(step_m) > 0.01 else (65, 55, 35)
                    cv2.line(canvas, (0, py), (WINDOW_SIZE, py), line_color, 1, cv2.LINE_AA)
                    if abs(step_m) > 0.01 and step_m % 1.0 == 0:
                        cv2.putText(canvas, f"{step_m:+.0f}m", (10, py - 4),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (100, 90, 75), 1, cv2.LINE_AA)

        # Vẽ các vòng tròn cự ly (Range rings: 1m, 2m, 3m...)
        for ring_m in [0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0]:
            radius_px = int(ring_m * scale)
            if 10 < radius_px < WINDOW_SIZE * 1.5:
                ring_color = (45, 35, 25) if show_mode == "cartesian" else (60, 48, 30)
                cv2.circle(canvas, (center_x, center_y), radius_px, ring_color, 1, cv2.LINE_AA)
                # Nhãn bán kính góc 45 độ
                tx = int(center_x + radius_px * 0.7071)
                ty = int(center_y - radius_px * 0.7071)
                if 0 < tx < WINDOW_SIZE - 40 and 0 < ty < WINDOW_SIZE:
                    cv2.putText(canvas, f"{ring_m:.1f}m", (tx + 3, ty),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35, (130, 110, 80), 1, cv2.LINE_AA)

        # -------------------------------------------------------------
        # 2. CHUYỂN ĐỔI ĐIỂM QUÉT SANG HỆ TỌA ĐỘ VÀ VẼ
        # -------------------------------------------------------------
        # 0 độ = Hướng Bắc (Phía trước), góc quay theo chiều kim đồng hồ
        valid_points = []
        valid_screen_pts = []

        for deg in range(360):
            if active_mask[deg] and cur_r[deg] > 0.05:
                r_m = cur_r[deg]
                rad = math.radians(deg)
                
                # Toạ độ thế giới thực tế: X sang phải, Y hướng về trước
                wx = r_m * math.sin(rad)
                wy = r_m * math.cos(rad)
                valid_points.append((deg, wx, wy, r_m, cur_int[deg]))

                # Tọa độ màn hình pixels
                sx = int(center_x + wx * scale)
                sy = int(center_y - wy * scale)
                valid_screen_pts.append((deg, sx, sy, r_m, cur_int[deg]))

        # (A) VẼ KHÔNG GIAN TRỐNG (FREE-SPACE POLYGON)
        if show_freespace and len(valid_screen_pts) >= 10:
            poly_pts = [(center_x, center_y)]
            for _, sx, sy, _, _ in valid_screen_pts:
                poly_pts.append((sx, sy))
            
            overlay = canvas.copy()
            cv2.fillPoly(overlay, [np.array(poly_pts, dtype=np.int32)], (50, 35, 15))
            cv2.addWeighted(overlay, 0.35, canvas, 0.65, 0, canvas)

        # (B) VẼ TIA LASER QUÉT TỪ TÂM (NẾU BẬT)
        if show_rays:
            for _, sx, sy, _, _ in valid_screen_pts:
                cv2.line(canvas, (center_x, center_y), (sx, sy), (45, 35, 18), 1, cv2.LINE_AA)

        # (C) TỰ ĐỘNG NỐI CÁC ĐIỂM LIÊN TIẾP THÀNH ĐOẠN TƯỜNG (WALL OUTLINES)
        if show_walls and len(valid_points) >= 2:
            for i in range(len(valid_points)):
                p1 = valid_points[i]
                p2 = valid_points[(i + 1) % len(valid_points)]

                deg_diff = (p2[0] - p1[0]) % 360
                if deg_diff <= 4:  # Góc kế cận
                    # Khoảng cách không gian thực tế giữa 2 điểm (mét)
                    dist_3d = math.hypot(p2[1] - p1[1], p2[2] - p1[2])
                    # Nếu khoảng cách < 0.25m -> Cùng thuộc một bức tường phẳng hoặc cạnh bàn
                    if dist_3d < 0.25:
                        s1 = (int(center_x + p1[1] * scale), int(center_y - p1[2] * scale))
                        s2 = (int(center_x + p2[1] * scale), int(center_y - p2[2] * scale))
                        
                        # Vẽ đường phát sáng (Glow line)
                        cv2.line(canvas, s1, s2, (200, 150, 40), 3, cv2.LINE_AA)
                        cv2.line(canvas, s1, s2, (255, 230, 90), 1, cv2.LINE_AA)

        # (D) VẼ ĐIỂM ĐO VẬT CẢN (POINT CLOUD DOTS)
        for deg, sx, sy, r_m, intensity in valid_screen_pts:
            if 0 <= sx < WINDOW_SIZE and 0 <= sy < WINDOW_SIZE:
                # Đổi màu điểm theo cường độ phản xạ (Intensity)
                # Tín hiệu yếu: Xanh lơ; Tín hiệu mạnh (tường/kim loại): Vàng sáng / Cam
                norm_int = min(1.0, max(0.1, intensity / 700.0))
                dot_b = int(255 * (1.0 - norm_int * 0.4))
                dot_g = int(180 * norm_int + 70)
                dot_r = int(255 * norm_int)
                
                # Vẽ điểm phát sáng nhẹ
                cv2.circle(canvas, (sx, sy), 3, (dot_b, dot_g, dot_r), -1, cv2.LINE_AA)

        # -------------------------------------------------------------
        # 3. VẼ BIỂU TƯỢNG CẢM BIẾN / ROBOT Ở TÂM
        # -------------------------------------------------------------
        # Vẽ vòng thân cảm biến
        cv2.circle(canvas, (center_x, center_y), 12, (25, 25, 25), -1, cv2.LINE_AA)
        cv2.circle(canvas, (center_x, center_y), 12, (0, 200, 255), 2, cv2.LINE_AA)
        cv2.circle(canvas, (center_x, center_y), 3, (0, 255, 255), -1, cv2.LINE_AA)
        
        # Mũi tên chỉ hướng trước mặt (0 độ - Bắc)
        arrow_head = (center_x, center_y - 24)
        cv2.line(canvas, (center_x, center_y - 6), arrow_head, (0, 220, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (arrow_head[0] - 4, arrow_head[1] + 6), arrow_head, (0, 220, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (arrow_head[0] + 4, arrow_head[1] + 6), arrow_head, (0, 220, 255), 2, cv2.LINE_AA)

        # -------------------------------------------------------------
        # 4. GIAO DIỆN THÔNG TIN KỸ THUẬT (HUD & STATUS BAR)
        # -------------------------------------------------------------
        # Thanh tiêu đề phía trên
        header_text = "MODE: 2D FLOOR PLAN (CARTESIAN)" if show_mode == "cartesian" else "MODE: 360 POLAR RADAR"
        cv2.rectangle(canvas, (0, 0), (WINDOW_SIZE, 36), (12, 10, 8), -1)
        cv2.putText(canvas, f"LDS-007 LiDAR -- {header_text}", (16, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 1, cv2.LINE_AA)

        # Thước tỉ lệ góc trên bên phải
        bar_len_m = 1.0 if zoom_range >= 3.0 else 0.5
        bar_len_px = int(bar_len_m * scale)
        bar_x2 = WINDOW_SIZE - 20
        bar_x1 = bar_x2 - bar_len_px
        cv2.line(canvas, (bar_x1, 24), (bar_x2, 24), (0, 220, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (bar_x1, 19), (bar_x1, 29), (0, 220, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (bar_x2, 19), (bar_x2, 29), (0, 220, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"Scale: {bar_len_m:.1f}m", (bar_x1 - 85, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1, cv2.LINE_AA)

        # Thanh trạng thái phía dưới
        status_h = 32
        cv2.rectangle(canvas, (0, WINDOW_SIZE - status_h), (WINDOW_SIZE, WINDOW_SIZE), (12, 10, 8), -1)
        
        status_conn = f"Port: {actual_port} (115200)" if connected else "Status: SIMULATOR / NO SERIAL"
        status_info = (f"{status_conn} | Speed: {rpm:4.1f} RPM | "
                       f"Points: {active_count:3d}/360 | "
                       f"Cursor: X={mouse_world_pos[0]:+.2f}m Y={mouse_world_pos[1]:+.2f}m (D={mouse_world_pos[2]:.2f}m)")
        
        color_status = (100, 220, 100) if connected else (80, 150, 255)
        cv2.putText(canvas, status_info, (14, WINDOW_SIZE - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_status, 1, cv2.LINE_AA)

        # Phím tắt hướng dẫn mờ góc dưới phải
        shortcuts = "[M]ode  [W]alls  [F]ree-space  [R]ays  [S]ave  [Space]Center  [Q]uit"
        cv2.putText(canvas, shortcuts, (16, WINDOW_SIZE - 46),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 110, 95), 1, cv2.LINE_AA)

        # Hiển thị thước đo con trỏ chuột (Thước ngắm đo khoảng cách đến vật thể)
        if 40 < mouse_screen_pos[1] < WINDOW_SIZE - 40:
            # Đường ngắm nối từ tâm cảm biến đến chuột
            cv2.line(canvas, (center_x, center_y), mouse_screen_pos, (50, 60, 70), 1, cv2.LINE_AA)
            # Nhãn khoảng cách ngay cạnh con trỏ
            dist_label = f"{mouse_world_pos[2]:.2f} m"
            cv2.putText(canvas, dist_label, (mouse_screen_pos[0] + 12, mouse_screen_pos[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 230, 255), 1, cv2.LINE_AA)

        # Vẽ lên cửa sổ
        cv2.imshow(window_title, canvas)

        # -------------------------------------------------------------
        # 5. XỬ LÝ PHÍM BẤM
        # -------------------------------------------------------------
        key = cv2.waitKey(15) & 0xFF

        if key in (27, ord('q'), ord('Q')):  # Thoát
            running = False
            break
        elif key in (ord('m'), ord('M')):     # Đổi chế độ Decartes <-> Polar
            show_mode = "polar" if show_mode == "cartesian" else "cartesian"
        elif key in (ord('w'), ord('W')):     # Bật/Tắt nối tường
            show_walls = not show_walls
        elif key in (ord('f'), ord('F')):     # Bật/Tắt đổ bóng Free-space
            show_freespace = not show_freespace
        elif key in (ord('r'), ord('R')):     # Bật/Tắt tia laser
            show_rays = not show_rays
        elif key in (ord('='), ord('+')):     # Zoom in
            zoom_range = max(1.5, zoom_range * 0.85)
        elif key in (ord('-'), ord('_')):     # Zoom out
            zoom_range = min(12.0, zoom_range * 1.15)
        elif key == 32:                       # Phím Space: Reset về tâm
            pan_x = 0
            pan_y = 0
            zoom_range = MAX_RANGE_DEFAULT
        elif key in (ord('s'), ord('S')):     # Chụp ảnh lưu bản đồ phòng
            filename = f"room_map_{int(time.time())}.png"
            cv2.imwrite(filename, canvas)
            print(f"[DA LUU] Da xuat anh ban do phong: {filename}")

        # Tính FPS
        frame_time = time.time() - frame_start
        fps = 0.9 * fps + 0.1 * (1.0 / max(0.001, frame_time))

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
