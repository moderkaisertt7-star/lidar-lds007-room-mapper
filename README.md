# LiDAR LDS-007 Reader & 2D Room Mapper

Real-time 360-degree laser scanner interface and 2D room mapping tool for the **LDS-007 LiDAR** sensor using **ESP32** and **Python**.

## Features
- **UART Packet Decoding:** Parses 22-byte LDS-007 packets at `115200` baud (sync header, RPM, angle index, distance, signal quality).
- **Live Radar View (`lidar_radar_view.py`):** Real-time polar scan visualization over serial.
- **2D Room Mapper (`lidar_room_mapper.py`):** Accumulates polar scan points into a 2D Cartesian occupancy map snapshot.

## Repository Structure
- `firmware/esp32_lds007_reader/` - ESP32 serial bridge / packet reader firmware
- `lidar_radar_view.py` - Real-time 360-degree radar visualizer
- `lidar_room_mapper.py` - 2D room mapping script
- `docs/` - Sample scan output (`lidar_snapshot.png`, `room_map_preview.png`)

## Sample Output
![Room Map Preview](docs/room_map_preview.png)

## Author
**Nguyen Le Minh Sang** - Control Engineering & Automation, International University (VNU-HCM)
