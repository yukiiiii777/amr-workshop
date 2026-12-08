import pyrealsense2 as rs

print("=== 设备枚举 ===", flush=True)
ctx = rs.context()
devs = list(ctx.query_devices())
print(f"找到 {len(devs)} 个 RealSense 设备", flush=True)

for d in devs:
    print("", flush=True)
    print("设备名称:", d.get_info(rs.camera_info.name), flush=True)
    for info in (rs.camera_info.serial_number, rs.camera_info.firmware_version,
                 rs.camera_info.usb_type_descriptor, rs.camera_info.product_line,
                 rs.camera_info.physical_port):
        try:
            print(f"  {info.name}: {d.get_info(info)}", flush=True)
        except Exception:
            pass
    print("  传感器:", flush=True)
    for s in d.query_sensors():
        print("    -", s.get_info(rs.camera_info.name), flush=True)
        for p in s.get_stream_profiles():
            if p.is_video_stream_profile():
                v = p.as_video_stream_profile()
                print(f"        {p.stream_type().name:10s} {v.width()}x{v.height()} "
                      f"@{p.fps()}fps {p.format().name}", flush=True)
