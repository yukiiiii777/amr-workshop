import sys
import cv2

BACKENDS = [
    (cv2.CAP_DSHOW, "DirectShow"),
    (cv2.CAP_MSMF, "MSMF"),
]

print("opencv:", cv2.__version__, flush=True)
print("", flush=True)

found = []
for backend, bname in BACKENDS:
    print(f"--- {bname} ---", flush=True)
    for i in range(5):
        cap = cv2.VideoCapture()
        try:
            ok_open = cap.open(i, backend)
        except Exception as e:
            print(f"  索引{i}: 打开异常 {e}", flush=True)
            cap.release()
            continue
        if not ok_open:
            cap.release()
            continue
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = cap.get(cv2.CAP_PROP_FPS)
        ok, frame = cap.read()
        info = f"  索引{i}: 声明 {w}x{h}@{fps:.0f}"
        if ok and frame is not None:
            info += f" | 读帧成功 实际{frame.shape}"
            found.append((bname, i, frame.shape))
        else:
            info += " | 读帧失败(可能是深度流或不支持格式)"
        print(info, flush=True)
        cap.release()
    print("", flush=True)

print("=== 汇总 ===", flush=True)
for f in found:
    print("  可用:", f, flush=True)
if not found:
    print("  没有任何设备能读出图像帧", flush=True)
