
"""
RPi5 Metal Plate Detector - TWO PICK POSITION VERSION

Use this with:
  metal_plate_picker_TWO_PICK_POSITIONS.ino

Important:
- This Python does NOT spam X.
- It sends A1P1/A1P2 when one object is detected.
- It sends A2/B2/C2/D2/E2 when two objects are detected.
- Press keyboard '1' to manually send A1P1 or '2' to manually send A1P2 for testing.
- Press 'q' to quit.

Run:
  python rpi5_detect_TWO_PICK_POSITIONS.py --port /dev/ttyUSB0 --conf 0.50 --stable-frames 5

If your Arduino is ACM:
  python rpi5_detect_TWO_PICK_POSITIONS.py --port /dev/ttyACM0 --conf 0.50 --stable-frames 5
"""

import argparse
import glob
import os
import sys
import time
import threading

import cv2
import numpy as np
import serial


CLASSES = [
    "Plate_Type_1",
    "Plate_Type_2",
    "Plate_Type_3",
    "Plate_Type_4",
    "Plate_Type_5",
]

PLATE_CODES = {
    "Plate_Type_1": "A",
    "Plate_Type_2": "B",
    "Plate_Type_3": "C",
    "Plate_Type_4": "D",
    "Plate_Type_5": "E",
}

SEARCH_DIR = "/home/johnlloyd005/Capstone"

IMG_SIZE = 416
CONF_THRES = 0.50
IOU_THRES = 0.45

SERIAL_PORT = "/dev/ttyUSB0"
SERIAL_BAUD = 115200
SERIAL_TIMEOUT = 0.1

STABLE_FRAMES_REQUIRED = 5
SEND_COOLDOWN = 5.0
MIN_BOX_AREA_RATIO = 0.003
POSITION_SPLIT_X_RATIO = 0.50  # Left side = P1, right side = P2. Adjust after camera mounting.

COLOURS = [
    (0, 255, 0),
    (255, 128, 0),
    (0, 128, 255),
    (255, 0, 128),
    (128, 0, 255),
]


def find_onnx_model(search_dir):
    files = glob.glob(os.path.join(search_dir, "**", "*.onnx"), recursive=True)
    if not files:
        raise FileNotFoundError(f"No .onnx model found inside {search_dir}")
    files.sort(key=os.path.getmtime, reverse=True)
    return files[0]


class ArduinoLink:
    def __init__(self, port, baud):
        try:
            self.ser = serial.Serial(port, baud, timeout=SERIAL_TIMEOUT)
            print(f"[Serial] Opened {port} @ {baud}")
            print("[Serial] Waiting 3 seconds for Arduino reset...")
            time.sleep(3.0)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            print("[Serial] Ready.")
        except serial.SerialException as e:
            sys.exit(f"[Serial] Cannot open {port}: {e}")

        self.lock = threading.Lock()
        self.last_send_time = 0
        self.busy = False

    def read_available(self):
        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
                if line:
                    print(f"[Arduino] {line}")

                    if line in ["DONE", "READY", "STOP_COMPLETE", "CYCLE_DONE"]:
                        self.busy = False

                    if "BLOCKED" in line or "NOT_ARMED" in line or "NOT_HOMED" in line:
                        self.busy = False
            except Exception:
                break

    def send_code(self, code_byte, label="manual", force=False):
        now = time.time()

        if self.busy and not force:
            print("[Serial] Not sending: Arduino is busy.")
            return False

        if not force and (now - self.last_send_time) < SEND_COOLDOWN:
            print("[Serial] Not sending: cooldown.")
            return False

        with self.lock:
            if isinstance(code_byte, str):
                payload = code_byte.encode()
            else:
                payload = code_byte

            self.ser.write(payload)
            self.ser.flush()

            self.last_send_time = now
            self.busy = True

            print(f"[Serial] SENT {payload.decode(errors='ignore').strip()} for {label}")

        return True

    def send_plate(self, plate_name, object_count=1, pick_position=None, force=False):
        code = PLATE_CODES.get(plate_name)
        if code is None:
            print(f"[Serial] No code for {plate_name}")
            return False

        object_count = max(1, min(int(object_count), 2))

        if object_count == 1:
            if pick_position not in [1, 2]:
                print("[Serial] Not sending: one-object command needs pick_position 1 or 2.")
                return False
            # Arduino expects A1P1/A1P2, B1P1/B1P2, etc. for one detected object.
            payload = f"{code}1P{pick_position}\n"
            label = f"{plate_name}, objects=1, P{pick_position}"
        else:
            # Arduino expects A2/B2/C2/D2/E2 for two objects.
            # The Arduino will pick Position 1 first, then Position 2.
            payload = f"{code}2\n"
            label = f"{plate_name}, objects=2, P1_then_P2"

        return self.send_code(payload, label=label, force=force)

    def close(self):
        self.ser.close()


def load_model(path):
    try:
        import onnxruntime as ort
    except ImportError:
        sys.exit("onnxruntime not found. Run: pip install onnxruntime")

    opts = ort.SessionOptions()
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    opts.intra_op_num_threads = 4
    opts.inter_op_num_threads = 1
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL

    session = ort.InferenceSession(
        path,
        sess_options=opts,
        providers=["CPUExecutionProvider"],
    )

    input_name = session.get_inputs()[0].name

    print(f"Input : {input_name} {session.get_inputs()[0].shape}")
    print(f"Output: {session.get_outputs()[0].name} {session.get_outputs()[0].shape}")

    return session, input_name


def preprocess(frame, img_size):
    h, w = frame.shape[:2]
    scale = img_size / max(h, w)

    nh = int(h * scale)
    nw = int(w * scale)

    resized = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)

    pad_h = img_size - nh
    pad_w = img_size - nw

    top = pad_h // 2
    bottom = pad_h - top
    left = pad_w // 2
    right = pad_w - left

    padded = cv2.copyMakeBorder(
        resized,
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )

    img = padded[..., ::-1].transpose(2, 0, 1)
    blob = np.ascontiguousarray(img, dtype=np.float32) / 255.0

    return blob[np.newaxis], (scale, (left, top))


def xywh2xyxy(x):
    y = np.empty_like(x)
    y[:, 0] = x[:, 0] - x[:, 2] / 2
    y[:, 1] = x[:, 1] - x[:, 3] / 2
    y[:, 2] = x[:, 0] + x[:, 2] / 2
    y[:, 3] = x[:, 1] + x[:, 3] / 2
    return y


def nms(boxes, scores, iou_threshold):
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]

    areas = (x2 - x1 + 1) * (y2 - y1 + 1)
    order = scores.argsort()[::-1]
    keep = []

    while order.size:
        i = order[0]
        keep.append(i)

        if order.size == 1:
            break

        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])

        w = np.maximum(0.0, xx2 - xx1 + 1)
        h = np.maximum(0.0, yy2 - yy1 + 1)

        iou = (w * h) / (areas[i] + areas[order[1:]] - w * h + 1e-6)

        order = order[np.where(iou <= iou_threshold)[0] + 1]

    return keep


def postprocess(outputs, orig_shape, scale, pad, conf_thres, iou_thres):
    pred = outputs[0][0]

    obj_conf = pred[:, 4]
    cls_probs = pred[:, 5:]

    scores = obj_conf[:, None] * cls_probs
    cls_ids = np.argmax(scores, axis=1)
    cls_confs = scores[np.arange(len(scores)), cls_ids]

    mask = cls_confs > conf_thres

    if not mask.any():
        return []

    pred = pred[mask]
    cls_ids = cls_ids[mask]
    cls_confs = cls_confs[mask]

    boxes = xywh2xyxy(pred[:, :4])
    keep = nms(boxes, cls_confs, iou_thres)

    boxes = boxes[keep]
    cls_ids = cls_ids[keep]
    cls_confs = cls_confs[keep]

    pad_x, pad_y = pad
    oh, ow = orig_shape[:2]
    frame_area = ow * oh

    results = []

    for box, cid, conf in zip(boxes, cls_ids, cls_confs):
        x1 = int((box[0] - pad_x) / scale)
        y1 = int((box[1] - pad_y) / scale)
        x2 = int((box[2] - pad_x) / scale)
        y2 = int((box[3] - pad_y) / scale)

        x1 = max(0, x1)
        y1 = max(0, y1)
        x2 = min(ow - 1, x2)
        y2 = min(oh - 1, y2)

        area = max(0, x2 - x1) * max(0, y2 - y1)
        area_ratio = area / frame_area

        if area_ratio < MIN_BOX_AREA_RATIO:
            continue

        results.append((int(cid), float(conf), (x1, y1, x2, y2)))

    return results


def pick_best_detection(dets):
    if not dets:
        return None
    return max(dets, key=lambda d: d[1])


def count_valid_objects(dets):
    # Arduino can currently perform 1 or 2 object cycles.
    # Count valid bounding boxes and cap at 2.
    if not dets:
        return 0
    return min(len(dets), 2)


def get_pick_position(det, frame_width):
    # Determines whether a single detected plate is in Pick Position 1 or Pick Position 2.
    # Default logic:
    #   left side of the camera frame  = P1
    #   right side of the camera frame = P2
    # Adjust POSITION_SPLIT_X_RATIO if your camera is not centered.
    _, _, (x1, y1, x2, y2) = det
    cx = (x1 + x2) / 2.0
    split_x = frame_width * POSITION_SPLIT_X_RATIO
    return 1 if cx < split_x else 2


def draw(frame, dets, status):
    for cid, conf, (x1, y1, x2, y2) in dets:
        colour = COLOURS[cid % len(COLOURS)]
        label = f"{CLASSES[cid]} {conf:.2f}"

        cv2.rectangle(frame, (x1, y1), (x2, y2), colour, 2)

        cv2.putText(
            frame,
            label,
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            colour,
            2,
        )

    cv2.putText(
        frame,
        status,
        (10, 60),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 255, 255),
        2,
    )

    return frame


def run_camera(session, input_name, img_size, arduino, stable_frames):
    try:
        from picamera2 import Picamera2
    except ImportError:
        sys.exit("picamera2 not found. Run: pip install picamera2")

    cam = Picamera2()
    config = cam.create_preview_configuration(
        main={"size": (1280, 720), "format": "BGR888"}
    )
    cam.configure(config)
    cam.start()
    time.sleep(1.0)

    print("Camera running.")
    print("Press '1' to manually send A1P1. Press '2' to manually send A1P2.")
    print("Press 'q' to quit.")

    last_plate = None
    stable_count = 0
    fps_buf = []

    try:
        while True:
            t0 = time.time()

            arduino.read_available()

            frame = cam.capture_array()

            blob, (scale, pad) = preprocess(frame, img_size)
            outputs = session.run(None, {input_name: blob})
            dets = postprocess(outputs, frame.shape, scale, pad, CONF_THRES, IOU_THRES)

            best = pick_best_detection(dets)

            if best is None:
                last_plate = None
                stable_count = 0
                status = "NO VALID DETECTION"
            else:
                cid, conf, _ = best
                plate_name = CLASSES[cid]
                object_count = count_valid_objects(dets)
                pick_position = None

                if object_count == 1:
                    pick_position = get_pick_position(best, frame.shape[1])

                # Stable requirement includes plate type, object count, and pick position for one object.
                if object_count == 1:
                    candidate_key = f"{plate_name}_{object_count}_P{pick_position}"
                    pos_text = f"P{pick_position}"
                else:
                    candidate_key = f"{plate_name}_{object_count}"
                    pos_text = "P1+P2"

                if candidate_key == last_plate:
                    stable_count += 1
                else:
                    last_plate = candidate_key
                    stable_count = 1

                status = f"{plate_name} objects={object_count} {pos_text} conf={conf:.2f} stable {stable_count}/{stable_frames}"
                print(f"[Vision] {status}")

                if stable_count >= stable_frames:
                    sent = arduino.send_plate(
                        plate_name,
                        object_count=object_count,
                        pick_position=pick_position,
                    )

                    if sent:
                        status = f"SENT {plate_name} objects={object_count} {pos_text}"
                        stable_count = 0
                        last_plate = None

            elapsed = time.time() - t0
            fps_buf.append(1.0 / elapsed if elapsed > 0 else 0)
            if len(fps_buf) > 30:
                fps_buf.pop(0)

            avg_fps = sum(fps_buf) / len(fps_buf)

            frame = draw(frame, dets, status)

            cv2.putText(
                frame,
                f"FPS: {avg_fps:.1f}",
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 255, 0),
                2,
            )

            cv2.imshow("Metal Plate Detector", frame)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break

            if key == ord("1"):
                print("[Manual] Sending A1P1")
                arduino.send_code("A1P1\n", label="manual A1P1", force=True)

            if key == ord("2"):
                print("[Manual] Sending A1P2")
                arduino.send_code("A1P2\n", label="manual A1P2", force=True)

    finally:
        cam.stop()
        cv2.destroyAllWindows()
        arduino.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument("--model", default=None)
    parser.add_argument("--search-dir", default=SEARCH_DIR)
    parser.add_argument("--port", default=SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=SERIAL_BAUD)
    parser.add_argument("--conf", type=float, default=CONF_THRES)
    parser.add_argument("--iou", type=float, default=IOU_THRES)
    parser.add_argument("--size", type=int, default=IMG_SIZE)
    parser.add_argument("--stable-frames", type=int, default=STABLE_FRAMES_REQUIRED)
    parser.add_argument("--cooldown", type=float, default=SEND_COOLDOWN)

    args = parser.parse_args()

    CONF_THRES = args.conf
    IOU_THRES = args.iou
    SEND_COOLDOWN = args.cooldown

    model_path = args.model if args.model else find_onnx_model(args.search_dir)

    print(f"Loading model: {model_path}")
    session, input_name = load_model(model_path)
    print("Model loaded.")

    arduino = ArduinoLink(args.port, args.baud)

    run_camera(session, input_name, args.size, arduino, args.stable_frames)
