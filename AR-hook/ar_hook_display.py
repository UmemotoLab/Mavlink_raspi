"""AR の検出結果の描画と、最新フレームのローカル配信。"""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np


def draw_marker_poses(
    cv2, aruco, img, detections, calibration, marker_dimensions,
    hand_pose, cargo_pose, hand_distance,
):
    """カメラ画像を複製し、オフセット適用前のマーカー姿勢を描画する。"""
    corners, ids, detected_ids = detections
    camera_matrix, distortion_coeff = calibration
    marker_size, square_side, cargo_marker_ids = marker_dimensions
    half_side = square_side / 2
    display = img.copy()
    if ids is not None:
        display = aruco.drawDetectedMarkers(display, corners, ids)

        # Hookの検出姿勢（オフセット適用前）を軸で表示する。
        if hand_pose is not None:
            raw_id1_cam, id1_rvec_cam = hand_pose
            try:
                cv2.drawFrameAxes(
                    display, camera_matrix, distortion_coeff,
                    id1_rvec_cam, raw_id1_cam, marker_size * 1.5
                )
            except AttributeError:
                try:
                    cv2.aruco.drawAxis(
                        display, camera_matrix, distortion_coeff,
                        id1_rvec_cam, raw_id1_cam, marker_size * 1.5
                    )
                except AttributeError:
                    pass

        if cargo_pose is not None:
            raw_center_cam, raw_rvec_cargo = cargo_pose
            # Cargo中心と軸はオフセット適用前のPnP推定値を表示する。
            center_pts_3d = np.array([[0.0, 0.0, 0.0]], dtype=np.float32)
            center_img_pts, _ = cv2.projectPoints(
                center_pts_3d, raw_rvec_cargo, raw_center_cam, camera_matrix, distortion_coeff
            )
            center_pixel = tuple(center_img_pts[0][0].astype(int))
            cv2.circle(display, center_pixel, 8, (0, 255, 0), 2, lineType=cv2.LINE_AA)
            cv2.circle(display, center_pixel, 2, (0, 255, 0), -1, lineType=cv2.LINE_AA)
            H, W = img.shape[:2]
            display_dx = center_pixel[0] - W // 2
            display_dy = center_pixel[1] - H // 2
            cv2.putText(display, f"Cargo Center PRE-offset (px): ({display_dx}, {display_dy})",
                        (center_pixel[0] + 10, center_pixel[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

            # 2. 座標系の描画 (X:赤, Y:緑, Z:青)
            try:
                cv2.drawFrameAxes(display, camera_matrix, distortion_coeff, raw_rvec_cargo, raw_center_cam, square_side)
            except AttributeError:
                try:
                    cv2.aruco.drawAxis(display, camera_matrix, distortion_coeff, raw_rvec_cargo, raw_center_cam, square_side)
                except AttributeError:
                    pass

            # 3. 荷物マーカー4枚がすべて検出されている場合、15cm四方の枠を描画
            if all(mid in detected_ids for mid in cargo_marker_ids):
                square_pts_3d = np.array([
                    [-half_side,  half_side, 0.0],
                    [ half_side,  half_side, 0.0],
                    [ half_side, -half_side, 0.0],
                    [-half_side, -half_side, 0.0]
                ], dtype=np.float32)
                square_img_pts, _ = cv2.projectPoints(
                    square_pts_3d, raw_rvec_cargo, raw_center_cam, camera_matrix, distortion_coeff
                )
                pts_2d = square_img_pts.reshape(-1, 2).astype(np.int32)
                cv2.polylines(display, [pts_2d], isClosed=True, color=(0, 165, 255), thickness=2, lineType=cv2.LINE_AA)
                cv2.putText(display, "15cm Cargo Frame", (pts_2d[0][0], pts_2d[0][1] - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1, cv2.LINE_AA)

            # 4. 画面上にHookの相対位置を表示
            if hand_pose is not None:
                dist_x, dist_y, dist_z = hand_distance
                text_str = f"Hook Rel to Center: X:{dist_x:.3f} Y:{dist_y:.3f} Z:{dist_z:.3f}"
                cv2.putText(display, text_str, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            else:
                cv2.putText(display, "Hook Rel to Center: N/A (Hook invisible)", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2, lineType=cv2.LINE_AA)
    return display


def start_camera_stream_server(port, is_running, latest_frame):
    """Serve the latest annotated camera frame on loopback for SSH tunneling."""
    class CameraStreamHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                page = (
                    "<!doctype html><html><head><meta charset='utf-8'>"
                    "<title>AR-hook camera</title></head><body style='margin:0;background:#111'>"
                    "<img src='/stream.mjpg' style='width:100%;height:auto'>"
                    "</body></html>"
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
                return
            if self.path != "/stream.mjpg":
                self.send_error(404)
                return

            self.send_response(200)
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.end_headers()
            try:
                while is_running():
                    frame = latest_frame()
                    if frame is None:
                        time.sleep(0.05)
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(
                        f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                    )
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.08)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def log_message(self, format, *args):
            return

    server = ThreadingHTTPServer(("127.0.0.1", int(port)), CameraStreamHandler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
