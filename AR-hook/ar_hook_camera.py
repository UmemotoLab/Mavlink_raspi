"""カメラの起動、撮影時刻の取得、内部パラメータの読み込み。"""

import math
import time

import numpy as np


def open_camera(cv2, picamera_factory, width, height, fps, frame_duration_us):
    """Picamera2 を優先し、利用できない場合は USB カメラを開く。"""
    print(f"カメラ初期化中（解像度: {width}x{height}）...")
    picam2 = None
    cap = None
    if picamera_factory is not None:
        print("Raspberry Pi Camera (Picamera2) を使用します。")
        try:
            picam2 = picamera_factory()
            config = picam2.create_preview_configuration(main={"format": 'BGR888', "size": (width, height)})
            picam2.configure(config)
            picam2.start()
            try:
                picam2.set_controls({
                    "FrameDurationLimits": (
                        frame_duration_us,
                        frame_duration_us,
                    )
                })
                print(
                    f"✓ AR計測レート上限を{fps}Hz"
                    f"（{frame_duration_us}μs/frame）に設定しました。"
                )
            except Exception as e:
                print(
                    f"⚠ Picamera2で{fps}Hzを設定できません"
                    f" ({e})。カメラ既定レートで続行します。"
                )
            print(f"✓ Picamera2 起動完了 ({width}x{height})")
        except Exception as e:
            print(f"⚠ Picamera2 の起動に失敗しました: {e}。USBカメラへの切り替えを試みます。")
            picam2 = None
    if picam2 is None:
        print("USBカメラ (VideoCapture) を起動します。")
        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            print("❌ エラー: カメラを開けませんでした。追跡スレッドを停止します。")
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not cap.set(cv2.CAP_PROP_FPS, fps):
            print(
                f"⚠ USBカメラが{fps}Hz設定を受け付けませんでした。"
            )
        if not cap.set(cv2.CAP_PROP_BUFFERSIZE, 1):
            print("⚠ USBカメラのフレームバッファサイズを1にできませんでした。")
        actual_camera_fps = cap.get(cv2.CAP_PROP_FPS)
        if actual_camera_fps > 0:
            print(f"USBカメラ申告FPS: {actual_camera_fps:.1f}")
        print(f"✓ USBカメラ 起動完了 ({width}x{height})")
    return picam2, cap


def load_camera_calibration(params_file, width, height):
    # カメラキャリブレーションパラメータの読み込み
    # デフォルト値（640x360用）を新解像度に合わせてスケール調整
    camera_matrix = np.array([
        [786.38858756 * (width / 640.0),   0.,                                     351.02240753 * (width / 640.0)],
        [0.,                                    788.85699087 * (height / 360.0),  260.48178893 * (height / 360.0)],
        [0.,                                    0.,                                     1.]
    ])
    distortion_coeff = np.array([-0.03169828, -0.16365523, 0.0051104, -0.00278013, 0.50978427])
    if params_file.exists():
        try:
            with np.load(params_file) as data:
                camera_matrix = data["mtx"]
                distortion_coeff = data["dist"]
            print(f"✓ カメラ内部パラメータをロードしました: {params_file}")
            print(
                "  画像上の光学主点 (cx, cy): "
                f"({camera_matrix[0, 2]:.2f}, {camera_matrix[1, 2]:.2f}) px"
            )
        except Exception as e:
            print(f"⚠ カメラパラメータのロードに失敗しました ({e})。デフォルト値を使用します。")
    else:
        print("⚠ camera_params.npz が見つかりません。デフォルトのキャリブレーション値を使用します。")
    return camera_matrix, distortion_coeff


def _camera_sensor_timestamp_to_unix(sensor_timestamp_ns):
    sensor_timestamp_s = float(sensor_timestamp_ns) / 1_000_000_000.0
    if not math.isfinite(sensor_timestamp_s) or sensor_timestamp_s < 0:
        raise ValueError("Picamera2 SensorTimestamp is invalid")
    return sensor_timestamp_s + time.time() - time.monotonic()


def read_camera_frame(picam2, cap, warned_missing_sensor_timestamp):
    # フレーム取得
    if picam2:
        request = picam2.capture_request()
        try:
            img = request.make_array("main")
            metadata = request.get_metadata()
            sensor_timestamp_ns = metadata.get("SensorTimestamp")
            if sensor_timestamp_ns is None:
                frame_timestamp_s = time.time()
                if not warned_missing_sensor_timestamp:
                    print(
                        "⚠ Picamera2のSensorTimestampがありません。"
                        "フレーム取得時刻を代用するため、校正時刻の精度が低下します。"
                    )
                    warned_missing_sensor_timestamp = True
            else:
                frame_timestamp_s = _camera_sensor_timestamp_to_unix(
                    sensor_timestamp_ns
                )
            ret = True
        finally:
            request.release()
    else:
        ret, img = cap.read()
        frame_timestamp_s = time.time()
        if not warned_missing_sensor_timestamp:
            print(
                "⚠ USBカメラはOpenCVのフレーム取得完了時刻を使用します。"
                "撮影時刻との遅延が残るため、精密校正にはPicamera2を使用してください。"
            )
            warned_missing_sensor_timestamp = True
    return ret, img, frame_timestamp_s, warned_missing_sensor_timestamp
