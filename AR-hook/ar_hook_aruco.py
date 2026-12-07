"""OpenCV のバージョン差を吸収する ArUco 検出関数。"""

# ───── ArUco 検出 ID の取り出し（OpenCV 4.x / 5.x 共通） ─────
def _flatten_aruco_ids(values):
    """ArUco の ids を入れ子の深さに依存せず平坦化する（numpy 非依存）。

    `cv2.aruco.detectMarkers()` の ids は OpenCV 4.x では (N, 1)、
    5.x では (N,) 形状の ndarray で返る。ndarray の `tolist()` と
    反復だけを使うため、numpy が無い環境（list/tuple を渡す場合）でも動く。
    """
    if values is None:
        return []
    # numpy 配列は tolist() で list へ落としてから再帰的に平坦化する。
    # tolist を持たない型（list / tuple / int など）はそのまま扱う。
    tolist = getattr(values, "tolist", None)
    if callable(tolist):
        try:
            values = tolist()
        except Exception:
            # tolist の実装差で失敗しても反復で読めるので続行する
            pass
    if isinstance(values, (list, tuple)):
        flat = []
        for value in values:
            flat.extend(_flatten_aruco_ids(value))
        return flat
    return [values]


def aruco_ids_to_list(ids):
    """ArUco の検出 ID を int のリストにして返す（形状非依存）。

    対応する形状:
      * (N, 1) … OpenCV 4.x（例: [[1], [2]]）
      * (N,)   … OpenCV 5.x（例: [1, 2]）
      * None   … 未検出
      * 空配列 … 0 件検出
    いずれも例外を出さず、未検出・0 件は [] を返す。
    旧実装は ids を 2 次元前提で添字参照していたため、(N,) 形状で
    IndexError になった。ids の参照はこの関数に集約する。
    """
    result = []
    for value in _flatten_aruco_ids(ids):
        try:
            result.append(int(value))
        except (TypeError, ValueError, OverflowError):
            # 数値に変換できない要素は無視する（記録・追従を止めない）
            continue
    return result

# ───── ArUco 検出 API の互換層（OpenCV 4.6 / 4.7+ / 5.x 共通） ─────
# 理由: 実機 Raspberry Pi 5 / Debian 12 の `sudo apt install python3-opencv` は
#   OpenCV 4.6 系で、4.7 で追加された `cv2.aruco.ArucoDetector` と
#   `cv2.aruco.DetectorParameters()` が存在しません（実測:
#   hasattr(cv2.aruco, "ArucoDetector") は False）。4.6 では
#   `aruco.detectMarkers(img, dictionary, parameters=...)` と
#   `aruco.DetectorParameters_create()` を使います。
#   旧実装は `aruco.ArucoDetector(dictionary, params)` を直接生成していたため、
#   カメラ復旧後の追跡ループで AttributeError になっていました。
#   バージョン差の吸収はこの 1 箇所に集約し、呼び出し側は常に
#   `(corners, ids, rejected)` を受け取ります（ids は aruco_ids_to_list() へ）。
ARUCO_API_DETECTOR = "ArucoDetector (OpenCV 4.7+)"
ARUCO_API_LEGACY = "detectMarkers (OpenCV 4.6 互換)"


def aruco_create_detector_params(module):
    """ArUco の検出パラメータを生成する（4.7+ / 4.6 両対応）。

    `aruco.DetectorParameters()` が使えればそれを使い、無ければ
    4.6 の `aruco.DetectorParameters_create()` にフォールバックします。
    戻り値は (params, 生成に使った API 名)。どちらも無ければ AttributeError。
    """
    factory = getattr(module, "DetectorParameters", None)
    if callable(factory):
        return factory(), "DetectorParameters"
    legacy_factory = getattr(module, "DetectorParameters_create", None)
    if callable(legacy_factory):
        return legacy_factory(), "DetectorParameters_create"
    raise AttributeError(
        "ArUco のパラメータ生成 API（DetectorParameters / "
        "DetectorParameters_create）が見つかりません"
    )


def _aruco_normalize_detection(result):
    """ArUco の検出結果を常に (corners, ids, rejected) の 3 要素へ正規化する。

    4.7+ の ArucoDetector.detectMarkers() も 4.6 の aruco.detectMarkers() も
    3 要素を返しますが、実装差で 2 要素（corners, ids）の場合も例外にせず
    rejected を空リストで補います。
    """
    if result is None:
        return [], None, []
    try:
        corners, ids, rejected = result
    except (TypeError, ValueError):
        try:
            corners, ids = result
        except (TypeError, ValueError):
            raise TypeError(
                "ArUco の検出結果を (corners, ids, rejected) として解釈できません"
            )
        rejected = []
    return corners, ids, rejected


def build_aruco_detector(module):
    """ArUco の辞書・パラメータ・検出関数を組み立てる（OpenCV 4.6 / 4.7+ 両対応）。

    戻り値: (detect, params, dictionary, api_label)
      detect(img) -> (corners, ids, rejected)

    * 辞書は両 API 共通の `getPredefinedDictionary(DICT_4X4_50)` を使う。
    * `ArucoDetector` があれば `ArucoDetector(dictionary, params).detectMarkers(img)`、
      無ければ `aruco.detectMarkers(img, dictionary, parameters=params)` を使う。
    * corner refinement の設定値は従来と同じ（既定値を変えない）。
    """
    if module is None:
        raise RuntimeError("cv2.aruco が利用できません（OpenCV 未導入の環境）")

    dictionary = module.getPredefinedDictionary(module.DICT_4X4_50)
    params, _params_api = aruco_create_detector_params(module)
    # 既存の corner refinement 設定（しきい値・既定値）は変更しない。
    params.cornerRefinementMethod = module.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 30
    params.cornerRefinementMinAccuracy = 0.1

    detector_factory = getattr(module, "ArucoDetector", None)
    if callable(detector_factory):
        detector = detector_factory(dictionary, params)

        def detect(image):
            return _aruco_normalize_detection(detector.detectMarkers(image))

        return detect, params, dictionary, ARUCO_API_DETECTOR

    legacy_detect = getattr(module, "detectMarkers", None)
    if not callable(legacy_detect):
        raise AttributeError(
            "ArUco の検出 API（ArucoDetector / detectMarkers）が見つかりません"
        )

    def detect(image):
        return _aruco_normalize_detection(
            legacy_detect(image, dictionary, parameters=params)
        )

    return detect, params, dictionary, ARUCO_API_LEGACY
