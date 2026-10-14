"""
IntersectionCamera RGB capture utility.

capture_image (MCP named tool)이 render product/annotator 초기화 문제로
'NoneType' object has no attribute '__array_interface__' 오류를 반복적으로
발생시켜, Isaac Sim 5.0의 공식 Camera 센서 API(isaacsim.sensors.camera.Camera)로
직접 캡처하는 우회 경로를 제공한다.

이 스크립트는 이미 실행 중인 Isaac Sim 프로세스 안에서 실행되는 것을 전제로 한다.
SimulationApp을 새로 생성하지 않으며, 기존 Camera Prim
(/World/Infrastructure/Cameras/IntersectionCamera)을 재사용한다.
"""

import numpy as np

CAMERA_PRIM_PATH = "/World/Infrastructure/Cameras/IntersectionCamera"
OUTPUT_PATH = "/home/tupa/infra_vlm_isaacsim/outputs/camera/phase4/intersection_camera_final.png"
WARMUP_FRAMES = 30
RESOLUTION = (1280, 720)


def _warmup(app, num_frames):
    for _ in range(num_frames):
        app.update()


def _save_png(image_array, output_path):
    from PIL import Image
    rgb = image_array[:, :, :3].astype(np.uint8)
    Image.fromarray(rgb, mode="RGB").save(output_path)


def capture_via_camera_api():
    """Isaac Sim 5.0 Camera 센서 API를 사용한 1차 캡처 경로.

    주의: 이 환경에서는 Camera 클래스가 내부적으로 만드는 offscreen
    render product의 'rgb' annotator가 채워지지 않는 문제(get_rgba() -> shape (0,))가
    확인되어, 실질적으로는 capture_via_active_viewport()가 주 경로로 사용된다.
    """
    import omni.kit.app
    from isaacsim.sensors.camera import Camera

    app = omni.kit.app.get_app()

    camera = Camera(prim_path=CAMERA_PRIM_PATH, resolution=RESOLUTION)
    camera.initialize()

    _warmup(app, WARMUP_FRAMES)

    rgba = camera.get_rgba()
    if rgba is None or getattr(rgba, "size", 0) == 0:
        raise RuntimeError(f"Camera.get_rgba() returned empty data: {rgba!r}")

    return rgba


def capture_via_active_viewport():
    """활성 Viewport(IntersectionCamera가 이미 active camera로 설정된 상태)를
    omni.kit.viewport.utility.capture_viewport_to_file로 직접 캡처하는 경로.

    Camera API/Replicator의 offscreen render product 초기화 문제를 우회하여,
    이미 정상적으로 렌더링 중인 활성 Viewport의 프레임을 그대로 저장한다.
    """
    import omni.kit.viewport.utility as vp_util
    import numpy as np
    from PIL import Image

    vp = vp_util.get_active_viewport()
    if vp is None:
        raise RuntimeError("get_active_viewport() returned None")

    active_camera = str(vp.get_active_camera())
    if active_camera != CAMERA_PRIM_PATH:
        raise RuntimeError(
            f"active viewport camera ({active_camera}) != {CAMERA_PRIM_PATH}; "
            "capture aborted to avoid saving the wrong camera's view"
        )

    vp_util.capture_viewport_to_file(vp, file_path=OUTPUT_PATH)

    # capture_viewport_to_file은 Kit 렌더 루프에 기록을 예약하며, 파일 시스템에
    # 반영되기까지 앱 업데이트가 몇 프레임 더 필요할 수 있다.
    import omni.kit.app
    app = omni.kit.app.get_app()
    _warmup(app, WARMUP_FRAMES)

    import os
    if not os.path.exists(OUTPUT_PATH):
        raise RuntimeError(f"capture_viewport_to_file did not produce a file at {OUTPUT_PATH}")

    img = Image.open(OUTPUT_PATH).convert("RGB")
    return np.array(img)


def capture_via_replicator():
    """Camera API 실패 시 사용하는 Replicator Render Product + rgb annotator 경로."""
    import omni.kit.app
    import omni.replicator.core as rep

    app = omni.kit.app.get_app()

    render_product = rep.create.render_product(CAMERA_PRIM_PATH, RESOLUTION)
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annotator.attach([render_product])

    _warmup(app, WARMUP_FRAMES)
    rep.orchestrator.step()

    rgba = rgb_annotator.get_data()
    if rgba is None:
        raise RuntimeError("rgb annotator get_data() returned None after warmup")

    rgb_annotator.detach()
    render_product.destroy()

    return rgba


def capture():
    """
    IntersectionCamera에서 RGB 이미지를 캡처하여 OUTPUT_PATH에 저장한다.
    Camera API를 우선 사용하고, 실패 시 Replicator 경로로 전환한다.
    동일 오류에 대한 재시도는 최대 3회로 제한한다.
    """
    last_error = None
    attempts = [
        ("camera_api", capture_via_camera_api),
        ("active_viewport", capture_via_active_viewport),
        ("replicator", capture_via_replicator),
    ]

    for name, fn in attempts:
        try:
            rgb = fn()
            info = {
                "method": name,
                "shape": tuple(rgb.shape),
                "dtype": str(rgb.dtype),
                "min": float(rgb.min()),
                "max": float(rgb.max()),
                "status": "success",
            }
            if name != "active_viewport":
                # active_viewport 경로는 capture_viewport_to_file이 이미 저장을 완료함
                _save_png(rgb, OUTPUT_PATH)
            info["saved_to"] = OUTPUT_PATH
            return info
        except Exception as e:
            last_error = f"[{name}] {e}"
            continue

    return {"status": "error", "message": last_error}


if __name__ == "__main__":
    result = capture()
    print(result)
