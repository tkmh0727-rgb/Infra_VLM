"""
Phase 6B/6C/7A/7 통합 컨트롤러 - 얇은 ScriptNode 진입점.

이 환경에서는 OnPlaybackTick -> ScriptNode 기반 Action Graph의 scriptPath 파일이
일정 크기/복잡도(약 300줄 이상)를 넘으면 ScriptNode가 예외 로그 없이 조용히
tick을 멈추는 현상이 발견되었다 (Phase 7 도로/신호 확장 작업 중 이분 탐색으로
확인: 120줄짜리 최소 스크립트는 정상 동작, 400~700줄짜리는 동일한 조건에서
전부 실패). 이를 회피하기 위해 이 파일은 아주 작게 유지하고, 실제 로직 전체는
일반 Python import로 불러오는 별도 모듈 `phase7_intersection_logic.py`에 둔다
(일반 import는 이 크기 제한의 영향을 받지 않는다).

Action Graph는 여전히 /World/ActionGraphs/Phase6CombinedGraph 단 하나만 사용한다
(다중 Action Graph 동시 운용 시 최신 것만 tick되는 별도의 기존 버그 회피).
"""

import sys

_LOGIC_DIR = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts"
if _LOGIC_DIR not in sys.path:
    sys.path.insert(0, _LOGIC_DIR)

# importlib.reload()/spec_from_file_location() 둘 다 이 환경에서 오래된 캐시된
# 내용을 반환하는 현상이 관찰되었다. del sys.modules + 신규 import로 매번
# 디스크에서 확실히 새로 읽도록 강제한다 (capture_intersection_camera.py에서도
# 사용된 이 프로젝트의 기존 확립된 패턴).
_MODULE_NAME = "phase7_intersection_logic"
if _MODULE_NAME in sys.modules:
    del sys.modules[_MODULE_NAME]
import phase7_intersection_logic as _logic


def setup(db):
    _logic.setup(db)


def compute(db):
    return _logic.compute(db)
