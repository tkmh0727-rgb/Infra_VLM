"""
Phase 8 통합 컨트롤러 - 얇은 ScriptNode 진입점.

이 파일은 ScriptNode의 scriptPath 크기/복잡도 제한(약 300줄, 이 프로젝트에서
반복 확인됨)을 피하기 위해 작게 유지되며, 실제 로직 전체는 별도 파일
`phase8_intersection_logic.py`에 있다.

중요, 두 가지 확인된 이슈:
1. `import phase8_intersection_logic` + `del sys.modules[...]` 방식(이전 버전)은
   이 환경에서 신뢰할 수 없음 -- 소스 파일을 수정한 뒤 강제로 재-import해도
   예전 바이트코드 내용이 그대로 반환되는 현상이 재현됨.
2. Kit의 ScriptNode 확장이 scriptPath 파일을 임시 파일로 복사해 실행하는
   과정에서, 함수 바깥의 최상위(top-level) 변수 대입이 함수 실행 시점에는
   보이지 않아 `NameError`가 발생하는 현상도 확인됨(top-level 문장 순서/스코프를
   그대로 보존하지 않는 것으로 추정).

따라서 이 파일은 (a) `import` 문을 전혀 쓰지 않고 로직 파일의 소스 텍스트를
직접 읽어 `exec()`하며(이 프로젝트의 결정론적 검증 하네스와 동일한 방식,
캐싱 버그의 영향을 받지 않음), (b) 모든 상태와 로직을 setup/compute 함수
"내부"에만 두고(함수 객체 자체의 속성에 상태를 저장) top-level 변수 대입에
전혀 의존하지 않는다.
"""


def _load_logic():
    path = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/phase8_intersection_logic.py"
    with open(path, "r", encoding="utf-8") as f:
        source = f.read()
    ns = {"__name__": "phase8_intersection_logic", "__file__": path}
    exec(compile(source, path, "exec"), ns)
    return ns


def setup(db):
    setup.logic_ns = _load_logic()
    setup.logic_ns["setup"](db)


def compute(db):
    if not hasattr(setup, "logic_ns"):
        setup.logic_ns = _load_logic()
    return setup.logic_ns["compute"](db)
