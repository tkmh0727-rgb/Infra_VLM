# 선행연구 조사 — 시나리오 구성 참고자료 (2026-09-07)

> 목적: `docs/2026-09-07_system_overview.md`에 정리한 Infra-VLM 시스템(인프라 단일
> 카메라 + VLM + SPaT + Hybrid Safety Node 기반 AMR 횡단보도 안전 시스템)의
> **시나리오(특히 occlusion) 구성**을 설계하기 위해 세 방향으로 선행연구를 조사한 결과.
> 웹 검색 기반 조사이며, 각 항목에 출처 URL을 달아둠. 원문 확인 전 인용하지 말 것
> (특히 "미검증" 표시된 항목).

---

## A. 교차로/횡단보도 Occlusion 시나리오 설계

### 공식 분류체계/표준

- **ISO 34502** — AV 안전검증용 "critical scenario"를 지각 교란/교통 교란(도로 기하·타 참여자 행동)/차량제어 교란의 조합으로 정의. 인접 차선 정체 차량에 가려진 보행자 등 **occlusion 시나리오를 명시적으로 포함**. 우리 T자 교차로의 occluder 시나리오를 risk-factor 카테고리별로 분류하는 기준으로 쓰기 좋음.
- **NHTSA Pre-Crash Scenario Typology** — GES 사고 데이터 기반 37개 시나리오. Pedestrian/Maneuver, Pedestrian/No-Maneuver 두 유형이 보행자 사고 비용의 ~88%를 커버. 후속 연구에서 신호 전환 시점의 정체차량 occlusion 등 3개 occlusion 하위시나리오로 확장됨 — "왜 이 지점에서 occlusion이 문제인가"를 뒷받침하는 실증적 근거로 활용 가능.
- **Euro NCAP AEB VRU 테스트 프로토콜** — **가장 바로 재사용 가능한 "레시피"**: CPNC-50(어린이 대상, 50% overlap) 시나리오가 대형 주차 차량(occluder) 뒤에서 5km/h로 등장하는 보행자 + 접근 차량 10~60km/h 조합을 구체적으로 규정. 우리 프로젝트의 occluder 배치 + 보행자 등장 타이밍 설계에 그대로 참고 가능.
- **PEGASUS 프로젝트** — 6계층 시나리오 기술 방법(도로 기하/교통 인프라/임시 변경/이동체/환경/V2X 정보). 구체적 occlusion 파라미터셋은 검색으로 확인 못 함 — **방법론만 인용**, 특정 수치는 인용하지 말 것.
- **AASHTO/FHWA/NACTO 시거(sight-distance) 기준** — 시거 삼각형(운전자 14.5ft 후퇴, 3.5ft 눈높이), 횡단보도 인근 주차 금지 거리(속도별 10~100ft). Occluder-횡단보도 간 거리를 임의값이 아닌 현실적 근거로 설정할 때 참고.

### Occlusion-aware 위험 추정 ("phantom pedestrian")

- **Occlusion-Aware Risk Assessment for AD in Urban Environments** (CMU, [arXiv:1809.04629](https://arxiv.org/pdf/1809.04629)) — occlusion-aware risk field의 원조격, worst-case phantom pedestrian 생성.
- **Pedestrian Emergence Estimation and Occlusion-Aware Risk Assessment** ([arXiv:2107.02326](https://arxiv.org/pdf/2107.02326)) — CARLA에서 무작위 배치한 주차 차량에 대해 visibility-polygon 계산으로 보행자 등장확률 추정 — **우리 occluder+보행자 시나리오 생성 방법론으로 바로 응용 가능**.
- **Simplified Reachability Quantification** ([arXiv:2306.07004](https://arxiv.org/pdf/2306.07004)), **Overcoming the Fear of the Dark** ([arXiv:2309.15501](https://arxiv.org/pdf/2309.15501)) — phantom-agent 도달가능집합으로 과도한 보수성 완화.

### 시뮬레이션 벤치마크의 occluder 파라미터화

CARLA 기반 연구들([arXiv:2107.02326](https://arxiv.org/pdf/2107.02326), [arXiv:1802.06314](https://arxiv.org/pdf/1802.06314))은 주차 차량을 무작위 배치하고 시행마다 visibility polygon을 계산하는 방식 — **occluder 크기/위치/거리를 표준화된 파라미터 스키마로 정식화한 논문은 못 찾음(공백 영역)**. 우리가 직접 스키마를 만든다면 이 자체가 기여가 될 수 있음.

### 로봇(AMR) 특화 연구 — 거의 없음

"보행로에서 도로 횡단 시 충돌 회피" 관련 특허(US10282995, US11227497 등)는 occlusion 감지 시 **자율 횡단 대신 외부/인프라 지원을 요청**하는 구조로, 우리 시나리오와 가장 가까운 선행 사례이나 특허이지 동료심사 논문은 아님. **AMR 전용 occlusion 시나리오 분류체계를 다룬 학술 논문은 발견 못 함** — AV occlusion 연구와 인도-로봇 HRI 연구 사이의 공백으로, 우리 프로젝트가 이 공백을 메우는 것으로 포지셔닝 가능.

---

## B. VLM 기반 장면 이해 / 위험판단 벤치마크

### 벤치마크/데이터셋

- **DRAMA** (WACV 2023, [arXiv:2209.10767](https://arxiv.org/abs/2209.10767)) — risk-object bbox + 자유서술 위험 캡션 + Q&A. "risk object" 프레이밍의 원조.
- **DRAMA-X** ([arXiv:2506.17590](https://arxiv.org/html/2506.17590v1)) — 최신 VLM(GPT-4o 등)도 위험 서술은 잘하지만 **정밀 위치추정(localization)은 여전히 취약**(GPT-4o ~2% vs Qwen2.5 ~48%) — **VLM은 정밀 좌표보다 장면 수준 분류/플래그로 쓰는 게 낫다**는 우리 설계(`scene_risk`, `recommended_action` 같은 범주형 출력) 방향을 뒷받침.
- **CODA** (ECCV 2022, [arXiv:2203.07724](https://arxiv.org/abs/2203.07724)) — corner-case 객체에서 탐지기 성능 30~50% 하락 — 불확실 시 보수적 fallback 근거.
- **DriveLM** (ECCV 2024, [arXiv:2312.14150](https://arxiv.org/abs/2312.14150)) — perception→prediction→planning을 체이닝한 구조화 VQA — **자유 텍스트 대신 구조화된 중간표현으로 나누는 선례**.
- **AutoTrust** ([arXiv:2412.15206](https://arxiv.org/abs/2412.15206)) — DriveVLM 신뢰성 벤치마크. 일반 VLM(GPT-4o-mini 등)이 주행 특화 모델보다 신뢰성에서 더 나은 경우도 있고, DriveLM-Agent는 민감정보를 쉽게 유출 — **신뢰도 게이팅 설계의 근거**.

### 구조화 JSON/scene-graph로 출력 → 별도 안전 모듈이 결정 (직접 제어 아님)

- **Structured Labeling Enables Faster VLMs for E2E AD** ([arXiv:2506.05442](https://arxiv.org/abs/2506.05442)) — 자유 텍스트 대신 **JSON형 구조화 장면표현**(NuScenes-S) 도입, 결정 정확도 ~20%↑ + 추론속도 10배↑ — **우리 `scene_context` JSON 설계와 가장 직접적으로 일치하는 선례**.
- **VLMLight** ([arXiv:2505.19486](https://arxiv.org/html/2505.19486)) — 빠른 RL 결정 브랜치 + 느린 LLM/VLM 고수준 추론 브랜치를 메타컨트롤러로 분리 — **"VLM이 제안, 별도 결정론적 모듈이 최종 결정"하는 우리 Hybrid Safety Node 구조의 명확한 선례**.
- **"Is it safe to cross?"** ([arXiv:2402.06794](https://arxiv.org/abs/2402.06794)) — GPT-4V로 횡단 안전도를 -2~2 수치 점수화. 단, **인프라 고정 카메라가 아니라 로봇 탑재(egocentric) 카메라** 기반이라는 차이는 명시 필요.

### 신뢰도/불확실성 → 보수적 fallback (우리의 "confidence<0.6→unknown→stop" 규칙 관련)

- **KnowNo** (CoRL 2023, [arXiv:2307.01928](https://arxiv.org/abs/2307.01928)) — conformal prediction으로 LLM 플래너 불확실성에 통계적 보장을 부여, 모호하면 행동 대신 개입 요청 — **신뢰도 임계값→안전 fallback 규칙의 가장 엄밀한 선례**.
- **Risk-Averse Control with LLM Commonsense** ([arXiv:2503.07020](https://arxiv.org/html/2503.07020)) — 규칙 기반 제약 체크 + 신뢰도 게이팅 + 위험최소화 fallback을 결합한 계층적 안전 구조 — **우리 Hybrid Safety Node와 아키텍처적으로 가장 유사**.
- **The Yes-Man Syndrome** ([arXiv:2605.20544](https://arxiv.org/abs/2605.20544)) — VLM 플래너가 모호한 상황에서도 "일단 행동"하려는 경향을 문서화 — **우리의 stop-on-uncertainty 규칙이 막으려는 실패모드를 실증**.

### 인프라(고정) 카메라 기반 VLM — 가장 얕게 다뤄진 영역

- **InfraDet3D** ([arXiv:2305.00314](https://arxiv.org/abs/2305.00314)), **A9 Intersection Dataset** ([arXiv:2306.09266](https://arxiv.org/abs/2306.09266)) — 실제 교차로에 설치된 로드사이드 카메라+LiDAR (VLM 이전 세대이지만 "고정 시점 인프라 센싱" 패러다임 자체는 우리와 동일).
- **MP-PVIR** ([arXiv:2511.14120](https://arxiv.org/abs/2511.14120)) — 멀티뷰 로드사이드 영상을 두 개의 특화 VLM으로 처리해 구조화된 사고 진단 리포트 생성 — **인프라 카메라 VLM 추론의 직접적 선례**.
- **결론(중요)**: "(a) 인프라/고정 카메라 + (b) JSON scene_context 출력 + (c) 수치 신뢰도로 별도 규칙기반 컨트롤러를 게이팅"을 **동시에 만족하는 논문은 없음** — 세 요소가 각각 다른 논문에 흩어져 있음. 이 조합 자체가 우리 프로젝트의 novelty claim이 될 수 있음.

---

## C. 인프라 카메라 기반 V2X/협력 인지 시스템

### 협력 인지 데이터셋 (로드사이드 센서)

- **DAIR-V2X** ([arXiv:2204.05575](https://arxiv.org/abs/2204.05575)) — 최초의 대규모 실세계 차량-인프라 협력 데이터셋. 인프라 데이터 융합 시 +15% AP — **"고정 카메라 한 대 추가"의 정량적 이득 근거**.
- **Rope3D** ([arXiv:2203.13608](https://arxiv.org/abs/2203.13608)) — **로드사이드 전용** 데이터셋(50k 이미지, 26개 교차로). 로드사이드 카메라가 전방(차량 탑재) 시점 대비 **occlusion에 강하고 장기 예측에 유리**하다고 명시적으로 주장 — 우리 프로젝트 전제를 정당화하는 문구로 직접 인용 가능.
- **V2X-Sim** ([arXiv:2202.08449](https://arxiv.org/pdf/2202.08449)) — CARLA/SUMO 공동 시뮬레이션, RSU(roadside unit)마다 RGB 카메라 4대+LiDAR 탑재 — **Isaac Sim 단일 인프라 카메라 설정과 가장 가까운 시뮬레이션 선례**.
- **TUMTraf V2X** ([arXiv:2403.01316](https://arxiv.org/pdf/2403.01316)) — 독일 Providentia 테스트필드의 실제 갠트리 설치 로드사이드 카메라+LiDAR — 실제 인프라 카메라 리그 설계 참고용.

### 보행자/횡단보도 안전 특화 (V2I)

- **USDOT CVRIA "Pedestrian in Signalized Crosswalk Warning"** — 신호 교차로 인프라 보행자 센서/카메라가 접근 차량에 경고를 보내는 표준 유스케이스 — "인프라 카메라가 횡단 주체를 보호한다"는 프레이밍에 직접 부합.
- **VENUS** — 엣지-AI 로드사이드 "스마트 노드"가 보행자/자전거/장애인 이용자의 방향성 횡단 요청을 생성해 SPaT 신호제어기로 전달 — VLM은 아니지만 **인프라 카메라→구조화 신호→컨트롤러 파이프라인 구조가 우리와 거의 동일**.
- 로봇 도로횡단 충돌회피 특허(위 A절과 동일 특허들) — occlusion 인지 시 인프라/외부 지원 요청.

### 서베이/설계 근거

- **"Networked Roadside Perception Units for AD"** (PMC7571128) — RSPU가 고정된 상공 시점으로 occlusion/사각지대 문제를 해결한다고 명시적으로 프레이밍 — **우리 프로젝트 동기 서술에 가장 근접**.
- **RSU 배치 최적화 연구** (Ma et al., *Computer-Aided Civil and Infrastructure Engineering*, 2024) — occlusion 제약 하 RSU 배치 최적화 — 카메라를 "어디에" 놓을지 정당화할 때 참고.

### 공백 (중요)

검색 결과, **"Isaac Sim"과 인프라 카메라 V2I 테스트베드를 결합한 선행연구는 발견되지 않음** — 명시적으로 novelty로 주장 가능. 또한 **차량이 아닌 지상 로봇(AMR)을 위한 인프라 카메라 협력인지 논문도 동료심사 문헌에서 발견 못 함**.

---

## D. 종합 — 시나리오 설계에 반영할 것

1. **Occluder 배치**: Euro NCAP CPNC-50 레시피(대형 차량 occluder + 저속 보행자 등장) + AASHTO/NACTO 시거 기준으로 현실적 거리 산정. 무작위가 아니라 "왜 이 위치·크기인지" 설명 가능하게.
2. **scene_context 스키마**: 자유 텍스트가 아니라 지금처럼 JSON 범주형 필드 유지 — Structured Labeling(arXiv:2506.05442), DriveLM의 구조화 중간표현 선례와 일치. VLM에게 정밀 좌표가 아니라 범주 판단을 맡기는 것이 DRAMA-X 결과와도 부합.
3. **신뢰도 게이팅**: KnowNo/Risk-Averse Control 선례처럼, "모호하면 정지"를 단순 임계값이 아니라 **명시적 fallback 정책**으로 문서화하면 설계 근거가 탄탄해짐.
4. **Novelty 포지셔닝**: (a) Isaac Sim 기반 인프라-VLM-AMR 통합 테스트베드, (b) 인프라 고정 카메라 + JSON scene_context + confidence-gated rule-based safety의 3요소 결합, (c) AMR(차량 아님) 대상 — 이 세 가지 모두 선행연구에서 공백으로 확인됨. Related Work 섹션에서 "왜 우리가 필요한가"의 근거로 그대로 사용 가능.

---

## 전체 출처 목록

<details>
<summary>펼치기 (약 45개 링크)</summary>

**A. Occlusion 시나리오**
- [ISO 34502 Temporal Logic Formalisation](https://arxiv.org/pdf/2403.18764)
- [Generation of critical pedestrian scenarios for AV testing](https://www.sciencedirect.com/science/article/abs/pii/S000145752500048X)
- [Safety Challenges for AVs in the Absence of Connectivity](https://arxiv.org/pdf/2006.03987)
- [Euro NCAP AEB VRU Test Protocol v2.0.1](https://cdn.euroncap.com/cars/assets/euro_ncap_aeb_vru_test_protocol_v202_5323bb181e.pdf)
- [Euro NCAP AEB LSS VRU Test Protocol v4.3](https://cdn.euroncap.com/media/75436/euro-ncap-aeb-lss-vru-test-protocol-v43.pdf)
- [PEGASUS Project overview](https://www.researchgate.net/publication/330482709_Introduction_to_PEGASUS)
- [NHTSA Pre-Crash Scenario Typology](https://www.nhtsa.gov/document/pre-crash-scenario-typology-crash-avoidance-research)
- [Statistics of Light-Vehicle Pre-Crash Scenarios 2011-2015](https://rosap.ntl.bts.gov/view/dot/41932/dot_41932_DS1.pdf)
- [Occlusion-Aware Risk Assessment for AD (CMU)](https://arxiv.org/pdf/1809.04629)
- [Pedestrian Emergence Estimation and Occlusion-Aware Risk Assessment](https://arxiv.org/pdf/2107.02326)
- [Occlusion-aware Risk Assessment via Reachability Quantification](https://arxiv.org/pdf/2306.07004)
- [Overcoming the Fear of the Dark](https://arxiv.org/pdf/2309.15501)
- [Potential risk assessment under occluded vision](https://www.nature.com/articles/s41598-022-08810-z)
- [AV Speed Control for Safe Navigation of Occluded Pedestrian Crosswalk](https://arxiv.org/pdf/1802.06314)
- [V2V-based Collision-avoidance for Fully Occluded Pedestrians](https://arxiv.org/pdf/2303.13032)
- [Pedestrian Collision Avoidance for Scenarios with Occlusions](https://arxiv.org/pdf/1904.11566)
- [Objective Method for Pedestrian Occlusion Level Classification](https://arxiv.org/pdf/2205.05412)
- [Assumptions on Occlusions in Urban Environments for AV Speed Decisions](https://arxiv.org/pdf/2305.08785)
- [Recognition of occluded pedestrians at signal-free intersections](https://www.maxapress.com/article/doi/10.48130/dts-0024-0007)
- [Mobile robot collision avoidance system (patent)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10282995)
- [Pedestrian-Robot Interaction on Sidewalks](https://dl.acm.org/doi/fullHtml/10.1145/3701571.3701581)
- [NACTO Visibility/Sight Distance](https://nacto.org/publication/urban-street-design-guide/intersection-design-elements/visibility-sight-distance/)
- [Pedestrian Crossing Sight Distance Guidelines](https://www.researchgate.net/publication/283298404_Pedestrian_Crossing_Sight_Distance_Lateral_Clearance_Guidelines_for_Roadways)

**B. VLM 장면이해/위험판단**
- [DRAMA](https://arxiv.org/abs/2209.10767) / [project](https://usa.honda-ri.com/drama)
- [DRAMA-X](https://arxiv.org/html/2506.17590v1)
- [CODA](https://arxiv.org/abs/2203.07724)
- [DriveLM](https://arxiv.org/abs/2312.14150) / [GitHub](https://github.com/OpenDriveLab/DriveLM)
- [AutoTrust](https://arxiv.org/abs/2412.15206) / [GitHub](https://github.com/taco-group/AutoTrust)
- [Structured Labeling for E2E AD](https://arxiv.org/abs/2506.05442)
- [MLLM-SUL](https://arxiv.org/pdf/2412.19406)
- [GraphPilot](https://arxiv.org/pdf/2511.11266)
- [VLMLight](https://arxiv.org/html/2505.19486)
- ["Is it safe to cross?"](https://arxiv.org/abs/2402.06794)
- [KnowNo](https://arxiv.org/abs/2307.01928)
- [Risk-Averse Control with LLM Commonsense](https://arxiv.org/html/2503.07020)
- [The Yes-Man Syndrome](https://arxiv.org/abs/2605.20544)
- [When Robots Should Say "I Don't Know"](https://arxiv.org/abs/2512.04597)
- [VL-Uncertainty](https://arxiv.org/html/2411.11919)
- [Safety Not Found (404)](https://arxiv.org/html/2601.05529v3/)
- [InfraDet3D](https://arxiv.org/abs/2305.00314)
- [A9 Intersection Dataset](https://arxiv.org/abs/2306.09266)
- [VENUS](https://www.sciencedirect.com/science/article/abs/pii/S0968090X22003096)
- [MP-PVIR](https://arxiv.org/abs/2511.14120)
- [Inter-3D VQA](https://arxiv.org/html/2608.28762)
- [TrafficLens](https://arxiv.org/html/2511.20965)
- [CrashSight](https://arxiv.org/html/2604.08457) / [Infrastructure-Centric World Models](https://arxiv.org/html/2604.17651)
- [Real-Time Bike-Pedestrian Safety System](https://arxiv.org/pdf/2604.17046)

**C. V2X 협력 인지**
- [DAIR-V2X](https://arxiv.org/abs/2204.05575)
- [Collaborative Perception Datasets (GitHub list)](https://github.com/frankwnb/Collaborative-Perception-Datasets-for-Autonomous-Driving)
- [Rope3D](https://arxiv.org/abs/2203.13608)
- [V2X-Seq](https://ar5iv.labs.arxiv.org/html/2305.05938)
- [TUMTraf V2X](https://arxiv.org/pdf/2403.01316) / [dev kit](https://github.com/tum-traffic-dataset/tum-traffic-dataset-dev-kit)
- [V2X-Radar](https://arxiv.org/html/2411.10962v3)
- [Multi-V2X](https://arxiv.org/pdf/2409.04980)
- [Collaborative Perception Datasets: A Review](https://arxiv.org/pdf/2504.12696)
- [Collaborative Perception Datasets: A Survey](https://arxiv.org/abs/2404.14022)
- [V2X-Sim](https://arxiv.org/pdf/2202.08449)
- [USDOT CVRIA Pedestrian Crosswalk Warning](https://local.iteris.com/cvria/html/applications/app51.html)
- [ITS Camera-Based Pedestrian Detection Alert System](https://www.itskrs.its.dot.gov/2021-b01611)
- [V2I Communication for Emergency Vehicle Priority and Pedestrian Safety](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11769025/)
- [Roadside Unit for Infrastructure Assisted Intersection Control](https://arxiv.org/pdf/2409.00866)
- [Towards V2X AD: Survey on Collaborative Perception](https://arxiv.org/pdf/2308.16714)
- [V2X Cooperative Perception: Recent Advances and Challenges](https://arxiv.org/abs/2310.03525v3)
- [Networked Roadside Perception Units for AD](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7571128/)
- [Virtual-real-fusion simulation framework for RSU placement](https://onlinelibrary.wiley.com/doi/abs/10.1111/mice.13167)
- [Mobile robot collision avoidance patent (US11227497)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11227497)

</details>

## 미검증 항목 (원문 확인 전 인용 금지)

- PEGASUS의 구체적 occlusion 파라미터셋 (방법론 자체만 확인됨)
- Occluder 크기/위치를 표준화한 파라미터 스키마 논문 (존재 자체를 못 찾음 — 공백)
- NuScenes-QA, Rank2Tell, BDD-X, Talk2Car의 구체적 수치 (검색 요약 수준, 원문 미대조)
- OPV2V, V2Xverse의 정확한 arXiv ID (원 논문 직접 확인 필요)
- "Is it safe to cross?" 원문 PDF (403 에러로 접근 실패, abstract만 확인)
