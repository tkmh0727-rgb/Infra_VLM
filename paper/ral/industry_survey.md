# 상용 배송 로봇의 횡단보도 통행 방식 조사 (2026-11-11)

목적: RA-L 원고 `main.tex`(한국어) / `main_en.tex`(영문) 서론·관련 연구 보강. 확인된 내용만 논문에 쓰고, 근거가 약한 내용은 쓰지 않는다.
bib 키는 `refs.bib`에 추가해 두었다 (`% Added 2026-11-11: commercial sidewalk robots` 블록).

## 1. 확인된 사실 (출처와 함께)

### Starship Technologies
| 항목 | 확인 내용 | 출처 |
|---|---|---|
| 센서 | 카메라 12대, 초음파, 레이더(ToF 언급). "카메라와 센서가 지도 작성·위치 추정·차량·신호등 검출의 주 정보원" | `starshipfaq` |
| 횡단 지점 | 서비스 전 횡단 지점을 미리 지도에 지정. 횡단보도(zebra), 신호등, 비표시 지점 포함. 지정 지점에서만 횡단 | `starship2022roadusers` |
| 횡단 판단 | "보행자 신호가 녹색이거나 안전하다고 판단될 때 횡단". 차량·보행자가 가까우면 대기. 횡단 중 차량 검출 시 후진 가능 | `starship2022roadusers` |
| 신호 통신 | "일부 지역에서는 로봇이 신호 시스템과 통신" (2022-09). 그 전에는 보행자가 버튼을 눌러 달라고 요청 | `starship2022wild` |
| 원격 보조 | 로봇이 멈추면 원격 보조자가 알림을 받고 저해상도 카메라로 조종 가능. "99% 이상 자율" | `starshipfaq` |
| 특허 | 로봇 탑재 카메라로 보행자 신호 상태 판단, 차량은 크기·궤적으로 위험 판단, 횡단 중 제2 센서(예: 레이더)로 감시. 결정 논리는 탑재 처리 장치(또는 서버) | `heinla2022patent` |

### 현대차·기아 로보틱스랩 (달이 딜리버리) — 필기에는 없었지만 국내 신호정보 연계의 유일한 공개 사례
| 항목 | 확인 내용 | 출처 |
|---|---|---|
| 시연 | 2024-08-09 의왕 부곡파출소 앞 횡단보도, 경찰청·도로교통공단·의왕시 | `hyundai2024dale`, `boannews2024robot` |
| 센서 | 라이다 2개, 카메라 모듈 4개 | `hyundai2024dale` |
| 신호 연계 | 경찰청 실시간 교통신호정보 수집·제공 시스템 → 로봇 **관제 시스템**(로봇 직접 수신 아님). 관제가 점멸 순서·대기 시간을 미리 계산해 경로 안내, 로봇은 관제 지시에 따라 횡단 | `hyundai2024dale` |
| 이중 확인 | 탑재 AI 비전으로 현장 신호를 한 번 더 확인 | `hyundai2024dale`, `boannews2024robot` |
| 기존 로봇의 한계(공단 발언) | "기존 실외이동로봇은 카메라로 신호등 등화상태를 인식해 신호잔여시간을 파악할 수 없고 기상상태·역광·장애물 등으로 인해 신호정보를 제대로 인식할 수 없다" | `koroad2024signal` |
| 기존 로봇의 한계(경찰청 보도자료) | "자체 센서(카메라 등)만으로 주변 환경을 인식해 횡단보도에서 주변의 차량이나 사람에 시야가 가려지는 갑작스러운 돌발상황에 대처하지 못하는 우려" | `boannews2024robot` |

### 뉴빌리티 (뉴비)
| 항목 | 확인 내용 | 출처 |
|---|---|---|
| 센서 | 라이다 없이 카메라·비주얼 AI. 대당 카메라 10개 이상, 레이더·스테레오 카메라로 장애물, GNSS 취약 구간은 카메라 V-SLAM | `neubilityfaq`(채용 Q&A), `bloter2026neubie` |
| 신호 인식 | 몸체 카메라로 신호등 색 구분. 현장 취재: 녹색이 3초 남자 다음 신호를 기다림 | `bloter2026neubie` |
| 인증 조건 | 모든 뉴비 모델: "신호등이 없는 횡단보도 통행 시 관제 원격 승인 후 자율주행" | `kiria2026cert` |
| 사고 사례 | 2024-12 송도: 정지선을 넘어 정차한 차량이 신호등을 가림 → 관제센터가 다른 보행자를 보고 녹색으로 판단해 원격 조종으로 횡단 → 신호가 바뀌고 우회전 차량과 접촉 | `aitimes2024neubility` |

### 로보티즈 (개미)
| 항목 | 확인 내용 | 출처 |
|---|---|---|
| 센서 | 라이다와 카메라, 약 6 km/h, 운영자 상시 모니터링 | `robotisaifaq` |
| 횡단 | "교통 법규에 따라 횡단보도 신호를 스스로 인식해서 안전하게 길을 건너요" (방법 미공개) | `robotisaifaq` |
| 실증 | 2021년부터 마곡 규제 샌드박스, 본사 관제센터에서 실시간 모니터링 | `sedaily2023gaemi` |
| 인증 | 2024-01 뉴빌리티와 함께 최초 인증. 조건: 경사로 6 km/h 제한, "신호등이 없는 횡단보도 통행 시 관제 원격 승인 후 자율주행" | `irobotnews2024cert`, `kiria2026cert` |

### 인증 조건 전반 (KIRIA 목록, 2026-11-11 열람)
- 뉴빌리티·로보티즈·네이버랩스(Lungo): 무신호 횡단보도는 관제 원격 승인 후 자율주행.
- 도구로보틱스(Patrover): 신호 횡단보도는 원격 조종, 무신호는 원격 승인 후 자율주행.
- 모빈(M3.5): 신호·무신호 모두 원격 조종.
- 에이치엘로보틱스(GOALIE), 현대차 MobED Pro: 횡단보도 통행 불가.
- 인증 단위는 "로봇 + 관제장치" 조합.

## 2. 근거가 부족하거나 확인하지 못한 것 (논문에 쓰지 말 것)
- Starship 로봇이 "신호등과 직접 통신"하는 기술의 방식·지역(헬싱키 언급은 영국 의회 제출 문서 검색 요약에만 있고 원문은 접근 차단). 회사 블로그의 "일부 지역에서 통신" 한 문장만 인용 가능.
- Starship의 "90 m 거리에서 이동체 검출"은 회사 주장. 수치는 쓰지 않는 편이 안전.
- Starship이 신호 횡단보도에서 차량을 어떤 규칙으로 판단하는지(특허의 일반 기술 외 공개 자료 없음).
- 뉴빌리티·로보티즈가 **신호 횡단보도**에서 원격 개입을 요구하는 조건: 인증 조건은 무신호 횡단보도만 명시. 신호 횡단보도는 자율로 본다는 것이 인증 조건의 함의이나, 실제 운영 규칙은 공개되지 않음.
- 로보티즈 개미의 신호 인식 방식(카메라인지, 신호정보 연계인지) 미공개. 필기의 "시험 환경에서 보행신호 녹색 전환 활용" 사례는 찾지 못함.
- 뉴빌리티·로보티즈가 현재 SPaT(신호정보)를 쓴다는 근거 없음. 국내 공개 사례는 현대차·기아 시연뿐이고 그것도 상용 서비스가 아닌 시연.
- 뉴비 카메라 "10개 이상"은 채용 Q&A 출처라 공식 사양으로 보기 어려움. "다수의 카메라"로 쓰는 것이 안전.
- 필기의 "Starship: 다수 카메라·레이더·초음파" → 확인됨. "지정 횡단 지점에서 차량·신호 확인 후 횡단" → 확인됨.

## 3. 연구 공백과의 연결 (확인된 사실만으로)
1. **남은 녹색 시간**: Starship·뉴비·개미·달이 모두 **탑재 카메라로 신호 색**을 읽는다. 도로교통공단이 "카메라로는 신호잔여시간을 알 수 없다"고 공식 발언했고, 뉴비 취재 사례(3초 남아 대기)는 색만으로 판단할 때 보수적 휴리스틱에 기대야 함을 보여준다. → 본 논문의 **시간 제약**과 M0–M1 비교의 현실 근거.
2. **관측 위치**: Starship 특허와 경찰청 보도자료 모두 차량 인식은 로봇 탑재 센서로 한다. 경찰청은 "차량·사람에 시야가 가려지는 돌발상황" 우려를 명시했고, 뉴빌리티 사고는 **신호등 가림 + 우회전 차량**이라는 본 논문 시나리오(V 계열 가림, G·L 계열 우회전)와 같은 구조다. 현대차 시연의 신호 연계도 **신호 정보만** 보태고 차량 정보는 보태지 않는다. → **상충 제약**과 M1–M2 비교의 현실 근거.
3. **원격 승인의 한계**: 인증 조건이 무신호 횡단보도에서 원격 승인을 요구하고, 일부 기종은 신호 횡단보도도 원격 조종이다. 뉴빌리티 사고는 원격 조종자도 같은 로봇 카메라를 보기 때문에 관측 한계를 해소하지 못함을 보여준다. → 인프라 관측이 원격 관제를 대체한다고 주장하지 말고, "원격 조종자도 로봇과 같은 시야 제약을 공유한다"는 선에서 연결.
4. **인프라 연계의 현재 형태**: 국내 신호정보 연계는 관제 시스템을 거쳐 로봇에 지시하는 구조(현대차)이고, 영상 기반 인프라 인지와 결합한 사례는 없다. → 본 논문의 M2(인프라 검출·추적)·M3·M4가 다루는 공백.
- 주의: "기존 기업 시스템은 자율 횡단을 못 한다", "반드시 원격 승인을 받아야 한다"는 표현은 쓰지 않는다. 인증 조건과 공개 사고 보고를 사실대로 인용한다.

## 4. 원고에 넣을 위치와 문안

### (a) main.tex 서론 1문단 — "횡단보도로 도로를 건널 수 있다." 다음에 추가
```latex
실제 운행 중인 보도 로봇은 이 횡단을 탑재 센서로 수행한다. Starship은 카메라 12대와 초음파·레이더 센서로 미리 지정한 횡단 지점에서 차량과 보행자 신호를 확인한 뒤 건너고, 하루 약 12만 5천 회의 도로 횡단을 보고한다~\cite{starshipfaq,starship2022roadusers,heinla2022patent}. 국내에서 운행안전인증을 받은 로봇들도 라이다·카메라 또는 카메라만으로 주변을 인식하며, 인증 조건에는 신호등이 없는 횡단보도에서 관제의 원격 승인을 받은 뒤 자율주행하도록 한 기종이 많다~\cite{kiria2026cert,robotisaifaq,neubilityfaq}.
```

### (b) main.tex 서론 3문단 — 탑재 인식의 두 한계 뒤("...관측 위치에 달려 있다." 앞 또는 뒤)에 추가
```latex
두 한계는 실제 운행에서도 드러난다. 한국도로교통공단은 기존 실외이동로봇이 카메라로 신호 등화 상태만 인식하므로 신호 잔여시간을 알 수 없고, 기상·역광·장애물에 따라 신호 인식이 실패한다고 밝혔다~\cite{koroad2024signal}. 2024년 인천에서는 정지선을 넘어 정차한 차량이 보행자 신호등을 가려 배송 로봇이 신호를 보지 못했고, 원격 관제자가 주변 보행자의 움직임으로 녹색이라 판단해 횡단시킨 뒤 신호가 바뀌어 우회전 차량과 접촉하는 사고가 보고되었다~\cite{aitimes2024neubility}. 원격 관제자도 로봇과 같은 카메라를 보므로 관측 위치의 제약을 공유한다.
```

### (c) main.tex 서론 4문단 — "\spat\ 메시지~\cite{sae2020j2735}는 신호 상태와 남은 시간을 제공한다." 다음에 추가
```latex
국내에서는 2024년 경찰청의 실시간 교통신호정보를 배송 로봇 관제 시스템에 연계해 횡단보도를 건너는 시연이 이루어졌으나, 신호 정보만 보태고 차량 인식은 여전히 탑재 센서에 맡긴다~\cite{hyundai2024dale,boannews2024robot}.
```

### (d) main.tex 관련 연구 A절 — 셋째 문장("...남은 녹색 시간은 쓸 수 없다.") 다음에 추가
```latex
상용 보도 로봇도 같은 구조다. Starship의 특허는 탑재 카메라로 보행자 신호 상태를 판단하고 차량을 크기와 궤적으로 평가하며 횡단 중에는 제2 센서로 위험을 감시하는 방법을 기술하고~\cite{heinla2022patent}, 회사 자료는 보행자 신호가 녹색이거나 안전하다고 판단될 때 지정 지점에서 건넌다고 설명한다~\cite{starship2022roadusers}. 일부 지역에서 신호 시스템과 통신한다는 언급은 있으나 방식은 공개되지 않았다~\cite{starship2022wild}. 국내 뉴빌리티와 로보티즈의 로봇은 각각 카메라 중심, 라이다·카메라 구성으로 신호 색을 탑재 카메라로 읽으며~\cite{neubilityfaq,bloter2026neubie,robotisaifaq}, 현대차·기아는 경찰청 신호정보를 관제 시스템을 통해 로봇에 전달하고 탑재 비전으로 현장 신호를 재확인하는 시연을 보였다~\cite{hyundai2024dale}.
```
그리고 같은 절의 "국내에서는 배송 로봇을 실시간 신호 정보와 연계한 시연이 있었으나~\cite{boannews2024robot}" 문장은 (d)와 겹치므로 `\cite{boannews2024robot,hyundai2024dale}`로 합치거나 삭제.

### (e) main_en.tex 대응 문안
```latex
% Intro, paragraph 1, after "...cross roads at crosswalks, subject to the same signals as a pedestrian."
Deployed sidewalk robots perform this crossing with onboard sensors. Starship robots check vehicles and the pedestrian signal with twelve cameras, ultrasonic sensors and radar at pre-mapped crossing points and report about 125,000 road crossings per day~\cite{starshipfaq,starship2022roadusers,heinla2022patent}. Robots certified in Korea perceive their surroundings with LiDAR and cameras or with cameras alone, and for many models the certificate requires remote approval from the control center before autonomous crossing at unsignalized crosswalks~\cite{kiria2026cert,robotisaifaq,neubilityfaq}.

% Intro, paragraph 3, at the end
Both limits appear in deployment. The Korea Road Traffic Authority stated that existing outdoor robots recognize only the signal state by camera, cannot know the remaining time, and fail under weather, backlight and obstacles~\cite{koroad2024signal}. In 2024 a delivery robot in Incheon could not see the pedestrian signal because a car had stopped over the stop line; the remote operator inferred green from other pedestrians and drove the robot across, the signal changed, and the robot contacted a right-turning vehicle~\cite{aitimes2024neubility}. A remote operator sees the same cameras as the robot and therefore shares its viewpoint constraint.

% Intro, paragraph 4, after the SPaT sentence
In Korea, a 2024 demonstration linked the police real-time signal feed to a delivery-robot fleet controller for crossing, but it added only signal information and left vehicle perception to onboard sensors~\cite{hyundai2024dale,boannews2024robot}.

% Related Work A, after "...so the remaining green time is unavailable."
Commercial sidewalk robots follow the same structure. Starship's patent describes reading the pedestrian signal with an onboard camera, judging vehicles by size and trajectory, and monitoring hazards with a second sensor during the crossing~\cite{heinla2022patent}; company material states that robots cross at pre-mapped points when the pedestrian light is green or when judged safe~\cite{starship2022roadusers}, and mentions communication with traffic-light systems in some areas without describing it~\cite{starship2022wild}. In Korea, Neubility's camera-only and ROBOTIS's LiDAR--camera robots read signal colors with onboard cameras~\cite{neubilityfaq,bloter2026neubie,robotisaifaq}, and Hyundai--Kia demonstrated delivering police signal data through a fleet controller with onboard vision re-checking the on-site signal~\cite{hyundai2024dale}.
```

## 5. 분량 주의
(a)+(b)+(c)+(d)를 모두 넣으면 서론·관련 연구가 약 250단어 늘어난다. RA-L 8쪽 한도를 생각하면 (b)와 (d)를 우선 넣고, (a)는 첫 문장만, (c)는 (d)에 합치는 것을 권한다.
