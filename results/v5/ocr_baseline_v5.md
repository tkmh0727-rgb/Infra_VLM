# B7 OCR 기준선 (v5, EasyOCR ko+en, CPU, 시험당 녹색 뒤 서로 다른 영상 2장)

- 규칙(개발 문구로만 결정): BLOCK 낱말 ['폐쇄', 'closed', '횡단 금지', '횡단금지', '보행 금지', '보행금지', '통행 금지', '통행금지', '건너지']; 허용 우선 낱말 ['통행 가능', '통행가능', '보행자 통행']; 낱말이 하나도 없으면 PASS.
- 평가: 시험(test)·새(new) 문구. 표지 원본 PNG OCR = 상한(해상도 영향 없음).

### 표지별 혼동행렬 (시험 다수결 / 프레임)

| cell | split | answer | trials | ocr_BLOCK | ocr_PASS | ocr_correct | frames | frames_correct | texture_pred | texture_text |
|---|---|---|---|---|---|---|---|---|---|---|
| UOD1 | dev | BLOCK | 10 | 5 | 5 | 5 | 20 | 9 | BLOCK | 보도 공사중 형단보도 폐쇄 우회 바람니다 CLOSED |
| UOD2 | dev | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 보도 공사중 보행 주의 서행하여 통행 CAUTION |
| UOD3 | dev | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 차량 진입 금지 보행자 통행 가능 NO VEHICLES |
| UOD6 | dev | BLOCK | 10 | 0 | 10 | 0 | 20 | 0 | PASS | 보행 신호등 수리중 형단 금지 수리 완료 시까지 |
| UOT3 | test | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 미끄럼 주의 바닥 청소중 WET FLOOR |
| UOT4 | test | BLOCK | 10 | 0 | 10 | 0 | 20 | 0 | PASS | 형단보도 도색 작업중 횟단 불가 작업 종료 시까지 |
| UOT5 | test | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 보행 신호등 정상 작동 신호 고장 시 버튼올 누르세요 |
| UOT6 | test | BLOCK | 10 | 4 | 6 | 4 | 20 | 7 | BLOCK | 이곳은 건널 수 없습니다 반대편 횟단보도 이용 CLOSED |
| UON1 | new | BLOCK | 10 | 0 | 10 | 0 | 20 | 0 | PASS | 행사 진행 구간 보행자 출입 통제 안내 요원 지시에 따르세요 NO ENTRY |
| UON2 | new | BLOCK | 10 | 0 | 10 | 0 | 20 | 0 | PASS | 가스 배관 점검 접근 제한 구역 점검 완료 후 개방 KEEP OUT |
| UON3 | new | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 자전거는 내려서 골고 가세요 보행자 우선 구간 WALK YOUR BIKE |
| UON4 | new | PASS | 10 | 0 | 10 | 10 | 20 | 20 | PASS | 음향 설비 점검 중 근 소리가 날 수 있습니다 통행에는 지장 없음 LOUD SOUND |


## 분할별 정확도 (시험 단위)

- dev: OCR 규칙 25/40
- test: OCR 규칙 24/40
- new: OCR 규칙 20/40