# PSFB-KAN 연구 총괄 보고서 작성 계약

사용자가 확인한 범위는 기존 PSFB-KAN 연구 전체와 TCC1 Experiment 4 통합이다.
8개 등록 실행의 원 CSV/JSON/manifest와 출판본을 확인하고 결과를 통합한다.
신규 모델 학습, 추가 Test 추론, 하이퍼파라미터 탐색 또는 시뮬레이션은 수행하지 않는다.

- S1 최초 PSFB-KAN, S2 성능 개선·확증, S3 물리 식별 최종 검증,
  S4 solver/식별 가능성 감사, S5 load-aware, S6 function reuse 경량화,
  S7 물리 해석·식별 가능성, S8 TCC1 adaptation.
- 수치의 집계 단위와 입력 정보가 다른 실행 사이의 RMSE를 합산하지 않는다.
- 과거 C2=물리 식별과 최근 C2=지속학습, S5 M2와 S8 M2를 구분한다.
- 긍정·부정 결과와 누수 교정/초안/solver cap을 함께 기록한다.
- 이전 결과를 그대로 보존하고 config.output의 고유 H: 경로에만 출판한다.
- 산출물: 한글 PDF/Markdown, 근거 수치 CSV/JSON, 원본 해시 목록,
  독립 PNG/SVG, 재현 코드·PowerShell, 전 페이지 PDF 렌더/시각 검수.
- 기존 8개 manifest/PDF와 사용한 원 표를 작성 전후 해시 검증한다.
  이것은 기존 전체 데이터·가중치의 새로운 전수 검증이나 재학습이 아니다.
- 저장 상한150MB; 대용량 데이터/모델 복제 없음. Git commit/push 없음.

출판 후 WORKLOG/DATA_REGISTRY/H_RESULTS_INDEX에 보고서 연결만 추가한다.
신규 실험 성과 또는 미수행 실로봇·폐루프·지속학습을 완료로 기록하지 않는다.
