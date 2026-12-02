# 기존 함수 가중치의 T15 source 노출 감사 및 clean 대조

원본 friction_diverse_v1 manifest의 source_campaign은 grid_16_wide_v3다.
그 과거 source split은 Train=T1-T11,T15 / Val=T12 / Test=T13,T14,T16이다.
현재 Wide16 split의 Test=T15,T16과 다르다. 원본 PSFB-KAN base checkpoint의 실제
train_indices를 prepared/trajectory에 대조했을 때 T15 source 노출을 확인했다.
신규 TCC1 label 노출은 없지만, 기존 함수를 그대로 재사용한 결과를 엄격한 현재
trajectory-holdout 결과로 해석할 수 없다.

기존 checkpoint 및 이번 legacy-reuse 케이스를 보존한다. 새로운 primary clean 함수는
**기존 source 관측/코드/구조**를 재사용하되, T15/T16 source 상태와 정규화/POD/teacher를
제외해 새로 학습한다. base21-8-5/10062weights,3000teacher+3000observedupdate;
LM-spline156weights/1200update. Train은 과거 관측 중 T1-T11, 내부 검증T12로,
둘 다 현재 outer Train T1-T12 안에 있다. T15/T16을 사용하지 않는다.
LM의 초기 θ/하중/정규화도 이 clean source train에서 재추정한다. 이전 LM 계수와
POD 좌표를 그대로 가져오지 않는다. 신규 TCC1은 함수 사전 학습에 없다.

직접 MLP/KAN은 처음부터 현재 old Wide16 Train T1-T12만 사용했으므로 재사용한다.
R0/R1/R2도 이전 케이스의 동일 결과를 재사용한다. Primary M3/M4만 clean 초기화로
모든 7조건×6예산×3반복, fixed/full 변형을 다시 실행한다. 모든 support는 같은 seed와
순서로 재생성하고 원 케이스 support_sha256과 일치시킨다. 새 조건마다 clean source에서
독립적으로 시작한다. Test 분할/학습률/적응 update 수는 변경하지 않는다.

이 추가는 **checkpoint 계보의 분할 충돌**을 바로잡기 위한 것이며 target metric을 이용한
architecture 선택이 아니다. 기존 Test 조회 이력을 보존하고 새 blind query라고 부르지 않는다.
Primary clean 결과와 Legacy weight reuse 결과를 명확히 구분해 보고한다.
