"""K9 전용: 진욱님이 정한 설정값을 업데이트 때 한 번만 넣어 준다.

- PRESETS 의 번호가 기기에 저장된 K9PresetVersion 보다 크면 그 묶음을 적용하고 번호를 올린다.
- 한 번 적용한 묶음은 다시 적용하지 않으므로, 그 뒤에 메뉴에서 직접 바꾼 값은 덮어쓰지 않는다.
- 새 값을 업데이트로 보내려면 번호를 하나 올린 묶음을 아래에 추가한다(바꿀 항목만).
- 이 브랜치에 없는 항목은 건너뛴다.
- 진욱님이 차에서 직접 바꾼 값은 주행 로그(initData)에서 읽어 다음 묶음에 그대로 적어 둔다(덮어써서 되돌리지 않는다).
"""
PRESETS = [
  # 1: 2026-12-17 설정 파일 v10(백업 대비 변경 8개) + 새 기능 "모두 2" + 저속 회전 최저 계산 속도
  (1, {
    "CustomSteerMax": 450,
    "CustomSR": 140,
    "AutoCurveSpeedFactor": 120,
    "TFollowGap4": 130,
    "SpeedTFFactor": 13,
    "MyDrivingModeAuto": 0,
    "MyDrivingMode": 3,
    "VehicleNaviAtcHighwaySpeed": 80,
    "K9NooMode": 2,
    "K9EdgeAvoidMode": 2,
    "K9StopObstacleMode": 2,
    "K9CenterPassMode": 2,
    "K9LowSpeedTurnMin": 10,
    # 진욱님이 차에서 직접 바꾼 값(2026-12-17 21시 주행 로그에서 확인) — 재설치해도 유지되도록 기록
    "AutoBlinkerControl": 1,
    "ModelPathIndicator": True,
    "K9AtcForkStartDist": 700,
    "K9HighwayRampMin": 68,
    "AutoTurnControlHighwaySpeed": 80,
  }),
  # 2: 2026-12-17 23시 진욱님 선택(주행 000001f8 우회전 분석 뒤): 좌·우회전 전 시속 15까지 감속, 700m 전부터 차로 옮기기
  (2, {
    "AutoTurnControlSpeedTurn": 15,
    "K9AtcTurnStartDist": 700,
  }),
  # 3: 2026-12-17 23시 진욱님 선택(직접 페달 운전 43분 분석 뒤): 가속 세기 "중간", 컴포트 브레이크 2.0(선택은 1.9, 허용 최저가 2.0)
  #    시속 0/10/40/60 가속 한도 1.8/1.5/1.15/0.95 → 1.3/1.1/0.9/0.75 (80km/h 이상은 그대로), 감속은 더 멀리서 부드럽게
  (3, {
    "CruiseMaxVals0": 130,
    "CruiseMaxVals1": 110,
    "CruiseMaxVals2": 90,
    "CruiseMaxVals3": 75,
    "ComfortBrake": 200,   # 진욱님 선택은 1.9였으나 원본이 2.0~3.0만 허용(코드에서 묶음) → 허용 최저값 2.0
  }),
  # 4: 2026-12-18 05:55 진욱님 지시("니가 바꿔"): 차가 차로 중앙보다 오른쪽으로 8~15cm 치우쳐 달려(우커브 47cm) 카메라 YAW 보정 -0.10도
  (4, {
    "CameraYawTrimDeg": -10,
  }),
  # 5: 2026-12-18 06:25 진욱님 지시("파고들면 SAD하고 SR 조정해 로그 쌓이면"), k9-1.0.0 전용.
  #    새 모델이 좌·우커브 모두 안쪽으로 파고듦(우커브 +39cm, 좌커브 -25cm). 고정 조향 지연 0.30초가 학습값 0.15초보다 길어
  #    모델이 더 먼 앞을 보고 일찍 꺾음 → 0.20초로 한 단계 낮춤. SR(140, 학습 14.1)은 이 결과를 본 뒤 조정.
  (5, {
    "SteerActuatorDelay": 20,
  }),
  # 6: 2026-12-18 07:05 진욱님 지시("커브 회전 시 좌우 붙는 것도 SAD·SR 조정해서 업데이트해, 다른 것도 포함해서"), k9-1.0.0 전용.
  #    SR 140 → 133(5%): 같은 핸들각을 더 큰 회전으로 읽어 덜 꺾음 → 커브 안쪽 파고듦·교차로 과회전 함께 완화 목적.
  #    고속도로 분기 앞 감속 80 → 70: 진출 차로가 분기 100~150m 전에야 열려(05:16·06:40 두 번 모두) 차로 옮길 시간이 부족.
  (6, {
    "CustomSR": 133,
    "AutoTurnControlHighwaySpeed": 70,
  }),
  # 7: 2026-12-18 18:40 진욱님 지시("기록만 하지 말고 일단 설정에 갖다 넣어, 운행하면서 데이터 쌓아 나가게").
  #    기록만 하던 기능을 적용 단계로: 진출 차로 열림 미리 인정(2), 기억한 나들목 앞 미리 감속(2),
  #    내 운전 배우기 적용(2: 커브가 속도를 정한 통과 5개가 모인 반경대부터), 추월·회피 알림(2: 알림만, 차는 움직이지 않음).
  (7, {
    "K9ExitEarly": 2,
    "K9ExitMemMode": 2,
    "K9CurveLearnMode": 2,
    "K9LeadAvoidMode": 2,
  }),
  # 8: 2026-12-18 18:10 진욱님 선택("되돌려"): 분기 진출을 옛 동작으로. 분기 안내가 시작되면 진출 차로가 열리기 전부터
  #    차선변경을 미리 요청(원본 동작). 갓길이 넓은 곳에서 갓길 쪽으로 움직일 수 있으므로 분기 앞에서 핸들에 손을 두고 확인.
  (8, {
    "K9ExitEarly": 0,
  }),
  # 9: 2026-12-18 18:40 진욱님 지시("학습 이 정도면 안 돼? 항목에 반영해봐"): 지금까지 로그 429구간을 다시 돌려 찾은
  #    '커브가 속도를 정한 통과' 10건을 내 운전 배우기 자료에 미리 넣는다(차에 이미 같은 칸 자료가 있으면 건드리지 않음).
  #    반경대별 5건이 차면 적용되므로 100~150m대는 1건, 150~250m대는 2건만 더 모이면 반영된다.
  (9, {
    "K9CurveLearnSeed": {"b0-60": [2.3], "b60-100": [1.05, 2.93], "b100-150": [0.99, 1.17, 1.24, 1.7], "b150-250": [1.12, 1.07, 0.79]},
  }),
  # 10: 2026-12-18 21:30 진욱님 지시("아이디어 반영해"): 분기 앞 차로 안 미리 붙기(2), 지금까지 로그에서 찾은 나들목 2곳을
  #     나들목 기억에 미리 넣음(차에 이미 있는 곳은 건드리지 않음). 늦은 자동 진입 막기(2초)는 기본값으로 켜짐.
  (10, {
    "K9ExitHugMode": 2,
    "K9ExitMemSeed": [
      {"lat": 35.414021, "lon": 126.656616, "hdg": 316.0, "side": "L", "dist": 244.0, "n": 1},
      {"lat": 35.302544, "lon": 126.559864, "hdg": 207.0, "side": "R", "dist": 253.5, "n": 2},
      {"lat": 34.987526, "lon": 127.512573, "hdg": 101.0, "side": "R", "dist": 99.0, "n": 2},
      {"lat": 34.917641, "lon": 127.547791, "hdg": 211.0, "side": "R", "dist": 254.0, "n": 1},
    ],
  }),
  # 11: 2026-12-18 21:45 진욱님 선택("409로 되돌려 올리기"). CustomSteerMax 450 → 409.
  #     로그 429구간: 384·409로 달린 248구간은 조향 모터 일시 정지(steerTempUnavailable) 0회, 450 이후 180구간은 30회.
  #     대부분 최대 힘(93% 이상)을 0.4초 넘게 낸 직후. 회전 중 1.3초마다 힘이 0으로 떨어졌다가 다시 쌓여
  #     실제 낸 힘이 오히려 줄었음(000001f8-23 우회전: 목표 곡률의 절반).
  (11, {
    "CustomSteerMax": 409,
  }),
  # 12: 2026-12-18 21:50 진욱님 지시("깜빡이 안 넣어도 들어가라고"): 좌회전·왼쪽 분기 차로 옮기기 자동.
  #     중앙선 방지 조건(왼쪽 점선 1초 + 레이더 마주 오는 차 없음)을 만족할 때만.
  (12, {
    "K9AtcLeftAuto": 1,
  }),
  # 13: 2026-12-19 진욱님 "일단 넣어보자" — ad2das 포크 차선 중앙 학습 보정 켜기(빠른 복귀는 기본 켜짐)
  (13, {
    "LaneCenterBlend": 1,
  }),
  # 14: 2026-12-19 진욱님 "고속도로 나들목·혼자 자동 추월·교차로 회전에 집중, 전부 다 해": 느린 앞차 자동 추월·복귀(모드 4)
  (14, {
    "K9LeadAvoidMode": 4,
    "K9TurnSteerDeltaUp": 8,       # 교차로 회전 중에만 핸들 감는 속도 5 → 8(0→409 약 0.8초 → 0.5초)
  }),
  # 15: 2026-12-19 진욱님 "추월해서 차선변경하고 속도를 순간적으로 올려야" — 추월 중 가속 한도 1.2m/s²(평소 시속 80~110에서 약 0.7~0.8)
  (15, {
    "K9OvertakeAccel": 120,
  }),
  # 16: 2026-12-19 19:17 진욱님 "항목 수정해서 올려": 분기 진출을 '진출 차로가 열리면 바로 출발'(2)로.
  #     옛 동작(0)은 재생 000001fc-39에서 분기 644m 전에 갓길 쪽으로 시작. 2는 진출 차로가 열린 97m에서 시작(진욱님 직접 92m)
  (16, {
    "K9ExitEarly": 2,
  }),
  # 17: 2026-12-20 진욱님 "둘 다" + "좌표 올려도 돼": NOO 차로 옮긴 곳 기억(K9NooMoveData)에 지난 로그(12-16~18)에서
  #     분기 쪽으로 차로를 끝까지 옮긴 곳 7곳(모두 진욱님 손)을 미리 넣음. 차에 이미 있는 곳(같은 쪽 150m 안)은 건드리지 않음
  (17, {
    "K9NooMoveSeed": [
      {"lat": 34.925003, "lon": 127.554115, "hdg": 36.2, "side": "R", "dist": 577.0, "n": 1},
      {"lat": 35.413502, "lon": 126.657227, "hdg": 316.0, "side": "L", "dist": 323.0, "n": 1},
      {"lat": 35.302486, "lon": 126.55983, "hdg": 207.6, "side": "R", "dist": 244.0, "n": 1},
      {"lat": 37.407772, "lon": 127.110565, "hdg": 267.0, "side": "R", "dist": 1084.0, "n": 1},
      {"lat": 34.983807, "lon": 127.518349, "hdg": 135.0, "side": "L", "dist": 187.0, "n": 1},
      {"lat": 34.917431, "lon": 127.54763, "hdg": 211.0, "side": "R", "dist": 227.0, "n": 1},
      {"lat": 34.800964, "lon": 127.644402, "hdg": 102.1, "side": "R", "dist": 405.0, "n": 1},
    ],
  }),
  # 18: 2026-12-20 진욱님 "시내에서는 무조건 실선이라도 넘어가, 거리 상관없이. 버스차로는 나중에 로그 나오면 다시 설정"
  # 18: 2026-12-20 진욱님 지시("시내에서는 실선이라도 넘어가", "티맵 차선 정보와 연동"): 시내 경로 차로 옮기기 실선 넘기.
  (18, {
    "K9CitySolidCross": 1,
  }),
  # 19: 2026-12-20 진욱님 선택("지금 켜서 올려"): 직진 경로인데 회전 전용 차로에 있으면 티맵 차로 안내로 미리 빠져나오기.
  (19, {
    "K9CityLanePrep": 1,
  }),
  # 20: 2026-12-21 진욱님 선택("켜서 올림"): NOO 티맵 차로 그림 사용 + 버스전용차로(추정)로 추월 안 함.
  (20, {
    "K9NooNavi": 1,
    "K9OvertakeBusBlock": 1,
  }),
  # 21: 2026-12-21 진욱님 선택("켜서 올림"): 시내 교차로 앞 가속 안 하기 + 비 오는 날 모드.
  (21, {
    "K9SignalPrep": 1,
    "K9RainMode": 1,
  }),
  # 22: 2026-12-21 진욱님 선택("0.05로 한 단계"): 조향 마찰 0.025 → 0.05. 로그 추정은 고속 약 0.09, 저속은 더 큼(표본 적음).
  #     횡가속 계수(1900)는 그대로: 고속 추정 3.3~3.9, 저속 추정 1.3~1.5라 1.9가 그 사이.
  (22, {
    "LateralTorqueFriction": 50,
  }),
  # 23: 2026-12-21 진욱님 지시("니가 사각 BSD 바꿔"): 시각 BSD 신뢰도 기준 45 → 기본 94. 시각 BSD(OnnxBsdEnabled)는 꺼진 그대로라
  #     지금 주행엔 영향 없음, 나중에 켰을 때 옆에 차가 없는데 있다고 잘못 판단하는 것을 막음.
  (23, {
    "OnnxBsdThreshold": 94,
  }),
  # 24: 2026-12-21 진욱님 선택(다른 AI 교차 발견): 핸들 최대 힘 450 → 409. 조향 모터 멈춤 25번이 모두 450일 때,
  #     직전 힘 419~450(384·409 때는 0번). + 시동 직후 쏠림 줄이기(적분 보정값 미리 넣기) 켬.
  (24, {
    "CustomSteerMax": 409,
    "K9LatIWarm": 1,
  }),
  # 25: 2026-12-22 진욱님 지시: 차가 스스로 옮기거나 돌 때 깜빡이 자동(주차 시험을 한 번 한 뒤부터), 깜빡이만으로 차로 바꾸기 없앰.
  (25, {
    "K9AutoBlinker": 1,
    "K9BlinkerNoLaneChange": 1,
  }),
  # 26: 2026-12-22 진욱님 지시(ssikssik 대조 6번): 느린 앞차에 따라붙기 전에 미리 추월. 조향 한도·조향비·선행 조향은 기본값(변화 없음)으로만 넣음.
  (26, {
    "K9OvertakeFast": 1,
  }),
  # 27: 2026-12-22 진욱님 "올려": 차선 색 인식을 기록만(초당 5번, 가장 가벼운 단계). 주행 판단에는 쓰지 않음.
  (27, {
    "CcncLaneTypeDetection": 1,
  }),
  # 28: 2026-12-23 진욱님 "아까 네 아이디어 올려봐": 차로를 옮겨야 하는데 옆 차 때문에 못 옮기면 속도를 살짝 맞춰 틈 만들기.
  (28, {
    "K9AtcGapMode": 2,
  }),
  # 29: 2026-12-23 진욱님 "첫번째 마지막꺼 올려": 교차로 기억 적용, 고속도로 합류(깜빡이·속도는 차가, 옮기기는 핸들을 살짝 밀면)
  (29, {
    "K9TurnMemMode": 2,
    "K9MergeMode": 2,
  }),
  # 30: 2026-12-23 진욱님 "내가 패스한 거 말고 나머지 올려라": 커브·정지선·터널·톨게이트 기억, 내리막, 끼어들기, 정체 꼬리, 출발 반응,
  #     화물차 옆 비켜 가기, 램프 가운데 잡기 기억
  (30, {
    "K9CurveMemMode": 2,
    "K9StopMemMode": 2,
    "K9TunnelMode": 2,
    "K9TollMode": 2,
    "K9DownhillMode": 2,
    "K9CutInMode": 2,
    "K9JamMode": 2,
    "K9FastStart": 2,
    "K9TruckShift": 2,
    "K9RampMemMode": 2,
  }),
  # 31: 2026-12-24 진욱님: 고속도로는 카메라+티맵, 일반 도로는 카메라만으로 커브 감속("자동으로 변경")
  #    고속도로 출구는 커브 전에 80까지 줄이고 램프는 굽은 만큼 80~70으로(출구 앞 속도 70 → 80, 램프 최저 68은 그대로)
  (31, {
    "K9TurnSpeedAuto": 1,
    "AutoTurnControlHighwaySpeed": 80,
  }),
  # 32: 2026-12-24 진욱님 "다 만들어": 시내 회전 차로 미리 가기, 카메라가 차선을 놓치면 알림, 합류 차 비켜 주기
  (32, {
    "K9TurnLaneMode": 2,
    "K9CamPoorMode": 2,
    "K9MergeYieldMode": 2,
  }),
  # 33: 2026-12-24 진욱님 "적정한 값이라면 수정해서 넣어": 횡가속 계수 1900은 그대로 두고 빠를 때 미리 넣는 힘에만 2500. 업다운 5·7은 그대로
  (33, {
    "K9LatAccelHigh": 2500,
    # 조향비 133 → 137을 꼭 함께. 지금은 빠를 때 힘을 더 미는 것과 133이 덜 돌게 하는 것이 서로 지워지고 있어,
    # 위 값만 바꾸면 시속 57 이상에서 3~4% 덜 돌고(바깥), 조향비만 올리면 5% 더 돎(안쪽). 함께면 ±1% (로그 계산, 실차 전)
    # 실제 조향비는 13.8~14.4로 재지만, 전에 안쪽으로 파고든 적이 있어 140 대신 137
    "CustomSR": 137,
  }),
  # 34: 2026-12-24 진욱님 "그 로직 만들어서 넣어": 모든 경로 회전에서 조금 일찍 감고, 과하면 바로 풀고 다음엔 덜 감기
  (34, {"K9TurnMemMode": 3}),
  # 35: 2026-12-24 진욱님 "시뮬레이션해서 적정값 찾아서 올려": 로그에서 차로 변경은 시작부터 차체가 다 넘어갈 때까지 보통 3.8초(긴 것 4.9초).
  # 2초 전 시작은 갈림길에서 선에 걸침 → 4초보다 적게 남으면 스스로 시작하지 않음
  (35, {"K9ForkLateCut": 40}),
  # 36: 2026-12-24 진욱님 "앞차가 화물차인데 가까이 가서 급브레이크" + "상황에 맞게 자동으로 항목 숫자가 바뀌게":
  # 레이더에 150m부터 보이는 느린 앞차에 미리 살살 감속, 조향비를 차가 배운 값에 맞춰 133~140 안에서 스스로 조절
  (36, {"K9FarLeadMode": 2, "K9SrAuto": 1}),
  # 37: 2026-12-24 진욱님 "13일 때가 가장 잘 돈다 그 말 아니야" → "일단 그렇게 해": 교차로 회전 진입 속도 15 → 13
  (37, {"AutoTurnControlSpeedTurn": 13}),
  # 38: 2026-12-24 진욱님 "나머지도 돌려 자동 찾아": 설정 301개를 훑어 로그로 이득이 보인 둘.
  # 길 기울기에 맞춘 가감속 보정, 많이 흔들린 방지턱은 기억해 다음에 더 천천히
  (38, {"K9GradeComp": 1, "K9BumpMode": 2}),
  # 39: 2026-12-24 21:32 주차 시험에서 바깥 등이 안 켜지고 계기판만 켜짐 → 진욱님이 정해 둔 방식:
  # 왼쪽 깜빡이를 켜면 상황을 보고 추월, 복귀는 깜빡이 없이 스스로. 계기판만 켜는 자동 깜빡이는 끔
  (39, {"K9OvertakeLever": 1, "K9AutoBlinker": 0}),
  # 40: 2026-12-24 진욱님 "깜빡이 켜면 자동 차선변경 부활해 놓고 설정에서 0으로": 기능은 되살리고 꺼 둠
  (40, {"K9BlinkerNoLaneChange": 1, "K9BlinkerLaneChange": 0}),
  # 41: 2026-12-25 진욱님 "추월할 때 너무 급격하게 속도가 올라가 동승자가 놀랄 것 같다": 추월 가속 1.2 → 0.8, 천천히 올림
  (41, {"K9OvertakeAccel": 80}),
  # 42: 2026-12-25 진욱님 "1차로로 정속 주행 1분 이상 못하게, 1·2차로에 차가 없으면 2차로로, 깜빡이 안 켜도 자동으로"
  (42, {"K9PassLaneMin": 1}),
  # 43: 2026-12-25 진욱님 "80 이하에서는 추월을 못 하게 돼 있으니 자동으로 차선 변경할 수 있게"
  (43, {"K9BlinkerLaneChange": 2}),
  # 44: 2026-12-25 진욱님 "정속 주행 시간 되면 2차로로 빠지는 로직은 삭제해"(로그 00000204 1112초: 그 규칙이 옆 차 바로 옆으로 들어가려 함)
  (44, {"K9PassLaneMin": 0}),
  # 45: 2026-12-25 진욱님 "서행에서 중앙 유지 못 함, 내가 핸들 개입이 많아져"(로그 00000208--8e 2~5번 구간)
  (45, {"K9LowCenter": 2}),
  # 46: 2026-12-26 진욱님 "오른쪽 분기는 자동으로 들어가게 해, 깜빡이 안 넣어도"(로그 0000020d 순천IC·신대교차로: 나가는 차로를 실선으로 읽어 못 들어감)
  (46, {"K9ExitEarly": 3}),
  # 47: 2026-12-26 진욱님 "분기 빠져나가는 것만 자동으로, 다른 건 모두 항목 지워버려, 내가 알아서 차선변경할게",
  #     "분기 맨 오른쪽 차선으로 자동 유도하는 기능도 지워". 설정 화면에서도 지웠고, 코드도 이 값과 상관없이 끔(desire_helper _k9_exit_only)
  (47, {"K9NooMode": 0, "K9LeadAvoidMode": 0, "K9OvertakeAccel": 0, "K9OvertakeFast": 0, "K9OvertakeLever": 0, "K9OvertakeColor": 0,
        "K9PassLaneMin": 0, "K9MergeMode": 0, "K9MergeYieldMode": 0, "K9CityLanePrep": 0, "K9TurnLaneMode": 0, "K9AtcGapMode": 0,
        "K9AtcLeftAuto": 0, "K9ExitHugMode": 0, "K9AtcTurnStartDist": 0, "K9AtcForkAuto": 0, "K9CenterPassMode": 0,
        "K9AutoBlinker": 0, "K9BlinkerNoLaneChange": 0, "K9BlinkerLaneChange": 1}),
  # 48: 2026-12-26 밤 진욱님 "자동추월기능은 남겨놔 자동복귀하고": 추월·복귀만 묶음 69 때 값으로 되살림
  #     (왼쪽 깜빡이를 켜면 추월, 오른쪽 깜빡이를 켜면 복귀. 12-25에 정하신 방식)
  (48, {"K9LeadAvoidMode": 4, "K9OvertakeAccel": 80, "K9OvertakeFast": 1, "K9OvertakeLever": 1, "K9OvertakeBusBlock": 1,
        "K9BlinkerNoLaneChange": 1}),
  # 49: 2026-12-29 진욱님 "기록만 하지 말고 적용해": 크루즈로 지나간 커브의 굽은 정도를 외워 다음에 미리 줄임(묶음 83)
  (49, {"K9ShapeMemMode": 2}),
  # 50: 2026-12-29 진욱님 "올려 검증해서": 일반 도로 커브도 차로 가운데로(묶음 84)
  (50, {"K9CurveCenter": 2}),
]


def _seed_exit_mem(params, seed, key="K9ExitMemData", cap=30) -> bool:
  """나들목 기억(또는 차로 옮긴 곳 기억)에 로그에서 찾은 곳을 합친다. 같은 쪽·150m 안에 이미 저장된 곳이 있으면 넣지 않는다."""
  import json
  from openpilot.selfdrive.carrot.k9_exit_memory import _dist_m
  raw = params.get(key)
  raw = raw.decode() if isinstance(raw, bytes) else (raw or "")
  try:
    data = json.loads(raw) if raw else []
  except Exception:
    data = []
  if not isinstance(data, list):
    data = []
  added = False
  for e in seed:
    near = any(x.get("side") == e["side"] and _dist_m(float(x["lat"]), float(x["lon"]), e["lat"], e["lon"]) < 150.0 for x in data)
    if not near and len(data) < cap:
      data.append(dict(e))
      added = True
  if added:
    params.put(key, json.dumps(data, separators=(",", ":")))
  return added


def _seed_curve_learn(params, seed) -> bool:
  """내 운전 배우기 자료에 로그에서 찾은 값을 합친다. 차에 이미 있는 칸은 그대로 둔다."""
  import json
  raw = params.get("K9CurveLearnData")
  raw = raw.decode() if isinstance(raw, bytes) else (raw or "")
  try:
    data = json.loads(raw) if raw else {}
  except Exception:
    data = {}
  if not isinstance(data, dict):
    data = {}
  added = False
  for key, values in seed.items():
    if not data.get(key):
      data[key] = list(values)
      added = True
  if added:
    params.put("K9CurveLearnData", json.dumps(data, separators=(",", ":")))
  return added


def apply_k9_presets(params) -> list:
  """적용한 (항목, 이전 값, 새 값) 목록을 돌려준다. 실패해도 부팅을 막지 않는다."""
  changed = []
  try:
    current = params.get_int("K9PresetVersion")
  except Exception:
    return changed
  latest = current
  for version, values in PRESETS:
    if version <= current:
      continue
    for key, value in values.items():
      try:
        if key == "K9ExitMemSeed":
          if params.check_key("K9ExitMemData") and _seed_exit_mem(params, value):
            changed.append((key, "", "seeded"))
          continue
        if key == "K9NooMoveSeed":
          if params.check_key("K9NooMoveData") and _seed_exit_mem(params, value, "K9NooMoveData", 40):
            changed.append((key, "", "seeded"))
          continue
        if key == "K9CurveLearnSeed":
          if params.check_key("K9CurveLearnData") and _seed_curve_learn(params, value):
            changed.append((key, "", "seeded"))
          continue
        if not params.check_key(key):
          continue
        if isinstance(value, bool):
          old = params.get_bool(key)
          if old != value:
            params.put_bool(key, value)
            changed.append((key, old, value))
          continue
        old = params.get_int(key)
        if old != value:
          params.put_int(key, int(value))
          changed.append((key, old, value))
      except Exception:
        continue
    latest = max(latest, version)
  if latest != current:
    try:
      params.put_int("K9PresetVersion", latest)
    except Exception:
      pass
  return changed
