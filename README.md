🚁 제23회 한국로봇항공기경연대회
VTOL AAM 조난자 구조 자율비행 시스템
VTOL 고정익 기반 완전 자율비행 및 조난자 구조 임무 시스템 개발 프로젝트

🏆 프로젝트 개요
제23회 한국로봇항공기경연대회(AAM Tech Challenge)는
VTOL 고정익 항공기를 활용하여 천이 비행, 경로점 통과, 조난자 구조, 자동 착륙까지 수행하는 고난도 자율비행 대회이다.
본 프로젝트는 대회 본선 임무를 완수하기 위해
기체 설계부터 비행 제어, Vision 인식, Mission 로직, 실제 비행 검증까지 전 과정을 통합 개발하였다.

🎯 임무 목표
본 시스템은 다음 임무를 완전 자율로 수행하도록 설계되었다.
버티포트 자동 수직 이륙
지정된 경로점(WP1~WP5) 통과
회전익 ↔ 고정익 천이
조난자 자동 인식
조난자 구조 및 안전 구역 하기
버티포트 복귀 후 자동 수직 착륙

✈ 시스템 구성
1️⃣ Aircraft Platform
VTOL 4+1 구조
조난자 구조 장비 직접 설계
모듈형 기체 구성

2️⃣ Flight Control
ArduPilot VTOL Firmware 기반 제어
천이 가속도 ±0.3G 제한 조건 만족
고도 침하 최소화 제어 로직 구현
자동/수동 전환 검증

3️⃣ Autonomy Stack
Ubuntu 22.04
ROS2 Humble
MAVROS / MAVLink 통신
Mission State Machine 직접 구현
GNSS 10Hz 비행 로그 저장

4️⃣ Vision & Rescue
실시간 조난자 자동 인식
회전익 모드 정밀 접근 제어
GCS 기반 구조 장비 제어
중앙 가드 기준 정밀 하기

🧠 핵심 기술 요소
▪ VTOL 천이 안정화
회전익 → 고정익 전환 시 Pitch 보정
Throttle Ramp Profile 적용
고도 침하 최소화 로직
천이 구간 가속도 모니터링

▪ 자율 경로점 통과
고정익 Cruise 안정화
WP 통과 이벤트 스탬핑 기록
Mission 단계별 상태 검증

▪ 정밀 구조 임무
Vision 기반 목표물 추적
Hover 위치 오차 최소화
하기 위치 오차 보정 제어

🗺 Mission Flow
Vertical Takeoff (Rotary Mode)
        ↓
WP1 Hover
        ↓
Transition → Fixed-wing
        ↓
WP2 ~ WP5 Cruise
        ↓
Transition → Rotary
        ↓
Survivor Detection
        ↓
Rescue & Drop
        ↓
Return to Vertiport
        ↓
Autonomous Vertical Landing

📊 평가 항목 대응 전략
평가 항목	대응 전략
경로점 통과	GNSS 오차 최소화 튜닝
천이 기능	가속도 제한 제어 로직 적용
조난자 구조	Vision + Hover 안정화
착륙 정확도	버티포트 중심 좌표 보정
수행 시간	Mission 자동화 최적화
SW 가산점	자체 Mission Node 개발

📁 Repository 구조
.
├── mission/          # 자율 임무 로직
├── flight_control/   # VTOL 제어 및 천이 로직
├── vision/           # 조난자 인식 모듈
├── simulation/       # SITL / Gazebo 환경
├── hardware/         # 구조 장비 설계
├── logs/             # GNSS 및 비행 데이터
└── README.md

🔬 검증 과정
ArduPilot SITL 기반 사전 시뮬레이션
Gazebo 환경 전체 임무 검증
GNSS 궤적 분석
천이 가속도 데이터 확인
반복 실비행 테스트 수행

📈 프로젝트 성과
✔ 완전 자율 임무 수행
✔ 안정적 VTOL 천이 구현
✔ 조난자 자동 인식 및 구조 성공
✔ 정밀 자동 착륙 검증

🎥 결과 자료
실비행 영상
GNSS 궤적 시각화
시스템 아키텍처 다이어그램
구조 장비 설계 CAD

🧩 프로젝트 의의
본 프로젝트는 단순한 드론 제작이 아닌,
Flight Dynamics
Automatic Control
Computer Vision
Embedded System
Mission-level Autonomy
를 통합한 실제 AAM 자율 시스템 구현 사례이다.
