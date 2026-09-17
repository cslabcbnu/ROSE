# 커스텀 executor로 좋은 논문을 쓴 사례: 읽기 목록

2026-09-17 정리. 순서는 ROSE_NEXT(`executor-focus.md`)와의 관련도 순이다. 별표는
"먼저 읽을 것". 서지는 검색으로 확인했지만 페이지 번호 등은 원문에서 다시 확인할 것.

## A. 직접 경쟁: OS에 스케줄링을 넘긴 executor

### ★ ROSRT: Enabling Flexible Scheduling in ROS 2 — Liu, Wagle, Ahmed, Tong, Anderson (UNC). **RTSS 2025**
- 문제: rclcpp executor는 선점도 사용자 우선순위도 없다. 기존 변형들은 선점, 우선순위,
  범용성 중 하나를 포기했다.
- 만든 것: `NoExecutor`. wait set도 event queue도 없이 DDS의 메시지 이벤트 핸들러에서
  **곧바로 OS worker 스레드에 콜백을 배정**하고, 스케줄링을 OS에 맡긴다. FP는
  SCHED_FIFO, EDF는 **SCHED_EXT로 직접 구현한 EDF 스케줄러**(Linux 6.12+).
  subscription에 `set_sched_attr`/`set_edf_attr` 두 함수만 추가, 나머지 API는 그대로.
- 결과: publisher→subscriber 오버헤드 69 µs를 최대 60% 감축(p99 47 µs). Autoware
  Reference System(LiDAR 모듈 시뮬레이션) 사례 연구.
- 왜 중요한가: **우리 focus 문서 4절의 1번(wake 경로 단축)과 4번(배치)을 유저스페이스와
  DDS 위에서 이미 상당 부분 했다.** ROSE_NEXT는 이 위에 서야 한다. 남는 차이는
  (a) DDS 수신 스레드 → worker라는 hop이 커널 publish → worker로 줄어드는 것,
  (b) 메시지가 나르는 end-to-end 데드라인(ROSRT의 EDF 속성은 subscription별 정적),
  (c) zero-copy ring, 장치 fence와 dispatch가 한 경로라는 것. 47 µs를 크게 밑돌지
  못하면 (a)는 주장할 수 없다.
- 코드: github.com/sizheliu-unc/rclcpp. Table I(기존 executor 비교표)와 III절의
  "polling points problem" 설명이 관련 연구 절을 쓸 때 그대로 유용하다.
- PDF: http://www.cs.unc.edu/~anderson/papers/rtss25b.pdf

### ★ Callback Isolated Executor — Ishikawa-Aso, Yano, Azumi, Kato (TIER IV). **RTAS 2025 WiP** "Middleware-Transparent Callback Enforcement in Commoditized Component-Oriented Real-Time Systems"
- 콜백(그룹)마다 OS 스레드 하나, epoll 대기, thread configurator가 정책·우선순위·
  affinity 설정. "nested scheduling" 제거가 논지.
- robotaxi 공도 주행에서 최악 응답시간 약 5배 개선. Agnocast와 세트로 Autoware에 들어감.
- ROSRT는 각주에서 "정확한 메커니즘이 불분명하다"며 비교에서 제외했다. 두 그룹이
  같은 방향으로 가고 있다는 뜻이다.
- github.com/autowarefoundation/callback_isolated_executor

## B. executor 안에 우선순위·데드라인을 넣은 계열 (Kim 그룹, UC Riverside)

### ★ PiCAS: New Design of Priority-Driven Chain-Aware Scheduling for ROS2 — Choi, Xiang, Kim. **RTAS 2021**
- rclcpp executor를 고쳐 체인 우선순위를 엄격히 따르게 하고, 콜백·노드·executor
  배정 알고리즘과 응답시간 분석을 함께 제시. 커스텀 executor 논문의 원형.
- github.com/rtenlab/ros2-picas. "체인 우선순위 + 분석 + 구현 + 평가"라는 논문
  구조를 그대로 배울 것.

### Timing Analysis and Priority-driven Enhancements of ROS 2 Multi-threaded Executors — Sobhani, Choi, Kim. **RTAS 2023** (확장판 arXiv 2408.08440)
- 멀티스레드 executor의 응답시간 모델과 **Chain-Instance-Level EDF**: 체인 인스턴스의
  데드라인으로 콜백을 정렬. 우리의 "메시지가 데드라인을 나른다"와 가장 가까운
  아이디어이지만 프로세스 안에 갇혀 있다.

### Theory-Guided Adaptive Scheduling for ROS 2 (LaME) — Enright, Sobhani, Kim. **RTNS 2025**
- 런타임 모니터링 + 분석으로 스레드 예산과 체인 배정을 동적으로 조정. Autoware
  reference system, Jetson. "분석을 런타임에 쓴다"는 각도.

## C. 분석 기반 (executor 의미론이 왜 분석을 어렵게 하는가)

### ★ Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling — Casini, Blass, Lütkebohle, Brandenburg. **ECRTS 2019**
- rclcpp executor의 polling point 의미론을 처음 모델링. 우리가 "커널 dispatch는
  모델을 교과서적으로 단순화한다"고 주장하려면 이 논문이 기준선이다.

### Response Time Analysis and Priority Assignment of Processing Chains on ROS2 Executors — Tang et al. **RTSS 2020**
### A ROS 2 Response-Time Analysis Exploiting Starvation Freedom and Execution-Time Variance — Blass, Casini, Bozhko, Brandenburg. **RTSS 2021**
### Real-Time Scheduling and Analysis of Processing Chains on Multi-threaded Executor in ROS 2 — Jiang et al. **RTSS 2022**
### End-to-End Timing Analysis in ROS 2 — Teper, Günzel, Ueter, von der Brüggen, Chen. **RTSS 2022**
### Thread Carefully: Preventing Starvation in the ROS 2 Multi-Threaded Executor — Teper et al. **EMSOFT 2024**
- 멀티스레드 executor의 기아 문제와 최소 수정. "기존 executor의 버그를 찾아 고치고
  분석한다"는 유형의 논문.

### Fixed-Priority and EDF Schedules for ROS2 Graphs on Uniprocessor — Bell, Teper, Günzel, Gill, Chen. arXiv 2512.16926 (2025-11)
- events executor의 큐를 바꾸고 LIFO 전달을 요구해 임의 그래프에 job-level 고정
  우선순위를 구현. DAG 태스크 모델과의 동치를 보임.

## D. 자동화·실무 계열

### ROS-Llama: Automatic Latency Management for ROS 2 — Blass, Hamann, Lange, Ziegenbein, Brandenburg. **RTAS 2021**
- 사용자가 RT 지식 없이 지연 목표만 주면 SCHED_DEADLINE 예약과 배정을 자동으로.
  "Benefits, Challenges, and Open Problems"라는 부제대로 열린 문제 목록이 유용.

### The rclc Executor — Staschulat, Lütkebohle, Lange. **EMSOFT 2020 WiP** (+ Budget-based real-time Executor for Micro-ROS, arXiv 2105.05590)
- micro-ROS용 결정적 executor. 실행 순서 고정, 트리거 조건, 예산.

## E. 개관

### ★ A Survey of Real-Time Support, Analysis, and Advancements in ROS 2 — Casini, Chen, Li, Reghenzani, Teper. **LITES 2026** (arXiv 2601.10722)
- executor 설계, 분석, GPU 관리, micro-ROS, DDS 지연 bound, 도구까지 분류. 관련
  연구 절의 뼈대로 쓰기에 가장 좋다. 가장 먼저 읽을 것.

## 읽으면서 확인할 질문

1. ROSRT가 DDS 이벤트 핸들러에서 worker를 깨우기까지의 경로에서 무엇이 47 µs를
   차지하는가. 커널 publish → worker 직접 wake가 그중 얼마를 없앨 수 있는가.
2. ROSRT/CIE/CIL-EDF 어느 것도 **프로세스 경계를 넘어 메시지에 실린 데드라인**을
   쓰지 않는가. (지금까지 본 바로는 그렇다. 이것이 ROSE_NEXT의 명분 2번이다.)
3. 이들 논문의 평가가 공통으로 쓰는 워크로드는 Autoware Reference System이다.
   우리도 같은 것을 써야 비교가 된다.
4. ROSRT Table I의 비교 축(선점, 우선순위, 폴링 여부, 범용성, 오버헤드)에 "데이터
   경로와 통합", "프로세스 간 데드라인", "장치 이벤트" 세 열을 더한 것이 우리 표다.

## 출처
- ROSRT: http://www.cs.unc.edu/~anderson/papers/rtss25b.pdf
- PiCAS: https://dblp.org/rec/conf/rtas/ChoiXK21.html , https://github.com/rtenlab/ros2-picas
- Sobhani RTAS 2023 확장판: https://arxiv.org/abs/2408.08440
- LaME: https://intra.ece.ucr.edu/~hyoseung/pdf/RTNS25_LaME.pdf
- Casini ECRTS 2019: https://drops.dagstuhl.de/storage/00lipics/lipics-vol133-ecrts2019/LIPIcs.ECRTS.2019.6/LIPIcs.ECRTS.2019.6.pdf
- Blass RTSS 2021: https://people.mpi-sws.org/~bbb/papers/pdf/rtss21-ros.pdf
- Teper EMSOFT 2024: https://web.eng.fiu.edu/gaquan/Papers/ESWEEK24Papers/EMSOFT/EMSOFT_347_Teper
- Bell arXiv 2512.16926: https://arxiv.org/abs/2512.16926
- ROS-Llama: https://ieeexplore.ieee.org/abstract/document/9470451
- rclc executor: https://arxiv.org/pdf/2105.05590
- Survey LITES 2026: https://arxiv.org/abs/2601.10722
- CIE: https://github.com/autowarefoundation/callback_isolated_executor
