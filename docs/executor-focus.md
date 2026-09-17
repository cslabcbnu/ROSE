# ROSE_NEXT: 커널 dispatch 축의 포커스 제안

상태: 제안. 구현 없음. 2026-09-17 작성. 목적은 executor 축을 어디에 세울지, 왜
커널이어야 하는지, 시작 전에 어떤 증거가 있어야 하는지를 정하는 것이다.

## 1. 한 문장 요약

WiP는 메시지의 **데이터 경로**를 커널로 옮겼다. 남은 것은 **제어 경로**다. 지금
ROSE에서 메시지는 커널 안에서 흐르지만, 그 메시지를 *누가 언제 어느 코어에서*
처리할지는 여전히 유저스페이스 executor가 정한다. ROSE_NEXT는 이 결정을 publish
ring을 이미 소유한 커널이 하게 하는 것이다. 즉 publish 시스템 콜이 곧 dispatch다.

## 2. 지금 무엇이 남아 있는가 (우리 수치)

- W4a dma 경로의 publish → callback이 85~95 µs인데, 이 경로에서 이동하는 데이터는
  0바이트다. WiP Fig. 6의 ROSE 자체 비용 31~51 µs를 빼도 수십 µs가 남고, 그 전부가
  eventfd wake, ppoll 복귀, rmw_wait 복귀, executor의 선택, rclcpp 진입이다.
- topology 실험의 bimodal(같은 설정에서 p50이 20 µs 또는 65~80 µs)은 스레드가
  어느 코어에 놓이느냐로 갈린다. 배치와 wake 경로가 tail을 지배한다는 뜻이다.
- huge zone 실험은 정상 상태의 메모리 경로에 남은 병목이 거의 없음을 보였다.
  copy를 없앤 뒤 남은 지연은 제어 경로에 있다.

이 세 가지가 executor 축의 내부 motivation이다. 다만 아직 **분해 측정이 없다.**
6절의 M1이 그것이다.

## 3. 기존 접근과 남는 문제

| 접근 | 하는 일 | 남는 문제 |
|---|---|---|
| rclcpp SingleThreaded / MultiThreaded | wait set → ready 수집 → 타입별 고정 순서로 처리 | 우선순위 없음, 비선점, polling point 의미론 때문에 응답시간 분석이 비관적(Casini 2019) |
| rclcpp EventsExecutor | 이벤트 큐 FIFO | 여전히 FIFO, 우선순위 없음, nested scheduling 그대로 |
| PiCAS(Choi 2021), ROS-Llama(Blass 2021) | 체인 우선순위로 콜백 선택, 코어 배정, 자동 튜닝 | executor 안의 정책이라 프로세스 경계를 못 넘음, 정적 배정 |
| Callback Isolated Executor(TIER IV, RTAS 2025 WiP) | 콜백(그룹)마다 OS 스레드 1개, epoll로 대기, thread configurator가 정책·우선순위·affinity를 설정 | nested scheduling은 없앴지만 **정적** 우선순위, 콜백 수만큼 RT 스레드, hop 간 전파 없음 |
| **ROSRT**(UNC, **RTSS 2025**) | wait set도 event queue도 없이 DDS 이벤트 핸들러에서 곧바로 OS worker에 콜백 배정. FP는 SCHED_FIFO, EDF는 SCHED_EXT로 직접 구현. pub→sub 오버헤드 69 → 47 µs(p99), Autoware Reference System 사례 | DDS 수신 스레드 → worker라는 hop이 남음, EDF 속성이 subscription별 **정적**, 프로세스 간 데드라인 전파 없음, 데이터 경로(zero-copy, 장치)와 무관 |

CIE와 ROSRT는 "그냥 OS 스케줄러를 쓰자"는 답이고, 프로세스 안에서는 옳다. 특히
ROSRT는 4절의 1번(wake 경로 단축)과 4번(배치)을 유저스페이스에서 이미 상당 부분
했다. 그래서 ROSE_NEXT는 이들을 다시 만드는 것이 아니라 **이들이 구조적으로 못 하는
것**(메시지가 나르는 데드라인, 프로세스 간 전역 뷰, 데이터 경로·장치 fence와 한
경로인 dispatch)에만 서야 하고, 1번은 ROSRT의 47 µs를 크게 밑돌 때만 주장한다.
목록은 `executor-reading.md`.

## 4. 왜 커널이어야 하는가

유저스페이스 dispatcher로도 우선순위 큐는 만들 수 있다. 커널이어야만 되는 것은 네
가지다.

1. **publish가 곧 dispatch다.** 커널은 publish 시점에 ring에 항목을 넣으면서 어느
   구독자가 대기 중인지 이미 안다. 지금은 eventfd → ppoll → wait set 재수집 →
   executor 선택 → 콜백이라는 네 단계를 거친다. 커널이 구독자 프로세스의 pending
   큐에 곧바로 넣고 적절한 worker 하나를 깨우면 wake 한 번으로 끝나고, 중간 dispatcher
   스레드도 없다. pending 항목은 새 자료구조가 아니라 **ring entry 그 자체**다.
2. **메시지가 우선순위를 나른다.** 스레드 우선순위는 정적이지만 콜백의 긴급도는
   메시지에 달려 있다(체인 데드라인, 센서 timestamp의 나이). 커널은 헤더를 소유하므로
   publish 시점에 데드라인을 읽고 EDF/FP로 정렬할 수 있고, 다음 hop의 publish에
   그대로 전파할 수 있다. 여러 체인이 공유하는 노드(예: 융합 노드)에서 정적 스레드
   우선순위는 두 체인을 구분하지 못하지만 메시지 데드라인은 구분한다.
3. **프로세스를 가로지르는 전역 뷰.** 시스템의 모든 pending 콜백을 한 곳에서 본다.
   critical 체인의 메시지가 우선순위 낮은 프로세스에 걸려 있으면 그 프로세스의
   worker를 그 콜백에 대해 boost할 수 있다. 어떤 유저스페이스 executor도 다른
   프로세스의 큐를 보지 못한다.
4. **wake 시점의 배치와 계측이 공짜다.** CPU마다 pin된 worker를 두면 dispatcher가
   "어느 CPU의 worker를 깨울지"를 고르는 것으로 배치가 끝난다. publisher가 방금 쓴
   데이터, 장치 DMA가 올린 데이터가 있는 LLC 도메인을 고를 수 있다. 그리고 worker가
   "이전 콜백 끝, 다음 것 달라"고 돌아올 때 커널이 콜백 실행시간을 자동으로 계측하므로
   budget 초과 감지와 runtime monitoring이 추가 비용 없이 따라온다.

huge zone 논의에서 나온 "캐시" 항목은 4번으로 흡수된다. 페이지 배치가 아니라
wake 배치가 남은 캐시 문제다.

## 5. 설계 스케치

```
publisher process                 kernel (rose_core)                    subscriber process
-----------------                 ------------------                    ------------------
publish(msg, deadline)  ─ioctl─▶  ring push                              worker[cpu k]:
                                  for each sub s of topic:                 loop {
                                    pq[s.proc].insert(entry, key)            e = ioctl(ROSE_NEXT, done=prev)
                                    pick cpu k for s.proc                    ← blocks until pq nonempty
                                    wake worker[s.proc][k]                   run callback(e)   ← rclcpp execute_subscription
                                                                           }
```

- **pq[proc]**: 프로세스별 pending 큐. key는 정책에 따라 (deadline) 또는 (priority,
  seq). 항목은 ring entry 참조라 복사가 없다. 프로세스 경계를 넘는 락은 publish가
  구독자 프로세스 큐에 넣는 그 순간뿐이고, 지금의 eventfd_signal과 같은 자리다.
- **worker pool**: 프로세스당 CPU 수만큼, 각 CPU에 pin. CIE처럼 콜백 수만큼이 아니라
  코어 수만큼이라 Autoware 규모에서도 스레드 수가 고정된다. 정책에 따라 SCHED_FIFO
  또는 SCHED_DEADLINE 속성을 커널이 콜백 단위로 바꿔 준다.
- **ROSE_NEXT ioctl**: "이전 콜백 완료 보고 + 다음 콜백 대기"를 한 시스템 콜로. 완료
  보고에 실행시간이 붙어 계측이 된다.
- **rclcpp 통합**: rclcpp::Executor를 상속한 RoseExecutor. spin()이 위 loop다. ROSE
  구독은 ROSE_NEXT로, 타이머는 EventsExecutor처럼 timers manager 스레드로, delegate
  (DDS) 엔티티는 별도 wait 스레드가 ready를 ROSE_NEXT 큐에 주입(ioctl)한다.
  애플리케이션 코드는 executor 타입만 바꾼다.
- **헤더 확장**: rose_p2 publish에 deadline/priority 필드. 없으면 seq 순서(FIFO)로
  동작해 지금과 같다.

## 6. 만들기 전에 필요한 증거 (motivation 실험)

**M1. 85 µs 분해.** dma 경로에서 커널 publish 완료 → eventfd_signal → sched_wakeup
→ 스레드 실행 시작 → rmw_wait 복귀 → executor 선택 → 콜백 진입을 타임스탬프로
분해한다. ftrace(sched_wakeup, sched_switch)와 rmw 안의 clock_gettime으로 충분하다.
SingleThreadedExecutor, EventsExecutor, CIE, **ROSRT** 네 가지로 잰다. 기대: executor
구간이 지배적이고 엔티티 수와 CPU 부하에 민감. ROSRT에서도 DDS 스레드 → worker
hop이 남아 있어야 1번 근거가 선다. 아니면 1번 근거가 없어진다.

**M2. 스케일과 부하.** 한 프로세스의 구독 수를 1 → 64로 늘리며 publish → callback
p50/p99.9를 잰다(wait set O(n)). 같은 것을 다른 코어에 stress를 걸고 반복한다.

**M3. 정적 우선순위가 못 푸는 경우.** 두 체인이 하나의 융합 노드를 공유하는 합성
파이프라인. critical 체인의 메시지와 best-effort 체인의 메시지가 같은 콜백 큐에
쌓일 때, rclcpp(FIFO), CIE(정적 스레드 우선순위), 메시지 데드라인 순서 세 가지의
critical 체인 응답시간 분포. CIE로도 안 풀리는 것이 나와야 2번의 근거가 된다.

M1, M2는 지금 장비로 하루면 되고, M3는 합성 노드 세 개면 된다. 세 실험이 모두
기대대로면 진행하고, M1에서 executor 구간이 작게 나오면 이 축은 접는다.

## 7. RTSS를 위한 주장과 분석

- **응답시간 모델의 단순화.** rclcpp의 polling point 의미론은 분석을 비관적으로
  만든다(Casini 2019의 핵심). 커널이 프로세스별 pq에서 FP 또는 EDF로 비선점 콜백을
  꺼내고 worker가 코어당 하나면, 모델은 교과서적 비선점 FP/EDF가 되어 기존 분석이
  그대로 적용되고 더 tight하다. 이것이 논문의 분석 절이다.
- **hop 간 데드라인 전파.** 체인 데드라인이 메시지에 실려 각 hop에서 남은 시간으로
  EDF된다. 프로세스 수와 무관하게 end-to-end 응답시간 bound가 나온다.
- **CPU 간섭 아래 tail.** 데이터 경로에 CPU가 없고(WiP), 제어 경로가 커널 wake 한
  번이면 부하 아래 p99.9가 어떻게 되는지가 주 실험이다.
- **runtime monitoring.** ROSE_NEXT 완료 보고로 콜백 실행시간 분포와 budget 초과가
  커널에서 나온다. RTSS의 runtime verification 관심사와 맞는다.

## 8. 위험

- **rclcpp 통합 범위.** 타이머, 서비스, delegate 엔티티, callback group 의미론
  (MutuallyExclusive)을 RoseExecutor가 지켜야 한다. EventsExecutor가 같은 문제를
  이미 풀었으므로 그 구조를 따라간다. 처음에는 subscription만 ROSE_NEXT로 보낸다.
- **경합.** 구독자가 많은 토픽의 publish는 구독자 프로세스 수만큼 pq 삽입과 wake를
  한다. 지금도 eventfd_signal을 같은 수만큼 하므로 차수는 같다. pq는 프로세스별
  락이라 전역 락은 없다.
- **worker가 콜백 안에서 블록하는 경우.** 코어당 worker 하나면 그 코어의 큐가
  멈춘다. CIE와 같은 문제이고, 블록 시 예비 worker를 깨우는 방식(kernel의 workqueue가
  하는 것)으로 완화한다.
- **CIE와의 차별이 실험으로 안 보일 위험.** M3가 그 검증이다. M3에서 CIE와 차이가
  없으면 ROSE_NEXT의 명분은 1번(wake 경로 단축)과 4번(배치·계측)만 남고, 그것만으로는
  full paper의 한 축으로 약하다.

## 9. 결정 기준

- M1: executor 구간이 dma 경로 지연의 절반 이상이고 엔티티 수·부하에 따라 증가한다.
- M3: 메시지 데드라인 순서가 CIE 대비 critical 체인의 p99를 유의미하게 줄인다.
- 둘 다 만족하면 5절 설계로 진행한다. 하나만 만족하면 그 부분만 Autoware 절의
  보조 기능으로 축소한다. 둘 다 아니면 접고 장치 체인에 집중한다.

## 10. 읽을 것

Casini et al., ECRTS 2019 (rclcpp executor 응답시간 분석). Tang et al., RTSS 2020
(콜백 체인). Blass et al., RTAS 2021 (ROS-Llama). Choi et al., RTAS 2021 (PiCAS).
Teper et al., RTAS 2022 (end-to-end timing). Ishikawa-Aso et al., RTAS 2025 WiP
(Middleware-Transparent Callback Enforcement, CIE). rclcpp EventsExecutor 설계
(iRobot). 서지는 확인이 필요하다.
