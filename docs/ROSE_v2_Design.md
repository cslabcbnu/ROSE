# ROSE v2 설계 문서 — Kernel-Owned Topic Runtime for ROS 2

> 검토용 설계안. 구현 착수 전 방향 검증을 위해 작성.
> 대상 독자: 시스템/미들웨어 배경이 있는 검토자. ROS 2 rmw 계층에 대한 기본 이해 가정.

---

## 0. 한 줄 요약

ROSE는 ROS 2의 DDS 기반 rmw 구현을 대체하는 새로운 미들웨어로, **토픽을 커널이 소유하는 런타임 객체(Topic Runtime)로 실체화**한다. 커널 모듈이 토픽별 공유메모리·메시지 수명·동기화·할당을 권위있게 관리하며, 각 rmw 함수는 얇은 사용자 공간 래퍼로서 `ioctl`을 통해 커널과 통신한다. 목표는 직렬화 제거(1차)와 진정한 zero-copy(2차)를 통한 초저지연 IPC이다.

---

## 1. 배경과 문제 정의

### 1.1 기존 ROS 2 / DDS의 비용

표준 ROS 2에서 `publisher->publish(msg)`는 다음 경로를 거친다:

```
app heap → serialize → writer history cache → (socket) → reader cache → deserialize → app heap
```

동일 호스트 내(intra-host) 통신조차 직렬화/역직렬화와 다중 복사를 수반한다. 대규모 시스템(예: Autoware)에서는 대부분의 통신이 동일 호스트 내에서 일어나며, PointCloud2 같은 대형 메시지의 직렬화·복사 비용이 지연과 CPU/메모리 압박의 주요 원인이 된다.

### 1.2 DDS가 이 비용을 지불하는 이유: 소유권 분리

DDS는 `publish` 시점에 메시지를 **자기 캐시로 복사**하여 publisher와 subscriber를 완전히 분리한다. 덕분에 publisher는 원본을 자유롭게 소멸·재사용할 수 있지만, 그 복사 자체가 제거 대상 오버헤드다.

### 1.3 기존 zero-copy 접근의 한계

- **Iceoryx**: 정적 크기 메시지만 지원. `std::vector`를 쓰는 unsized 타입은 메시지 정의를 고정 배열로 재작성해야 하며, 이는 생태계 대부분(std_msgs/sensor_msgs 등이 unsized)과 충돌.
- **Agnocast** (arXiv 2506.16882): LD_PRELOAD로 heap 전체를 SHM에 매핑하여 unsized까지 지원. 단 (a) publisher heap 전체가 subscriber에 노출되어 격리가 없고, (b) 메시지별 메타데이터 예약 공간이 없어 외부 스마트포인터에 의존하며, (c) 수명 회수가 publisher single-writer라 중앙 병목이 있다.

### 1.4 ROSE의 위치

ROSE는 Agnocast와 문제의식(unsized zero-copy, 무수정 호환)을 공유하되, **메모리 소유·수명 모델**에서 갈라진다. Agnocast가 "publisher heap을 통째로 공유 + 사용자 공간 수명 관리"라면, ROSE는 **"토픽 메모리를 커널이 owner로 소유 + 커널이 수명·격리·회수를 권위있게 관리"**이다.

---

## 2. 설계 목표와 비목표

### 2.1 목표

1. **직렬화 제거**: 동일 호스트 pub/sub 간 직렬화/역직렬화 비용 0.
2. **커널 소유 Topic Runtime**: 토픽 메모리·수명·동기화·할당을 커널이 권위있게 관리.
3. **unsized 메시지 지원**: `std::vector`/`std::string` 등 런타임 재할당 타입 지원 (QB).
4. **ROS 2 생태계 무손상**: 메시지 타입 정의(rosidl 생성물)를 바꾸지 않음.
5. **진정한 zero-copy** (2차): 복사·직렬화 0.

### 2.2 비목표 (명시적 제외)

- **다른 DDS와의 호환/브릿지**: ROSE는 DDS를 대체하며, 다른 DDS와 공존하지 않는다. (Agnocast의 bridge에 대응하는 기능 없음.)
- **크로스 호스트 통신**: 1차 범위는 동일 호스트 IPC. 원격은 향후 과제.
- **메시지 타입 정의 변경**: 3.2 참조 — 불가능하며 시도하지 않음.

---

## 3. 핵심 설계 결정과 근거

### 3.1 왜 "커널이 Topic Runtime을 소유"인가

기존 DDS에서 토픽은 이름/GUID를 잇는 논리적 개념일 뿐이고, 실제 데이터는 publisher heap과 DDS 캐시에 흩어져 있다. ROSE는 토픽을 **커널 소유의 가상 메모리 객체(VMA)**로 실체화한다. 커널이 소유함으로써 얻는 것:

- **토픽 단위 격리**: subscriber는 해당 토픽의 공개된 메시지만 접근. publisher의 다른 데이터를 볼 수 없음. (Agnocast는 heap 전체 노출.)
- **publisher 독립 수명**: publisher 프로세스가 죽어도 커널이 arena를 보존. 이미 발행된 메시지를 읽던 subscriber는 계속 읽을 수 있음. RT/차량용의 fault isolation 요구에 부합.
- **중앙 병목 없는 회수**: ref_count가 0이 되는 순간(마지막 subscriber의 return 또는 프로세스 종료 감지) 커널이 즉시 회수. publisher single-writer 병목 없음.

이것이 Agnocast 대비 차별점이며, "커널에서 후킹한다"는 사실 자체가 아니라 **소유·수명 모델**이 기여의 핵심이다.

### 3.2 왜 메시지 타입을 못 바꾸고 allocator 후킹이 불가피한가

`sensor_msgs::msg::Image::data`는 rosidl이 생성한 헤더에서 `std::vector<uint8_t, std::allocator<uint8_t>>`로 **컴파일 타임에 고정**된다. rosidl의 empy 템플릿이 allocator 타입을 `std::allocator<void>`로 하드코딩하기 때문에 컨테이너에 커스텀 allocator를 주입할 수 없다. 타입을 `std::vector<uint8_t, RoseAllocator>`로 바꾸면 그것은 더 이상 `sensor_msgs::msg::Image`가 아니며, 이를 사용하는 모든 기존 노드/라이브러리와 타입 불일치·링크 에러가 발생한다(생태계 파손). C++17 polymorphic allocator도 컨테이너 타입 비호환으로 해결 못 함.

**결론**: 메시지 타입(상위 allocator)은 못 바꾼다. 유일한 길은 하위 레벨(malloc/free)을 후킹하여 "타입은 그대로 std::allocator이되 그 malloc이 SHM을 반환"하게 만드는 것. 이는 우회가 아니라 C++/rosidl 제약이 강제하는 거의 유일한 해법이며, Agnocast가 LD_PRELOAD를 쓴 이유도 동일하다(DDS 호환 목적이 아님).

- **1차**: 후킹 없이 introspection으로 arena에 flatten(1-copy). 커널 Topic Runtime을 후킹과 분리해 검증.
- **2차**: LD_PRELOAD로 malloc/free 후킹 → 진정한 zero-copy.

### 3.3 zero-copy 성립 조건

subscriber가 포인터 하나로 메시지를 읽으려면(직렬화 없이):

1. **메시지 내부 포인터가 모두 SHM 안을 가리켜야** 함 → allocator 후킹으로 vector 데이터가 SHM에서 malloc.
2. **SHM이 pub/sub 양쪽에서 동일 가상주소**여야 함 → MAP_FIXED로 동일 vaddr 매핑.

이 두 조건이 만족되면 publisher가 subscriber에게 **메시지 시작 주소 하나**만 넘겨도 subscriber가 `reinterpret_cast<T*>(vaddr)`로 즉시 접근 가능하다. ROS 2 메시지는 primitive + 배열로만 구성되고 raw 포인터/가상함수(vtable)가 없어 이 조건에 부합한다. 넘기는 것은 "레이아웃 기술서(=직렬화의 변종)"가 아니라 **주소 하나**임에 유의 — 타입이 이미 레이아웃을 안다.

### 3.4 "선택적 공개"와 zero-copy의 긴장

DDS는 "app heap에 자유롭게 만들고 publish로 골라 공개"(선택적 공개)가 가능하지만, 이는 토픽으로 옮길 때 복사를 수반한다. zero-copy는 "메시지가 토픽 arena에서 태어남"을 요구하므로, 태어난 것이 곧 공개 대상이 된다. 즉 **선택적 공개와 zero-copy는 동시에 성립하기 어렵다.**

ROSE의 해소: publisher의 malloc을 arena로 후킹하되(2차), **"공개"는 별도의 Published Ring 등록으로 표현**한다. publisher는 arena에 자유롭게 메시지를 만들고(작업 공간), `publish()`가 해당 메시지의 vaddr를 Ring에 등록하는 순간에만 subscriber에 공개된다. 미공개 메시지는 subscriber가 볼 수 없다(격리). 1차에서는 후킹이 없으므로 이 긴장이 표면화되지 않고 1-copy로 단순 처리한다.

### 3.5 실제 ROS 2 코드 패턴 (설계 단순화 근거)

전형적 publisher는 콜백당 메시지 1개를 만들어 즉시 publish한다:

```cpp
void timer_callback() {
  auto msg = std_msgs::msg::String();
  msg.data = "Hello " + std::to_string(count_++);
  publisher_->publish(msg);   // 만들면 곧 공개
}
```

"여러 개 만들고 일부만 공개"는 사실상 나타나지 않는다. subscriber는 `SharedPtr`로 받아 콜백 종료 시 참조를 해제한다. 따라서:

- 미공개 메시지 회수 로직은 1차에서 불필요(과잉설계).
- 진짜 문제는 **"publisher가 객체를 재사용/소멸하는데 subscriber는 아직 읽는 중"**이며, DDS는 복사로, ROSE는 **ref_count로 메모리를 보호**하여 해결.
- QoS depth = ring 슬롯 수 = "동시에 살려둘 in-flight 메시지 수".

---

## 4. 메모리 레이아웃 (Topic Runtime)

### 4.1 토픽 VMA 구조

각 토픽은 커널 소유의 단일 가상 메모리 영역으로 실체화되며, 모든 참여 프로세스가 동일 vaddr(`ROSE_TOPIC_BASE + id * TOPIC_STRIDE`)에 MAP_FIXED로 매핑한다.

```
Topic VMA (커널 소유, pub/sub 동일 vaddr)
┌────────────────────────────────────────────┐
│ Metadata                                    │  토픽 상태: lock, ring head/tail,
│                                             │  pub/sub count, qos, generation
├────────────────────────────────────────────┤
│ Slot Descriptors [ring_depth]               │  = "메시지 매핑 테이블"
│   { msg_vaddr, size, seq, state,            │  공개된 메시지의 위치·수명 추적
│     ref_count, unrecv_subs }                │
├────────────────────────────────────────────┤
│ Message Arena                               │  실제 메시지 데이터가 사는 곳
│   (1차: bump + ring 회수)                   │  arena_alloc / arena_free 인터페이스로
│   (2차: MMU 페이징 또는 free-list)          │  추상화 (뒤 구현 교체 가능)
└────────────────────────────────────────────┘
```

### 4.2 가상주소 예약과 lazy 물리 할당

- **vaddr 예약**: 토픽당 큰 stride(예: 1GB)를 예약. 이는 가상주소 범위일 뿐 물리 메모리가 아니므로 크게 잡아도 무방(Agnocast도 동일 논리). 뒤 주소 충돌 문제를 원천 차단.
- **물리 할당**: 1차는 `arena 확장 ioctl`로 필요 시 페이지를 붙임(방식 b). 2차에서 fault handler(방식 a)로 최적화 여지.
- **동일 vaddr 불변식**: zero-copy는 물리 연속이 아니라 **가상주소 동일성**만 요구. 따라서 물리 페이지는 흩어져도 되며(2차 페이징의 근거), 1차에서는 연속 bump로 단순화.

### 4.3 Arena allocator: 1차(bump+ring) vs 2차(페이징)

**1차 — bump + ring 순서 회수:**
- `arena_alloc(topic, size)`: 현재 bump 커서에서 size만큼 연속 구간 할당, 커서 전진.
- unsized 처리: `std::vector`가 커지면 vector 자체가 **더 큰 연속 구간으로 재이사**(vector의 본래 realloc 동작). allocator는 연속 구간을 제공하기만 하면 됨. (소프트웨어 매핑 테이블만으로는 흩어진 페이지를 vector에 연속처럼 보일 수 없으므로, 1차는 "연속 구간 제공 + vector 재이사"로 처리.)
- 회수: ref_count가 0이 된 슬롯을 ring 순서(가장 오래된 것부터)로 반납 → 빈 구간이 뭉쳐 외부 단편화 최소화.

**2차 — MMU 페이징 (arena_alloc/free 내부만 교체):**
- 흩어진 물리 페이지를 연속 가상주소에 매핑(`vmf_insert_pfn` 등)하여 외부 단편화를 근본 제거. vector가 진짜 연속(가상)으로 인식.
- **1차의 slot/ref_count/ring/publish/take는 그대로 재사용** — arena 인터페이스 뒤만 바뀌므로 국소 교체. 1차가 2차의 baseline이 되어 페이징의 이득을 측정 가능.

### 4.4 슬롯 상태 머신과 수명

```
FREE ──alloc──▶ BORROWED ──write done──▶ READY(committed)
  ▲                                          │
  │                                       take(ref++)
  │                                          ▼
  └──ref_count==0 && ring 재사용──◀────── READING
```

- **ref_count**: 해당 슬롯 메시지를 take했으나 아직 return하지 않은 subscriber 수.
- **unrecv_subs**: 아직 이 메시지를 받지 않은 subscriber 수(durability/전달 보장용, 1차는 필드만).
- **회수 조건**: ref_count == 0 && (best-effort: ring이 한 바퀴 돌아 슬롯 재사용 필요 시) 또는 (reliable: 명시적). publisher 생존과 무관하게 커널이 판단.
- **publisher free의 지연**(2차): 후킹된 free가 공개된 메시지를 반납하려 하면 커널이 ref_count를 확인하여 실제 회수를 지연. publisher가 놓아도 subscriber 참조가 남으면 유지.

### 4.5 Ring depth = QoS History Depth

`node->create_publisher<T>("/topic", 10)`의 depth(10)가 곧 ring 슬롯 수. KEEP_LAST(N) → 슬롯 N개. publisher는 depth개까지 앞서 나갈 수 있고, 그 이상이면 QoS에 따라: best-effort는 가장 오래된 슬롯 덮어쓰기, reliable은 block/backpressure(2차).

---

## 5. 데이터 평면 흐름

### 5.1 Publish (1차: introspection flatten, 1-copy)

```
rmw_publish(pub, msg):
  1. ioctl(ALLOC_SLOT, topic) → 커널이 락 하에 슬롯 예약, slot_idx 반환 (signal 없음)
  2. arena에 msg를 flatten:
       - fixed part: 슬롯 구간에 구조체 복사
       - variable part(string/vector): arena에 복사, 슬롯 내 포인터를 arena vaddr로 재작성
  3. ioctl(COMMIT_SLOT, slot_idx, msg_vaddr, size)
       → 커널이 슬롯 메타 기록 후 state=READY, committed 전진, subscriber eventfd signal
```

- ALLOC과 COMMIT을 분리하는 이유: write-before-signal 보장 + 슬롯 경쟁 제거(과거 predicted_slot 레이스의 교훈).
- 2차에서는 1·2단계가 "후킹된 malloc이 이미 arena에 구성" + "포인터만 Ring 등록"으로 바뀌어 0-copy가 됨.

### 5.2 Take

```
rmw_take(sub, msg_out, taken):
  1. eventfd로 깨어난 뒤 ioctl(TAKE, topic, sub_id)
       → 커널이 committed 범위 내 다음 슬롯의 msg_vaddr 반환, ref_count++
  2. 1차: msg_vaddr의 arena 데이터를 msg_out으로 복사(owned 복원) → rclcpp가 안전하게 소유·소멸
     2차(loaned): msg_vaddr를 그대로 노출, 복사 없음
  3. (loaned 경로) 콜백 종료 시 ioctl(RETURN, slot_idx) → ref_count--
```

- 1차에서 owned 복원을 하는 이유: rclcpp가 일반 take로 받은 메시지를 자기가 소멸시키므로, arena 포인터를 그대로 두면 소멸자가 SHM을 free하려다 크래시(과거 `__libc_free` 사례). 1-copy 복원으로 안전 확보.
- 2차 loaned 경로는 소멸자가 SHM을 건드리지 않도록 스마트포인터/return 규약으로 처리.

### 5.3 동기화

- eventfd per subscriber. publish COMMIT 시 커널이 해당 토픽의 모든 subscriber eventfd를 signal.
- `rmw_wait`는 epoll로 다중 eventfd + guard condition을 대기. wait_timeout을 커널 대기로 변환.

---

## 6. rmw 인터페이스 구현 계획

### 6.1 전체 규모

Jazzy rmw 인터페이스는 약 189개 함수(타입 제외)로 구성된다. rmw 구현체는 **모든 함수를 정의**해야 하며(누락 시 링크 에러), 미지원 함수는 `RMW_RET_UNSUPPORTED`를 반환하는 스텁으로 채운다.

### 6.2 파일 구조 (rmw_fastrtps 골격 차용)

rmw_fastrtps는 `rmw_fastrtps_cpp`(얇은 진입점) + `rmw_fastrtps_shared_cpp`(실제 구현)의 2계층이다. ROSE는 **실제 로직이 커널에 있으므로**, cpp 파일들은 얇은 래퍼(인자 검증 + ioctl 변환) 역할만 한다.

주요 파일(각 rmw 함수 그룹 대응): `rmw_init`, `rmw_node`, `rmw_publisher`, `rmw_subscription`, `rmw_publish`, `rmw_take`, `rmw_wait`, `rmw_wait_set`, `rmw_guard_condition`, `rmw_event`, `rmw_qos`, `rmw_count`, `rmw_*_names_and_types`, `rmw_get_topic_endpoint_info`, `rmw_serialize`(UNSUPPORTED), `identifier`, `rmw_features`, `rmw_gid`, `rmw_logging`, service 계열(`rmw_client`/`rmw_service`/`rmw_request`/`rmw_response`).

### 6.3 1차 실구현 대상

| 그룹 | 함수 | 커널 ioctl |
|---|---|---|
| init | rmw_init, rmw_shutdown, context_fini | /dev/rose open, context |
| node | create/destroy_node, graph_guard_condition | CREATE/DESTROY_NODE |
| publisher | create/destroy_publisher, get_actual_qos, count_matched | CREATE_PUB (+qos depth) |
| subscription | create/destroy_subscription, count_matched | CREATE_SUB + eventfd |
| publish | rmw_publish | ALLOC_SLOT → COMMIT_SLOT |
| take | rmw_take, take_with_info | TAKE (+ ref_count) |
| wait | rmw_wait, create/destroy_wait_set | epoll + eventfd |
| guard | create/destroy/trigger_guard_condition | eventfd |
| graph | count_pub/sub, get_topic_names_and_types | GET_NODES/TOPICS |
| misc | get_implementation_identifier, get_serialization_format | 상수 |

### 6.4 2차 이후

- loaned API 6종(borrow/publish_loaned/take_loaned/return ×2) → zero-copy 경로.
- LD_PRELOAD malloc/free 후킹.
- MMU 페이징 arena.
- reliable/durable QoS 실동작.
- service/client (send/take request·response).
- serialize/deserialize는 지속적으로 UNSUPPORTED (ROSE는 직렬화하지 않음).

---

## 7. 구현 단계와 검증 게이트

### 7.1 1차 범위 (확정)

- **커널**: Topic Runtime = bump arena + ring(depth=QoS) + 슬롯 디스크립터 + ref_count + arena 확장 ioctl. `arena_alloc`/`arena_free` 인터페이스 분리(2차 대비).
- **rmw**: 189개 스텁 전부 + 6.3의 pub/sub 핵심 실구현.
- **publish 경로**: introspection flatten 1-copy (후킹 없음).
- **unsized**: String을 검증 게이트로, Image는 재귀 flatten이 처리하면 보너스.
- **QoS**: Depth만 실동작, Reliability/Durability는 필드만.

### 7.2 1차 완료 정의 (검증 게이트)

1. talker/listener **무수정** 실행.
2. crash 없이 listener 콜백이 주기적으로 호출.
3. String 데이터 내용이 정확히 전달.
4. ref_count 기반 슬롯 회수 동작(ring 재사용 확인).
5. 커널/rmw 헤더 일치, rmmod/insmod 클린.

이 5개 통과 = 커널 Topic Runtime 검증 완료.

### 7.3 2차 이후 순서

LD_PRELOAD 0-copy → MMU 페이징 arena → reliable/durable QoS → service/client → (원격은 별도 과제).

---

## 8. Agnocast 대비 차별점 요약

| 측면 | Agnocast | ROSE |
|---|---|---|
| 메모리 소유 | publisher heap 통째 SHM 매핑 | 토픽별 arena를 커널이 소유 |
| 격리 | publisher heap 전체 노출 | 토픽 단위 + 공개 메시지만 노출 |
| 메시지 메타데이터 | 예약 공간 없음(외부 스마트포인터) | 슬롯 디스크립터에 내장 |
| 수명 회수 주체 | publisher single-writer(중앙 병목) | 커널(publisher 독립) |
| publisher 사망 시 | 진행 중 메시지 위험 | 커널이 arena 보존 |
| 후킹 | LD_PRELOAD(프로세스 전역) | (2차) LD_PRELOAD, 단 커널 arena 타겟팅 여지 |
| 단편화 관리 | heap 크게 잡아 회피 | (2차) 커널 페이징으로 정밀 관리 |

핵심 기여는 후킹 메커니즘이 아니라 **"커널이 토픽 메모리의 권위있는 owner로서 격리·수명·회수를 제공"**하는 소유 모델이다.

---

## 9. 알려진 리스크와 미해결 지점 (검토 요청 항목)

1. **1차 1-copy의 성능 위치**: 직렬화는 제거하나 1-copy가 남는다. DDS 대비 우위는 명확하나 Iceoryx/Agnocast(0-copy) 대비 열위. 1차는 "커널 Topic Runtime 검증 + 무수정"이 목적이고 0-copy는 2차임을 명확히 해야 함.
2. **후킹의 참신성**: LD_PRELOAD는 Agnocast와 겹친다. 차별성을 후킹이 아니라 소유·수명 모델에 두는 서사가 유지되는지 검토 필요.
3. **1차 bump 단편화**: unsized 대형 메시지에서 크기 편차가 크면 ring 회수만으로 부족할 수 있음. 이 경우가 실제로 얼마나 자주 발생하는지, 2차 페이징 착수 시점 판단 필요.
4. **동일 vaddr 매핑의 견고성**: 프로세스마다 MAP_FIXED가 실패하는 경우(주소 충돌) 처리. vaddr 예약 stride를 충분히 크게 잡아 완화하나, 다수 토픽 시 총 vaddr 예약량 검토.
5. **프로세스 비정상 종료 시 정합성**: 커널이 프로세스 종료를 후킹하여 ref_count/슬롯을 정리해야 함(Agnocast도 동일). 1차 범위 포함 여부 결정 필요.
6. **loaned 경로 검증 워크로드**: 2차 0-copy 검증은 loaned API를 쓰는 워크로드가 필요한데, 이를 자체 제작해야 함(무수정 워크로드로는 1-copy 경로만 검증됨).
7. **QoS 정책 확장**: 1차는 depth만. reliable(재전송/backpressure)과 durability(late-joiner)는 ref_count/회수 정책을 더 정교하게 요구.

---

## 10. 부록: 용어

- **Topic Runtime**: 토픽을 커널 소유의 메모리·수명·동기화 관리 객체로 실체화한 것. ROSE의 핵심 개념.
- **Arena**: 토픽 VMA 내 메시지 데이터가 실제로 할당되는 영역.
- **Slot Descriptor**: 공개된 메시지의 위치(vaddr)·크기·수명(ref_count)을 담는 ring 엔트리. "메시지 매핑 테이블" 역할.
- **flatten**: introspection으로 메시지를 순회하며 가변 필드를 arena로 옮기고 포인터를 재작성하는 것(1차, 1-copy).
- **동일 vaddr 불변식**: pub/sub이 토픽 arena를 같은 가상주소에 매핑하여 내부 포인터가 전 프로세스에서 유효하게 하는 성질. zero-copy의 전제.
