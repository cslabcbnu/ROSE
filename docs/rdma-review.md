# RDMA 기반 호스트 간 ROSE: 결정 전 기능 검토

상태: 검토만, 구현 없음. 2026-09-11에 `abi-and-export` 브랜치를 기준으로 작성.
목적은 ROSE의 동일 호스트 zero-copy를 호스트 간으로 확장할지, 한다면 어떤 형태로
할지, 그 비용이 얼마인지 결정하는 것이다.

## 1. RDMA가 활용할 수 있는 ROSE의 기존 속성

| ROSE 속성 | RDMA 설계에 주는 것 |
|---|---|
| 노드별 고정 가상 band(`ROSE_SYSTEM_BASE + id * 4 GB`), 모든 프로세스에서 동일 | 메시지의 절대 포인터가 같은 node id를 부여한 어느 호스트에서도 유효하다. 상대 호스트의 같은 가상 주소로 RDMA WRITE하면 포인터 재배치가 필요 없다. DDS가 직렬화로 피하려는 것이 바로 그 재배치다. |
| `dma-buf` export가 가능한 커널 소유 슬롯(publisher 쪽, 이제 subscriber 쪽도) | `ibv_reg_dmabuf_mr()`이 dma-buf를 `get_user_pages`로 pin하지 않고 RDMA memory region으로 등록한다. take한 메시지를 송신용으로, 수신 arena를 상대가 써 넣을 대상으로 등록할 수 있다. |
| 참조 카운트, pin, quarantine에 의한 슬롯 수명 | 수신 호스트의 복사본은 자기 수명을 가진 일반 슬롯이다. 분산 참조 카운팅이 없다. wire hop이 copy이므로 두 호스트의 수명이 분리된다. |
| `ROSE_PUBLISH_FENCED` | RDMA completion은 fence가 아니라 이벤트지만 형태는 같다. completion이 오면 worker에서 수신 슬롯을 publish하고, 애플리케이션 스레드는 경로에 없다. |
| `ROSE_SLOT_WATCH` | 송신자는 자기 슬롯을 재사용하기 위해 수신자가 소비했는지 알아야 하고, 수신자는 송신자에게 credit을 하나 더 주기 위해 자기 슬롯이 비었는지 알아야 한다. 둘 다 이 신호다. |
| `ROSE_QUERY` ABI signature와 feature bit | 두 호스트가 헤더에 합의해야 하며, 처음 교환하는 것이 이 signature다. |
| 토픽당 하나의 타입(`layout_hash`) | 상대 endpoint가 같은 hash를 들고 오므로, 호스트 간 layout 불일치도 호스트 안과 같은 방식으로 거부된다. |

## 2. 중요한 RDMA 기능과 각각의 대응

이 호스트의 rdma-core 50에서 사용 가능한 verb(`/usr/include/infiniband/verbs.h`):
`ibv_reg_dmabuf_mr`, `IBV_WR_RDMA_WRITE_WITH_IMM`, memory window(`ibv_alloc_mw`),
on-demand paging(`IBV_ACCESS_ON_DEMAND`). `rdma_cma.h`(librdmacm-dev)는 설치되어
있지 않고 런타임 라이브러리만 있다.

- **memory 등록은 메시지당이 아니라 band당 한 번.** 등록은 수십 µs가 들고 페이지를
  pin한다. publish마다 하면 이득이 사라진다. 수신 ring(수신자 arena의 한 구간)을 한
  번 등록하고, 송신자의 나가는 슬롯은 take될 때 dma-buf로 등록한다. memory window로
  상대가 들고 있는 rkey를 수신 ring으로만 좁힐 수 있다.
- **RDMA WRITE WITH IMMEDIATE.** 송신자가 payload를 수신자의 슬롯에 쓰고, 32비트
  immediate가 수신 ring 인덱스(또는 sequence)를 전달한다. 수신자는 immediate를 잡기
  위해서만 receive work request를 post하고, 데이터는 그것을 거치지 않는다. 메시지당
  completion 하나, scatter/gather 조립 없음, 소프트웨어 checksum 없음.
- **Reliable Connected(RC) queue pair.** 순서 보장과 재전송을 NIC가 한다. 지금까지
  커널이 읽은 적 없는 ROSE의 `reliability` QoS 필드가 여기서 의미를 얻는다.
  RELIABLE에는 RC, BEST_EFFORT에는 UD(unreliable datagram)도 가능하지만 UD는
  메시지를 MTU로 제한하므로, 둘 다 RC로 하고 credit 기반 back-pressure를 두는 것이
  현실적인 형태다.
- **credit.** 수신자가 N개 슬롯의 ring을 소유하고 N개 credit을 준다. 수신 슬롯이
  FREE가 되면(`SLOT_WATCH`) credit이 돌아온다. 송신자는 credit 없이 쓰면 안 된다.
  import 경로가 지금 로컬에서 강제하는 buffer-ring 규칙과 정확히 같다.
- **completion 처리.** 호스트당 bridge 스레드 또는 작은 커널 helper가 completion
  queue를 비운다. 유저스페이스 bridge가 실용적인 첫 단계다. QP, credit, "원격
  publisher" 역할을 소유하고 수신한 슬롯을 `PUBLISH_P2`로 로컬 토픽에 publish한다
  (나중에 fenced-publish 형태의 커널 쪽 completion 주도 publish로 갈 수 있다).

## 3. 설계 스케치

```
host A (publisher 쪽)                        host B (subscriber 쪽)
--------------------------------             --------------------------------
앱이 슬롯 S에 publish(어느 경로든)            bridge가 수신 ring R(노드 band X의
bridge가 subscriber로 S를 take               일부)을 한 번 등록; rkey + credit을
  -> rose_export_taken_dmabuf                A에 보냄
  -> ibv_reg_dmabuf_mr(슬롯별 캐시)
credit 있음? S에서 B의 R[k] 주소로            NIC가 A가 쓴 것과 같은 가상 주소의
  RDMA WRITE_WITH_IMM                        R[k]에 payload를 씀
completion -> S의 loan 반환                  immediate k -> bridge가 R[k]를 publish
                                             (PUBLISH_P2, refs 없음, RELEASE)
                                             로컬 subscriber가 제자리에서 읽음
                                             R[k] FREE(SLOT_WATCH) -> credit 반환
```

node id: 메시지 master는 A의 band를 가리키는 절대 포인터를 담는다. B에서 유효하려면
B가 미러링된 band용으로 A의 node id를 예약(X = A의 id)하고 로컬 subscriber에게
read-only로 매핑해야 한다. 즉 node id는 클러스터 전역 namespace가 된다. 256개 id를
설정 시점에 호스트별로 나눈다(예: 4 호스트에 64개씩). 이를 위해 커널이 바뀔 필요는
없고, `CREATE_NODE`가 요청 id 범위를 받으면 된다.

control plane: DDS discovery를 유지하고(delegate가 이미 모든 노드에 쌍둥이를 준다)
`QUERY` signature 교환, QP 연결 파라미터, rkey, credit용 작은 side channel을
더한다. Zenoh든 raw TCP 소켓이든 된다. 흥미로운 부분은 아니다.

## 4. 필요한 것

- **하드웨어.** 같은 스위치에 붙은 RoCE v2 NIC(ConnectX-4 이상, iRDMA 지원 Intel
  E810) 호스트 두 대. 이 호스트는 1 GbE 포트 4개(Intel 82571, I350)만 있고 RDMA
  장치가 없다. Soft-RoCE(`rdma_rxe`, 이 커널에 있음)는 일반 Ethernet 위에서 전체
  소프트웨어 스택을 돌리므로 위의 모든 것을 개발하고 기능 검증하기에 충분하다.
  ROSE export에 대한 `ibv_reg_dmabuf_mr`까지 포함해서다. 하지만 위장된 CPU copy이므로
  무엇을 측정하기에는 충분하지 않다.
- **소프트웨어.** rdma-core는 설치됨. `librdmacm-dev`와 `ibverbs-utils`는 없음
  (때가 되면 `apt install librdmacm-dev ibverbs-utils`).
- **커널.** data path에 새로운 것은 없다. `ibv_reg_dmabuf_mr`은 exporter가
  `dma_buf_pin`/`unpin` 또는 dynamic attachment를 지원해야 한다. ROSE exporter는
  static scatterlist로 `map_dma_buf`를 구현하는데 mlx5 드라이버는 이를 받아들이고
  (pin한다), rxe는 dma-buf 등록을 아예 쓰지 않는다. 그래서 rxe 개발 경로는 매핑된
  band를 `ibv_reg_mr`로 등록하고 실제 하드웨어에서 dma-buf로 전환한다.
- **rmw/bridge.** 이제 존재하는 subscriber/publisher 진입점 두 개를 쓰는 호스트당
  bridge 프로세스(또는 rmw 안의 스레드). 커널은 RDMA를 알 필요가 없다.

## 5. 구현 전에 정리할 열린 질문

1. **누가 어느 band를 미러링하는가.** 모든 호스트에서 원격 node id를 예약하면
   포인터는 유효하지만 원격 노드당 4 GB 주소 공간을 쓴다. 4 호스트 × 64 노드는
   괜찮고 256 × 256은 아니다. 분할 방식과, 미러링 band를 원격 노드 단위로 할지
   원격 토픽 단위로 할지 정한다.
2. **호스트 간 retention.** A의 TRANSIENT_LOCAL은 A의 슬롯을 pin한다. B의 late
   joiner는 B의 bridge가 자기 ring에서 replay해 주어야 하고, 이는 bridge가 마지막
   D개 수신 슬롯을 pin해 두는 것을 뜻한다. 같은 정책이 한 hop 뒤에서 반복된다.
   bridge가 retention을 구현할지, 호스트 로컬로 선언할지 정한다.
3. **rkey의 보안.** rkey는 상대에게 수신 ring에 대한 write 권한을 준다. memory
   window가 ring으로 한정하지만, 잘못 동작하는 상대가 다른 토픽에 닿지 못하도록 ring은
   전용 band 구간이어야 한다.
4. **참조를 가진 타입.** payload가 참조된 슬롯에 있는 메시지(hooked-malloc 경로)는
   master와 payload, 두 구간이다. bridge가 둘 다 보내거나(WRITE 두 번, immediate
   하나) loaned/flattened image만 보낸다. loanable image는 이미 슬롯마다 있으니
   그것만 보내는 것이 가장 단순하다.
5. **측정 계획.** CycloneDDS UDP 및 iceoryx2 + Zenoh 대비 메시지 크기별 p50/p99
   지연, 양쪽 호스트의 메시지당 CPU, 그리고 fan-out(wire 전송 한 번, 로컬 subscriber
   N개). 이 설계가 확실히 이겨야 하는 곳은 fan-out이다.

## 6. 권고

기능 프로토타입은 Soft-RoCE에서 지금 진행한다. 필요한 ROSE 쪽 조각이 이 브랜치에
모두 있고 커널 변경이 없기 때문이다. 이 머신의 `rdma_rxe` 장치 두 개(network
namespace 두 개 또는 놀고 있는 포트 두 개) 사이에서 토픽 하나를 미러링하는 bridge를
만들면 질문 1, 2, 4가 논쟁이 아니라 코드로 정리된다. 성능 주장과, 호스트 간 통신을
full paper의 헤드라인으로 삼을지의 결정은 RoCE 가능한 호스트 두 대가 생길 때까지
미룬다. 그것 없이는 주장을 측정할 수 없고, 동일 호스트 장치 체인(센서 → 슬롯 →
가속기, CPU copy 없음, fenced)만으로도 이미 완결된 이야기다.

UDP 기반 변형(소켓 버퍼로의 DMA 또는 소켓 버퍼로부터의 DMA)은 만들 가치가 없다.
큰 UDP 메시지의 비용은 payload copy가 아니라 fragmentation, 패킷별 처리, 재조립이며,
소켓 버퍼로 DMA를 아무리 해도 그중 어느 것도 없어지지 않는다. 범용 NIC를 지원해야
한다면 ROSE arena 위의 UMEM을 쓰는 AF_XDP가 실제로 스택을 우회하는 대안이다.
