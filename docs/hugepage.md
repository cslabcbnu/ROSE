# Huge-page zone: 설계, 측정, 결론

상태: `abi-and-export` 브랜치에 구현됨(커밋 `bba9470`, `9bd2b73`), 기본값
활성(`huge_mb=64`). 2026-09-10/11에 2소켓 Xeon E5-2696 v4 호스트, Linux
6.8.0-90, worktree 모듈, 논문 유저스페이스로 측정.

## 1. 요약

huge zone은 크고 반복적으로 할당되는 슬롯을 2 MB 페이지로 뒷받침하고, 프로세스마다
PTE 512개 대신 PMD 하나로 매핑한다. 모듈 안에서만 구현되며 메인라인 커널 코드는
건드리지 않는다.

측정으로 확인된 이득:

- 메시지마다 매핑이 해제되는 경로에서 publisher의 페이지 매핑 비용이 사라진다.
  현재 ROSE에서 그런 경로는 TRANSIENT_LOCAL retention 하나다. retention은
  publish된 슬롯을 매번 write-protect하는데, 이때 3 MB fill이 2,550 → 415 µs,
  `publish()`가 48 → 19 µs로 준다.
- 테스트 쌍의 프로세스 단위 카운터가 개선된다(talker minor fault −83%, dTLB
  store miss −87%, task clock −30%). 시작 비용과 ring의 첫 랩이 포함된 수치다.

측정으로 확인된 한계:

- publish→callback 지연은 논문의 W4a 셀(dma 경로 ±1 µs), topology 셀(bimodal
  편차 안), Autoware pointcloud 파이프라인(top lidar p50 1,364 / 1,329 / 1,349 µs,
  huge_mb 0 / 64 / 256) 모두에서 변하지 않는다.
- CPU가 payload를 쓰는 publisher(Autoware pointcloud 컨테이너)의 정상 상태 CPU도
  변하지 않는다.

이유는 구조적이다. ROSE는 슬롯을 해제할 때 매핑을 zap하지 않고(retention의
write-protect만 예외), volatile 토픽의 working set은 depth × size이므로 첫 랩
이후에는 publisher도 subscriber도 다시 fault하지 않는다. 큰 버퍼를 순차로 훑는
데 남는 주소 변환 비용은 x86에서 작다. 따라서 huge zone은 retention/워밍업
기능이며 latency 기능이 아니다. 논문에서도 그렇게 제시해야 한다.

## 2. 동기

출발점은 hot/cold 페이지 기법(자주 쓰는 페이지를 더 빠른 메모리에 두기)이 NUMA나
CXL이 없는 단일 노드의 커널 소유 토픽 런타임에도 대응물이 있느냐는 질문이었다.
copy를 없앴다는 것은 모든 소비자가 생산자의 페이지를 직접 만진다는 뜻이고, 그
페이지에 *도달하는* 비용(page fault, TLB miss, page walk)이 커널 모듈이 손댈 수
있는 메모리 경로다. 후보는 2 MB 페이지로 payload를 선매핑하는 것과 캐시에 미리
넣어두는 것 두 가지였고, 워크로드별 정책이 필요 없고 모듈 안에서 끝나는 앞의
것을 구현했다.

## 3. 설계

### 3.1 배치

각 노드의 band에는 이미 page bitmap으로 관리되는 payload 영역이 하나 있다. zone은
그 영역의 상단에서 잘라낸다. `huge_zone_start`(페이지 단위)가 아래의 4 KB zone과
위의 huge zone을 나누므로, 기존 슬롯 LUT, quarantine, retention 로직이 그대로
적용된다. populate 전까지 zone은 주소 공간일 뿐이다.

### 3.2 populate

노드가 `huge_min_kb` 이상 크기의 할당을 `huge_after`번(기본 4회, 2 MB) 하고 나면
unbound workqueue 항목이 그 노드의 zone을 populate한다. worker는 publisher
컨텍스트에서 기록해 둔 NUMA 노드에 `alloc_pages_node()`로 order-9 run을 할당하고,
기존 페이지별 참조 처리가 계속 동작하도록 `split_page()`한 뒤, 2 MB chunk마다 head를
`n->hmap`에 저장한다. publish 경로에서는 high-order 할당이 절대 일어나지 않는다.
예전 `contig_kb` 시도가 4배 비쌌던 원인이 바로 그것이었다.

### 3.3 할당

큰 할당(≥ `huge_min_kb`)은 zone을 먼저 시도한다. 크기를 2 MB로 올림하고 512페이지
정렬 마스크로 `bitmap_find_next_zero_area()`를 부른다. zone이 아직 populate되지
않았거나 가득 찼으면 4 KB 페이지를 받고 `huge_fallback_total`이 증가한다. 작은
할당은 4 KB zone으로 제한된다(`limit = huge_zone_start`). 가상 2 MB 경계와 물리
2 MB 경계가 일치하도록 `payload_start`는 PMD 정렬된다.

### 3.4 fault 경로

일반 fault 핸들러가 처리한다(`huge_fault`가 아니다. THP 검사가 PFNMAP vma를
제외하므로 `huge_fault`는 호출되지 않는다). 페이지가 populate된 zone 안에 있고,
vma가 `VM_PFNMAP`이고, `*vmf->pmd`가 none이면 `vmf_insert_pfn_pmd()`로 chunk를
매핑하고 `huge_faults_total`을 센다. 현재 retain 중인 슬롯(`retain_pins != 0`)에
대한 write fault는 대신 4 KB 경로를 탄다. PMD에는 `pfn_mkwrite` 알림이 없기
때문인데, 이 가드가 없으면 publisher가 read-only PMD 위에서 무한히 fault한다
(bring-up 중 발견한 무한 fault 루프).

retention의 write-protect는 `zap_vma_ptes()`를 쓰며 이는 huge PMD도 해제한다.
다음 write가 2 MB chunk를 한 번에 다시 fault한다. TRANSIENT_LOCAL 이득의 메커니즘
전부가 이것이다.

### 3.5 파라미터와 카운터

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `huge_mb` | 64 | 노드당 zone 크기(MB), 0이면 비활성. `arena_mb`가 짝수여야 함 |
| `huge_min_kb` | 2048 | 이 크기 이상인 슬롯이 zone 후보 |
| `huge_after` | 4 | zone을 populate하기 전까지 필요한 큰 할당 횟수 |
| `huge_slots_total` | ro | zone에서 제공한 슬롯 수 |
| `huge_fallback_total` | ro | 4 KB 페이지로 떨어진 큰 슬롯 수(zone 미populate 또는 가득 참) |
| `huge_faults_total` | ro | PMD 하나로 응답한 fault 수 |
| `huge_kb_total` | ro | zone에 populate된 메모리 |

`ROSE_FEAT_HUGE`가 `ROSE_QUERY`로 보고된다. `kernel/tests/test_huge`가 할당 배치,
PMD fault(카운터가 모듈 전역이라 delta 기준), retention 가드를 검사한다.

## 4. 측정

모든 실행은 worktree 모듈을 쓰고, 조건 간에는 `huge_mb`(한 번은 `huge_min_kb`도)만
다르다. 별도 표기가 없으면 유저스페이스는 논문의 `rose_ws` rmw와 heap hook이다.

### 4.1 프로세스 카운터, 테스트 쌍 (`huge_bench.sh`)

3 MB PointCloud2, TRANSIENT_LOCAL depth 5, 10 Hz로 30 메시지, 시작 비용을 포함한
프로세스 전체에 `perf stat`, 워밍업 실행 후 각 1회:

| 프로세스 | 페이지 | minor fault | dTLB load / store miss | task clock |
|---|---|---|---|---|
| talker | 4 KB | 48,081 | 310 k / 450 k | 204 ms |
| talker | 2 MB | 8,197 | 180 k / 58 k | 141 ms |
| listener, owned take | 4 KB | 9,625 | 397 k / 159 k | 183 ms |
| listener, owned take | 2 MB | 4,263 | 262 k / 94 k | 173 ms |
| listener, loaned take | 4 KB | 7,326 | 301 k / 31 k | 159 ms |
| listener, loaned take | 2 MB | 2,727 | 263 k / 33 k | 160 ms |

30개 슬롯 중 26개가 zone에서 나왔다(worker가 populate하는 동안 처음 4개는 4 KB
페이지로, 1개는 fallback). PMD 매핑 64개가 약 26 × 768 × 2번의 PTE fault를 대신했다.

여기서 발견한 함정: 첫 버전은 zone을 worker 컨텍스트에서 할당해 원격 소켓에
놓였고, huge 슬롯이 로컬에서 fault한 4 KB 페이지보다 *느리게* 나왔다. publisher의
NUMA 노드를 기록해 두는 것으로 고쳤다.

### 4.2 시간이 어디에 쓰이는가, 테스트 쌍 (`lat_bench.sh`)

`lat_talker`/`lat_listener`, 3 MB, 20 Hz, 80 메시지, 처음 5개 제외, 두 프로세스를
한 NUMA 노드에 고정, p50, µs:

| QoS | 페이지 | fill | publish() | publish → callback, owned | publish → callback, loaned |
|---|---|---|---|---|---|
| volatile | 4 KB | 430 | 10 | 674 | 238 |
| volatile | 2 MB | 378 | 10 | 633 | 256 |
| TRANSIENT_LOCAL | 4 KB | 2,550 | 48 | 666 | 198 |
| TRANSIENT_LOCAL | 2 MB | 415 | 19 | 670 | 306 |

volatile 행이 같은 것은 워밍업 이후 어느 구성도 fault하지 않기 때문이다.
TRANSIENT_LOCAL은 프레임마다 다시 fault하므로(PTE 768개 vs PMD 2개) publisher의
프레임당 비용이 2.6 ms → 0.43 ms가 된다. publish→callback은 어느 QoS에서도 움직이지
않는다. stamp가 fill 뒤에 찍히고, 그 뒤 경로에는 제거할 page walk가 남아 있지 않다.

### 4.3 논문 실험 W4a (`paper_bench.sh`)

카메라 → 토픽, publish → callback, 3회 반복 풀링(셀당 654 샘플), µs:

| 셀 | huge 0 p50 / p99 | huge 64 p50 / p99 | 논문(w4a2) p50 |
|---|---|---|---|
| fixed / dma 1080p | 85.2 / 130.5 | 86.2 / 131.9 | 89.8 |
| fixed / dma 2160p | 84.8 / 150.4 | 78.6 / 132.9 | 86.2 |
| image / dma 1080p | 88.7 / 136.2 | 89.4 / 142.4 | 92.3 |
| image / dma 2160p | 95.8 / 148.5 | 91.2 / 137.8 | 96.1 |
| image / loan 1080p | 874 / 1,119 | 866 / 1,081 | - |
| image / loan 2160p | 5,548 / 6,010 | 4,968 / 5,715 | - |

dma 셀은 노이즈 안이다. 장치가 payload를 쓰고 CPU는 손대지 않는다. publisher가
16.6 MB 프레임을 CPU로 채우는 loan/2160p 셀은 p50 10%, p99 5% 개선되고, 1080p는 약
1%다.

### 4.4 논문 실험 W4d, topology (`w4d_sweep.sh`)

rose:dma, N=8, 1080p Image, 5회 반복 풀링, µs. (처음 집계에서 64 조건의 fan-in
p99가 670 µs로 나왔는데, 리소스 샘플 파일 `*_res.csv`가 latency로 읽힌 것이어서
여기서는 제외했다.)

| topology | huge 0 p50 / p99 / p99.9 | huge 64 p50 / p99 / p99.9 | 논문(w4d5) |
|---|---|---|---|
| fan-out | 125.9 / 182.5 / 213.9 | 130.6 / 182.7 / 203.4 | 123.8 / 172.0 / 188.6 |
| fan-in | 63.1 / 104.1 / 150.8 | 63.8 / 103.7 / 125.6 | 65.8 / 105.3 / 124.5 |
| topics | 63.0 / 103.8 / 125.4 | 81.8 / 115.7 / 135.7 | 66.9 / 104.7 / 123.2 |

fan-in과 topics는 반복마다 bimodal이다(스레드 배치에 따라 p50이 20 근처 또는
65~80 µs 근처에 떨어진다). topics의 차이는 높은 모드에 걸린 반복이 5회 대 3회인
것이지 huge page 효과가 아니다. 64 조건 종료 시 모듈 카운터: zone 슬롯 21,865,
fallback 9,219(42%), topology 노드들에 걸쳐 4.3 GB populate. 64 MB zone은 16.6 MB
프레임과 8-way topology에 너무 작고, 노드당 populate 비용도 누적된다.

### 4.5 Autoware, sample rosbag의 logging_simulator (`run_aw.sh`)

기존 `/root/aw_bench` 하네스: `env_rose.sh`(논문 rmw, 논문 heap hook, `ROSE_TOPICS`는
`pointcloud_before_sync` 4개와 concatenated cloud), owned take로 PublishedTime →
probe callback을 재는 `aw_latency_probe`, bag 0.2배속, 토픽당 약 295 메시지, 조건당 1회.

| 토픽 | huge 0 p50 / p99 | huge 64 p50 / p99 | huge 256, `huge_min_kb=64` p50 / p99 |
|---|---|---|---|
| top (3.0 MB) | 1,364 / 2,869 | 1,329 / 2,249 | 1,349 / 2,770 |
| left (131 KB) | 237 / 482 | 232 / 404 | 218 / 358 |
| right (116 KB) | 253 / 870 | 236 / 668 | 222 / 440 |

bag 재생 구간의 프로세스별 delta:

| | huge 0 | huge 64 | huge 256 |
|---|---|---|---|
| top 전처리 컨테이너, minor fault | 138 k | 151 k | 145 k |
| top 전처리 컨테이너, CPU ticks | 1,633 | 1,645 | 1,604 |
| probe, minor fault | 14.2 k | 7.4 k | 6.4 k |
| probe, CPU ticks | 224 | 228 | 222 |
| zone 슬롯 / fallback / PMD fault | 0 / 0 / 0 | 3,514 / 2 / 48 | 11,147 / 8 / 89 |

유의미한 변화가 없다. top lidar p50은 조건 간 2% 안이고 p99는 양방향으로 움직인다.
세 번째 조건의 side lidar 개선은 1회 실행이며, 같은 구성의 8월 실행(side p50
440~450 µs)과 비교하면 실행 간 편차보다 작다. probe의 fault는 절반이 되지만 실행
전체에 14 k, 즉 3 MB 메시지당 약 48개로 메시지당 768페이지에 훨씬 못 미친다.
ring의 슬롯이 한 번 fault한 뒤 PTE를 유지한 채 재사용되기 때문이다. publisher
컨테이너의 fault는 payload first-touch에서 나오는 것이 아니고(zone을 켜도 변하지
않는다) CPU도 평평하다.

부수 관찰: `huge_mb=0`에서 top lidar p50이 1,364 µs인데, 같은 유저스페이스를 논문
모듈에서 돌린 2026-08-01 실행은 2,160 µs였다. 이 기능과 무관한 모듈 또는 호스트 상태
차이이며 아직 분리하지 않았다.

## 5. 해석

- **매핑은 슬롯 재사용 후에도 유지된다.** 모듈 안의 `zap_vma_ptes()`는 retention의
  write-protect 한 곳뿐이다. volatile 토픽의 working set은 depth × size이고, 그 안의
  모든 페이지는 프로세스마다 한 번 fault하고 다시는 하지 않는다. 4 KB 경로에는
  제거할 메시지당 fault 비용이 없다.
- **dma 경로에는 CPU write가 없다.** 논문의 헤드라인 셀은 장치가 쓴 payload를
  측정한다. 주소 변환 비용은 그 경로에 아예 없다.
- **순차 스트리밍은 x86에서 TLB에 묶이지 않는다.** 3~16 MB 버퍼를 순서대로 채우거나
  읽으면 페이지 테이블 항목이 캐시에 머물고 page walker는 바쁘지만 싸다. loan/2160p
  셀의 10%가 대략 상한이다.
- **stamp는 fill 뒤에 찍힌다.** fill이 개선되는 곳에서도 publish→callback 지표는
  그것을 보지 못한다. Autoware probe가 쓰는 Autoware의 PublishedTime도 같은 성질이다.

그러므로 zone이 값을 하는 곳은 메시지마다 새 페이지를 매핑하는 경로다.
TRANSIENT_LOCAL retention(측정됨, fill 6배), 새 subscriber 합류, 프로세스 시작,
아직 재사용되지 않거나 커지는 ring. 실재하지만 한정된 비용들이다.

## 6. 권고

- zone은 4.1~4.2절 수치와 함께 retention/워밍업 메커니즘으로 제시하고, 논문 실험과
  Autoware에서 end-to-end 지연은 변하지 않았다고(4.3~4.5절) 명시한다. latency
  이득을 주장하지 않는다.
- 출시 기본값으로 `huge_mb=0`을 검토한다. 측정된 회귀는 없지만 활성 노드당 64 MB를
  populate하며(8-way topology 실행에서 4.3 GB), 이득은 TRANSIENT_LOCAL 대용량 메시지
  토픽만 거둔다. 그런 토픽에는 `huge_mb=64`가 여전히 맞는 설정이다.
- `contig_kb`를 제거한다. zone이 이를 포괄한다.
- retention이 주 경로가 되면(예: Autoware concatenate 노드용 `ROSE_LOAN_HOLD`)
  재검토한다. 정확히 zone이 비용을 회수하는 워크로드이며, 그때 돌릴 실험은 여러
  subscriber가 붙은 TRANSIENT_LOCAL 대용량 토픽에서 publish→callback이 아니라
  publisher의 fill과 CPU를 재는 것이다.

## 7. 산출물

- 커널: `kernel/rose_core.c`(zone 할당자, populate worker, PMD fault 분기),
  `kernel/rose_ioctl.h`(`ROSE_FEAT_HUGE`), `kernel/tests/test_huge.c`.
- 결과: `/root/rose_ws/bench/exp6_sensor/results/hugecmp_0_0911_160404`,
  `hugecmp_64_0911_161510`(W4a, W4d);
  `/root/aw_bench/results/20260911_164031_aw_huge0`,
  `20260911_164438_aw_huge64`, `20260911_164845_aw_huge256_min64`(Autoware,
  `proc_start/end.tsv` 스냅샷과 모듈 카운터 포함).
- README "Measurements / Huge-page zone"에 4.1~4.2 표가 있다.
