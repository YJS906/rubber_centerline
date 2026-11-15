# autorace_rubber_centerline — 라바콘 검출과 중앙 경로 생성

LIMO Pro의 2D LiDAR 스캔에서 콘 후보를 검출하고, **원호 기반 경로 생성 게이트 → Delaunay 삼각분할 → 경계 제약이 있는 빔 탐색**으로 라바콘 중앙 경로를 생성하는 ROS 2 C++ 패키지입니다.

## 최신 버전과 브랜치

최신 구현은 [`feat/rubber_arc_min1_c++`](https://github.com/YJS906/autorace_rubber_centerline/tree/feat/rubber_arc_min1_c%2B%2B) 브랜치에 있습니다. 이 README는 **2026-11-15 원호 통과 1개 게이트 버전 [`c10e2d1`](https://github.com/YJS906/autorace_rubber_centerline/commit/c10e2d1006bdc556f8ce831c4864f6c2d13c147a)**를 기준으로 설명하며, 아래 소스·설정·검증 링크도 해당 커밋을 가리킵니다. 기본 브랜치 `main`의 실행 코드는 이전 `feat/flag_c++_rubber` 버전입니다.

| 브랜치 | 구현 버전 | 변경 내용 |
|---|---|---|
| `main` | 이전 `feat/flag_c++_rubber` | 원호 통과 3개 기준의 초기 게이트 |
| `perf/rubber_c++` | 이전 설정 캐시 최적화 | 원호 통과 3개 기준, YAML 시작 시 해석·검증·캐싱 |
| `feat/rubber_arc_min1_c++` | 최신 1개 게이트 | 원호 통과 1개 이상이면 경로 계산 허용, 0개이면 정지·이력 초기화. YAML 시작 설정 캐시 유지 |

같은 10개 bag, 4,209스캔에서 경로 출력은 2,667 → 2,841스캔으로 늘었고 기존 경로 유실은 없었습니다. 최신 버전을 사용하려면 아래 [빌드 및 플래너 실행](#9-빌드-및-플래너-실행)의 브랜치 선택 절차를 따릅니다.

원호 판정은 **현재 스캔에서 경로 생성을 허용할지** 결정합니다. 허용된 스캔의 중앙 경로는 원호 통과 여부와 관계없이 **기존 검출 후보 전체**로 계산합니다. 게이트 진입·해제에는 타이머, 누적 검출 횟수, 활성화 래치를 사용하지 않습니다.

| 항목 | 현재 구현 |
|---|---|
| 입력 | `sensor_msgs/msg/LaserScan`, 관측 시각의 TF |
| 기본 검출 | 스캔 인접성 기반 적응형 유클리드 클러스터링 + 크기·깊이·PCA 직선 제거 |
| 경로 생성 게이트 | 5점 이상 원호 증거를 통과한 후보가 현재 ROI 전체에서 1개 이상 |
| 시간 연속성 | odom 좌표의 최소 비용 할당과 좌우 신뢰도, 짧은 이전 경로 참조 |
| 중앙 경로 | Bowyer–Watson Delaunay + 변 중점 후보 + KD-tree 근방 조회 + 빔 탐색 |
| 실행 | 검출·원호 판정·경로 생성은 C++ |
| 시각화 | 기본 launch에서 RViz 실행 및 마커 발행 없음 |

## 1. 처리 구조

```mermaid
flowchart TD
    A["LaserScan + observation-time TF"] --> B["Range / ROI / adaptive clustering"]
    B --> C["Legacy cone candidates: 3 to 90 points"]
    C --> D["Arc evidence: minimum 5 points"]
    D --> G{"Arc-pass count at least 1?"}
    G -->|No| S["Empty path + STOP; reset history"]
    G -->|Yes| T["All legacy candidates + temporal side priors"]
    T --> U["Delaunay triangulation"]
    U --> V["Midpoint candidates + boundary constraints"]
    V --> W["Beam search + reference-path cost"]
    W --> X["ConeTrajectory: path, state, deadline"]
    S --> X
```

처리 단위는 하나의 **처리된 스캔**입니다. 기본 플래너는 최대 20Hz로 스캔을 수용하고, 대기 슬롯에는 최신 스캔만 유지합니다. 계산 중 새 입력이 들어오면 아직 처리하지 않은 이전 대기 입력을 교체합니다.

설정은 노드 생성 시 YAML 파일을 읽고 검증한 뒤 숫자형 구조체로 변환합니다. 검출·원호 검사·추적·경로 계산은 읽기 전용 설정값을 사용하며, 스캔 처리와 이력 초기화 중에는 YAML 조회나 자료형 변환을 수행하지 않습니다. 설정 파일 변경은 노드를 재시작할 때 반영됩니다. 구현: [설정 구조체](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/config.hpp), [시작 시 변환](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/config.cpp).

구현: [planner core](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/core.cpp), [ROS planner node](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/node.cpp).

## 2. 좌표계와 입력 계약

| 좌표계 | 용도 |
|---|---|
| `LaserScan.header.frame_id` | 점군 검출, ROI, 출력 경로의 관측 좌표계 |
| `odom` | 시간에 따른 콘 대응과 이전 경로 이동을 위한 고정 좌표계 |
| `base_link` | 센서 장착 TF의 유효성을 확인하는 차량 기준 프레임 |

이전 관측 시각을 $t_{k-1}$, 현재 관측 시각을 $t_k$라 하면, 이전 경로 참조는 다음 순서로 현재 스캔 좌표계에 이동합니다.

$$
p_{L(t_k)} = T_{L(t_k)\leftarrow O}\,T_{O\leftarrow L(t_{k-1})}\,p_{L(t_{k-1})}
$$

콘 대응은 관측점을 odom에 변환하여 계산하고, 이전 경로는 odom을 거쳐 현재 관측 좌표계로 표현합니다. **한 스캔 내부의 빔별 취득 시각을 보정하는 LiDAR deskew는 구현하지 않습니다.**

플래너의 탐색 진행축은 `heading_rad`로 회전한 로컬 +X입니다. 노드 기본값 `heading_rad=0`은 스캔 좌표의 +X를 사용하며, TF에서 차량의 전방 yaw를 자동으로 대입하지 않습니다. 이 노드 파라미터는 현재 `cpp_rubber.launch.py`의 launch 인자로 노출되어 있지 않습니다. LiDAR 장착 방향, `base_link` 원점, TF는 차량 구성과 함께 확인해야 합니다.

각도 단위는 rad, 길이는 m, 시간은 s입니다. 아래 기본값은 [good_rubber.yaml](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone/config/good_rubber.yaml)과 [플래너 노드](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/node.cpp)의 기본값을 기준으로 합니다.

## 3. 기존 콘 후보 검출

### 3.1 범위 제한과 적응형 클러스터링

유효한 거리 $r_i$를 극좌표에서 2D 점 $p_i$로 변환합니다. 거리 제한은 YAML 범위와 센서의 `range_min`, `range_max`를 모두 만족해야 합니다.

인접한 유효 빔 사이의 인덱스 차이를 $g$, 각도 간격을 $\Delta\theta$라 하면 연결 허용 거리는 다음과 같습니다.

$$
d_{\mathrm{link}} = \min\left(0.20,\;0.025 + 8.0\,\min(r_i,r_j)\,|\Delta\theta|\,g\right)
$$

$g\le2$이고 두 점의 유클리드 거리가 이 값 이하일 때 같은 점군으로 묶습니다. 중간 1개 빔 누락을 허용하며, 거리가 멀수록 커지는 빔 간격을 반영합니다. 거의 360도인 스캔은 시작·끝 점군도 동일 조건으로 병합합니다.

### 3.2 점군 통과 조건

| 항목 | 기본 조건 | 의미 |
|---|---|---|
| 센서 거리 | 0.16–5.0m | 센서 자체 유효 거리도 만족 |
| ROI 중심 | x: −2.5–5.0m, y: −3.5–3.5m | LiDAR 좌표의 점군 평균 위치 기준 |
| 점 개수 | 3–90개 | 기존 경로 계산 후보의 기준 |
| 점군 지름 | 0.035–0.19m | 점군에서 가장 멀리 떨어진 두 점의 거리 |
| 거리 방향 깊이 | 최대 0.18m | 점군의 최대 측정 거리 − 최소 측정 거리 |
| 직선 제거 | 지름 >0.12m이고 두께 <0.006m이면 제외 | 긴 직선 조각 제거 |

직선 제거의 두께는 점군 공분산의 작은 고유값에 제곱근을 취한 값입니다. PCA로 구한 주축에 수직인 방향의 퍼짐에 해당합니다.

후보 위치는 점군 평균 $\bar p$를 센서에서 멀어지는 방향으로 4cm 이동하여 계산합니다.

$$
p_{\mathrm{cone}}=\bar p+0.04\frac{\bar p}{\max(\|\bar p\|,10^{-9})}
$$

`nominal_radius=0.04`는 이 위치 보정에 쓰는 고정값입니다. 원호에서 추정한 중심이나 반지름으로 경로 후보 좌표를 교체하지 않습니다. 검출기는 색상, 반사 강도, 높이 또는 학습된 물체 클래스를 사용하지 않습니다.

구현: [geometry.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/geometry.cpp).

## 4. 원호 증거와 매 스캔 허가 게이트

### 4.1 원 피팅 알고리즘

기존 검출을 통과한 각 점군의 원래 점들에 다음 검사를 적용합니다.

1. 최소 5점을 요구하고, 점군 평균을 제거한 뒤 RMS 크기로 정규화합니다.
2. **대수적 최소제곱 원 피팅**으로 중심과 반지름의 초기값을 구합니다. 선형계는 Eigen의 Jacobi SVD로 풀고 랭크가 부족한 점군을 제외합니다.
3. **Gauss–Newton 기하학적 최소제곱**으로 중심과 반지름을 보정합니다. 잔차는 $e_i=\|p_i-c\|-R$이며, 최대 8회 반복하고 스텝 크기 1, 0.5, 0.25, 0.125 중 오차를 줄이는 스텝을 사용합니다.
4. 반지름, 방사 방향 RMSE, 원호 각도 범위, 직선 대비 적합도와 센서 방향 일치율을 검사합니다.
5. 6점 이상에서는 스캔 순서의 모든 유효 분할에 대해 각 구간에 최소 3점을 갖는 **두 직선 적합**도 평가합니다. 두 직선으로 훨씬 잘 설명되는 모서리 형상을 추가로 제외합니다.

RMSE는 다음과 같습니다.

$$
\mathrm{RMSE}_{\mathrm{circle}}=\sqrt{\frac{1}{N}\sum_i(\|p_i-c\|-R)^2}
$$

| 검사 | 기본 통과 기준 |
|---|---|
| 점 수 | ≥5 |
| 추정 반지름 | 0.025–0.12m |
| 원호 각도 범위 | 0.85–3.3rad, 약 48.7–189.1도 |
| 원 피팅 RMSE | ≤0.008m **동시에** RMSE/R ≤0.12 |
| 직선 대비 오차 비율 | 원 RMSE / 직선 RMSE ≤0.7 |
| 센서 방향 일치율 | ≥0.9, 방향 허용 오차 0.008m |
| 모서리 제거 | 원 RMSE >0.002m, 두 직선 각도 >0.5rad, 두 직선 RMSE < 원 RMSE×0.6를 모두 만족하면 제외 |

직선 RMSE는 평균을 제거한 점 행렬의 작은 특이값을 $\sqrt N$으로 나눈 값입니다. 센서 방향 검사는 $(p_i-c)\cdot p_i/\|p_i\|\le0.008$을 만족하는 점의 비율입니다. 반지름 4cm의 점군은 상대 오차 조건 때문에 RMSE가 4.8mm 이하여야 합니다.

이 검사는 원통형 단면의 기하학적 증거입니다. 같은 단면을 가진 기둥이나 다른 물체를 의미적으로 구분하는 분류기는 아닙니다.

### 4.2 게이트의 정확한 동작

```text
현재 스캔의 기존 검출 후보 전체를 유지한다.
각 후보에 대해 5점 이상 + 원호 검사를 수행한다.
통과 개수 < 1:
    좌우 기억과 경로 참조를 초기화한다.
    경로 탐색을 실행하지 않는다.
    빈 경로 / STOP / arc_gate_insufficient_cones를 출력한다.
통과 개수 >= 1:
    기존 검출 후보 전체로 기존 C++ 경로 탐색을 수행한다.
    유효한 경로가 만들어진 경우에만 CURRENT를 출력한다.
```

1개 조건은 **전체 ROI에서의 합계**입니다. 원호 통과 후보가 1개 이상이면 경로 계산을 허용하고, 0개이면 차단합니다. 전방 위치나 좌우별 개수를 별도로 요구하지 않습니다. 경로 계산에는 기본 검출 후보가 최소 3개 필요하며, 공선 배치, 삼각형 제거 또는 경계 제약으로 경로가 생성되지 않을 수 있습니다.

매 스캔에서 바로 허용·차단하므로 5초 대기나 재진입 지연이 없습니다. 게이트가 닫히면 이력이 초기화되므로, 다시 열렸을 때의 경로는 중단 없이 실행한 기존 플래너와 일부 달라질 수 있습니다. `detector.arc_gate.enabled: false`로 게이트만 비활성화할 수 있습니다.

구현: [arc_gate.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/arc_gate.cpp), [Core::process](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/core.cpp).

## 5. 좌우 콘의 시간 연속성

게이트가 열린 스캔에서 현재 후보를 odom 좌표로 이동시키고, 기존 관측과 **직사각형 최소 비용 할당(Hungarian 계열)**으로 대응시킵니다. 비용은 위치의 유클리드 거리이고 미대응 열도 포함합니다. 가까운 대안과 구분이 어려운 매칭은 제외합니다.

| 항목 | 기본값 |
|---|---|
| 대응 허용 거리 / 모호성 여유 | 0.18m / 0.04m |
| 신뢰도 사용을 위한 대응 수 / 잔차 중앙값 | 최소 3개 / 최대 0.08m |
| 관측 기억 보관 / 최대 트랙 수 | 0.6s / 64개 |
| 좌우 점수 감쇠 시정수 / 최대 절댓값 | 0.4s / 3.0 |

유효 경로에서 왼쪽으로 사용된 후보에는 양의 점수, 오른쪽에는 음의 점수를 누적하고 시간에 따라 지수 감쇠합니다. 충분한 관측과 매칭 신뢰도가 있을 때 이전 좌우 판정과 반대인 후보 확장에 비용을 추가합니다. 현재 관측이 이전 판단을 수정할 수 있도록 **연성 비용**으로 적용합니다.

이 기억은 현재 스캔의 좌우 분류를 돕습니다. 관측되지 않은 콘을 현재 경로 입력에 추가하지 않으며, 콘 대응에는 Kalman 필터 대신 위치 기반 할당을 사용합니다. 원호 통과 개수에도 이전 스캔의 콘을 누적하지 않습니다.

구현: [memory.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/memory.cpp).

## 6. Delaunay 기반 중앙 경로 생성

### 6.1 삼각분할과 중점 후보

현재 후보 좌표를 사용해 **Bowyer–Watson 방식의 Delaunay 삼각분할**을 계산합니다. 점 삽입 시 외접원 조건을 위반하는 삼각형을 제거하고, 생긴 구멍의 경계를 다시 삼각형으로 연결하는 구현입니다.

최대 변 길이 1.5m 또는 최소 내각 0.2rad 조건을 위반한 삼각형은 제거합니다. 남은 삼각형의 변에서 중점을 만들고 KD-tree로 주변 중점 후보를 조회합니다. 탐색 중 좌우 경계로 인정된 두 후보를 $l_k,r_k$라 하면 중앙 경로점은 다음과 같습니다.

$$
m_k=\frac{l_k+r_k}{2}
$$

중점은 가능한 게이트 후보이며 모든 변을 유효한 좌우 콘 쌍으로 확정하는 것은 아닙니다. 최종적으로 경계 검사와 경로 비용을 통과한 순서 있는 중점열을 출력합니다. 현재 경로 생성에는 스플라인 피팅이나 별도 평활화 단계를 적용하지 않습니다.

### 6.2 후보 확장과 경계 제약

| 제약 | 기본값 또는 동작 |
|---|---|
| 중점 근방 탐색 반경 | 1.0m |
| 연속 중점 최소 간격 | 0.12m |
| 일반 탐색 진행 각도 변화 | 최대 1.3rad |
| 일반 탐색 최소 트랙 폭 | 0.45m |
| 최종 경계 검사 트랙 폭 | 0.3–1.2m |
| 연속 폭의 최대 비율 | 2.0 |
| 같은 쪽 경계점 사이 간격 | 최대 1.0m |
| 경계점 방향 / 회전 | 진행축 차이 최대 1.4rad / 연속 경계 방향 변화 최대 1.3rad |
| 교차·분류 | 경계 자체 교차, 좌우 교차, 같은 후보의 좌우 중복 배정 제외 |

트랙 폭은 콘 쌍의 단순 거리가 아니라 **진행 방향에 수직인 투영 폭**입니다. 변 길이 제한과 별도로 검사합니다.

후보 간 거리가 0.5m 이하인 연결 성분을 Union–Find로 구성합니다. 한 연결 성분을 양쪽 경계에 동시에 배정할 수 없습니다. 같은 쪽 경계를 0.5m보다 길게 연결할 때는 두 후보가 같은 연결 성분이어야 하며, 이 경우에도 1.0m 상한은 유지됩니다. 이 제약은 고립된 먼 점으로의 연결을 줄이지만 벽 오검출을 의미적으로 판별하지는 않습니다.

### 6.3 빔 탐색과 경로 점수

이 C++ 프로파일은 전체 경로 점수 함수 `traceCost`를 설정하여 **빔 탐색 분기**를 사용합니다. 기본 빔 폭은 24, 탐색 깊이는 최대 12이며 각 상태에서 최대 8개 확장 후보를 고려합니다. 유효한 짧은 경로도 평가하여 깊이가 긴 경로가 항상 선택되는 것을 방지합니다.

기본 경로 비용은 다음 형태입니다.

$$
J=-0.8\min(L,1.8)+0.25\bar h+0.7\|m_0\|+4.0E_y+1.2E_\psi+0.15E_\kappa
$$

| 기호 | 구현에서의 의미 |
|---|---|
| $L$ | 중점열의 경로 길이. 길이 보상은 1.8m에서 포화 |
| $\bar h$ | 거리·진행 각도·폭 변화 및 좌우 이력 비용을 포함한 확장 비용 평균 |
| $m_0$ | 첫 중점. 원점에서 먼 경로 시작에 비용 부여 |
| $E_y$ | 참조 경로와의 최근접 거리 차이 |
| $E_\psi$ | 참조 경로와의 진행 방향 차이 |
| $E_\kappa$ | 이산 곡률 차이 |

참조 비교는 후보 경로 시작에서 누적 0.8m까지 수행하고, 거리 진행에 따라 가중치를 줄입니다. 거리 오차와 곡률 차이는 각각 0.8m, 4.0에서 포화합니다. 참조의 관측 구간을 벗어난 부분은 외삽하여 맞추지 않으며, 유효한 참조가 없으면 참조 오차 항을 추가하지 않습니다. 같은 비용의 빔 후보 정렬에는 길이도 사용합니다.

일반 탐색에서 전방 중점 수가 2개 미만이면 완화 탐색을 시도합니다. 이때 탐색 반경 1.75m, 각도 상한 90도, 깊이 최대 6을 사용합니다. 일반 탐색의 최소 폭은 약 0.257m, 확장 휴리스틱 상한은 2.625로 완화합니다. **삼각형 필터와 별도 경계 제약은 그대로 유지**됩니다. 기존 정상 경로가 유효하면 완화 경로와 비용을 비교해 정상 경로를 유지할 수 있습니다.

구현: [DelaunayTri.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/vendor/urinay/src/modules/DelaunayTri.cpp), [WayComputer.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/vendor/urinay/src/modules/WayComputer.cpp), [boundary_constraints.hpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/cone_planner_comparison/cpp/boundary_constraints.hpp), [trajectory_cost.hpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/cone_planner_comparison/cpp/trajectory_cost.hpp).

### 6.4 이전 경로 참조와 출력의 구분

이전 선택 경로는 최대 0.5s 동안 현재 좌표계로 이동·투영하여 새 경로의 연속성 비용에 사용합니다. 초기 위치 차이와 스캔의 장애물 증거도 참조 사용 여부에 영향을 줍니다.

`Selection::finish()`의 복구·안정화·곡률 관련 처리는 참조 이력을 관리합니다. 함수 내부에서 계산한 복구 경로가 `Core::process()`의 최종 출력 경로를 교체하지는 않습니다. 따라서 `recovery` 또는 `supervisor` 설정에 값이 존재한다는 이유만으로 복구 경로가 최종 출력에 적용되는 것은 아닙니다.

구현: [selection.cpp](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/selection.cpp).

## 7. ROS 플래너 입출력과 실행 감시

### 7.1 입력과 출력

| 토픽 | 형식 / 역할 |
|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan`, 기본 입력. SensorDataQoS, depth 1 |
| `/tf`, `/tf_static` | 관측 시각의 odom pose와 센서 장착 TF |
| `/rubber_cone/trajectory` | `rubber_control_msgs/msg/ConeTrajectory`, 관측 좌표계의 경로와 상태 출력 |

출력 메시지는 `path`, `state`, `stop_reason`, `valid_until`, `source_id`, `epoch`, `sequence` 및 `speed_scale` 메타데이터를 같은 관측 결과로 묶습니다. 플래너 publisher는 Reliable/Transient Local/depth 1입니다. 출력 경로는 `LaserScan.header.frame_id`와 스캔 시각을 사용합니다.

| 상황 | 플래너 출력 |
|---|---|
| 원호 통과 콘 0개 | 빈 경로, `STOP`, `arc_gate_insufficient_cones` |
| 게이트 통과 후 유효한 경로 ≥2점 | 중앙 경로, `CURRENT` |
| 게이트 통과 후 탐색 실패 | 빈 경로, `STOP`. 일반적인 실패는 `no_cached_path`로 정리 |
| 입력 만료·TF 누락·잘못된 스캔 | 결과 무효화 또는 빈 경로와 해당 사유 출력 |

### 7.2 입력·실행 감시

| 항목 | 기본값 / 처리 |
|---|---|
| 스캔 수용 주파수 / 최대 빔 수 | 20Hz / 20,000 |
| TF 대기 / pose 시각 허용 차이 | 0.03s / 0.05s |
| 출력 스캔 최대 나이 | 0.3s |
| 벽시계 기반 출력 진행 감시 | 0.5s |
| 최대 roll·pitch | 0.1rad |

스캔 크기·메타데이터·프레임, 유한한 pose, 회전 표현과 평면성 등을 검사합니다. 중복 스캔은 새 진행으로 취급하지 않으며 시간 역행·ROS clock 변화는 epoch와 내부 상태를 초기화하는 데 사용합니다. 작업자는 epoch가 달라진 결과와 계산 중 만료된 결과를 버립니다.

**원호 게이트의 허용·차단에는 시간 조건이 없으며, 위 시간 제한은 입력과 계산 결과의 유효성을 관리하기 위한 것입니다.**

구현: [planner node](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_cone_cpp/src/node.cpp), [ConeTrajectory.msg](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/packages/rubber_control_msgs/msg/ConeTrajectory.msg).

## 8. 설정 해석 시 주의할 항목

| 설정 또는 기능 | 현재 native 프로파일의 실제 동작 |
|---|---|
| `detector.arc_gate` | 현재 스캔의 경로 생성 허가에 사용 |
| `detector.arc_filter.enabled: true` | 기존 후보를 원호 통과 후보로 교체하는 프로파일은 시작 시 거부 |
| `detector.max_cones: 45` | native 검출 개수 제한으로 사용하지 않음 |
| `detector.range_noise_sigma` | 현재 native 검출에서 사용하지 않음 |
| `trajectory.reference_max_age_s` 등 | 경로 참조의 유효성과 연속성 비용에 사용 |
| `recovery` 및 일부 `supervisor` 항목 | 이력 관리에 사용. 최종 출력의 복구 경로 대체 기능으로 해석하면 안 됨 |
| `tree_search_max_height`, `max_search_options`, `overnext_midpoint_angle` | 설정 구조에는 남아 있으나 현재 `traceCost` 빔 탐색의 폭·깊이 제한을 대표하지 않음. 실제 제한은 빔 폭 24 / 깊이 12 / 상태당 최대 8개 |

핵심 동작은 YAML의 이름만으로 판단하지 않고 위 소스 연결을 기준으로 해석해야 합니다.

## 9. 빌드 및 플래너 실행

Ubuntu 22.04 / ROS 2 Humble 기준입니다. 필요한 패치 적용 Urinay 소스를 저장소에 포함하며 빌드 중 다운로드하지 않습니다. 전체 배포 구성을 빌드하는 기존 스크립트를 사용합니다.

새로 내려받을 때는 최신 브랜치를 지정합니다.

```bash
git clone --branch feat/rubber_arc_min1_c++ --single-branch https://github.com/YJS906/autorace_rubber_centerline.git
cd autorace_rubber_centerline
```

이미 복제한 저장소라면 저장소 루트에서 최신 브랜치로 전환합니다.

```bash
git fetch origin 'refs/heads/feat/rubber_arc_min1_c++:refs/remotes/origin/feat/rubber_arc_min1_c++'
git switch feat/rubber_arc_min1_c++
git pull --ff-only origin feat/rubber_arc_min1_c++
```

`feat/rubber_arc_min1_c++` 브랜치에서 의존성을 설치하고 빌드·테스트합니다.

```bash
sudo apt install build-essential cmake python3-colcon-common-extensions \
  libeigen3-dev libyaml-cpp-dev ros-humble-ament-cmake-gtest \
  ros-humble-rclcpp ros-humble-rcl-interfaces ros-humble-ament-index-cpp \
  ros-humble-tf2-ros ros-humble-sensor-msgs ros-humble-nav-msgs \
  ros-humble-geometry-msgs ros-humble-std-msgs ros-humble-ackermann-msgs \
  ros-humble-visualization-msgs ros-humble-diagnostic-msgs ros-humble-ros2launch
./scripts/build_cpp.sh
./scripts/test_cpp.sh
```

테스트를 포함하여 `-DCMAKE_BUILD_TYPE=Release`로 빌드합니다. `build_cpp/`, `install_cpp/`, `log_cpp/`는 로컬 생성 파일입니다. 기본 실행에서는 시각화 마커를 발행하지 않습니다.

실시간 LiDAR와 TF 입력으로 **플래너 노드만** 실행하려면:

```bash
source /opt/ros/humble/setup.bash
source install_cpp/setup.bash
ros2 run rubber_cone_cpp cone_node
```

입력 토픽과 프레임은 `scan_topic`, `scan_frame`, `fixed_frame`, `body_frame` 노드 파라미터로 지정합니다. 기본 입력은 `/scan`, 고정 프레임은 `odom`, 차량 프레임은 `base_link`입니다. 센서·차량 드라이버와 odometry/TF publisher는 별도로 제공해야 합니다.

설정을 변경한 뒤에는 다시 빌드·설치하거나, 복사한 YAML을 `algorithm_config` 노드 파라미터로 지정합니다. 최신 버전은 시작 시 읽은 설정을 캐싱하므로 YAML 변경 후 플래너 노드를 재시작해야 합니다. `detector.arc_gate.enabled: false`는 게이트가 없는 기존 경로 생성 동작을 비교할 때 사용합니다.

### bag 재생

```bash
# 터미널 1: ROS 환경과 install_cpp/setup.bash를 source한 뒤 실행
ros2 run rubber_cone_cpp cone_node --ros-args -p use_sim_time:=true

# 터미널 2: 기록된 경로는 재발행하지 않고 센서·TF 입력만 재생
ros2 bag play /path/to/bag --clock --topics /scan /tf /tf_static
```

생성된 경로와 사유는 `/rubber_cone/trajectory`에서 확인할 수 있습니다.

## 10. 검증 결과와 적용 한계

### 검증된 범위

| 검증 | 결과 |
|---|---|
| 로컬 Release 빌드 | 3개 패키지 빌드·설치 성공, 소스·설치 설정 일치 |
| 개인 저장소 독립 배포 검증 | 원본과 80개 파일 일치, C++ 검사 34항목, 4,209스캔 출력 비교 및 ROS 403스캔 재현 통과 |
| 이전 독립 저장소 Release 빌드 | 이전 3개 게이트의 독립 배포 구성 빌드 성공 |
| 원호 게이트·시작 설정 C++ 단위 검사 | 기본 1개 게이트의 즉시 차단·재허용, 3개 게이트 설정, YAML 수명 독립성 및 초기화 오류 검사 9항목 통과 |
| 1개 게이트 변경 비교 | 10개 bag, 4,209스캔에서 기존 경로 2,667 → 2,841스캔. 새 경로 174스캔, 기존 경로 유실 0스캔, 기존 경로 좌표 변경 87스캔 |
| 설치 기본값의 1개 게이트 재현 | 10개 bag, 4,209스캔의 모든 출력이 검토한 1개 게이트 결과와 정확히 일치 |
| 설치 기본값의 1개 게이트 ROS 재현 | 403스캔의 경로·상태·사유 일치, 좌표 오차 0. TF 누락·입력 만료·시간 역행 검사 통과 |
| 이전 3개 게이트의 독립 bag 재현 | 2개 bag, 795개 유효 스캔에서 원본의 검출·원호 판정·경로·사유 일치 |
| 독립 ROS 시작 | 플래너 시작 및 기본 구성의 시각화 토픽 미발행 확인 |
| 이전 3개 게이트 검증 | 10개 bag, 4,209개 유효 스캔 |
| 이전 3개 게이트 ROS 경로 재현 | 대상 bag 403스캔, 오프라인 결과와 좌표 오차 0 |
| YAML 시작 설정 캐시 회귀 | 10개 bag, 4,209스캔의 검출·원호 증거·경계·경로·사유가 변경 전과 정확히 일치 |
| 선택 설정·다른 설정값 회귀 | 게이트 생략/비활성화, 연결 거리 기본값, 복구 비활성화 등 7개 구성의 2,401스캔 일치 |
| 설정 캐시 ROS 재현 | 403스캔의 경로·상태·사유 일치, TF 누락·시간 역행·입력 만료 검사 통과 |

시작 설정 캐시의 [변경 전후 검증 결과](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/yaml_startup_cache.json)는 이전 3개 게이트 설정을 유지하고 동일 입력을 재생한 당시 결과입니다. 같은 데스크톱의 Release 빌드에서 측정한 평균 계산 시간은 0.967ms에서 0.434ms로 약 55% 감소했습니다. 시작 설정 처리, 입력 파일 해석, 출력 직렬화, ROS 통신 및 TF 대기는 측정에서 제외했습니다.

현재 1개 게이트의 [비교 검증 결과](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/arc_gate_min1.json)는 `detector.arc_gate.min_cones`만 3에서 1로 바꾼 동일 입력 재생입니다. 원호 형상 기준과 최소 거리 0.16m는 유지했습니다. 추가로 허용된 630스캔 중 174스캔에서 경로가 생성됐고, 456스캔은 기본 후보 부족이나 경로 탐색 실패로 빈 경로였습니다. 기존 경로가 달라진 87스캔은 매 스캔 전에 양쪽 이력을 동일하게 초기화하면 출력이 정확히 일치했습니다. 더 많은 경로 출력이 경로 정답 일치율이나 실차 주행 성공률의 향상을 의미하지는 않습니다.

| Bag | 유효 스캔 | 기존 C++ 경로 | 원호 통과 후보만으로 경로 계산한 이전 실험 | 이전 3개 게이트 + 기존 후보 전체 | 현재 1개 게이트 + 기존 후보 전체 |
|---|---:|---:|---:|---:|---:|
| `rubber_20261108_222805` | 403 | 322 | 246 | 300 | **321** |
| `YJS-BAG` | 392 | 250 | 188 | 201 | **234** |

이 표의 수치는 경로가 2점 이상 생성된 **프레임 수**입니다. 콘 검출 정확도, 경로의 정답 일치율 또는 미션 성공률을 의미하지 않습니다. 비교 좌표 허용 오차는 $10^{-9}$m이며 검증 장비의 처리 시간을 LIMO 차량 CPU 성능으로 일반화하지 않습니다.

### 알려진 한계

- 벽 조각·기둥·차량 일부가 기본 기하 조건을 통과할 수 있습니다. 원호 게이트가 열린 뒤에는 원호에 탈락한 후보도 실제 경로 계산에 참여합니다.
- 최소 5점 조건은 먼 콘·가려진 콘을 제외할 수 있고, 원호 통과 개수가 0개와 1개 사이로 바뀌면 스캔별 허용·차단이 반복될 수 있습니다. 현재 게이트에는 히스테리시스가 없습니다.
- 연결 간격·폭·교차 제약은 물체 클래스를 보장하지 않습니다. 오검출이 정상 경계처럼 이어지면 경로에 사용될 수 있습니다.
- 스캔 내부 motion compensation과 학습 기반 의미 분류는 구현하지 않습니다.
- 빔 탐색의 폭과 깊이는 제한되지만 전체 검출 후보 수에는 45개 제한이 없습니다. 삼각분할을 포함한 전체 처리의 최악 실행시간을 보장하는 구조는 아닙니다.
- 기록 입력을 이용한 재현 검증이며 실차 폐루프 경로 추종 검증은 수행하지 않았습니다.

검증 자료: [현재 1개 게이트의 독립 배포 검증](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/arc_gate_min1_export.json), [독립 구성 보고서](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/standalone_export.json), [독립 ROS 시작](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/standalone_launch.json), [원본 전체 보고서](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/docs/validation/original_gate_report.json).

## 11. 소스 구성과 출처

| 경로 | 역할 |
|---|---|
| `packages/rubber_cone_cpp/` | 원호 게이트·검출·시간 이력·계획·ROS 플래너 |
| `packages/cone_planner_comparison/cpp/` | 경계 제약 및 전체 경로 비용 |
| `packages/rubber_control_msgs/` | 원자적 경로/상태 메시지 |
| `packages/rubber_cone/config/good_rubber.yaml` | 플래너 기본 설정 |
| `vendor/urinay/` | C++ 이식 패치가 적용된 삼각분할·탐색 소스 |
| `patches/` | Urinay 이식 패치 |
| `docs/validation/` | 공개한 검증 범위와 결과 |

기반 커밋은 협업 저장소 `DCAM1/autorace_2026`의 `jinseung` 브랜치
[`4ca8ce6`](https://github.com/DCAM1/autorace_2026/commit/4ca8ce69c7f472a4129a9a98b187312943f80564)입니다.
Urinay는 `origovi/urinay`의 `a8fe5c004d9583755b58112c05fda70147853dc0`에 로컬 패치를 적용했습니다.
원본 경로·파일 해시와 의존 소스 출처는 [SOURCE.json](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/SOURCE.json)에 기록했습니다.

루트 [GPL 라이선스](https://github.com/YJS906/autorace_rubber_centerline/blob/c10e2d1006bdc556f8ce831c4864f6c2d13c147a/LICENSE), 의존 소스의 라이선스 및 `packages/rubber_control/vendor/junho/`의 저작권·라이선스 고지를 보존합니다.
