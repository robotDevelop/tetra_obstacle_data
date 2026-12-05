# TETRA 장애물 회피 실험 — 분석 에이전트 인수인계

사용자가 요청한 파일명은 **AGNET.MD**이다. 일반적인 AGENTS.md 자동 탐색 규칙에 의존하지 말고 이 문서를 직접 읽는다.
이 문서는 사용자와의 대화를 요약한 실험 맥락이며, 원본 측정 데이터나 성능 검증 결과를 대체하지 않는다.

## 1. 실험 목적과 사용자 관찰

- 최초 연구 질문: “2D 라이다가 인식하지 못한 장애물을 depth 카메라가 인식했을 때, 어떤 global planner와 local planner 알고리즘의 회피 성능이 좋은가?”
- 현재 구현·비교의 중심은 **local planner DWB / MPPI / RPP 교체**이다. Global planner까지 바뀌었다고 가정하지 말고 세션 파라미터를 확인한다.
- 낮은 약 3cm 장애물도 검출하도록 요청했다. 실제 바닥에는 약간의 굴곡이 있다고 사용자가 확인했다.
- 사용자는 **로봇을 일자 통로 중앙에 두고 직선 목표를 지정했는데도 주행이 끊긴다**고 보고했다. 따라서 급회전만으로 끊김을 설명하면 안 된다.
- 사용자는 inflation이 과도해 보인다고 보고했고, 최종적으로 Global·Local 반경을 모두 0.45m로 지정했다.
- 현재 scenario의 `13cm`, `4EA`, `route13` 등은 사용자가 붙인 식별자다. 이름만으로 실측 높이·물체 수·경로 동일성을 확정하지 않는다. 이전에 논의한 3cm 목표와 실제 각 케이스를 혼동하지 않는다.
- 아직 어느 알고리즘이 가장 우수한지 확정한 결론은 없다. 성공 상태만으로 충돌 없음이나 원활한 주행을 단정하지 않는다.

## 2. 로봇·센서·환경

- ROS 2 Humble, 작업공간 `/home/robotdevelop/tetra_ws`, 소스 `/home/robotdevelop/tetra_ws/src/TETRA_ROS2_M`.
- 로봇: TETRA DS4-M. 사용자 호칭 D435; 실제 USB 열거에서는 D435i로 확인되었다.
- 카메라 브라켓: `/home/robotdevelop/Documents/카카오톡 받은 파일/cambrk_assy_45.STL`.
  사용자가 같은 경로의 최신 모델로 교체했다. 상판 직접 체결, 전방 아래 45도, 로봇 좌우 중앙 배치, 앞 모서리 기준 볼트 위치 75mm라는 설명을 반영했다.
- 마지막 모델 작업에서 기록된 TF: base_link→camera1_link xyz 약 `(0.1561724657, 0.0175, 0.3264785343)`m, pitch 45도; base_footprint→base_link z=0.1m. 실제 분석에서는 bag의 `/tf_static`과 해당 시점 모델을 우선한다.
- 기본 센서 토픽: `/scan`, `/odom`, `/camera1/depth/color/points`.
- 바닥 평면 추정 필터 출력: `/camera1/depth/obstacle_points`, `/camera1/depth/clearing_points`, `/camera1/depth/ground_plane`.
- 깊이 점군을 추정 바닥 기준으로 분리하며 최소 높이 0.025m, 최대 높이 0.60m를 사용한다. 0.025m는 약 3cm 장애물의 검출 여유를 위한 설정이지 검출률 보장이 아니다.
- local/global costmap에 lidar와 별도 depth voxel layer를 사용한다. Depth 장애물이 저장 지도 PGM에 영구 기록되는 것은 아니다.
- 실측 바닥이 TF상 전방 1m에서 약 1.4cm 낮게 보인 이력이 있다. 바닥 굴곡 때문에 이를 카메라 각도 오차로 단정하여 TF를 재보정하지 않았다.

## 3. 지도와 실행 방식

- 사용자가 지정한 원본 지도: `/home/robotdevelop/tetra_ws/src/TETRA_ROS2_M/maps/my_map.pgm` 및 `my_map.yaml`.
- Nav2 패키지의 `tetra_navigation2/maps/`에 같은 지도 쌍을 복사·설치했고 기본 `map_name`을 `my_map.yaml`로 변경했다.
- YAML: resolution=0.05m/cell, origin=[-7.68,-10.8,0], trinary, negate=0, occupied_thresh=0.65, free_thresh=0.25. PGM 크기=1529×511.
- 이름은 `tetra_slam_navigation.launch.py`지만 **현재 기본 slam:=false**다. map_server + AMCL + Nav2 + depth 필터 + RViz를 실행한다.
- `slam:=true`를 명시할 때만 Cartographer로 새로 맵핑한다. 초기에는 이 런치가 Cartographer를 기본 실행했으므로 옛 대화의 명령을 그대로 해석하지 않는다.
- bringup은 별도 실행. 저장 지도 모드에서는 RViz **2D Pose Estimate**로 실제 초기 위치·방향을 지정하고 scan/odom TF가 있어야 map→odom이 생성된다. 임의의 정적 map→odom을 추가해 오류를 숨기면 안 된다.
- 지도 선택: `map_name:=my_map.yaml`, 다른 절대 경로는 `map:=/path/map.yaml`.

```bash
source ~/tetra_ws/install/setup.bash
ros2 launch tetra_bringup tetra_bringup.launch.py use_rviz:=false
# 별도 터미널: 초기 위치 지정 후 목표를 보낸다.
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py \
  local_planner:=mppi record_experiment:=true \
  experiment_name:=depth_avoidance scenario:=straight_corridor_tuned01
```

## 4. 대화 중 확인한 오류와 튜닝 이력

1. 모터 정지와 RViz queue full:
   - 커널의 PL2303 `/dev/ttyUSB0` USB 수신 중단(-32), 모터 드라이버 ASCII polling 실패·종료, 이후 odom TF 중단과 RViz 큐 초과의 순서를 확인했다.
   - 모터와 D435가 같은 USB 2.0 허브에 있었다. 사용자가 카메라를 별도 포트로 옮겼으며 허브 분리는 확인했지만 카메라 연결 속도는 당시 여전히 480Mbps였다.
   - 드라이버에 포트 중복 소유 방지, EINTR 읽기 재처리, 세부 통신 오류 로그를 추가했다. 통신 단절 시 정지 동작은 유지했다.
   - 포트 변경 후 구동 명령 없이 65초간 1,364회 odometry/상태 조회에 성공했다. USB 제어 요청 오류 일부가 남아 있었으므로 장시간 주행 안정성 검증으로 확대 해석하지 않는다.
2. RViz Global Status/global costmap:
   - AMCL 초기 위치 미지정 경고 및 map TF 부재를 확인했다. 지도 파일 로딩 실패와는 별개였다.
   - 합성 입력으로 초기 위치 지정 후 map→odom→base_footprint 생성은 검증했다. 실제 초기 위치 정확도를 검증한 것은 아니다.
   - 별도로 RViz GLSL sampler 오류와 비정상 종료 기록도 있었다. 이 그래픽 오류의 해결 여부는 확인하지 않았다.
3. 직선 통로에서 주행 끊김:
   - 원래 global/local inflation=1.0m, cost_scaling_factor=2.0.
   - 로그에서 depth 관측이 4초 이상 오래됨, 20Hz 제어 주기 초과, `Failed to make progress`를 확인했다.
   - 12초간 별도 구독 관측에서 원본 depth 점군 12개(최대 간격 약 2.07초), 처리된 장애물/clearing 점군 0개를 받았다. 이 짧은 관측만으로 항상 발행되지 않는다고 확정할 수 없으며 QoS·전송·처리 상태를 함께 확인해야 한다.
   - 필터 로그에 RELIABILITY QoS 불일치 구독 경고도 있었다. 모든 costmap 구독이 불일치했다고 단정하지 않는다.
   - 1차 튜닝: inflation 1.0→0.65m, 비용 감쇠 계수 2→4; 아래 속도·부하 관련 설정 변경.
   - 이후 사용자 지시로 inflation **0.65→0.45m**. 현재 데이터에 두 설정의 세션이 함께 있다.
   - 변경은 파일에 저장되어 **각 런치 재시작 시 적용**된다. 대화 시점의 최신 파일 값이 모든 과거 세션 값은 아니다.

## 5. 문서 작성 시점의 설정 기준

| 항목 | 현재 파일 값 / 주의 |
|---|---|
| Global·Local inflation_radius | 0.45m |
| 두 inflation cost_scaling_factor | 4.0 |
| footprint | [[0.240,0.260],[-0.490,0.260],[-0.490,-0.260],[0.240,-0.260]]m |
| 실제 출력 최고 속도 | 선형 0.30m/s, 각속도 1.0rad/s |
| DWB | max_vel_x/max_speed_xy=0.30, max_vel_theta=1.0; 선형 가감속 ±0.5, 각가감속 ±1.5; trans_stopped_velocity=0.03; debug trajectory=false |
| MPPI | batch_size=600(기존1000), time_steps=34, model_dt=0.05, 제어주기20Hz, vx_max=0.30, wz_max=1.0 |
| RPP | desired_linear_vel=0.30, rotate_to_heading_angular_vel=1.0, max_angular_accel=1.5, inflation_cost_scaling_factor=4.0 |
| 카메라 런치 요청 profile | depth/color 각각 640x480x15(기존30fps). 실제 적용 프로파일·실측 발행률은 따로 확인 |
| depth clearing 상한 | 8,000점(기존32,000); 장애물 marking 점은 이 상한으로 줄이지 않음 |
| depth 신선도 | costmap expected_update_rate=0.5초 유지 |
| collision monitor | 정지 polygon과 slowdown polygon 유지. inflation 변경이 이 영역까지 줄인 것은 아님 |
| 정지 polygon | [0.32,0.32, 0.32,-0.32, -0.57,-0.32, -0.57,0.32] |
| 감속 polygon | [1.3,0.37, 1.3,-0.37, -0.65,-0.37, -0.65,0.37], slowdown_ratio=0.4 |

소프트웨어 검증은 통과했으나 튜닝이 실제 직선 주행 끊김을 해소했다는 검증 결과는 아직 대화에 없다.
원래 설정 백업: `/home/robotdevelop/tetra_tuning_backups/20261205_115525/`.
실제 적용값은 session/run의 파라미터 스냅샷을 우선하고 현재 YAML은 참고만 한다.

## 6. 데이터 수집 규칙과 파일 구조

- `record_experiment:=true`에서 기록. 기본 저장 루트 `~/tetra_experiments`, 실험 시리즈는 `experiment_name`, 케이스 ID는 `scenario`.
- `local_planner:=dwb|mppi|rpp|custom`. Custom은 사용자 params의 제어기 그대로 사용.
- 기록기는 목표·속도 명령을 보내지 않는 관측 노드다.
- NavigateToPose 목표 UUID 하나가 실험 1회. NavigateThroughPoses는 경유점 전체가 1회.
- 시계열 기본10Hz; 이동 거리 등은 수신 odometry 전체로 적분. bag 기본=true, raw depth 추가 기록 기본=false, RGB는 기본 기록 대상이 아니다.
- bag은 파일당512MiB 분할이며 전체 용량 제한은 아니다. 공간 부족/중도 종료 여부를 이벤트와 bag metadata에서 확인한다.
- scenario는 폴더명이 아니라 메타데이터 필드다. 반복 횟수는 goal UUID로 구분된다.

```text
<실험명>/<UTC시각_고유ID_알고리즘>/
  session.json                    # 시작 옵션, 설정 해시, 코드 상태
  launch_parameters.yaml          # 선택한 알고리즘의 시작 YAML
  parameter_snapshots.json        # 실행 노드에서 조회한 파라미터
  events.jsonl                    # 파라미터 변경, bag 상태 등
  summary.csv                     # 세션 내 종료 주행 요약
  rosbag2/                        # metadata.yaml 및 db3 등
  rosbag_record.log
  run_001_<UUID>/
    metadata.json                 # 지도/설정/부분 시작 여부
    timeseries.csv                # 시간별 값, SI 단위, UTF-8 BOM
    summary.json / summary.csv    # 목표 종료 결과
    parameters_at_finish.json
    events.jsonl
    annotations.json             # 사람이 입력한 충돌·제외 판정(있을 때)
    annotation_history.jsonl
```

폴더명 및 JSON의 UTC와 PC 로컬 시각(America/New_York)을 혼동하지 않는다.
ROS 시각과 wall time, use_sim_time도 확인한다. data_kind=real은 logger 옵션/시계 설정의 분류이며 실험 설계의 타당성을 인증하는 필드는 아니다.
`closed_utc` 누락만으로 run을 실패로 처리하지 않는다. 기록 중/프로세스 강제 종료 가능성이 있으므로 개별 summary와 bag 종료 상태를 확인한다.

## 7. 지표 해석과 집계 제한

- 성공률: 비교 가능한 완료 실험 중 succeeded / (succeeded+aborted+canceled). interrupted, incomplete, 부분 시작·목표 중첩·주행 중 파라미터 변경 등 품질 사유를 점검한다.
- 이동 거리: odom의 연속 XY 변위 누적. 외부 측위로 검증한 실제 궤적 거리가 아니다. 0.5초 초과 odom 간격과 비현실적 점프를 제외하며 coverage/jump 카운트를 함께 본다.
- 완료 시간: 목표 수락 stamp부터 종료 상태 수신까지. 통신 지연 포함; 제어기 계산 시간이 아니다.
- 경로 길이 비: 실제 odom 거리 / 처음 수신한 global plan 길이. 엄밀한 최단경로 기반 SPL로 표기하지 않는다.
- 최소 여유 거리: 센서 관측 XY에서 footprint 경계까지. lidar/depth/costmap 각각 기록. 미관측 영역의 물리적 최단거리나 충돌 여부를 보장하지 않는다.
- costmap 여유는 lethal 셀만 계산하고 inflation/unknown을 실제 장애물로 세지 않는다. 따라서 inflation 반경과 clearance를 같은 값으로 해석하지 않는다.
- 가속도/jerk: 3Hz 저역통과 odometry 속도의 차분 추정치. IMU 직접 측정 아님.
- 정지: |v|<0.02m/s, |w|<0.05rad/s. 누적 정지 시간과 1초 이상 정지 횟수를 구분한다.
- 회전 방향 전환은 진동 참고 지표. 정상 선회도 포함한다.
- 경로 오차는 최신 global plan 선분까지 거리. plan 메시지 수는 실제 재계획 경로 변경 횟수와 다르다.
- final_distance_remaining은 마지막 Nav2 feedback이며 실제 목표 도착 위치 오차가 아니다.
- 명령 수신 간격은 wall clock 기반이며 순수 알고리즘 계산 지연이 아니다.
- 프로세스 CPU는 코어 하나=100%. composition=true면 컨테이너 전체 부하이며 false의 controller_server 단독 부하와 섞지 않는다. 기록기·bag·RViz의 부하도 조건에 영향을 준다.
- 센서/odom 결측을 0으로 채우지 않는다. depth_fresh_ratio, depth_age_mean_s, odom_coverage_ratio, odom_jumps를 반드시 함께 보고한다.
- **실제 충돌은 사람이 영상/관찰로 판정**한다. bumper_active_mask 기본0으로 자동 충돌 집계가 비활성이다. 3cm 물체는 범퍼 미검출 가능. physical_collision_count 빈칸은 미검토이며 0이 아니다.
- 장애물 출현→회피 반응 시간, 검출 precision/recall, 실제 목표 오차는 기준 신호·정답·외부 측위 없이는 임의 계산하지 않는다.

현재 export는 성공 시간/경로 평균을 성공 실험 대상으로 산출한다. 경로는 odom coverage≥0.9, jump 없음 조건을 추가한다.
Depth 최소 여유 평균은 비교 가능한 완료 실험 중 depth coverage≥0.9 조건으로 산출한다(성공만 대상으로 하는 지표와 분모가 다름).
충돌률은 사람이 검토한 비교 가능 완료 실험만 분모에 들어간다. 모든 평균에 유효 표본 수를 함께 제시한다.

## 8. 비교 시 반드시 확인할 사항

1. session/run의 실제 설정, 지도 해시, 시작/종료 파라미터, 제외 사유를 먼저 읽는다. 설치된 현재 값으로 과거 실험을 덮어 해석하지 않는다.
2. 같은 지도·시나리오·장애물 배치·출발점/방향·목표·속도·센서/기록 옵션에서만 알고리즘을 비교한다. 0.65m와 0.45m inflation 데이터를 합쳐 알고리즘 우열을 결론 내리지 않는다.
3. 현재 여러 scenario에는 알고리즘 이름도 들어 있다. 예: box4EA_mppi_route13_2와 box4EA_dwb_route13_2. 실제 동일 배치라고 사용자 확인/증거 없이 문자열만 지워 자동 병합하지 않는다. 표준화가 필요하면 별도 매핑과 근거를 남기고 원본 이름은 보존한다.
4. 현재 exporter는 scenario, map_sha256, common_config_sha256, data_kind, CPU scope, bag/raw 옵션, 표본 주기, 시계 설정으로 조건을 나눈다. 전체 config 해시와 알고리즘도 그룹에 포함된다. 지도/설정 정보가 없으면 세션 간 합치지 않는다.
5. 설정 해시는 시작 YAML 중심이며 모든 외부 환경 차이를 보장하지 않는다. 카메라 실제 프로파일·USB·주행 중 변경은 스냅샷과 bag로 추가 확인한다.
6. 먼저 성공/실패·충돌·센서 신선도·정지/복구를 보고, 다음으로 시간·거리·부드러움·CPU를 비교한다. 성공한 run만 골라 전체 성공률을 주장하지 않는다.
7. 소수 표본의 평균만으로 우열을 확정하지 않는다. 조건별 표본 수·분산·제외 수를 표시한다. 초기 조건당 약10회 제안은 검정력 보장이 아니었다.
8. 원본 CSV/JSON/bag를 수정·삭제하지 않는다. 파생 보고서는 별도 reports에 저장한다. 과거 검증 데이터 삭제 요청은 아래 당시 데이터에 대해 완료된 요청이며 이후 수집 데이터의 삭제 허가가 아니다.
9. 데이터 분석 목적으로 실제 로봇에 목표·속도·모터 명령을 보내지 않는다. bag 재생이 필요하면 실제 로봇과 분리된 ROS_DOMAIN_ID에서 수행한다.

## 9. 보고서 및 수동 판정 명령

```bash
source ~/tetra_ws/install/setup.bash
ros2 run tetra_navigation2 experiment_report export \
  --input ~/tetra_experiments/depth_avoidance --xlsx

# 실제 영상/관찰로 확인한 값만 입력. 아래 경로는 대상 run으로 교체한다.
ros2 run tetra_navigation2 experiment_report label \
  /absolute/path/run_001_UUID --collisions 0 --notes '영상 확인: 접촉 없음'
ros2 run tetra_navigation2 experiment_report label \
  /absolute/path/run_001_UUID --exclude '실험 중 외부인이 경로에 진입'
```

`reports/<UTC시각>/`에 runs.csv, comparison.csv, report.json, comparison.xlsx 생성.
XLSX는 현재 PC의 artifact-tool 런타임에 의존한다. 다른 PC에서 없으면 --xlsx를 빼서 CSV/JSON을 생성한다.
annotations는 측정 summary와 분리된다. Excel을 편집해도 원본 판정이 바뀌지 않는다.

## 10. 데이터 정리 이력과 분석 시점 목록

사용자는 코드 확인용 데이터가 쓸모없으므로 모두 정리하라고 요청했다.
그 당시 `~/tetra_experiments`, `~/tetra_experiments_validation`, 합성 Excel 예제 출력 폴더,
`/tmp/tetra_native_metrics_logs`의 총158개 파일 약383MiB를 삭제했고 실험 루트를 빈 상태로 다시 만들었다.
코드·지도·튜닝 파라미터 백업은 보존했다. **아래 목록은 그 이후 새로 수집된 데이터**이다.
아래는 문서 작성 시점 스냅샷일 뿐이며 새 실험은 재검색한다. 성공 수는 action outcome 표기이며 충돌 판정을 뜻하지 않는다.

목록 확인 시각: `2026-12-05T17:51:04+00:00` (UTC).

| 세션 | scenario | local inflation(m) | run outcome 수 | session 종료 표식 |
|---|---|---:|---|---|
| 20261205T170143_21f14a4b_mppi | box13cm_route01 | 0.65 | 목표 기록 없음 | 있음 |
| 20261205T170224_82ef0a1e_mppi | box13cm_route01 | 0.65 | 목표 기록 없음 | 있음 |
| 20261205T170318_cb574801_mppi | box13cm_route01 | 0.65 | succeeded: 1 | 없음: 추가 확인 |
| 20261205T170700_b92a8cc4_mppi | box13cm_route11 | 0.65 | succeeded: 1 | 없음: 추가 확인 |
| 20261205T171023_e79e9371_rpp | box13cm_RPP_route12 | 0.65 | succeeded: 1 | 있음 |
| 20261205T171427_899d8303_dwb | box13cm_dwb_route13 | 0.65 | 목표 기록 없음 | 있음 |
| 20261205T171515_4650aeb5_dwb | box13cm_dwb_route13 | 0.65 | 목표 기록 없음 | 있음 |
| 20261205T171551_ea6d6e38_dwb | box13cm_dwb_route13 | 0.65 | succeeded: 2 | 있음 |
| 20261205T171845_396aaaf8_dwb | box13cm_dwb_route13 | 0.65 | succeeded: 1 | 없음: 추가 확인 |
| 20261205T172052_f8f8dd33_mppi | box13cm_mppi_route13 | 0.65 | succeeded: 1 | 있음 |
| 20261205T172539_e336999b_mppi | box4EA_mppi_route13 | 0.65 | 목표 기록 없음 | 없음: 추가 확인 |
| 20261205T172600_0650f2d8_mppi | box4EA_mppi_route13 | 0.65 | interrupted: 1, succeeded: 1 | 없음: 추가 확인 |
| 20261205T173333_46578814_mppi | box4EA_mppi_route13_2 | 0.45 | interrupted: 1 | 없음: 추가 확인 |
| 20261205T173734_6c5012d5_dwb | box4EA_dwb_route13_2 | 0.45 | succeeded: 1 | 있음 |
| 20261205T174212_805fc5b7_rpp | box4EA_rpp_route13_2 | 0.45 | succeeded: 1 | 있음 |

총 15개 세션, run outcome 합계: interrupted=2, succeeded=10. 이 숫자는 품질 필터를 적용한 비교 표본 수가 아니다.

## 11. 구현 확인 위치

- 상세 지표 정의/실행법: `/home/robotdevelop/tetra_ws/src/TETRA_ROS2_M/tetra_navigation2/EXPERIMENTS.md`
- 전체 실행 안내: 같은 패키지 `README.md`
- 공통 설정: `tetra_navigation2/params/navigation.yaml`
- 알고리즘 설정: `tetra_navigation2/params/controllers/{mppi,rpp}.yaml`; DWB는 공통 YAML 내부.
- 자동 수집/수학/집계 구현: `tetra_navigation2/tetra_navigation2/{experiment_logger,experiment_metrics,experiment_report}.py`
- 바닥 분리: `tetra_navigation2/src/depth_obstacle_filter.cpp`
- 카메라 프로파일 인자: `tetra_bringup/launch/tetra_bringup.launch.py`

분석 결과에는 사용한 세션/UUID, 조건 매핑, 필터·제외 기준, 유효 표본 수, 미검토 충돌 수,
센서 결측, 설정 차이, 재현 명령을 남긴다. 대화에서 제시된 가설과 실제 데이터로 확인한 사실을 분리한다.
