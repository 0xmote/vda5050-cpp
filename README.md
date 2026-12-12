# vda5050-cpp

VDA 5050 **3.0.1**을 로봇 쪽에서 쓰기 위한 C++17 라이브러리다. ROS 없이 동작하고, 공식 JSON 스키마로 검증한 메시지 타입과 로봇용 클래스 `vda5050::Vehicle`을 담았다.

- 메시지 8종(order, instantActions, responses, zoneSet, connection, state, visualization, factsheet)을 직렬화·역직렬화한다.
- `Vehicle`은 MQTT 토픽, 연결 상태(LWT), order 수락·갱신·거절, instantActions, 액션 상태 전이, 구역(zoneSet)과 요청(responses), state·visualization·factsheet 발행을 맡는다.
- 로봇 코드는 인터페이스 세 가지만 구현하면 된다: 주행(`NavigationDriver`), 상태(`StatusProvider`), 액션 핸들러(`ActionDefinition`).
- 라이선스: Apache-2.0 (`LICENSE`, `NOTICE`).

## 빠른 시작

필요한 것: CMake 3.24 이상, C++17 컴파일러, OpenSSL 개발 파일(TLS를 끄면 필요 없음). nlohmann/json, Paho MQTT C/C++, GoogleTest는 CMake가 소스로 받아 빌드한다(버전과 SHA-256 고정, `cmake/Dependencies.cmake`).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
# 브로커가 localhost:1883에 있다고 가정
./build/sim_robot tcp://localhost:1883 sim001
```

다른 터미널에서 order를 보낸다.

```bash
mosquitto_sub -t 'vda5050/v3/ExampleCo/sim001/#' -v &
mosquitto_pub -t vda5050/v3/ExampleCo/sim001/order -m '{
 "headerId":0,"timestamp":"2026-12-12T10:00:00.000Z","version":"3.0.1",
 "manufacturer":"ExampleCo","serialNumber":"sim001",
 "orderId":"o1","orderUpdateId":0,
 "nodes":[{"nodeId":"n0","sequenceId":0,"released":true,"nodePosition":{"x":0,"y":0,"mapId":"map1"},"actions":[]},
          {"nodeId":"n1","sequenceId":2,"released":true,"nodePosition":{"x":3,"y":0,"mapId":"map1"},
           "actions":[{"actionType":"pick","actionId":"a1","blockingType":"HARD"}]}],
 "edges":[{"edgeId":"e1","sequenceId":1,"released":true,"actions":[]}]}'
```

CMake 옵션:

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `VDA5050_BUILD_MQTT` | ON | Paho 기반 `vda5050::mqtt` 타깃 |
| `VDA5050_MQTT_WITH_SSL` | ON | Paho를 OpenSSL과 함께 빌드 |
| `VDA5050_BUILD_EXAMPLES` | ON | `sim_robot` |
| `VDA5050_BUILD_TESTS` | ON | 단위·스키마·통합 테스트 |

다른 CMake 프로젝트에서는 `add_subdirectory(vda5050-cpp)` 뒤 `vda5050::core`(메시지와 `Vehicle`, MQTT 없음)와 `vda5050::mqtt`(Paho 전송)를 링크한다.

## 로봇 코드에서 쓰는 방법

```cpp
class MyRobot : public vda5050::NavigationDriver, public vda5050::StatusProvider {
  void navigate(const vda5050::NavigationGoal& g) override;  // g.edge를 따라 g.endNode까지
  void pause() override;  void resume() override;  void cancel() override;
  vda5050::RobotStatus status() override;                    // 위치, 배터리, 안전 상태 ...
};

vda5050::Vehicle v(cfg, transport, robot, robot);
v.register_action(pick_definition);   // actionType별 핸들러
v.start();
// 로봇이 노드에 도착하면
v.node_reached(goal.endNode.sequenceId);
// 액션 핸들러는 받은 ActionReporter로 상태를 알린다
reporter.running();  reporter.finished("result");  reporter.failed("reason");
```

`examples/sim_robot.cpp`(98줄)가 전체 예다. 직선으로 1 m/s로 움직이는 가상 로봇에 pick/drop 액션(1초 뒤 FINISHED)을 붙였다.

## 클래스 구조

```
vda5050::Vehicle  (공개 API, 스레드 안전: 모든 호출은 내부 큐에 넣기만 함)
 └─ detail::VehicleCore  (작업 스레드 1개가 모든 상태를 소유)
     ├─ order 처리        src/vehicle_order.cpp   검증·수락·갱신·거절, 노드/엣지 진행
     ├─ 액션 처리         src/vehicle_actions.cpp blocking type 큐, 기본 instant action, pause/cancel
     ├─ 구역·요청         src/vehicle_zones.cpp   zoneSet 저장, zone/edge 요청, responses, lease
     └─ 발행              src/vehicle.cpp         state(주기+이벤트), visualization, factsheet, connection

로봇이 구현하는 것                 라이브러리가 부르는 시점
 NavigationDriver                  navigate / pause / resume / cancel
                                   is_start_node_reachable, can_reach_all_nodes, can_reach_orientation (선택)
 StatusProvider::status()          statusPollInterval마다(기본 200 ms) 위치·배터리·안전·모드 읽기
 ActionDefinition                  on_start(필수) / on_pause / on_resume / on_cancel / validate

전송 계층
 MqttTransport (추상)  ─ PahoTransport (vda5050::mqtt, TLS·사용자/비밀번호·자동 재연결)
                       ─ 테스트용 FakeTransport

메시지                messages.hpp (스키마와 1:1 구조체), json.hpp (to_json/from_json, parse<T>)
```

- **스레드 모델**: `Threading::Internal`(기본)은 `start()`에서 작업 스레드를 띄운다. `Threading::External`은 스레드를 만들지 않고 호출 쪽이 `spin_some()`을 부른다(ROS 2 실행기나 결정적 테스트용).
- 로봇 콜백(`navigate`, `on_start` 등)은 작업 스레드에서 불린다. 오래 걸리는 일은 콜백 안에서 하지 말고 로봇 쪽 스레드로 넘긴다. 콜백 안에서 `Vehicle` 메서드를 불러도 교착되지 않는다(큐에 넣기만 함).
- **주행 단위**: `navigate`는 한 번에 엣지 하나(시작 노드 → 끝 노드)를 준다. `lookahead`에는 다음에 갈 released 노드·엣지가 들어 있고, 멈춰야 하는 SOFT/HARD 액션 앞에서 끊긴다. 로봇은 끝 노드에 닿으면 `node_reached(sequenceId)`를 부른다.
- **state 발행**: `stateInterval`(기본 10 s, 스펙 상한 30 s)마다, 그리고 order 수락, 노드 도착, 액션 상태 변화, 오류 변화, 운전 모드·주행·충전·안전·적재 변화가 있을 때 바로 낸다. `minimumStateInterval`로 이벤트 발행 간격을 묶을 수 있다.

## 지원 범위 (3.0.1 기준)

| 항목 | 내용 |
|---|---|
| 토픽 | `interfaceName/v3/manufacturer/serialNumber/{order,instantActions,responses,zoneSet,state,visualization,connection,factsheet}`. connection만 QoS 1·retained, factsheet retained, 나머지 QoS 0 |
| connection | 연결 시 ONLINE, 정상 종료 시 OFFLINE, LWT는 CONNECTION_BROKEN. 선택 기능으로 HIBERNATING |
| order | 새 order, 갱신(stitching 노드 = 마지막 base 노드), horizon 교체, 완료된 order 이어 붙이기, 시작 노드 거리 검사(allowedDeviationXY 타원, theta) |
| order 거절 오류 | VALIDATION_FAILURE, UNSUPPORTED_PARAMETER, INVALID_ORDER_ACTION, OUTDATED_ORDER_UPDATE, SAME_ORDER_UPDATE_ID, ORDER_UPDATE_FOLLOWING_CANCEL, OTHER_ORDER_ACTIVE, START_NODE_OUT_OF_RANGE, NO_ROUTE_TO_TARGET, MOBILE_ROBOT_NOT_AVAILABLE, UNKNOWN_MAP_ID, ORIENTATION_UNREACHABLE. 주행 중 NODE_UNREACHABLE |
| instant action | cancelOrder, startPause, stopPause, stateRequest, factsheetRequest, clearInstantActions, trigger, retry, skipRetry. 구역을 지원하면 enableZoneSet, deleteZoneSet, clearZoneActions. 선택으로 startHibernation, stopHibernation. order·zone 액션으로 waitForTrigger |
| 액션 상태 | WAITING → INITIALIZING → RUNNING ⇄ PAUSED → FINISHED / FAILED, retriable이면 FAILED 대신 RETRIABLE |
| blocking type | NONE(병렬, 주행 허용), SOFT(병렬, 주행 멈춤), SINGLE(단독, 주행 허용), HARD(단독, 주행 멈춤) |
| 구역 | zoneSet 저장(DISABLED로 시작), DUPLICATE_ZONE_SET, ACCESS·REPLANNING 요청, 엣지 CORRIDOR 요청, GRANTED/QUEUED/REJECTED/REVOKED, lease 만료, 해제 잃음 오류(ZONE/CORRIDOR_RELEASE_LOST, *_LOSS_HANDLING), 구역 액션(entry/during/exit) |
| 운전 모드 | MANUAL, SERVICE, TEACH_IN, STARTUP으로 바뀌면 order 정리(MANUAL 외에는 lastNodeId 비움), AUTOMATIC/SEMIAUTOMATIC을 벗어나면 구역 요청 제거 |
| factsheet | 설정 템플릿 + 등록한 액션과 기본 액션 목록, timing, optionalParameters를 채워 연결 때·요청 때 발행 |

## 2.x와 달라진 점 (3.0)

공식 2.1.0과 3.0.1 스키마를 키 단위로 비교하고 3.0.1 문서로 확인했다.

- **새 토픽**: `responses`(마스터 제어 → 로봇, 요청에 대한 허가), `zoneSet`(구역 정의). 토픽 버전은 `v3`.
- **이름 변경**: `agvPosition` → `mobileRobotPosition`(`positionInitialized` → `localized`), `batteryState` → `powerSupply`(`batteryCharge` → `stateOfCharge`, `reach` → `range`), `safetyState.eStop` → `activeEmergencyStop`, `*Description` → `*Descriptor`, 엣지 `maxSpeed` → `maximumSpeed`, corridor `corridorRefPoint` → `corridorReferencePoint`.
- **state 분리·추가**: instant action과 zone action 상태가 `instantActionStates`, `zoneActionStates`로 따로 보고된다. `zoneRequests`, `edgeRequests`, `plannedPath`, `intermediatePath`, `zoneSets`, 오류·정보의 번역(`*Translations`), 액션 결과(`actionResult`)가 생겼다.
- **액션**: `retriable` 필드와 RETRIABLE 상태, `retry`/`skipRetry` 액션. factsheet 액션 정의에 `pauseAllowed`, `cancelAllowed`.
- **order**: `zoneSetId`가 빠졌다(구역은 zoneSet 토픽과 `enableZoneSet`으로). 엣지에서 `startNodeId`, `endNodeId`, `rotationAllowed`가 빠지고 `reachOrientationBeforeEntering`, `maximumMobileRobotHeight`, `minimumLoadHandlingDeviceHeight`가 생겼다. corridor에 `releaseRequired`, `releaseLossBehavior`.
- **연결 상태** HIBERNATING, **운전 모드** INTERVENED 추가.
- **factsheet**: `agvGeometry` → `mobileRobotGeometry`, `agvActions` → `mobileRobotActions`, `maxArrayLens` → `maximumArrayLengths`, `mobileRobotConfiguration` 추가, 물리 파라미터 이름 정리.
- **오류 유형** 이름이 표준화됐다(위 거절 오류 목록).

## 테스트 결과

환경(2026-12-12, 이 저장소에서 실행):

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 24.04 on WSL2 (Linux 6.6.87.2-microsoft-standard-WSL2) |
| 컴파일러 | g++ 13.3.0 |
| CMake | 3.28.3 |
| OpenSSL | 3.0.13 |
| mosquitto | 2.0.18 (테스트가 임시 포트·임시 설정으로 직접 띄움) |
| Python / jsonschema | 3.12.3 / 4.10.3 (Draft202012Validator) |
| nlohmann/json, Paho C, Paho C++, GoogleTest | 3.12.0, 1.3.16, 1.6.0, 1.17.0 |

```
cmake -S . -B build && cmake --build build -j && (cd build && ctest)
100% tests passed, 0 tests failed out of 59
```

- **단위 56개** (`tests/unit`): 직렬화 15개(모든 메시지 왕복, 필수 필드 누락·잘못된 타입·범위·enum, 조건부 필드, 타임스탬프, 토픽), `Vehicle` 41개(LWT·ONLINE·OFFLINE, 구독 QoS, order 수락과 노드 진행, 거절 오류 각각, 갱신·horizon 교체, blocking type별 실행 순서, 엣지 액션, RETRIABLE·retry·skipRetry, waitForTrigger, pause/resume, cancelOrder(취소 불가 액션 대기 포함), 운전 모드 정리, 구역·요청·lease, hibernation).
- **스키마 2개** (`tests/schema`): 손으로 만든 전체·최소 샘플과 `Vehicle`이 실제로 발행한 메시지 24개를 공식 3.0.1 스키마로 검증(date-time 형식 포함). 검증기가 잘못된 문서를 거르는지도 먼저 확인한다.
- **통합 1개, 시나리오 6단계** (`tests/integration/run_integration.py`): 임시 mosquitto + `sim_robot` + `mosquitto_pub/sub`.
  1. 시작하면 connection ONLINE, factsheet 발행
  2. order(n0 → n1 pick → n2 drop): lastNodeId가 n0 → n1 → n2로 바뀌고 pick이 WAITING → RUNNING → FINISHED, drop FINISHED
  3. 주행 중 cancelOrder: cancelOrder FINISHED, nodeStates·edgeStates 비움, 대기 액션 FAILED, 노드 사이에서 정지
  4. 취소 뒤 같은 order 갱신 → ORDER_UPDATE_FOLLOWING_CANCEL
  5. SIGTERM → OFFLINE, SIGKILL → 브로커가 LWT CONNECTION_BROKEN 발행
  6. 그동안 받은 메시지 26개 전부 공식 스키마 통과

  스크립트는 자기가 띄운 프로세스만 끈다. 시스템 mosquitto 서비스는 건드리지 않는다.

## 스펙에서 확인하지 못했거나 해석이 필요한 부분

스펙 문서와 스키마에 정해진 답이 없어 이렇게 정했다. 마스터 제어와 맞출 때 확인이 필요하다.

- **새 order인데 orderUpdateId가 0이 아님**, **갱신이 이어지지 않음**(시작 노드가 마지막 base 노드가 아님): 전용 오류 유형이 없어 VALIDATION_FAILURE로 보고한다.
- **zoneSet·responses 메시지 파싱 실패**: 해당 오류 유형이 없어 로그만 남긴다. instantActions 파싱 실패는 참조 없이 INVALID_INSTANT_ACTION.
- **같은 actionId의 instant action이 다시 옴**: 무시한다(중복 전송으로 본다).
- **엣지를 벗어날 때 아직 실행 중인 엣지 액션**: `on_cancel`을 부르고 FINISHED로 둔다. 시작하지 못한 엣지 액션은 FAILED.
- **CRITICAL·FATAL 오류가 하나라도 있으면** 새 주행 명령을 내지 않는다(order는 받는다).
- **optionalParameters 검사 범위**: nodePosition 하위 필드와 엣지 선택 필드만 본다. descriptor 필드와 액션 필드는 검사하지 않는다.
- **startPause/stopPause**: `driver.pause()`/`resume()`이 돌아오면 바로 FINISHED로 둔다(로봇이 실제로 섰는지는 기다리지 않음).
- **INTERVENED 모드**에서 허용되는 instant action 제한은 적용하지 않는다.
- **메모리 부족**: INSUFFICIENT_MEMORY는 감지하지 않는다. instantActionStates·zoneActionStates가 설정 상한(`max*ActionStates`, 기본 200)을 넘으면 INSTANT/ZONE_ACTION_STATES_FULL을 보고한다.

## 한계

- 실제 로봇·실제 마스터 제어와 붙여 본 적은 없다. 검증은 공식 스키마, 위 단위 테스트, 가상 로봇 통합 테스트까지다.
- 구역의 실제 동작(금지 구역 회피, 속도 제한, 방향 제한)은 로봇 쪽 일이다. 라이브러리는 zoneSet 저장·활성화·요청·보고만 한다.
- hibernation은 선택 기능이고 `wakeUpTime` 예약은 구현하지 않았다. `shutdown` 같은 장치 동작은 기본 액션에 없다(필요하면 `register_action`으로 추가).
- TLS 설정(`PahoTransportOptions`)은 있지만 테스트하지 않았다. MQTT 5와 공유 구독은 쓰지 않는다(MQTT 3.1.1).
- 경로 계획은 하지 않는다. `can_reach_all_nodes`, `can_reach_orientation`, `is_start_node_reachable`을 로봇이 구현하지 않으면 기본값(가능, 시작 노드는 거리 검사)을 쓴다.
- Linux(g++)에서만 빌드했다.

## ROS 2 어댑터를 붙이는 방법 (설계만)

라이브러리는 ROS를 모른다. 어댑터 패키지 하나를 따로 두고 다음처럼 잇는다.

1. **스레드**: `VehicleConfig::threading = Threading::External`로 두고, 노드의 타이머(예: 20 ms)에서 `vehicle.spin_some()`을 부른다. 그러면 모든 콜백이 ROS 실행기 스레드에서 돈다.
2. **주행**: `NavigationDriver`를 구현한 클래스가 Nav2 `NavigateThroughPoses`(또는 `FollowPath`) 액션 클라이언트를 갖는다. `navigate(goal)`에서 `goal.endNode.nodePosition`과 `lookahead`로 목표를 보내고, 결과 콜백에서 성공이면 `node_reached`, 실패면 `navigation_failed`, 취소 완료면 `navigation_stopped`를 부른다. `pause/resume`은 속도 0 명령이나 컨트롤러 일시 정지 서비스로.
3. **상태**: `StatusProvider::status()`는 구독해 둔 최신 값을 돌려준다. `/amcl_pose` 또는 tf(map → base_link) → `position`, `/odom` → `velocity`, `sensor_msgs/BatteryState` → `powerSupply`, 비상 정지·안전 필드 토픽 → `safetyState`. 값이 바뀌면 `status_changed()`로 바로 알린다.
4. **액션**: 로봇 액션(리프트, 도킹 등)은 `ActionDefinition::on_start`에서 ROS 액션 클라이언트를 부르고, 피드백·결과 콜백에서 `ActionReporter`로 상태를 알린다. `on_cancel`은 액션 취소 요청으로.
5. **전송**: MQTT는 그대로 `PahoTransport`를 쓴다(ROS 토픽으로 VDA 5050을 흘릴 필요가 없다). 진단용으로 `state_snapshot()`을 ROS 토픽에 다시 내보내면 rviz·rosbag에서 볼 수 있다.

## 저장소 구성

```
include/vda5050/   공개 헤더 (messages, json, enums, topics, timestamp, vehicle, robot_interfaces, transport, paho_transport)
src/               구현
examples/          sim_robot.cpp
schemas/vda5050-3.0.1/  공식 JSON 스키마(수정 없음), LICENSE.txt, SOURCE.md(출처·커밋·해시)
tests/unit/        GoogleTest 단위 테스트
tests/schema/      샘플 생성기 + 공식 스키마 검증 스크립트
tests/integration/ 임시 mosquitto 통합 테스트
cmake/             의존성(FetchContent, 버전·해시 고정)
```

## 라이선스

이 저장소의 코드는 Apache License 2.0이다. `schemas/vda5050-3.0.1/`의 스키마는 VDA의 라이선스(`schemas/vda5050-3.0.1/LICENSE.txt`)를 따른다. 빌드할 때 받는 서드파티 라이브러리는 `NOTICE`에 적었다.
