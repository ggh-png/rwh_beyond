# 빠른 시작

명령은 ROS 컨테이너 안에서 실행합니다. 이 문서의 작업 환경은
`moma_mj_lab_1.1.2_hostcan`, workspace는 `/root/ros2_ws`이며 장비에 맞게 경로를 조정합니다.
GPU 모델 서버와 필요한 네트워크 연결을 먼저 준비합니다.
서버 접속·컨테이너 시작·모델 health는 [외부 GPU 추론 서버 운영](inference-server-operation.md)을 따릅니다.

## 1. 환경과 Runner 시작

자동 시작되는 로봇 스냅샷은 [컨테이너 시작과 Runner 활성화](docker-containers.md#start-robot-snapshot)에서
기존 `/ros_runner`를 활성화합니다. 작업용 컨테이너처럼 Runner를 직접 시작해야 하는 환경에서는 아래를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch ros_runner runner.launch.py
```

외부 서버와 통신하는 방식은 `ros_runner/config/runners.yaml`에서 확인합니다.
직접 연결의 주소·포트는 `inference_connection`에서 관리합니다.
[런타임 설정](piper-runtime.md) · [SSH·공유 폴더 파일 추론](file-inference-exchange.md)

## 2. 실행 모드 선택

별도 터미널에서 ROS 환경을 source한 뒤 아래 중 하나를 호출합니다.

```bash
# 심: piper_sim 의존 실행 + ROS bridge + BT + RViz
ros2 service call /ros_runner/activate_bt_demo_sim std_srvs/srv/Empty '{}'
```

```bash
# 실물: piper_moveit 의존 실행 + ROS bridge + BT
ros2 service call /ros_runner/activate_bt_demo std_srvs/srv/Empty '{}'
```

활성화는 실행 환경을 시작하며 집기 Action 목표를 자동으로 보내지 않습니다.
실물 `bt_demo`는 기본적으로 시작 10초 후 `/exit_teach_mode`를 한 번 호출하며,
이 전환에는 팔 home 이동·모터 활성화가 포함될 수 있습니다.
전환 완료와 arm 상태를 확인한 뒤 집기 목표를 보냅니다.
실물에서는 CAN·모터·제어 모드를 [실물 제어 안내](piper-hardware-moveit.md)에 따라 준비합니다.

## 3. 준비 확인

```bash
ros2 service call /sam3/health std_srvs/srv/Trigger '{}'
ros2 service call /graspgenx/health std_srvs/srv/Trigger '{}'
ros2 action info /run_demo
ros2 topic hz /camera/color/image_raw
```

RGB·정렬 Depth·CameraInfo와 촬영 시각 TF가 필요합니다.
같은 로봇에 대한 MoveIt, 센서, BT navigator를 중복 실행하지 않습니다.

## 4. 대상 지정과 실행

기본 집기에는 저장된 `front`가 필요하며, 재시도에는 `left`·`right`도 필요합니다.
기본 자세가 아직 없다면 [관절 자세 저장](width-aware-bt.md#multiview)을 먼저 진행하세요.

```bash
ros2 action send_goal /run_demo rwh_beyond_msgs/action/RunDemo \
  '{target_text: "yellow block"}' --feedback
```

`target_text`를 생략하면 공통 YAML의 기본 대상을 사용합니다.
`behavior_tree`를 생략하면 심·실물 모두 `demo_multiview.xml`을 실행합니다.
목표는 준비·home·관측 이동부터 시작합니다.

기본 트리는 저장된 `front` 관절 자세에서 먼저 집기를 시도합니다.
실패하면 저장된 `left`·`right` 자세에서 촬영한 점군을 융합합니다.

## 5. 결과와 다음 실행

Action result의 `error_code=0`은 시퀀스 완료를 뜻합니다. 실제 물체 잡힘은 판정하지 않습니다.
실패 시 `error_domain`, `error_code`, `failed_stage`, `failed_node`, `error_source`, `error_msg`를 확인합니다.
기본 집기 트리의 다음 pick은 남은 대상을 **현재 위치에서 개방·해제**합니다.
지정 위치에 놓으려면 먼저 아래 배치 요청을 보냅니다.

```bash
ros2 action send_goal /run_demo rwh_beyond_msgs/action/RunDemo \
  '{mode: 2}' --feedback
```

기본 `place.xml`은 home → 저장된 `place` 관절 자세 → 0.10m 개방·해제 → 저장된 `front` → home 순서입니다.
배치 요청 전에 `place`와 `front` 자세를 등록합니다. [배치 트리](bt-flows.md#place-tree)

Action 취소는 [Action 인터페이스](bt-operation.md)를 참고하세요. ROS 프로세스 종료는 별도입니다.

```bash
ros2 service call /ros_runner/deactivate_bt_demo_sim std_srvs/srv/Empty '{}'
# 실물 BT를 사용했다면:
ros2 service call /ros_runner/deactivate_bt_demo std_srvs/srv/Empty '{}'
```

BT 종료가 MoveIt 등 의존 runner 전체의 종료를 뜻하지는 않습니다. 모두 종료하려면
`/ros_runner/deactivate_all`을 사용합니다.

## 직접 launch

MoveIt·controller·센서가 이미 준비된 환경에서 실행합니다.

```bash
ros2 launch rwh_beyond_bringup bt_demo.launch.py mode:=sim
# 실물 MoveIt이 이미 D405를 실행 중인 경우
ros2 launch rwh_beyond_bringup bt_demo.launch.py mode:=real start_sensors:=false rviz:=false
```

[공통 BT와 설정](real-bt.md) · [RViz](grasp-visualization.md)
