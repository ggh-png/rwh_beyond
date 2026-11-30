# SSH 파일 추론 설정

로봇 컨테이너와 GPU 서버가 이미지·점군·추론 결과를 파일로 주고받는 설정입니다. 로봇에서 모델 포트에 접근하기 어려운 환경에서도 SSH로 서버에 접속할 수 있으면 사용할 수 있습니다.

!!! note "적용 버전"
    이 페이지는 `v2.0.1` 기준입니다. 저장소의 `moma-mj-lab.repos`으로 관련 패키지를 함께 갱신하고 빌드하세요. 초기 `v2.0.0` 배포본과 `legacy-real-2026-11-26`에서 `mode: 1`은 기존 모델 연결로 집기를 실행합니다.

## 호출 모드

| 모드 | 동작 |
|---|---|
| `0` 또는 생략 | 기존 모델 연결로 집기 |
| `1` | 파일 교환으로 추론하고 집기 |
| `2` | 배치·놓기 |

파일 교환은 SAM 3·GraspGenX의 요청과 결과를 운반합니다. 카메라 촬영, 마스크와 깊이의 결합, 좌우 점군 융합, MoveIt 계획은 로봇에서 진행합니다.

## 1. Runner에서 전송 방식 선택

`ros_runner/config/runners.yaml`에서 `inference_transport` 한 항목을 설정합니다.

```yaml
inference_transport: ssh
```

| 값 | Runner 동작 | 호출 모드 |
|---|---|---|
| `direct` | 기존 모델 연결을 시작할 때 점검합니다. 필요하면 Runner가 기존 SSH 터널을 관리합니다. | `mode: 0` 또는 생략 |
| `ssh` | 직접 모델 연결 점검과 자동 터널을 건너뛰고, 요청·응답 파일을 SSH로 전달합니다. | `mode: 1` |
| `shared` | 직접 연결 점검과 자동 터널을 건너뛰고, 로봇과 서버가 각자의 폴더를 읽고 씁니다. 공유 마운트 또는 별도 전송 도구가 파일을 연결합니다. | `mode: 1` |

`ssh`는 Runner의 기존 `inference_connection`에 지정된 SSH 대상·포트·인증 설정을 사용합니다. 컨테이너에서 SSH 호스트 키를 확인할 수 있어야 합니다. `shared`는 SSH 설정 없이 사용할 수 있습니다. 방식을 바꾼 뒤 사용하는 BT Runner를 다시 활성화합니다. Runner 설정과 집기 호출 모드가 맞지 않으면 액션은 실행 전에 `INVALID_MODE`를 반환합니다.

## 2. 로봇과 서버의 기록 경로

### 호스트에 기록 보관 { #host-records }

[컨테이너 생성 가이드](docker-containers.md#persistent-data)의 기존 데이터 마운트는 호스트의 `~/wsyoon_data`를 컨테이너의 `/root/wsyoon_data`에 연결합니다. 이미 마운트된 컨테이너는 재생성할 필요가 없습니다.

| 위치 | 경로 |
|---|---|
| 호스트에서 직접 확인 | `~/beyond_demo/com_msgs` |
| 호스트의 실제 저장 위치 | `~/wsyoon_data/beyond_demo/com_msgs` |
| 로봇 컨테이너 | `/root/wsyoon_data/beyond_demo/com_msgs` |
| GPU 서버 | `~/beyond_demo/com_msgs` |

호스트에서 바로 확인하는 경로를 처음 만들 때 아래 명령을 실행합니다. 기존 `com_msgs`가 있으면 그 파일이나 디렉터리를 보존합니다.

```bash
mkdir -p "$HOME/wsyoon_data/beyond_demo/com_msgs" "$HOME/beyond_demo"
if [ ! -e "$HOME/beyond_demo/com_msgs" ] && [ ! -L "$HOME/beyond_demo/com_msgs" ]; then
  ln -s "$HOME/wsyoon_data/beyond_demo/com_msgs" "$HOME/beyond_demo/com_msgs"
fi
```

## 3. GPU 서버에서 파일 워커 시작

GPU 서버에서 기존 [SAM 3·GraspGenX 컨테이너](inference-server-operation.md)를 켭니다. 파일 워커는 서버의 로컬 모델 포트를 사용합니다. 워커를 실행하는 Python 환경에 NumPy, Pillow, pyzmq, msgpack, msgpack-numpy가 필요합니다.

BEYOND 저장소 루트에서 아래 명령을 실행합니다. GraspGenX를 `5556`으로 공개한 배포라면 `--grasp-endpoint`를 `tcp://127.0.0.1:5556`으로 지정합니다.

```bash
PYTHONPATH=./rwh_beyond_model_utils python3 -m rwh_beyond_model_utils.file_exchange_worker \
  --stage-bundles \
  --root "$HOME/beyond_demo/com_msgs" \
  --sam-endpoint tcp://127.0.0.1:5567 \
  --grasp-endpoint tcp://127.0.0.1:5566
```

BT 시뮬레이션은 기본으로 워커의 `--stage-bundles` 형식에 맞춰 요청합니다.
기존 파일 형식으로 실행할 경우 워커에서 이 옵션을 빼고 BT 런치에 `file_protocol:=flat`을 지정합니다.
실물 BT는 기본으로 기존 파일 형식을 사용하며, 두 브리지의 `file_protocol` 설정을 `stage_bundle`로 지정하면 stage bundle 워커에 연결할 수 있습니다.

각 브리지는 시작할 때 SSH 연결을 백그라운드에서 열고 이후 추론 요청에 재사용합니다.
GraspGenX 단계의 SSH 연결은 파지 결과 JSON을 전송할 때 압축을 사용합니다.
결과 확인 간격의 기본값은 브리지의 `file_poll_seconds`와 워커의 `--poll-seconds` 모두 0.05초입니다.
`shared`에서는 이 간격에 더해 공유 마운트나 별도 전송 도구에서 파일이 보이기까지의 시간이 걸립니다.

GPU 서버에서는 SSH 전송을 받는 계정과 파일 워커가 동일한 요청 경로를 사용해야 합니다. 초기 배포의 워커는 서버가 재시작되면 다시 실행합니다.

## 4. 호출하고 기록 확인

변경된 `rwh_beyond_msgs`, BT, Navigator와 두 ROS 브리지가 함께 빌드된 환경에서 데모를 실행합니다. 아래 명령은 MuJoCo 시뮬레이션 예시입니다.

```bash
ros2 service call /ros_runner/activate_bt_demo_sim std_srvs/srv/Empty '{}'
ros2 action send_goal /run_demo rwh_beyond_msgs/action/RunDemo \
  '{mode: 1, target_text: "Coca-Cola can"}' --feedback
```

파일 모드의 액션 요청이 승인되면 로봇이 동작 트리를 실행하기 전에 요청 폴더 하나를 만듭니다. 폴더 이름은 `20261125143230`처럼 **로봇 컨테이너 시간대의 초 단위 시각**을 사용합니다. 같은 초의 이름이 이미 있으면 다음 빈 초를 사용합니다. GPU 서버는 첫 전송이 도착하면 같은 이름의 폴더를 만듭니다.

아래 표는 파일명의 접미사를 보여 줍니다. 시뮬레이션에서는 파일명 앞에 시점, 추론 단계, 시도 번호를 붙입니다.
예를 들어 정면 SAM 요청과 결과는 `front.sam.attempt01.ready.json`과 `front.sam.attempt01.rx_mask.png`이고,
융합 점군의 파지 결과는 `fused.grasp.attempt01.rx_grasp_data.json`입니다.
기존 파일 형식에서는 정면 파일에 접두사가 없고 다른 시점에는 `left_`, `right_`, `fused_` 등을 붙입니다.

| 파일 | 내용 |
|---|---|
| `tx_text.json` | SAM 3에 보낼 대상 설명 |
| `tx_image.png` | 촬영한 RGB 이미지 |
| `rx_mask.png` | 입력 이미지와 해상도가 같은 SAM 3 이진 마스크 |
| `tx_object.pcd` | GraspGenX 입력용 바이너리 XYZ 점군 |
| `rx_grasp_data.json` | 좌표계·촬영 시각·파지 위치·쿼터니언·점수 |

로봇은 `*.ready.json`을 마지막에 보내고, 서버는 결과 파일을 쓴 뒤 `*.result.json`을 기록합니다. 실패하거나 취소된 요청도 남기므로 두 파일을 비교해 어느 단계에서 멈췄는지 확인할 수 있습니다. 사용자 정의 BT에서 분할 또는 파지를 반복할 때는 단계별 `exchange_view` 값을 구분합니다.

실제 SAM 3·GraspGenX를 사용한 MuJoCo 캔 집기에서 멀티뷰 경로가 `SUCCEEDED`로 끝났고, 호스트에서 여러 시점의 요청·응답을 확인했습니다. 실물 집기는 이 설정으로 검증하지 않았습니다.
