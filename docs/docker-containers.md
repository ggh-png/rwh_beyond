# 도커 컨테이너 구성

<span id="robot-runner-20261119"></span>

## 1. 이미지 로드 { #load-images }

이 절차는 `linux/amd64` 이미지용입니다. 로봇 PC와 GPU 서버에서 해당 역할의 명령만 실행합니다.
Docker Engine과 Podman을 지원하며, `docker`가 Podman 래퍼인 호스트에서는 `CONTAINER_ENGINE=podman`을 사용합니다.
ARM64 Jetson은
[별도 로드·생성 절차](https://github.com/ggh-png/ros2-docker/blob/main/docs/docker-containers.md#jetson-robot)를 사용합니다.

!!! important "터미널 입력 순서"

    - **로봇 PC** · [① 이미지 로드](#load-images) → [② X11 준비](#x11-auth) → [③ 로봇 컨테이너 생성](#create-robot-snapshot) → [④ 컨테이너 시작 및 Runner 활성화](#start-robot-snapshot)
    - **GPU 서버** · [① 모델 이미지 로드](#load-images) → [③ GPU·가중치 준비와 모델 시작](#create-robot-snapshot) → [모델 상태 확인](#model-health). SAM 3와 GraspGenX는 각각 실행합니다.

    각 장비의 호스트 Bash에서 진행합니다. 같은 컨테이너의 명령은 같은 터미널에서 실행해 변수 값을 이어서 사용합니다.
    다른 터미널에서는 사용하는 엔진과 컨테이너 이름을 다시 지정합니다.

**필수 · 아카이브 경로 입력 후 이미지 로드**

Docker Engine을 사용하는 경우 아래 블록 전에 `CONTAINER_ENGINE=docker`를 입력합니다.
이후에도 같은 엔진과 로그인 계정으로 작업합니다.

터미널의 현재 위치와 관계없이 `.tar.gz`의 절대 경로, 현재 폴더 기준 상대 경로, `~/`로 시작하는
경로를 입력할 수 있습니다. 공백이 있는 경로도 따옴표 없이 입력합니다.
받은 `.sha256` 파일은 아카이브 옆에 둡니다. 체크섬 파일이 있으면 검증을 통과한 경우에만 로드합니다.
이미 로드했다면 `images`로 태그를 확인하고 다음 단계로 진행합니다.

```bash
CONTAINER_ENGINE="${CONTAINER_ENGINE:-podman}"
IFS= read -r -p '이미지 아카이브 경로: ' archive &&
(
  set -e
  case "$archive" in
    "~/"*) archive="$HOME/${archive:2}" ;;
  esac
  cd -- "$(dirname -- "$archive")"
  archive_file="$(basename -- "$archive")"
  if [[ ! -f "$archive_file" ]]; then
    printf '아카이브를 찾을 수 없습니다. 입력 경로 %s\n' "$archive" >&2
    exit 1
  fi
  if [[ -f "$archive_file.sha256" ]]; then
    sha256sum -c -- "$archive_file.sha256"
  else
    printf '동봉된 체크섬 파일이 없어 해시 검증 없이 로드합니다.\n'
  fi
  "$CONTAINER_ENGINE" load -i "./$archive_file"
)
```

**완료 확인** · 로드 출력에 표시된 이미지 이름과 태그 전체를 ③에서 사용합니다.
Podman의 로봇 ver2 예시는 `localhost/rwh_beyond_robot:20261127-ver2-amd64`입니다.
`"${CONTAINER_ENGINE:-podman}" images`에서도 확인할 수 있습니다.

| 받은 파일 | 다음 단계에서 쓰는 값 |
|---|---|
| 로봇·SAM 3·GraspGenX 이미지 아카이브 | `load` 출력에 나온 이미지 이름과 태그 |
| `rwh_beyond_gpu_runtime_20261127-ver2.tar.gz` | [가중치와 설정 복원](#runtime-restore)에 사용하는 데이터 백업 |

아카이브 파일명, 이미지 이름·태그, 컨테이너 이름은 각각 정할 수 있습니다.
모델 두 개를 묶은 [20261117 아카이브](#load-images-20261117)는 한 번 로드하면 두 태그가 등록됩니다.

## 2. X11 인증 파일 준비 { #x11-auth }

**필수 · 로봇 PC에서 RViz·MuJoCo 화면 연결**

호스트의 그래픽 데스크톱 터미널에서 실행합니다.
SAM 3와 GraspGenX는 [컨테이너 생성](#create-robot-snapshot)으로 이동합니다.
기존에 지정한 경로, 현재 셸의
`XAUTHORITY`, 기본 `~/.Xauthority` 순으로 확인합니다. 필요하면 GDM과 Mutter의 인증 파일도 확인합니다.

```bash
RWH_XAUTH_FILE="${RWH_XAUTH_FILE:-${XAUTHORITY:-$HOME/.Xauthority}}"
x11_runtime_dir="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
if [[ ! -r "$RWH_XAUTH_FILE" && -r "$x11_runtime_dir/gdm/Xauthority" ]]; then
  RWH_XAUTH_FILE="$x11_runtime_dir/gdm/Xauthority"
fi
if [[ ( ! -f "$RWH_XAUTH_FILE" || ! -r "$RWH_XAUTH_FILE" ) && -d "$x11_runtime_dir" ]]; then
  RWH_XAUTH_FILE="$(find "$x11_runtime_dir" \
    -maxdepth 1 -type f -name '.mutter-Xwaylandauth.*' -print -quit)"
fi
if [[ -n "${DISPLAY:-}" && -f "$RWH_XAUTH_FILE" && -r "$RWH_XAUTH_FILE" && -d /tmp/.X11-unix ]]; then
  printf 'X11 준비 확인 · DISPLAY=%s · 인증 파일 %s\n' "$DISPLAY" "$RWH_XAUTH_FILE"
else
  echo '그래픽 데스크톱 터미널에서 실행하고 RWH_XAUTH_FILE을 확인하세요.' >&2
fi
```

`X11 준비 확인`이 출력된 후 다음 단계로 진행합니다.
GPU가 없는 로봇은 소프트웨어 OpenGL을 지원하는 X11 또는 Xwayland 세션에서 실행합니다.

<span id="container-one-liners"></span>

## 3. 컨테이너 생성 { #create-robot-snapshot }

**필수 · 이미지와 컨테이너 이름 지정**

`image`에는 ①에서 로드된 이미지의 이름과 태그를 입력합니다. `container_name`에는
새 컨테이너의 이름을 직접 정해 입력합니다. 예를 들어 `beyond-robot-lab`을 입력하면
이후 `start`, `exec`, `logs`에서도 이 이름을 사용합니다.

```bash
engine="${CONTAINER_ENGINE:-podman}"
read -r -p '로드된 이미지 이름:태그: ' image
read -r -p '새 컨테이너 이름: ' container_name
robot_mounts=()
test -n "$container_name" &&
  "$engine" image inspect --format '{{.Os}}/{{.Architecture}}' -- "$image"
```

**완료 확인** · `linux/amd64`가 출력되는지 확인합니다. 이미지 조회에 실패하면 ①에서 사용한 엔진,
계정, 이미지의 전체 태그를 확인합니다. 기존 컨테이너와 병행해 만들 때는 새 이름을 지정합니다.

??? note "선택 · 이미지 이름과 태그도 바꾸기"

    로드된 이미지에 원하는 이름과 태그를 추가하고, 생성 명령에서 그 이름을 사용합니다.
    아래 예시의 `localhost/lab/robot:demo`만 원하는 이름으로 바꾸세요. 최초 아카이브의 태그도 유지됩니다.

    ```bash
    new_image=localhost/lab/robot:demo
    "$engine" tag "$image" "$new_image" && image="$new_image"
    ```

**GPU를 쓰는 경우 필수 · NVIDIA 옵션 준비**

GPU 로봇, SAM 3, GraspGenX에서 실행합니다.

```bash
if [[ "$engine" == docker ]]; then
  gpu_args=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
else
  gpu_args=(--device nvidia.com/gpu=all --security-opt label=disable)
fi
```

Podman에서는 `nvidia-ctk cdi list`에 `nvidia.com/gpu=all`이 표시되는지 확인합니다.
Docker Engine에서는 NVIDIA Container Toolkit을 사용합니다. Docker 호스트에서 NVIDIA CDI를 사용한다면 `gpu_args=(--device nvidia.com/gpu=all -e NVIDIA_DRIVER_CAPABILITIES=all)`로 지정합니다.
[GPU 연결 설정](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html)

### 로봇의 선택 마운트

기본값은 이미지 안의 설정입니다. 배포 폴더의 `config/` 파일을 쓰거나 실물 장치를 연결할 때는
로봇 생성 명령 전에 아래 블록을 실행합니다. 현재 위치가 USB라면 호스트 설정을 둔 폴더를
`config_dir`로 지정할 수 있습니다.

??? note "사용할 설정 파일과 장치만 연결"

    ```bash
    config_dir="$PWD/config"  # 호스트 YAML이 다른 폴더에 있으면 그 경로로 변경
    runner_config_dir=/root/ros2_ws/src/ros_runner/config
    # 20261117 로봇 이미지라면 runner_config_dir=/opt/rwh_beyond/config
    runner_files=(runners robot_common robot_real robot_sim)
    if [[ "$runner_config_dir" == /opt/rwh_beyond/config ]]; then
      runner_files=(runners)
    fi

    robot_mounts=()
    for file in "${runner_files[@]}"; do
      if [[ -f "$config_dir/$file.yaml" ]]; then
        robot_mounts+=(-v "$config_dir/$file.yaml:$runner_config_dir/$file.yaml:ro")
      fi
    done
    if [[ -f "$config_dir/bt_demo.yaml" ]]; then
      robot_mounts+=(-v "$config_dir/bt_demo.yaml:/root/ros2_ws/src/rwh_beyond/rwh_beyond_bringup/config/bt_demo.yaml:ro")
    fi
    [[ ! -d /dev/bus/usb ]] || robot_mounts+=(-v /dev/bus/usb:/dev/bus/usb)
    [[ ! -d /run/udev ]] || robot_mounts+=(-v /run/udev:/run/udev:ro)
    ```

### GPU 서버의 가중치와 볼륨

**SAM 3·GraspGenX에서 필수 · 모델 배포본에 맞는 블록 하나 실행**

가중치는 모델이 학습한 값이며 실제 모델 추론에 필요합니다. `ver2` GPU 서버에 가중치와 설정이 남아 있으면
기존 경로를 마운트합니다. 새 서버이거나 기존 폴더를 잃어버렸다면 [런타임 백업](#runtime-restore)에서 복원합니다.

=== "ver2 · 외부 가중치"

    `runtime_dir`를 기존 GPU 서버의 가중치·설정 폴더로 지정합니다.
    SAM 3는 `sam3/models/sam3.pt`를, GraspGenX는 `graspgenx/models`와 `config/graspgenx.yaml`을 사용합니다.

    ```bash
    runtime_dir="$HOME/rwh_lab/rwh-inference/20261111"
    mkdir -p "$runtime_dir"/{sam3/cache,graspgenx/cache,graspgenx/trt,logs}
    model_shm=2g
    sam_mounts=(
      --mount "type=bind,src=$runtime_dir/sam3/models,dst=/data/models,readonly"
      -v "$runtime_dir/sam3/cache:/data/cache" -v "$runtime_dir/logs:/data/logs"
    )
    grasp_mounts=(
      --mount "type=bind,src=$runtime_dir/graspgenx/models,dst=/opt/GraspGenX/ext"
      --mount "type=bind,src=$runtime_dir/config/graspgenx.yaml,dst=/opt/deploy/config/server.remote.yaml,readonly"
      -v "$runtime_dir/graspgenx/cache:/data/cache" -v "$runtime_dir/graspgenx/trt:/data/trt"
      -v "$runtime_dir/logs:/data/logs"
    )
    ```

=== "20261117 · 이미지 내 가중치"

    [20261117 아카이브](#load-images-20261117)의 가중치를 사용하고, 캐시와 로그는
    이전 배포와 같은 이름의 볼륨에 보관합니다.

    ```bash
    model_shm=256m
    sam_mounts=(-v rwh_beyond_sam3_cache:/data/cache -v rwh_beyond_sam3_logs:/data/logs)
    grasp_mounts=(-v rwh_beyond_graspgenx_cache:/data/cache -v rwh_beyond_graspgenx_logs:/data/logs)
    ```

<span id="runtime-restore"></span>

??? note "선택 · ver2 GPU 런타임 백업에서 가중치와 설정 복원"

    백업 아카이브와 체크섬이 있는 폴더를 지정해 실행합니다. 새 폴더에 풀어 기존 설정과 가중치를 보존합니다.

    ```bash
    backup_dir="$HOME/RWH/beyond/ver2"  # 실제 백업 경로로 변경
    runtime_archive=rwh_beyond_gpu_runtime_20261127-ver2.tar.gz
    (
      cd -- "$backup_dir" &&
        sha256sum -c -- "$runtime_archive.sha256"
    ) &&
      restore_dir=$(mktemp -d "$HOME/rwh-gpu-runtime-ver2.XXXXXX") &&
      tar -xzf "$backup_dir/$runtime_archive" --no-same-owner -C "$restore_dir" &&
      printf 'runtime_dir=%s/rwh_lab/rwh-inference/20261111\n' "$restore_dir"
    ```

    출력된 경로를 `ver2 · 외부 가중치` 블록의 `runtime_dir`에 입력합니다.
    워커 소스도 `$restore_dir/beyond_demo/file-worker-v1` 아래에 복원됩니다. 복원한 소스로 워커를
    실행할 때는 그 디렉터리에서 `PYTHONPATH="$PWD"`를 사용합니다. [파일 워커 실행](file-inference-exchange.md)

**필수 · 해당하는 생성 명령 한 줄 실행**

<div class="container-command-table" markdown="1">

| 이미지 | 명령어 |
|---|---|
| **로봇 · NVIDIA GPU** | `test -n "${DISPLAY:-}" && test -r "${RWH_XAUTH_FILE:-}" && mkdir -p "$HOME/wsyoon_data" && "$engine" create --pull=never --name "$container_name" --hostname "$(hostname)" --network host --ipc host --init --privileged --restart unless-stopped -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" -e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/rwh_beyond.Xauthority -e QT_QPA_PLATFORM=xcb -v "$RWH_XAUTH_FILE:/tmp/rwh_beyond.Xauthority:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$HOME/wsyoon_data:/root/wsyoon_data" "${gpu_args[@]}" -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia "${robot_mounts[@]}" "$image"` |
| **로봇 · GPU 없음** | `test -n "${DISPLAY:-}" && test -r "${RWH_XAUTH_FILE:-}" && mkdir -p "$HOME/wsyoon_data" && "$engine" create --pull=never --name "$container_name" --hostname "$(hostname)" --network host --ipc host --init --privileged --restart unless-stopped -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" -e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/rwh_beyond.Xauthority -e QT_QPA_PLATFORM=xcb -v "$RWH_XAUTH_FILE:/tmp/rwh_beyond.Xauthority:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$HOME/wsyoon_data:/root/wsyoon_data" -e LIBGL_ALWAYS_SOFTWARE=1 "${robot_mounts[@]}" "$image"` |
| **SAM 3 서버** | `"$engine" run -d --pull=never --name "$container_name" --restart unless-stopped --shm-size "${model_shm:?가중치와 볼륨을 먼저 준비하세요}" "${gpu_args[@]}" -p 127.0.0.1:5567:5567 "${sam_mounts[@]}" "$image" && "$engine" logs -f "$container_name"` |
| **GraspGenX 서버** | `"$engine" run -d --pull=never --name "$container_name" --restart unless-stopped --shm-size "${model_shm:?가중치와 볼륨을 먼저 준비하세요}" "${gpu_args[@]}" -p 127.0.0.1:5566:5566 "${grasp_mounts[@]}" "$image" && "$engine" logs -f "$container_name"` |

</div>

로봇 생성 명령은 컨테이너 ID를 출력하고 정지 상태로 둡니다. [④에서 시작](#start-robot-snapshot)합니다.
로봇은 `--network host`를 사용하고, `--privileged`로 실물 장치 접근을 허용합니다.
장치를 개별로 연결하려면 [로봇 배포 helper](#robot-helper)를 참고하세요.

모델은 생성과 함께 시작하고 터미널에 로그가 표시됩니다. `Ctrl+C`는 로그 보기만 끝냅니다.
SAM 3는 `127.0.0.1:5567`, GraspGenX는 `127.0.0.1:5566`을 GPU 서버 호스트에 공개합니다.
GraspGenX 소스 빌드 템플릿의 `5556`과 구분하세요. 모델이 올라오면 [상태를 확인](#model-health)합니다.

??? note "컨테이너 이름 또는 포트가 이미 사용 중인 경우"

    같은 이름의 컨테이너가 있으면 `"$engine" ps -a`에서 기존 상태를 확인하세요.
    이미 만든 컨테이너는 `start`로 실행할 수 있습니다. 새 컨테이너를 만들 목적이면 다른 이름을 정하세요.
    모델의 포트가 이미 사용 중이면 해당 포트의 기존 서비스를 확인합니다.
    포트를 바꾸는 경우 Runner나 파일 워커의 접속 포트도 맞춥니다.

## 4. 컨테이너 시작과 Runner 활성화 { #start-robot-snapshot }

**필수 · 로봇 컨테이너 시작**

로봇 PC에서 같은 ROS 도메인의 기존 Runner를 종료한 뒤 실행합니다.

```bash
"${CONTAINER_ENGINE:-podman}" start "$container_name"
```

**필수 · 시작된 Runner 구성 및 활성화**

자동 시작되는 로봇 스냅샷은 `/ros_runner`를 `unconfigured` 상태로 띄웁니다.
아래 명령으로 기존 노드를 구성하고 활성화합니다. 컨테이너 안에서 `runner`를 다시 실행하면 노드가 중복됩니다.
`20261117` 로봇 이미지는 [별도 실행 절차](#container-shell)를 따릅니다.

```bash
"${CONTAINER_ENGINE:-podman}" exec "$container_name" /opt/rwh_beyond/entrypoint.sh \
  bash -ec 'ros2 lifecycle set /ros_runner configure &&
    ros2 lifecycle set /ros_runner activate &&
    ros2 lifecycle get /ros_runner'
```

**완료 확인** · `active [3]`가 표시되어야 합니다. 이미 `active`인 Runner는 바로 다음 단계로 진행할 수 있습니다.
`Node not found`가 나오면 컨테이너 상태와 Runner 로그를 확인합니다.

### MuJoCo 시뮬레이션 실행

MuJoCo 창을 띄우려면 `robot_sim.yaml`의 `robot_settings.ros__parameters.simulation.gui`를 `true`로 설정하고
`piper_sim`을 활성화합니다. 전체 집기·배치 시뮬레이션은 모델 서버를 준비한 뒤 `bt_demo_sim` 프로필을 사용합니다.
[실행 가이드](grasp-pipeline-guide.md)

```bash
"${CONTAINER_ENGINE:-podman}" exec -it "$container_name" /opt/rwh_beyond/entrypoint.sh \
  ros2 service call /ros_runner/activate_piper_sim std_srvs/srv/Empty '{}'
```

??? note "Runner 상태와 로그"

    스냅샷의 `auto_start:=false` 설정으로 Runner가 대기합니다. `configure`는
    `/root/ros2_ws/src/ros_runner/config/runners.yaml`을 읽습니다. `activate`는 기본 YAML에서
    `on_launch: true`인 `runtime_setup`을 실행해 장치와 추론 연결을 점검합니다.

    Runner 로그는 `"${CONTAINER_ENGINE:-podman}" logs -f "$container_name"`로 확인합니다.
    `20261123-live`에서 추론 서버에 비밀번호로 연결한다면 호스트 `config/runners.yaml`의
    `inference_connection.password`를 로컬에서 설정합니다.

<span id="mujoco-glx"></span>

??? note "MuJoCo 창이 열리지 않을 때"

    `No GLXFBConfigs returned` 또는 `Failed to find a suitable GLXFBConfig`가 보이면
    [X11 인증](#x11-auth)과 [생성 시 GPU·그래픽 옵션](#container-one-liners)을 확인합니다.
    NVIDIA 환경에서는 GLX 라이브러리까지 컨테이너에서 사용할 수 있어야 합니다.
    GPU 없는 행은 Mesa 소프트웨어 렌더링을 사용합니다. 현재 X11 서버가 소프트웨어 OpenGL 컨텍스트를
    제공하는지 확인하세요. NVIDIA 데스크톱에서 같은 오류가 반복되면 NVIDIA GPU 행을 사용합니다.
    화면 없이 관절·카메라·MoveIt만 실행할 때는 `simulation.gui: false`를 설정합니다.

## GPU 서버에서 모델 상태 확인 { #model-health }

각 모델을 생성한 터미널에서 로그 보기를 종료한 뒤 해당 모델의 상태 명령을 실행합니다.
`$container_name`은 그 터미널의 모델 컨테이너 이름입니다.

=== "SAM 3"

    ```bash
    "$engine" exec "$container_name" python -c \
      "from wire import request; r = request('tcp://127.0.0.1:5567', {'action': 'health'}, timeout=5); print(r); raise SystemExit(0 if r.get('status') == 'ok' and r.get('backend') == 'sam3' and r.get('mock') is False else 1)"
    ```

    `status: ok`, `backend: sam3`, `mock: False`를 확인합니다.

=== "GraspGenX"

    ```bash
    "$engine" exec "$container_name" python /opt/deploy/scripts/health_check.py \
      --endpoint tcp://127.0.0.1:5566
    ```

    `GraspGenX healthy`가 표시됩니다.

GPU 오류, 파일 누락, 또는 응답 시간 초과가 발생하면 `"$engine" logs --tail 100 "$container_name"`에서 첫 오류를 확인합니다.
모델 상태 확인은 GPU 서버 내부의 응답을 검증합니다. 로봇에서 집기 데모를 실행하려면
로봇의 Runner 설정에 맞는 연결도 준비하세요. `direct`는 모델 연결을, `ssh`와 `shared`는
파일 워커와 파일 전달 경로를 사용합니다.
[직접·SSH·공유 폴더 설정](file-inference-exchange.md) · [추론 서버 운영](inference-server-operation.md)

## 데이터 마운트·지도 파일 확인 { #persistent-data }

호스트의 `~/wsyoon_data`에 지도와 [파일 추론 기록](file-inference-exchange.md#host-records)이 남습니다.

??? note "지도 경로와 마운트 확인 명령"

    | 호스트 경로 | 컨테이너 경로 | 용도 |
    |---|---|---|
    | `~/wsyoon_data/beyond_demo/com_msgs` | `/root/wsyoon_data/beyond_demo/com_msgs` | [파일 추론 모드](file-inference-exchange.md#host-records)의 요청·응답 기록 |
    | `~/wsyoon_data/map/map.yaml` | `/root/wsyoon_data/map/map.yaml` | navigation의 기본 지도 YAML |
    | `~/wsyoon_data/map/` 안의 지도 이미지 | `/root/wsyoon_data/map/` 안의 지도 이미지 | YAML의 `image:`가 참조하는 파일 |
    | `~/wsyoon_data/maps/` | `/root/wsyoon_data/maps/` | map_save의 날짜별 저장 디렉터리 |

    `mkdir -p`는 빈 디렉터리만 준비하며 지도 파일을 생성하지 않습니다.
    기존 지도 YAML과 해당 이미지 파일을 함께 준비하고, YAML의 `image:`가
    컨테이너에서 접근 가능한 경로인지 확인합니다. 다른 지도를 사용할 때는 runner의
    `RWH_MAP_FILE`도 실제 컨테이너 경로에 맞춰야 합니다.

    컨테이너 생성 후 파일이 보이는지 확인합니다. 아래 검사는 로봇을 움직이지 않습니다.

    ```bash
    # 컨테이너에 연결된 호스트·컨테이너 마운트 경로 확인
    "${CONTAINER_ENGINE:-podman}" inspect "$container_name" --format '{{json .Mounts}}'
    # 컨테이너에서 기본 지도 YAML 파일이 보이는지 확인
    "${CONTAINER_ENGINE:-podman}" exec "$container_name" ls -l /root/wsyoon_data/map/map.yaml
    ```

    기존 컨테이너 안에만 있는 지도·관절 자세·설정은 교체 전에 호스트로 복사합니다.
    새 bind mount는 컨테이너의 같은 경로에 있던 내용을 가립니다.
    GPU 옵션이나 마운트를 바꾸려면 컨테이너를 재생성합니다.

## 20261117 배포 복원 { #deployment-containers }

`20261117` 아카이브를 가지고 이전 배포를 복원할 때 사용합니다.

??? note "20261117 이미지 로드·태그·접속"

    ### 아카이브 준비

    배포 담당자가 제공하는 이미지 아카이브와 설정·스크립트를 받아 `~/RWH/beyond`에 둡니다.
    현재 배포 원본 위치는 `/home/ggh/RWH/beyond`이며 다른 PC에서는 해당 폴더를 전달받습니다.
    별도 다운로드 URL이나 레지스트리 게시를 전제로 하지 않습니다.
    호스트에서 설정을 덮어쓸 때는 `config/`를, helper나 Compose를 사용할 때는 `scripts/`나
    `compose.models.yaml`을 함께 준비합니다.
    이 배포 폴더는 Git 저장소의 `deploy/`와 별개입니다.

    | 받을 파일 | 사용할 호스트 | 기존 아카이브에 저장된 태그 |
    |---|---|---|
    | `rwh_beyond_robot_20261117.tar.gz` | 로봇 PC | `docker.io/rwh_beyond/robot:20261117` |
    | `rwh_beyond_models_20261117.tar.gz` | GPU 서버 | `docker.io/rwh_beyond/graspgenx:20261117`, `docker.io/rwh_beyond/sam3:20261117` |

    같은 PC에서 로봇과 모델을 모두 실행하면 두 아카이브를 모두 받습니다.
    이미지 아카이브는 `docker load`가 읽으므로 미리 `tar`로 압축을 풀지 않습니다.
    기존 아카이브에는 위 태그가 저장돼 있습니다. 다음 단계에서 프로젝트의 고정 이미지 이름을
    등록합니다. 이 배포는 로컬 이미지로 실행하며 `docker pull`은 사용하지 않습니다.

    ### 이미지 로드 { #load-images-20261117 }

    프로젝트에서 사용하는 이미지 이름은 아래처럼 **고정**합니다.
    이미지 이름과 컨테이너 이름은 구분하며, `:20261117`은 이미지 버전 태그입니다.

    | 역할 | 고정 이미지 이름 | 컨테이너 이름 |
    |---|---|---|
    | 로봇 | `rwh_beyond_robot:20261117` | `rwh_beyond_robot` |
    | GraspGenX | `rwh_beyond_graspgenx:20261117` | `rwh_beyond_graspgenx` |
    | SAM 3 | `rwh_beyond_sam3:20261117` | `rwh_beyond_sam3` |

    직접 빌드할 때도 `-t rwh_beyond_robot:20261117`처럼 해당 고정 이름을 지정합니다.
    이미 만들어진 tar 파일은 `docker load`로 불러오고, 아래 `docker tag`로 이름을 등록합니다.
    `tag`는 같은 이미지에 이름을 추가하는 작업으로 이미지를 다시 빌드하지 않습니다.
    Podman에서는 이미지 목록에 `localhost/` 접두사가 붙어 보일 수 있습니다.

    해당 호스트에서 사용할 이미지를 로드하고 고정 이름을 등록합니다.

    #### 로봇 PC

    ```bash
    # 배포 파일과 설정이 있는 디렉터리로 이동
    cd ~/RWH/beyond
    # 로봇 이미지 아카이브를 로컬에 불러오기
    docker load --input rwh_beyond_robot_20261117.tar.gz
    # 로봇 이미지에 프로젝트 고정 이름 등록
    docker tag docker.io/rwh_beyond/robot:20261117 rwh_beyond_robot:20261117
    ```

    #### GPU 서버

    ```bash
    # 배포 파일과 설정이 있는 디렉터리로 이동
    cd ~/RWH/beyond
    # GraspGenX·SAM 3 이미지 아카이브를 로컬에 불러오기
    docker load --input rwh_beyond_models_20261117.tar.gz
    # GraspGenX 이미지에 프로젝트 고정 이름 등록
    docker tag docker.io/rwh_beyond/graspgenx:20261117 rwh_beyond_graspgenx:20261117
    # SAM 3 이미지에 프로젝트 고정 이름 등록
    docker tag docker.io/rwh_beyond/sam3:20261117 rwh_beyond_sam3:20261117
    ```

    현재 개발 호스트처럼 `docker`가 Podman wrapper이면 위 `docker load`, `docker tag`를
    각각 `podman load`, `podman tag`로 바꿉니다.
    두 아카이브를 모두 받은 환경에서는 `CONTAINER_ENGINE=podman ./scripts/load-images.sh`로
    이미지 로드와 고정 태그 등록을 한 번에 수행할 수 있습니다.
    Docker Engine에서는 `CONTAINER_ENGINE=docker`로 바꿉니다.
    예전 배포 스크립트에는 고정 태그 등록이 없을 수 있으므로 위 `tag` 명령을 먼저 수행하고,
    생성 helper와 `compose.models.yaml`도 고정 이미지 이름을 사용하는지 확인합니다.

    ### 20261117 이미지 실행

    [컨테이너 생성 표](#container-one-liners)에서 로드한 20261117 이미지 태그를 사용합니다.
    로봇의 CAN·카메라·시뮬레이션 설정은 `runners.yaml`에 있습니다.
    호스트 파일을 연결할 때는 컨테이너의 `/opt/rwh_beyond/config/runners.yaml`을 사용합니다.
    이 로봇 이미지는 `sleep infinity`로 대기하므로 셸에 접속한 뒤 `runner`를 직접 실행합니다.
    모델 이미지는 자체 서버를 시작합니다. `20261117 · 이미지 내 가중치`의 볼륨 설정을 사용하세요.

    ### 컨테이너 시작·접속 { #container-shell }

    생성한 로봇 컨테이너에 ROS 환경을 불러온 셸로 접속합니다.

    ```bash
    # 로봇 컨테이너에 ROS 환경을 불러온 셸로 접속
    docker exec -it rwh_beyond_robot /opt/rwh_beyond/entrypoint.sh bash --noprofile --norc
    ```

    컨테이너가 정지 상태면 먼저 시작합니다. `start`는 기존 생성 옵션을 그대로 사용합니다.

    ```bash
    # 생성돼 있는 정지 컨테이너 시작
    docker start rwh_beyond_robot
    ```

    서버 내부 셸이 필요하면 다음을 사용합니다. 모델 health 명령은
    [GPU 추론 서버 운영](inference-server-operation.md#model-docker-run)을 참고하세요.

    ```bash
    # GraspGenX 서버 컨테이너 내부 셸에 접속
    docker exec -it rwh_beyond_graspgenx bash
    # SAM 3 서버 컨테이너 내부 셸에 접속
    docker exec -it rwh_beyond_sam3 bash
    ```

## 컨테이너를 다시 이미지로 저장 { #container-to-image }

현재 컨테이너의 내부 변경분을 백업하거나 다른 PC로 옮길 때 사용합니다.

??? note "이미지 저장·전달과 별도 백업 항목"

    컨테이너 안에서 설치·수정한 내용을 이미지로 남길 때는 **호스트에서 `docker commit`**을 실행합니다.
    로봇 제어·지도 저장·모델 요청 등 진행 중인 작업을 마친 뒤 대기 상태에서 저장합니다.
    기본 commit은 실행 중인 컨테이너를 저장하는 동안 잠시 일시정지합니다.

    이미지 이름은 그대로 유지하고, 원본 `:20261117`과 구분되는 `:snapshot` 태그로 저장합니다.
    아래 명령은 필요한 컨테이너에 대해서만 실행합니다. 같은 `:snapshot` 태그로 다시 저장하면
    그 태그가 새 이미지로 갱신됩니다.

    <div class="container-command-table" markdown="1">

    | 대상 컨테이너 | 이미지로 저장하는 명령어 |
    |---|---|
    | **BEYOND Robot** | `# 로봇 컨테이너의 파일 변경분을 snapshot 이미지로 저장`<br/>`docker commit rwh_beyond_robot rwh_beyond_robot:snapshot` |
    | **GraspGenX 서버** | `# GraspGenX 컨테이너의 파일 변경분을 snapshot 이미지로 저장`<br/>`docker commit rwh_beyond_graspgenx rwh_beyond_graspgenx:snapshot` |
    | **SAM 3 서버** | `# SAM 3 컨테이너의 파일 변경분을 snapshot 이미지로 저장`<br/>`docker commit rwh_beyond_sam3 rwh_beyond_sam3:snapshot` |

    </div>

    ### 다른 PC로 전달할 tar.gz 파일 만들기

    `docker commit`은 로컬에 이미지를 만듭니다. 파일로 전달하려면 이어서 `docker save`로 저장합니다.
    아래 파일명은 원본 배포 파일과 구분되며, 같은 이름의 출력 파일이 있으면 덮어씁니다.

    ```bash
    # 로봇 snapshot 이미지를 압축된 배포 파일로 저장
    docker save rwh_beyond_robot:snapshot | gzip > rwh_beyond_robot_snapshot.tar.gz
    ```

    ```bash
    # 두 모델의 snapshot 이미지를 하나의 압축 파일에 함께 저장
    docker save rwh_beyond_graspgenx:snapshot rwh_beyond_sam3:snapshot | gzip > rwh_beyond_models_snapshot.tar.gz
    ```

    아카이브를 전달할 때 같은 디렉터리에서 체크섬을 생성해 함께 보냅니다.
    로봇과 모델 파일 중 받은 PC에서 사용할 아카이브를 지정합니다.

    ```bash
    archive=rwh_beyond_robot_snapshot.tar.gz  # 모델은 rwh_beyond_models_snapshot.tar.gz
    sha256sum -- "$archive" > "$archive.sha256"
    ```

    [① 이미지 로드](#load-images)로 돌아가 생성한 아카이브를 불러옵니다.
    [컨테이너 생성 명령](#container-one-liners)에는 로드 출력의 `:snapshot` 태그를 입력합니다.
    이미 만들어진 컨테이너에는 기존 이미지가 유지됩니다.
    현재 PC에서 별도 검증 컨테이너를 만들 때는 `--name`도 기존 이름과 겹치지 않게 지정합니다.
    Podman 환경에서는 `docker commit`, `docker load`를 각각 `podman commit`, `podman load`로 바꿉니다.
    로봇 이미지 하나는 `podman save`로 저장하고, 모델 두 개를 함께 저장할 때는 다음을 사용합니다.

    ```bash
    # Podman에서 두 모델 이미지를 하나의 Docker 호환 압축 파일로 저장
    podman save --multi-image-archive rwh_beyond_graspgenx:snapshot rwh_beyond_sam3:snapshot | gzip > rwh_beyond_models_snapshot.tar.gz
    ```

    ### 이미지에 포함되는 것과 별도로 전달할 것

    `docker commit`은 컨테이너 내부 파일 변경을 저장하지만 **bind mount·volume의 데이터는 포함하지 않습니다.**
    따라서 이번 구성에서는 다음 파일을 이미지 아카이브와 별도로 보관·전달합니다.

    | 별도 전달 항목 | 이유 |
    |---|---|
    | 호스트 `~/wsyoon_data/` | `/root/wsyoon_data`는 bind mount이므로 지도·저장 데이터를 commit에 포함하지 않음 |
    | 배포 폴더의 `config/` | 호스트에서 덮어쓴 Runner·장치·BT 설정을 보존할 때 전달 |
    | 배포 폴더의 `scripts/`, `compose.models.yaml` | 컨테이너 생성·연결 옵션을 다시 적용하는 데 사용 |
    | 서버의 cache·logs volume | 이미지가 아닌 별도 volume에 저장됨; 필요한 데이터만 별도 보관 |

    GPU·USB·X11·host network·포트·데이터 마운트 같은 **컨테이너 생성 옵션도 다시 지정**해야 합니다.
    서버 가중치를 외부 volume으로 바꾼 구성이라면 그 파일 역시 별도로 전달합니다.
    자세한 동작은 Docker의 [commit](https://docs.docker.com/reference/cli/docker/container/commit/)과
    [save](https://docs.docker.com/reference/cli/docker/image/save/) 문서를 참고하세요.

## 배포 helper { #engine-helpers }

기존 배포에 포함된 `robot.sh`, `models.sh`, Compose를 사용할 때 참고합니다.

??? note "배포 스크립트와 설정"

    ### 로봇 배포 helper { #robot-helper }

    20261117 배포 폴더의 `scripts/robot.sh`는 처음 `start`할 때 컨테이너를 만들고,
    이후에는 같은 이름의 컨테이너를 기존 생성 옵션으로 시작합니다. `status`로 상태를 확인하고,
    `shell`로 ROS 환경을 불러온 셸에 접속합니다. Runner 실행은 스크립트의 `runner`,
    컨테이너 종료는 `stop`을 사용합니다.

    | 설정 | 적용 방법 |
    |---|---|
    | Docker 또는 Podman | 호스트에 맞춰 `CONTAINER_ENGINE=docker` 또는 `CONTAINER_ENGINE=podman` 지정 |
    | NVIDIA GPU | GPU를 연결할 때 `RWH_GPU=1` 지정 |
    | 화면 | X11 준비 후 `export XAUTHORITY="$RWH_XAUTH_FILE"` |
    | 실물 장치 | helper가 존재하는 USB·udev·video·media·DRI 장치를 개별 전달하고, Podman에서는 `--group-add keep-groups`로 호스트 보조 그룹 유지 |
    | 영구 데이터 | `RWH_DATA_DIR`로 호스트 경로 지정 가능. 기본값은 `~/wsyoon_data`이며, 예전 helper는 [데이터 마운트](#persistent-data) 포함 여부 확인 |

    GPU·장치·마운트 옵션을 바꾸려면 기존 설정을 보존한 뒤 재생성합니다.
    컨테이너에는 `/root/ros2_ws`가 들어 있으므로 기존 개발 환경의 `/work` 마운트 없이 사용할 수 있습니다.

    ### 모델 배포 helper

    `scripts/models.sh` 및 `compose.models.yaml`을 사용하는 20261117 배포의 생성, 상태 확인, 로그,
    health 요청은 [GPU 추론 서버 운영](inference-server-operation.md#deployment-model-containers)에 정리돼 있습니다.

[ROS 환경과 빌드](project-containers.md) · [GPU 서버 운영·health](inference-server-operation.md) · [실행 가이드](grasp-pipeline-guide.md)
