# Unitree 온보드 추론

Jetson Orin NX, Jetson Linux 36.5에서 NVIDIA ARM64 PyTorch 이미지 위에 SAM 3와 GraspGenX를 별도로 빌드합니다. 로봇 컨테이너는 host 네트워크로 실행하고, 모델 포트는 Jetson의 루프백에만 공개합니다.

저장소 루트에서 빌드합니다.

```bash
docker build -f deploy/sam3-docker/Dockerfile.jetson -t rwh-beyond-sam3:jetson-25.06 deploy/sam3-docker
docker build -f deploy/graspgenx-docker/Dockerfile.jetson -t rwh-beyond-graspgenx:jetson-25.06 deploy/graspgenx-docker
```

모델 디렉터리에는 SAM 3 체크포인트와 GraspGenX 체크포인트 및 PiPER 그리퍼 자산을 둡니다. GPU 서버와 비교할 때는 동일한 파일을 사용합니다.

```text
beyond-onboard/
├── sam3-models/sam3.pt
└── graspgenx-models/
    ├── graspgenx_checkpoints/release/
    └── gripper_descriptions/
```

```bash
deploy/jetson-models/start.sh sam3 "$HOME/beyond-onboard"
deploy/jetson-models/start.sh graspgenx "$HOME/beyond-onboard"
docker logs rwh_beyond_sam3_onboard
docker logs rwh_beyond_graspgenx_onboard
```

로봇 컨테이너가 실제로 읽는 `runners.yaml`에서 `inference_transport: onboard`를 지정하고 BT를 재활성화합니다. Runner 시작 점검은 5567의 SAM 3와 5566의 GraspGenX에 직접 연결합니다. `/run_demo`에서 집기는 `mode: 0`입니다. 외부 SSH 파일 추론으로 돌아갈 때는 `inference_transport: ssh`와 해당 워커의 `file_protocol`을 설정하고 `mode: 1`을 사용합니다.
