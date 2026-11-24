# 바뀐 것

## 다음 버전 (작업 중, 2026-11-24 asym-track)

- slam_node를 racestack의 지금 소스로 우리 폴더에 빌드하는 `scripts/fullstack/build_slam_node.sh`(racestack 사본은 읽기만 한다)와,
  그 빌드를 쓰는 `SLAM_BUILD`, 매핑에서 IMU를 켜는 `MAP_IMU=1`(`run_fullstack.sh`). `racing-sim stack all`은 매핑이 `.pbstream`을
  썼으면 그것으로 위치를 추정한다(`LOCALIZE_ON=raw`면 전처럼 날 지도). 넣지 않으면 전과 같다(`docs/fullstack_sim.md`).
- `scripts/fullstack/render_still.py --chase`가 빈 그림을 내던 것을 고쳤다. 원인은 둘이다. 추적 카메라를 `sim.reset()` 뒤에 맨
  replicator render product로 만들었고, 관절 차는 RTX 카메라에 보이지 않는다. 이제 `replay_viz.py`와 같은 방법을 새 모듈
  `scripts/fullstack/chase_cam.py`로 함께 쓴다(reset 전에 만든 Isaac Lab Camera와, 물리 없는 차 사본). `render_still`에서는 사본을
  추적 프레임에만 보이게 해 앞 카메라 그림이 그대로다(픽셀 차이 평균 0.5~1.2, RTX 잡음). `replay_viz.py`의 출력은 비트까지 그대로다.
- O3 타이어 옵션 `diff`의 기본값을 `slip`에서 `offset`으로 바꿨다(`unicorn_sim/sim/tire_forces.py`). `slip`은 도넛처럼 한 차축의
  두 바퀴가 반대로 움직일 때 비율이 끝없이 커지는 버그였다(`docs/o3_slip.md` 1, 4절). `--o3 F`(이미 `diff=offset`)와
  `tire_model` 없는 차는 비트까지 그대로다. 하니스(w2 + h1115): grip 위치 오차 0.166 → 0.161 m(1 s), slip 0.486 → 0.420 m.
  slip 창의 방향·요레이트 오차는 커진다(바퀴마다 접촉 하중이 남아 있어서; 미끄럼은 F를 쓴다).
- 덕트 색 옵션 `--duct-look grey`(`ros2_sim.py --track`과 함께): 홀의 실제 덕트처럼 회색 천과 어두운 테. 기본은 그대로 노랑
  (`unicorn_sim/worlds/duct/spawn.py`의 `LOOKS`).
- 비대칭 덕트 트랙 `hall_asym_v1`(`unicorn_sim/worlds/duct/layouts/`)과 그것을 만든 도구 `scripts/duct/make_poly_layout.py`
  (모서리마다 반지름이 다른 다각형, 꺾임, 변마다 다른 차선 폭).

## 0.1.1-beta (2026-11-24)

- 연구실 공용 바탕 저장소에 기대지 않는다. 그 저장소에서 쓰던 것을 이 저장소로 옮겼다: 차 설정 `unicorn_sim/vehicles/UNICORN_5.py`,
  `UNICORN_light.py`(치수, 구동기, 서스펜션, 센서 장착과 센서 만드는 함수), Mid-360 스캔 패턴 코드 `unicorn_sim/sensors/`,
  지도 → 벽 메시 `unicorn_sim/worlds/map_track.py`, 애커만 바퀴 나누기 `unicorn_sim/wheel_control.py`. 값과 동작은 그대로다.
- 차·센서 USD와 Mid-360 스캔 패턴은 에셋 묶음 `sim-assets-0.1.1-beta`의 `car/`로 옮겼다(`unicorn_sim/paths.py`의 `car_usd`,
  `mid360_pattern_csv`). `install.sh`는 Isaac Sim 6.2.0, Isaac Lab 3.0.0, 이 저장소만 설치한다. `racing-sim check`는 차 USD도 본다.
- `scripts/ros2/send_initialpose.py`, `probe_bridge.py`가 없는 경로에서 ROS 2 모듈을 읽던 것을 고쳤다.
- MIT 라이선스(`LICENSE`), 제3자 고지(`NOTICE.md`), 에셋 출처(`PROVENANCE.md`).
- 스택 받기(TUTORIAL 2-2): `docs/repos-stack.yaml`이 racestack을 `unicorn-rs/`에, 원래 스택 `HMCL-UNIST/unicorn-racing-stack`을
  그 옆 `unicorn-racing-stack/`에 받는다(racestack의 빌드가 그 배치를 가정한다; 전에는 `racestack/` 하나만 받아 빌드가 실패했다).
  `racing-sim stack`과 `racing-sim check`는 `RACESTACK`을 realpath로 풀고 폴더 이름, 옆 폴더, 빌드 결과를 확인한다. `RACESTACK`이
  없으면 sim 옆의 `unicorn-rs`를 쓴다. 레이스라인 플래너는 `target/release/unicorn-globalplan`(racestack README의 `cargo build
  --release`)에서도 찾는다. 스택 이미지 이름은 `STACK_IMAGE`로 바꿀 수 있다(기본 `unicorn-rust:jazzy`).

## 0.1.0-beta (2026-11-24)

연구실 공유용 첫 베타. 연구실 저장소 `HMCLab_Isaac`의 `isaaclab3` 브랜치(커밋 `7be4fd5`)에서 레이싱 시뮬레이터 부분을
떼어 냈다(새 이력; 옛 이력은 원래 저장소에 있다).

- 들어간 것: RacingSim(PhysX 관절 차, 2D 라이다·Mid-360·IMU·카메라), O3 차 변형 F(`--o3 F`), 홀 트윈 v2(`--world hall_v2`,
  커튼 닫힘), 정적 덕트 트랙과 배치 형식(`--track`, 타원 `hall_oval_v1`), `scripts/ros2_sim.py`(ROS 2 인터페이스),
  스택 전체 연결 스크립트(`scripts/fullstack/`).
- 새로 만든 것: `racing-sim` 명령(`check`, `demo`, `layout`, `stack`, `fetch-assets`), 내장 순수추종 운전과 녹화
  (`--autodrive`, `--record-dir`; GIF, ROS 2 bag), 트랙 배치 검사와 그림(`unicorn_sim/preview.py`), `install.sh`,
  에셋 위치를 환경 변수·설정 파일로 정하기(`unicorn_sim/paths.py`).
- 옮기며 바꾼 것: 모듈 경로 `hmclab_isaac.envs.racing.sim` → `unicorn_sim.sim`, `hmclab_isaac.worlds.{hall,duct}` →
  `unicorn_sim.worlds.{hall,duct}`, `hmclab_isaac.utils.{ros2,o3_presets}` → `unicorn_sim.{ros2,o3_presets}`.
  차량 값 파일은 `sysid/out/` → `unicorn_sim/params/`. 연구실 장비의 경로는 모두 뺐다(홀 USD는 에셋 폴더에서,
  스택은 `RACESTACK`에서 찾는다). 옵션의 기본값과 동작은 원래 코드와 같다.
- 빠진 것: 홀 v1(`--world hall_v1_flat`은 에셋이 있을 때만), sysid·검증·실차 데이터 도구(비공개 저장소 `sim2real`).
