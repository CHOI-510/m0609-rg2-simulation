# M0609 + RG2 시뮬레이션 개발 지침

## 작업 위치와 의존성

- 개인 워크스페이스 루트는 `~/m0609_moveit_ws`다. 시작할 때 [루트 README](README.md), [구현 상세](docs/implementation.md), [검증 기록](docs/validation.md), [Gazebo 패키지 README](src/m0609_gz/README.md)를 읽는다. 이전 마일스톤 계획은 [초기 인계 기록](docs/initial-plan.md)에 보존한다.
- `~/ws_cobot_pjt/ws_dsr`는 읽기 전용 ROS 2 underlay다. 기존 소스와 설치 자산을 확인하고 재사용한다. 이 경로에서 수정, 빌드, 브랜치 변경을 하지 않는다.
- Gazebo 경로의 외부 패키지는 ament 패키지 이름으로 찾는다. 팀원 PC마다 다른 홈 경로를 소스와 모델에 하드코딩하지 않는다. 새 ROS 의존성이 있으면 패키지 매니페스트에 선언한다.
- 협동2 `work_project`가 이 패키지를 clone해서 실물 계획 모델로 참조한다(`rg2:=true camera:=true`). 모델 경로, xacro 인자, 링크 이름(`world`, `tool0`, `bracket_link`, `camera_link`, `rg2_*`)을 바꾸지 않는다. 장착·충돌 쌍을 바꾸면 [검증 기록](docs/validation.md)에 남긴다.
- 기존 `src/m0609_gz`는 Gazebo Harmonic과 MoveIt 2 데모다. 새 Python MuJoCo 데모는 루트의 `mujoco_demo/`에 추가한다. 구현 과정에서 기존 launch 동작을 보존한다.
- Python 의존성은 프로젝트별 가상환경에 설치한다. ROS 실행 검증은 실기와 분리된 로컬 시뮬레이션 도메인에서 한다.

## 초기 마일스톤

1. 공식 M0609 MJCF와 모델 메시를 고정된 커밋에서 가져와 Python으로 실행한다.
2. 기존 Gazebo Xacro를 기준으로 RG2 장착 변환, 손가락 관절 연동, `rg2_tcp` 및 접촉 형상을 구성한다.
3. 40 mm 정육면체를 양쪽 손가락의 접촉으로 잡아 50 mm 이상 들어 올리고 일정 시간 유지한다. 초기화 후 헤드리스에서 반복 검증하고 GUI에서 같은 시퀀스를 재생할 수 있게 한다.
4. 기존 MoveIt → Gazebo 팔 이동·RG2 개폐와 새 Python → MuJoCo 파지의 재현 방법을 저장소 루트 README에 정리한다.

현재 검증 범위에는 MoveIt 궤적을 Gazebo에서 실행·기록하고 MuJoCo에서 재생하는 경로와 `PickEnv`가 포함된다. 내려놓기, MoveIt → MuJoCo 직접 제어, 실기 연동, 정책 학습과 볼트 체결은 별도 작업이다.

실행한 명령, 의존성 버전, 수치 결과를 [검증 기록](docs/validation.md)에 남긴다. 검증하지 못한 항목은 막힌 단계와 오류를 기록한다. 공유용 Git 변경에는 소스와 필요한 문서만 포함하고, 원격 게시와 공유는 사용자가 대상과 권한을 지정한 뒤 진행한다.
