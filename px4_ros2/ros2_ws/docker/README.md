# Raspberry Pi 5에서 ROS 2 Humble 이미지 만들기

64비트 Linux가 설치된 Raspberry Pi 5에서 Git, Bash, tar와 Docker를 준비한다.
컨테이너는 Ubuntu 22.04 기반 ROS 2 Humble을 사용한다. 호스트에 ROS 2를 별도로 설치할 필요는 없다.
이미지는 탑재 애플리케이션용이다. SD 카드 OS 설치와 PX4 펌웨어 설치는 별도 단계다.

## 처음 내려받을 때

```bash
git clone https://github.com/sdfkjsdf/swarm_fixed_wing_collision_avoidance.git
cd swarm_fixed_wing_collision_avoidance
bash px4_ros2/ros2_ws/docker/build_pi.sh
```

기존 저장소에서는 필요한 커밋으로 이동한 후 마지막 명령만 실행한다.
기본값은 현재 체크아웃한 `HEAD`다. 저장하지 않은 변경이나 실험 폴더는 빌드에 포함되지 않는다.
이미지 이름은 `collision-avoidance:<커밋 앞 12자리>-arm64`이며 `--tag`로 바꿀 수 있다.
기존과 다른 태그를 사용하면 이전 이미지도 유지할 수 있다.

빌드 뒤에는 네트워크를 끈 임시 컨테이너에서 ARM64 플랫폼, 두 ROS 메시지,
실행 파일과 공유 라이브러리 연결을 확인한다. 마지막에 `Verified`와 이미지 이름이 나오면 통과다.
기체·장치 연결과 운용 프로그램 실행은 이 점검에서 제외된다.

## 2026년 12월 12일 탑재 소스로 다시 빌드할 때

저장소 최상위에서 실행한다. 전체 이력이 있는 복제본에 해당 커밋이 있어야 한다.

```bash
bash px4_ros2/ros2_ws/docker/build_pi.sh \
  --revision 38f288ee4d7a75484789449d06664b7ae14c0dae
```

당시의 패키지와 의존성 버전을 선택하고 현재의 Docker 제작 절차를 사용한다.
기본 이미지와 시스템 패키지는 빌드 시점에 따라 달라진다. 과거 실행 파일과의 바이트 단위 일치,
실험용 계측 변경, 현장 설정 복원은 보장하지 않는다.

## 외부 소스와 네트워크

[버전 목록](../px4_dependencies.repos)에서 선택한 커밋의 주소와 버전을 읽는다.
`px4_msgs`는 `EstimatorTrajectoryBelief.msg`가 들어 있는 프로젝트용 저장소가 필요하다.
`px4-ros2-interface-lib`에서는 `px4_ros2_cpp`를 빌드한다. 각 저장소의 고정 커밋을
일시적으로 받아 필요한 소스만 복사한다. 접근이 제한된 저장소는 해당 계정의 읽기 권한이 필요하다.
전체 개발 환경용 `px4_ros_com`, PX4 펌웨어, 시뮬레이터와 DDS Agent는 이 이미지의 빌드 대상에서 제외한다.

이미 두 저장소를 복원했다면 `--deps-src`에 두 폴더가 들어 있는 디렉터리를 지정한다.
아래와 같이 `--prepare-only`를 붙이면 Docker가 없는 PC에서도 새 폴더에 빌드 자료만 준비할 수 있다.

```bash
bash px4_ros2/ros2_ws/docker/build_pi.sh \
  --deps-src "$HOME/workspace/swarm-fixed-wing/ros2_ws/src" \
  --prepare-only "$HOME/pi-build"
```

준비한 폴더 전체를 파이로 옮긴 뒤 그 안에서 `bash docker/build_context.sh`를 실행한다.
이 단계에서는 Git을 사용하지 않는다. ROS 기본 이미지와 Ubuntu·ROS 패키지를 받으려면 인터넷이 필요하다.
빌드 중에는 병렬 컴파일을 기본 2개로 제한한다.
