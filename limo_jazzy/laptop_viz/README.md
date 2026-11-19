# 노트북에서 LIMO 보기 (RViz + Goal Pose)

## 기본: 듀얼부팅 Ubuntu 22.04 + Docker (호스트는 Humble 그대로)
Jazzy는 Ubuntu 24.04용 apt 패키지만 공식 제공된다([출처: ROS 2 Jazzy 설치 문서](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) "available for Ubuntu Noble (24.04)"). 22.04에는 apt로 못 깔기에 **이 컨테이너 안에서만 Jazzy**를 쓰고, 호스트 Humble과는 섞이지 않는다.

1. 노트북을 LIMO와 **같은 와이파이**에 연결한다.
2. `git clone <저장소>` 후 `cd rpt-limo-jazzy && git checkout feature/limo-jazzy-port` (있으면 `git pull`), `cd limo_jazzy/laptop_viz`
3. `bash install_jazzy_docker.sh` (Docker가 없으면 [공식 설치](https://docs.docker.com/engine/install/ubuntu/) 안내가 나온다)
4. `bash start.sh` (안 보이면 `bash start.sh <LIMO_IP>`; 화면 오류면 `SOFTWARE_GL=1 bash start.sh`)
5. RViz 위쪽 **2D Pose Estimate**로 위치를 찍고, **2D Goal Pose** 또는 Nav2 패널로 목표를 보낸다.

터미널 확인: `docker run --rm --net=host -e ROS_DOMAIN_ID=53 limo-viz-jazzy bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic list"`

## 예비: Windows WSL2 (Ubuntu 24.04) + apt Jazzy
WSL에 Ubuntu 24.04를 깔고 `bash install_jazzy_native.sh`, `bash start_native.sh [LIMO_IP]`. 같은 와이파이의 LIMO를 보려면 Windows의 `%UserProfile%\.wslconfig`에 `[wsl2]` 아래 `networkingMode=mirrored`가 필요하다(Windows 11 22H2 이상, 적용은 `wsl --shutdown` 후). [출처: Microsoft WSL 네트워킹 문서](https://learn.microsoft.com/windows/wsl/networking#mirrored-mode-networking)

## 문제 해결
- **토픽이 안 보임**: 학교 와이파이가 멀티캐스트를 막는 경우다. `bash start.sh <LIMO_IP>`로 다시 실행한다.
- **방화벽**: `sudo ufw status`가 active면 `sudo ufw allow from <LIMO_IP>` 하거나 잠깐 `sudo ufw disable`로 확인한다.
- **클라이언트 격리**: 와이파이가 기기끼리 통신을 막으면(`ping <LIMO_IP>` 실패) 안 된다. 다른 망(폰 핫스팟)이나 Tailscale을 쓴다.

## LIMO 와이파이 IP 찾기
LIMO 화면 터미널에서 `hostname -I`. 또는 데스크탑에서 `tailscale ssh wego@100.74.196.60 hostname -I` (이번에 확인: 172.17.50.175).
