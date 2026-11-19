#!/usr/bin/env bash
# Ubuntu 22.04(Humble)에서 Jazzy RViz 를 Docker 컨테이너로 쓰기 위한 준비. 호스트의 Humble 은 건드리지 않는다.
D=$(cd "$(dirname "$0")" && pwd)
if ! command -v docker >/dev/null 2>&1; then          # Docker 가 없으면 안내만 하고 끝냄 (자동 설치 안 함)
  echo "Docker 가 없습니다. 공식 설치 문서대로 먼저 설치하세요:"
  echo "  https://docs.docker.com/engine/install/ubuntu/   (apt 저장소 방식)"
  echo "설치 후:  sudo usermod -aG docker \$USER  -> 로그아웃/로그인(또는 재부팅) 후 이 스크립트를 다시 실행"
  exit 1
fi
if ! docker info >/dev/null 2>&1; then                 # 그룹 권한이 없으면 안내
  echo "docker 를 쓸 권한이 없습니다. sudo usermod -aG docker \$USER 후 로그아웃/로그인 하세요."; exit 1
fi
docker build -t limo-viz-jazzy "$D"                    # Dockerfile 로 작은 이미지 빌드 (처음 약 3~4GB 내려받음)
echo "준비 끝. 다음: bash start.sh"
