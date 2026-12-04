# 중소공장 자율주행 운반 로봇 (AMR)

공장 안에서 자재를 운반하고, 작업대 높이에 맞춰 적재 위치를 조절하기 위해 이동형 로봇과 리프트를 결합한 4인 팀 캡스톤입니다. 팀은 ROS 2 주행, 리프트, 작업자 조작 화면을 하나의 시제품에 통합했습니다.

[팀 시연 영상](https://www.youtube.com/watch?v=TZNeZHwiGjE) · [박지호의 구현 근거](#amr-personal-contribution) · [구성별 코드](#amr-source-map) · [개발환경 기록](#amr-development)

## 팀 프로젝트

| 항목 | 내용 |
| --- | --- |
| 프로젝트 기간 | 2023.05.01–2024.07.24 (기존 저장소 기록) |
| 팀원 | [박지호](https://github.com/JJo-0), [이건원](https://github.com/leegunwon), 조성우, 장영도 |
| 기술 | ROS 2 · Python/PyQt5 · 시리얼 통신 · Docker |
| 하드웨어 | 대차형 이동 플랫폼, 높이 조절 리프트, Raspberry Pi 계열 개발 환경 |

[![중소공장 자율주행 로봇 시연 영상 미리보기](https://i.ytimg.com/vi/TZNeZHwiGjE/hqdefault.jpg)](https://www.youtube.com/watch?v=TZNeZHwiGjE)

한국공학대학교 AML 연구실 채널에 공개된 팀 시연입니다. 영상은 팀 시제품의 동작을 보여주며, 개인 기여의 범위는 아래 코드 변경으로 확인할 수 있습니다.

<a name="amr-personal-contribution"></a>

## 박지호의 구현 근거: 리프트 조작 화면과 통신

기존 PyQt 조작 화면에서 리프트 명령을 보내고 장치 상태를 확인하는 부분을 개선했습니다. 시리얼 초기화와 명령 처리를 정리하고, 장치 상태를 별도 스레드에서 읽으며 연결·전송 오류를 기록하도록 변경했습니다.

**화면 조작 → 리프트에 명령 전송 → 장치 상태 수신 → 통신 오류 기록**

- [본인이 수정한 커밋: 변경 전후 비교](https://github.com/JJo-0/AMR_Proj/commit/13c06da72c2599b244adabd3ad8578ba429f113e)
- [현재 저장소의 팀 통합 GUI 코드](Proj/etc/touch_gui/std_GUI.py)
- [다른 프로젝트와 연구 이력](https://jjo-0.github.io/about/)

공개 커밋으로 확인할 수 있는 개인 작업은 위 GUI·시리얼 변경입니다. 로봇 주행 알고리즘, 리프트 기구, 전체 시스템 성과는 이 커밋의 개인 성과로 제시하지 않습니다.

<a name="amr-source-map"></a>

## 구성별 코드

| 구성 | 바로 가기 | 볼 수 있는 내용 |
| --- | --- | --- |
| 조작 화면·리프트 | [통합 GUI](Proj/etc/touch_gui/std_GUI.py) · [GUI 작업 기록](Proj/etc/touch_gui/) | 수동 조작, 리프트 명령, 장치 상태 표시와 통신 |
| ROS 2 주행 | [ROS 2 소스 스냅샷](Proj/dev-0716/src/) · [드라이버](Proj/driver/) | 팀이 다룬 ROS 2 소스와 드라이버 구성을 확인하는 경로 |
| 임베디드 통신 | [micro-ROS 작업 기록](com_proj/Micro_Ros_versions/) | 팀의 micro-ROS 버전별 작업 자료 |
| 실기기 시연 | [팀 시연 영상](https://www.youtube.com/watch?v=TZNeZHwiGjE) | AMR과 리프트를 결합한 시제품 |

<a name="amr-development"></a>

## 개발환경 기록

| 환경 | 저장소 경로 |
| --- | --- |
| ROS 2 Foxy | [설정 안내](foxy/.devcontainer/README.md) · [Dev Container 설정](foxy/.devcontainer/devcontainer.json) |
| ROS 2 Humble | [Dev Container 설정](humble/.devcontainer/devcontainer.json) |
| Raspberry Pi 5 / Foxy | [설정 안내](rasp5_foxy/.devcontainer/README.md) · [Dev Container 설정](rasp5_foxy/.devcontainer/devcontainer.json) |

기존 README에 기록된 장비는 Raspberry Pi 4·5, Jetson AGX Xavier, Intel N100 미니 PC 및 Intel 데스크톱입니다. 저장소에는 여러 시점의 개발 스냅샷이 있으며, 위 링크는 당시 환경의 참고 자료입니다. 시연에서 사용한 정확한 코드 버전과 현재 장비에서의 빌드·구동은 다시 검증하지 않았습니다. 기존 설치 설명은 [이전 README](https://github.com/JJo-0/AMR_Proj/blob/82c07a2292b48d80d264629dbba60cde0cc02cc5/README.md)에서 볼 수 있습니다.
