# openrb-controller

OpenRB-150 기반 Pan-Tilt 제어 펌웨어 (Arduino / Dynamixel2Arduino)

> Firmware for Pan-Tilt control using OpenRB-150 and Dynamixel servos.

---

## 개요 / Overview

OpenRB-150 보드와 Dynamixel 서보 2개(Pan ID:1, Tilt ID:2)를 이용한 Pan-Tilt 제어 펌웨어입니다.  
SCAN / MANUAL / TRACK / IDLE 4가지 동작 모드를 지원하며, 시리얼 프레임 통신으로 상위 장치(Jetson 등)와 연동됩니다.

Firmware for controlling a Pan-Tilt mechanism with OpenRB-150 and two Dynamixel servos (Pan ID:1, Tilt ID:2).  
Supports four operating modes (SCAN / MANUAL / TRACK / IDLE) and communicates with a host device (e.g. Jetson) via a custom serial frame protocol.

---

## 하드웨어 / Hardware

| 항목 | 내용 |
|------|------|
| 컨트롤러 | ROBOTIS OpenRB-150 |
| 서보 | Dynamixel XL430-W250-T (Protocol 2.0) |
| Pan 서보 ID | 1 |
| Tilt 서보 ID | 2 |
| 통신 속도 | 1,000,000 bps (Dynamixel) |
| 상위 장치 연결 | Serial3 (115200 bps) |

---

## 소프트웨어 의존성 / Dependencies

- [Dynamixel2Arduino](https://github.com/ROBOTIS-GIT/Dynamixel2Arduino)
- Arduino SAMD Board Manager
- OpenRB-150 Board Manager

Arduino IDE → Tools > Board > Boards Manager에서 **Arduino SAMD** 및 **OpenRB** 검색 후 설치.

---

## 디렉토리 구조 / Directory Structure

```
openrb-controller/
├── src/
│   └── pantilt_openrb.ino   # 메인 펌웨어
└── README.md
```

---

## 동작 모드 / Operating Modes

| 모드 | 설명 |
|------|------|
| `IDLE` | 초기 대기 상태 |
| `SCAN` | Pan 축을 MIN↔MAX 범위에서 자동 왕복 스캔 |
| `MANUAL` | 버튼 입력 또는 직접 좌표 지정으로 수동 제어 |
| `TRACK` | 상위 장치에서 수신한 좌표로 실시간 추적 |

---

## 시리얼 프레임 / Serial Frame Protocol

### 수신 프레임 (Host → OpenRB, 11 bytes)

| Byte | 내용 |
|------|------|
| 0 | START (0xAA) |
| 1 | Mode |
| 2 | Button flags |
| 3~4 | Pan 목표 위치 (uint16 LE) |
| 5~6 | Tilt 목표 위치 (uint16 LE) |
| 7 | Scan step |
| 8 | Manual step |
| 9 | Checksum (byte 1~8 합산) |
| 10 | END (0x55) |

### 송신 프레임 (OpenRB → Host, 40 bytes)

Pan / Tilt 각각의 Moving, PWM, Current, Velocity, Position, Voltage, Temperature, HW Error 포함.

---

## 버튼 플래그 / Button Flags (Manual 모드)

| 플래그 | 값 | 동작 |
|--------|----|------|
| BTN_PAN_PLUS | 0x01 | Pan + |
| BTN_PAN_MINUS | 0x02 | Pan - |
| BTN_TILT_PLUS | 0x04 | Tilt + |
| BTN_TILT_MINUS | 0x08 | Tilt - |
| BTN_HOME | 0x10 | 센터(2047)로 복귀 |

---

## 시리얼 디버그 명령어 / Serial Debug Commands

USB Serial (115200 bps) 연결 후 사용 가능합니다.

```
p <0~4095>         PAN 위치 이동
t <0~4095>         TILT 위치 이동
pt <pan> <tilt>    PAN + TILT 동시 이동
home               센터(2047)로 복귀
```

---

## Pan-Tilt 범위 / Position Range

| 축 | MIN | CENTER | MAX |
|----|-----|--------|-----|
| Pan | 511 | 2047 | 3583 |
| Tilt | 1600 | 2047 | 2450 |

---

## 관련 레포지토리 / Related Repositories

| 레포 | 설명 |
|------|------|
| [jetson-controller](https://github.com/ojh999) | Jetson 측 제어 코드 |
| [xybo-controller](https://github.com/ojh999) | 자이보 제어 코드 |
| openrb-controller | OpenRB-150 펌웨어 (현재) |

---

## 라이선스 / License

MIT License