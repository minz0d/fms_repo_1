# ESP32 모형 신호등

ESP32 Dev Module(WROOM-32 계열)에서 **빨강 10초 → 노랑 2초 → 초록 10초**를 반복한다. 초록 다음에는 바로 빨강으로 돌아간다. 업로드 후에는 보조배터리 USB 전원만으로 동작한다.

## 배선

일반 LED 3개를 사용하는 배선이다. LED의 `+` 쪽은 아래 GPIO에 330 Ω 저항을 직렬로 연결하고, `−` 쪽은 공통으로 ESP32의 `GND`에 연결한다.

| LED | GPIO |
| --- | --- |
| 빨강 | 27 |
| 노랑 | 26 |
| 초록 | 25 |

## Arduino IDE 없이 업로드

처음에는 아래 빌드 절차로 firmware/를 생성하거나 기존 배포본에서 firmware/를 복사한다.

Ubuntu에서 `flash.sh`가 있는 폴더를 연다. Python 3.10 이상과 `venv`가 필요하다. Ubuntu에서 `venv`가 없다면 `sudo apt install python3-venv`로 설치한다.

```bash
bash setup.sh
bash flash.sh
```

`setup.sh`는 처음 한 번 폴더 안의 `.venv`에 esptool을 설치한다. ESP32를 PC에 USB **데이터** 케이블로 연결하고 `flash.sh`를 실행하면, 잡힌 시리얼 포트가 하나일 때 자동 선택한다. 포트가 여러 개면 `bash flash.sh /dev/ttyUSB0`처럼 해당 포트를 지정한다. 이 명령은 ESP32의 기존 프로그램을 교체한다.

업로드가 끝나면 PC에서 USB를 빼고 보조배터리에 연결한다. 보드의 USB 포트로 전원을 공급한다. [ESP32-DevKitC 전원 구성](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html#power-supply-options)

## 점등 시간을 바꾸고 다시 빌드

`PinkyTrafficLights/PinkyTrafficLights.ino`의 `loop()`에서 `delay()` 값을 밀리초 단위로 바꾼다. 다시 빌드할 때는 [Arduino CLI](https://arduino.github.io/arduino-cli/latest/installation/)와 ESP32 코어가 필요하다. 포함된 펌웨어는 ESP32 코어 3.3.12로 빌드했다.

```bash
esp32_index=https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index --additional-urls "$esp32_index"
arduino-cli core install esp32:esp32@3.3.12 --additional-urls "$esp32_index"
bash build.sh
bash flash.sh
```

`build.sh`는 `firmware/`의 업로드용 파일을 갱신한다. 이 소스 묶음에는 스케치와 빌드·업로드 스크립트를 보관한다. [Arduino ESP32 코어](https://github.com/espressif/arduino-esp32/tree/3.3.12) · [esptool](https://pypi.org/project/esptool/5.3.1/)
