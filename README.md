# Robotic-Tank
A tracked robot with a pan/tilt camera, driven from a web page with live video. Runs on a Raspberry Pi 4.

## Items Required
* [Devastator Tank Mobile Robot Platform](https://www.amazon.com/dp/B014L1CF1K/ref=twister_B07YKSF8N7?_encoding=UTF8&th=1)
* [L298N Motor Drive Controller Board Module](https://www.amazon.com/Qunqi-Controller-Module-Stepper-Arduino/dp/B014KMHSW6/ref=asc_df_B014KMHSW6/?tag=hyprod-20&linkCode=df0&hvadid=167139094796&hvpos=&hvnetw=g&hvrand=8299905979766944063&hvpone=&hvptwo=&hvqmt=&hvdev=c&hvdvcmdl=&hvlocint=&hvlocphy=9021712&hvtargid=pla-306436938191&psc=1)
* [Raspberry PI Night Vision Camera](https://www.amazon.com/Raspberry-Camera-Webcam-OV5647-Adjustment/dp/B08QFM8TVV/ref=sr_1_1?crid=1AK0GBTKWLG6K&keywords=night+vision+camera+raspberry+pi&qid=1692113148&s=financial&sprefix=night+vision+camera+ras%2Cfinancial%2C99&sr=1-1)
* [Compact Battery Pack](https://www.amazon.com/EnergyQC-Portable-Ultra-Compact-Compatible-More-Black/dp/B0B12721V3/ref=sr_1_15?hvadid=174280170623&hvdev=c&hvlocphy=9021712&hvnetw=g&hvqmt=e&hvrand=5657593413140322175&hvtargid=kwd-1670787748&hydadcr=24659_9648993&keywords=usb%2Bbattery%2Bpack&qid=1691595030&sr=8-15&th=1)
* Raspberry Pi 4
* 2 servo motors (pan and tilt)
* 3D printed camera mount: [part A](hardware/camera_mount_A.stl), [part B](hardware/camera_mount_B.stl)

## Wiring
### Wiring with breadboard
<img width="1049" alt="Screenshot 2023-08-15 at 11 13 35 AM" src="https://github.com/ChalmersPhua00/Raspberry-Pi-4-Robotic-Tank/assets/107158272/210f5ba8-1a1e-4f4a-b8df-810a26f585cf">

### Wiring without breadboard (Recommended)
| Servo  | Pi4 |
| ------------- | ------------- |
| GND  | Pin 20 |
| VCC  | Pin 4 |
| Signal (up/down)  | GPIO12 |
| Signal (left/right)  | GPIO13 |

| L298N  | Pi4 |
| ------------- | ------------- |
| ENA  | GPIO25 |
| IN1  | GPIO4 |
| IN2  | GPIO17 |
| IN3  | GPIO27 |
| IN4  | GPIO23 |
| ENB  | GPIO22 |
| GND  | Pin 6 + 12V Power Connector (Soldered) |
| +12V  | 12V Power Connector |

## Setup
Needed once per Pi, on Raspberry Pi OS Bookworm (64-bit). Connect the camera, join the Pi to a Wi-Fi network with
internet access (with a screen, or in Raspberry Pi Imager), then:
```
git clone https://github.com/ChalmersPhua00/Robotic-Tank.git
cd Robotic-Tank
./setup.sh
```
`setup.sh` creates `.venv`, installs the Python packages in it and downloads the face model into `models/`.
The camera library, GPIO daemon and Wi-Fi tools come from apt, because they belong to the operating system.
It also makes the robot start at every boot. Nothing moves until you press Start.

## Connecting
Switch the robot on, wait 1 to 2 minutes, and use either way. `setup.sh` prints both links, with the access key,
and the Wi-Fi password. Open the full link once on each device; after that the browser remembers the key.
To see them again, run `./setup.sh` again (this restarts the program, so not while driving).

| | Connect your device to | Open |
| --- | --- | --- |
| Same network | The Wi-Fi the Pi is on | `http://raspberrypi.local:8080` |
| Robot's own Wi-Fi, no router or internet needed | `RoboTank` | `http://10.42.0.1:8080` |

* Both work at the same time. The Pi has one radio, so its own Wi-Fi uses the channel of the network it joined.
* To choose your own Wi-Fi password (8 characters or more), run this and restart the Pi:
  `sudo nmcli connection modify robotank-hotspot wifi-sec.psk "NEW PASSWORD"`
* `RoboTank` may be reported as having no internet. Stay connected to it anyway. If the page does not load on a phone,
  turn off mobile data.
* While a device is connected to `RoboTank`, the Pi does not go looking for other networks. It joins a known one within
  about two minutes after the last device leaves.
* If the Pi joins a 5 GHz network on a restricted (DFS) channel, `RoboTank` may not start. Use 2.4 GHz instead.

Turn it off with **Shut down** on the page and wait 10 seconds before cutting the power.

```
sudo systemctl stop robotank       # stop the program (start / restart work too)
journalctl -u robotank -e          # its messages
sudo systemctl disable --now robotank robotank-hotspot   # no longer start at boot
```

## Driving
**The first time, put the tank on a stand with its tracks off the ground.** Press Start and try each direction gently.
If something moves the wrong way, reverse it under Settings.

| | Keyboard | Gamepad |
| --- | --- | --- |
| Start / stop | Enter / Space | Start / B |
| Drive and steer | WASD, any combination | Left stick |
| Camera | Arrow keys, or click the picture | Right stick |
| Centre camera | C | Y |
| Zoom (digital, up to 4x) | - / + | |
| Speed limit | Z / X | |
| Manual / Track face / Follow me | 1 / 2 / 3 | |
| Snapshot | P | |

The on-screen sticks work with a mouse or by touch.

* **Track face** moves only the camera.
* **Follow me** also drives the tank. There is no obstacle sensor, so keep a finger on Space.
* **Snapshot** (P) saves the current picture to the Downloads folder of the device you are using.

Some browsers only allow gamepads on secure pages. If yours is not detected, run
`ssh -L 8080:localhost:8080 <user>@<pi>` and open `http://localhost:8080` instead.

The picture is also available at `/stream.mjpg?key=...` (for VLC or OpenCV) and `/snapshot.jpg?key=...`.
Traffic is not encrypted. Do not forward the port to the internet; use a VPN such as Tailscale.

### Files the robot writes
* `config.local.json`: the access key, and every setting you changed from its default. Delete it to reset both.
* `state.json`: the last camera position, so the camera does not jerk at the next start.

## Safety
* Nothing moves until you press Start.
* The tank stops if the browser is silent for 0.4 s, for example when it drives out of Wi-Fi range.
* If the program itself dies, a script inside the GPIO daemon cuts the motors after about 0.5 s.
* Camera speed, acceleration and range are limited to protect the printed mount.

## Development
Stop the running copy first: `sudo systemctl stop robotank`
```
./run.sh --no-gpio               # real camera, motors and servos untouched
./run.sh --no-gpio --no-camera   # no hardware used
.venv/bin/python -m unittest     # motion and safety tests
```
| File | Purpose |
| --- | --- |
| `robotank/config.py` | Wiring and default settings |
| `robotank/controller.py` | 50 Hz control loop, tracking and follow logic |
| `robotank/drive.py`, `gimbal.py` | Smooth track and camera motion |
| `robotank/hal.py` | GPIO access and motor cut-off |
| `robotank/vision.py` | Camera, video and face detection |
| `robotank/server.py`, `web/` | Web server and page |
| `system/robotank-hotspot` | Keeps the robot's own Wi-Fi running |
| `hardware/` | 3D models of the camera mount |

The original single-file scripts (2023 to 2025) are in the git history, up to commit `a21e561`.
