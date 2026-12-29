JEEVAN SCAN

START (practice mode, no drone needed)
1. Extract the whole zip first. Do not run anything from inside the zip.
2. Windows: double-click start_windows.bat
   Mac/Linux: open a terminal in this folder and run  sh start_mac_linux.sh
3. The browser opens. Click Launch Drone Simulator, then Start SAR Flight, then OK.
Keep the black window open and the browser tab visible while flying.
Do not open web/dashboard.html directly: it then runs without the drone program.
Needs Python 3.9+ and internet (the dashboard downloads its 3D library).

FILES (folder jeevan)
config.py      settings and safety limits
drone_mock.py  practice drone
drone_px4.py   real flight controller (PX4)
winch.py       sensor pod winch
radar.py       breathing radar
thermal.py     thermal camera and body-heat classifier
rgb.py         visible camera and person recognition
lidar.py       LiDAR, mapping, obstacle check
fusion.py      combines the sensors
world.py       random practice site
payload.py     joins the sensors together
controller.py  dashboard commands
safety.py      failsafes and return home
search.py      search, obstacle avoidance, inspecting targets
server.py      web server
web/link.js    connects the dashboard to the program

REAL HARDWARE (untested; simulate in PX4 first, propellers off for first checks)
pip install mavsdk pyserial numpy opencv-python
python run.py --drone serial:///dev/ttyACM0:921600 --winch --radar /dev/ttyACM1 --thermal 0 --rgb 1 --lidar 56301

TESTS
python tests/test_all.py

NEW FEATURES
- Net Loss button: 3 s hold alerts, 6 s climb 5 m, 10 s return home. Press again (or Restore) to reconnect.
- Triple-Loss button (practice drone only): no network, GPS or battery; retraces its path home and lands.
  A real drone that loses GPS is told to LAND; it has no GPS-free navigation in this program.
- Rescue priority: P1 breathing + seen by a camera, P2 one strong clue, P3 weak sighting.
- Victim Report button (bottom bar): downloads victim_report.csv.
- AI person detection on your laptop webcam (picture only, the practice drone ignores it):
    pip install opencv-python numpy
    python run.py --rgb 0 --model yolov8n.onnx
  You must get the yolov8n.onnx model file yourself and check its licence.

WHAT IS REAL (say this to judges)
  Real and tested here : flight and safety logic on a practice drone, the web link, the reports.
  Simulated            : drone, people, thermal, camera sightings, breathing radar, LiDAR.
  Written, never tried : PX4 flight, real thermal/radar/LiDAR/winch drivers, YOLO with a real model.
  Not built            : SLAM, seeing through rubble, snag or swing control of the pod.
  For the net-loss steps to work on a real drone, run this program on a computer ON the drone.

OPTIONS
  python run.py --realistic              practice at 5 m/s with real winch speed
  python run.py --rgb 0                  webcam with OpenCV's built-in detector (upright people only)
  python run.py --host 0.0.0.0 --cert cert.pem --key key.pem      encrypted, for other devices
  python score.py with_people_folder without_people_folder        measure the detector on your photos

TEST THE FLIGHT CODE IN PX4'S SIMULATOR (needs Linux or WSL; not done yet)
  Install PX4, run:  make px4_sitl gz_x500     then:  pip install mavsdk
  python run.py --drone udpin://0.0.0.0:14540

RECORDS
  The "records" folder keeps findings.csv and mission_log.txt. Reset does not delete them.

SECOND LOOK
If the drone is over a sighting and sees no body shape, but warmth below is uneven, stands out from the
surroundings and there is no fire within 2 m, it lowers the pod and listens with the radar. Breathing counts
only if two readings agree, then the drone moves 0.8 m and listens once more. Radar-only finds are marked
UNCONFIRMED (P3 if the second spot hears nothing). With low battery only one reading is taken and it says so.
With a real drone it does not lower the pod itself: it tells the operator what it sees.

NEEDS A CREW
Places it could not check are listed on the right of the screen, in the Victim Report CSV and in
records/findings.csv (NOT_CHECKED). Unconfirmed: send a crew after the confirmed victims.
In findings.csv, if an id appears twice with the same flight time, the last row is the current one.

THE POD AND FIRE
The pod is not lowered within 3 m of anything over 60 C (FIRE_KEEP_OUT_M in config.py). If a person is near a fire,
the drone first moves 1.2 m to the far side and listens from there. If that is still too close, the place is on the
crew list, marked URGENT when a body shape was seen.

SEARCH AREA
The "Search Area" button flies back-and-forth lines over a rectangle north and east of the launch point.

BUILT-IN PX4 STAND-IN (nothing to install)
python run.py --drone fake                 fly the real flight code (drone_px4.py) against a pretend PX4
python run.py --drone fake --fault rc      an RC pilot takes over 8 s after take-off
python run.py --drone fake --fault gps     GPS is lost
python run.py --drone fake --fault battery battery falls to 14%
It checks this program's logic. It is NOT PX4 and does not replace the real simulator or a flight.

PX4 SIMULATOR WITH PRACTICE PEOPLE
python3 run.py --drone udpin://0.0.0.0:14540 --sim-sensors
Every person and reading is invented. Never use --sim-sensors with a real drone.

PRACTICE MAPS
Every Reset makes a new random site: 1 to 7 people (alone, in pairs or threes, or none close together), lying in
any direction, with 0 to 2 fires, 0 to 3 debris piles and 2 to 5 buildings. --seed repeats the same series.
The radar can count people heard from one spot but not say where each lies, so someone can be listed twice.
Such records usually say "may be the same person as T-..": check before counting victims.

