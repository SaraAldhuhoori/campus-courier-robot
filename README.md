# Campus Courier Robot

An autonomous navigation script for the **Rosmaster** robot designed to travel from Station 1 to a blue cone at Station 2 inside a narrow workspace while maintaining safe obstacle clearances.

## 🛠️ Hardware & Software Stack
- **Platform:** Rosmaster Robot
- **Sensors:** YDLidar TG30, RGB Camera
- **Software:** Python 3, OpenCV, NumPy, `Rosmaster_Lib`

## ⚙️ Key Features
- **Target Tracking:** HSV-based blue cone detection with Gaussian smoothing.
- **Narrow-Corridor Navigation:** Clamped steering angles and conservative speed limits for tight environments.
- **Occlusion Handling:** Gentle forward re-acquisition routine when line of sight to the cone is temporarily blocked.
- **Stopping Threshold:** Automated stop using calibrated front LiDAR distance measurements.

## 📂 Project Structure
```text
campus-courier-robot/
├── README.md
├── requirements.txt
├── src/
│   └── campus_courier.py
└── media/
    └── (Add robot photos or demo GIFs here)
```

## ▶️ How to Run
```bash
pip install -r requirements.txt
python3 src/campus_courier.py
```
