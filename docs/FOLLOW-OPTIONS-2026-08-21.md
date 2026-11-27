# Ø2-02's sensors, and how a follow-me could find Bill without the remote

*Research brief, 2026-08-21: three independent sweeps (official specs, community follow implementations, on-dog compute), then a synthesis that states only what a sweep marked verified or likely and says where they disagreed. Bill: "does 02 have a camera/Vision?... we can get into that later." This is the 'later' material.*

1. Camera
Yes. Every Go2, PRO included, has one forward camera: 1280x720, 100° horizontal x 56° vertical, 15 Hz per Unitree's SDK doc; the brochure's "120°" is marketing. With SDK access it is reachable four ways: H.264 RTP multicast 230.1.1.1:1720; JPEG stills via the "videohub" RPC GetImageSample (stalls with error 3104 when looped); DDS topic rt/frontvideostream (H.264 720p/360p/180p, ~33 Hz, measured on an EDU; likely); and WebRTC via unitree_webrtc_connect (PRO, firmware 1.1.1). Also aboard: 4D LiDAR (L1, 360°x90°, on 2023 units), IMU, mic, speaker, front lamp and the UWB "tracking module". No ultrasonics. No Jetson: one RK3588S (6 TOPS NPU, 8 GB) runs locomotion, LiDAR/SLAM, video hub, WebRTC and voice together.

2. Locating you without the remote, least new hardware first
A. Camera person-tracking, nothing new. External PC over Wi-Fi: WebRTC frames -> YOLO "person" -> velocity. PRO precedents: sammirgit/go2-webrtc-teleop (fw 1.1.11, YOLO11, joystick topic) and BeBecpp/DimOs_Windows (YOLO + Kalman/IoU/HSV re-ID); yrn-dev follows with VideoClient + MediaPipe Pose + SportClient. On the dog itself the same loop can take DDS video instead of Wi-Fi. The one measured off-board PRO pipeline: 33.9 ms network, 1.75 s total reaction (likely). On-dog NPU inference has zero precedent; Rockchip's RK3588 int8 figure (yolov8n 73.5 fps, single core) exceeds the 15 Hz camera, but whether the dog's kernel ships rknpu/librknnrt is unverified.
B. LiDAR leg/torso tracking, nothing new, needs the DDS cloud. CuteCar384/unitree-go2-follow: /utlidar/cloud_deskewed -> 0.08-0.85 m slice -> DBSCAN -> Kalman + PID at 0.65 m -> SportClient.Move; target must be seeded. Over WebRTC the LiDAR only arrives as the compressed voxel map.
C. UWB companion tag, one small part. PRO carries the tracking base; rt/uwbstate gives distance_est/orientation_est, orisharabi's follower drives on that alone, and stock ISS 2.0 side-follow returns (M twice, 1.5/3.0 m/s). Distributor listing ("Follow Me Remote, UWB board required") and whether the tag is sold alone: unverified.
D. RGB-D camera + Jetson add-on, most hardware: Gorilla79, erib001 and BOLT all follow this way on EDU-class rigs.
No project follows the phone (GPS/BLE); the app has no remote-free follow mode.

3. Disagreements and gaps
- FOV 120° (brochure, QRE) vs 100°x56° (SDK); frame rate 15 Hz (Unitree) vs 30 fps (New Atlas) vs "1080p @ 15" (QRE). SDK taken as authoritative.
- LiDAR L1 (2023 manual) vs L2 (current product page): **Bill confirms L2** (2026-08-21).
- RK3588S: sweep 2 could not reach DARKNAVY (unverified); sweep 3 confirmed via two teardown mirrors.
- Multicast 230.1.1.1:1720: sweep 1 read Unitree's page directly; sweeps 2/3 only had secondhand quotes (likely).
- Unverified: whether the tag normally ships in the PRO box; stock firmware's NPU use or CPU load (the only profile is the G1, not Go2); that the "utrack" service is the UWB tracker. robotsguide's "AI-vision follow" line contradicts Unitree's manuals.

Sources
https://support.unitree.com/home/en/developer/Multimedia_Services
https://static.generation-robots.com/media/brochure-unitree-go2-fr.pdf
https://www.unitree.com/go2
https://www.unitree.com/mobile/L2/
https://physical-computing-lab.net/wp-content/uploads/Go2-User-Manual.pdf
https://physical-computing-lab.net/wp-content/uploads/Go2-Companion-Remote-Control.pdf
https://github.com/unitreerobotics/unitree_sdk2
https://github.com/unitreerobotics/unitree_sdk2_python
https://github.com/unitreerobotics/unitree_sdk2_python/issues/102
https://github.com/unitreerobotics/unitree_sdk2_python/issues/116
https://forum.mybotshop.de/t/unitree-go2-trouble-subscribing-to-unitree-go2-camera-topic/1438
https://forum.mybotshop.de/t/unitree-go2-pro-video-transmission/1311
https://github.com/Unitree-Go2-Robot/go2_robot/issues/10
https://github.com/legion1581/unitree_webrtc_connect
https://github.com/legion1581/go2_python_sdk
https://github.com/sammirgit/go2-webrtc-teleop
https://github.com/BeBecpp/DimOs_Windows
https://github.com/yrn-dev/Unitree-Go2-Vision-Based-Autonomous-Follower
https://github.com/orisharabi/unitree-go2-follow-system
https://github.com/CuteCar384/unitree-go2-follow
https://github.com/Gorilla79/Unitree_go2_human_following
https://github.com/erib001/autonomous_robot_following
https://github.com/sahillarious/BOLT
https://github.com/abizovnuralem/go2_ros2_sdk
https://note.com/tsux_com/n/n6c964710cccc
https://www.eefocus.com/article/1823167.html
https://www.163.com/dy/article/JT4JG28J0511AJLQ.html
https://boschko.ca/unitree-go2-rce/
https://arxiv.org/html/2509.14139v3
https://www.docs.quadruped.de/projects/go2/html/Overview_1.html
https://www.docs.quadruped.de/projects/go2/html/controller.html
https://github.com/airockchip/rknn_model_zoo
https://github.com/alebal123bal/khadas_yolov8n_multithread
https://link.springer.com/chapter/10.1007/978-3-032-29254-4_11
https://newatlas.com/robotics/review-unitree-go2-pro-quadruped-robot/
https://survey.crkennedy.com.au/products/utfolrem-go2/unitree-follow-me-remote-for-go2---uwb-board-required--
https://robotsguide.com/robots/go2