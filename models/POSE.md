# Person position overlay

The dashboard uses the original COCO detector to find people, then estimates legs in one higher-resolution crop. For widely separated people it uses a single wide pose pass. The Hailo-8 [YOLOv8s pose HEF](https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.20.0/hailo8/yolov8s_pose.hef) is stored as `yolov8s_pose_h8.hef` with SHA256 `456f96e5ed7674796d403d9fa24ff06e2aab37d274a846d6e5fff54da81d2859`. See the [Hailo model catalog](https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/public_models/HAILO8/HAILO8_pose_estimation.rst) and upstream [Ultralytics](https://github.com/ultralytics/ultralytics) project for model details and terms.

The dashboard estimates a standing person's bearing and range from the camera box and visible knee and ankle joints. Compatible LiDAR returns can refine the range. The projection depends on the camera mount and 16:9 crop. Range is approximate. Revalidate it after changes to the lens or mount.

## Follow mode

Follow combines camera bearing with distance from the wearable UWB tag. The Hailo-8 can also compare the appearance of people in the current Follow session. This requires the optional OSNet x1.0 model.

Run `python3 fetch_osnet.py` in this repository to download the [Hailo Model Zoo build](https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.20.0/hailo8/osnet_x1_0.hef). The installer verifies the SHA-256 digest and writes `models/osnet_x1_0.hef`. With the Hailo device free, run `python3 person_detector.py --check-reid` to test it with a synthetic image. The check does not use the camera or issue drive commands.

Start a new Follow session with the tag wearer alone in view. The worker learns a temporary reference from several clean frames. It compares new detections to that reference when another person appears or the track is interrupted. It discards the reference when the session ends. Descriptors stay on the Pi and are excluded from camera responses and traces. The trace reports match status and similarity scores.

Appearance and tag range cannot prove identity. Similar clothing, partial views and radio errors can cause ambiguity. Without an enrolled reference or model, only geometric association is available. A new session requires new enrollment.
