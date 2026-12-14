# Person position overlay

The dashboard uses the original COCO detector to find people, then estimates legs in one higher-resolution crop. For widely separated people it uses a single wide pose pass. The Hailo-8 [YOLOv8s pose HEF](https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.20.0/hailo8/yolov8s_pose.hef) is stored as `yolov8s_pose_h8.hef` with SHA256 `456f96e5ed7674796d403d9fa24ff06e2aab37d274a846d6e5fff54da81d2859`. See the [Hailo model catalog](https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/public_models/HAILO8/HAILO8_pose_estimation.rst) and upstream [Ultralytics](https://github.com/ultralytics/ultralytics) project for model details and terms.

The dashboard estimates a standing person's bearing and range from the camera box and visible knee and ankle joints. Compatible LiDAR returns can refine the range. The projection depends on the camera mount and 16:9 crop. Range is approximate. Revalidate it after changes to the lens or mount.

Follow person uses these estimates to command motion while armed. The separate map, LiDAR and proximity checks constrain motion. The tracker cannot verify identity and can acquire another person after a gap.
