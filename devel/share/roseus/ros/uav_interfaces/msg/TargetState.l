;; Auto-generated. Do not edit!


(when (boundp 'uav_interfaces::TargetState)
  (if (not (find-package "UAV_INTERFACES"))
    (make-package "UAV_INTERFACES"))
  (shadow 'TargetState (find-package "UAV_INTERFACES")))
(unless (find-package "UAV_INTERFACES::TARGETSTATE")
  (make-package "UAV_INTERFACES::TARGETSTATE"))

(in-package "ROS")
;;//! \htmlinclude TargetState.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass uav_interfaces::TargetState
  :super ros::object
  :slots (_header _valid _track_id _source _azimuth_body_rad _elevation_body_rad _range_m _confidence _lon_deg _lat_deg _alt_m _ve_mps _vn_mps _vd_mps _data_timestamp_ms ))

(defmethod uav_interfaces::TargetState
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:valid __valid) nil)
    ((:track_id __track_id) 0)
    ((:source __source) 0)
    ((:azimuth_body_rad __azimuth_body_rad) 0.0)
    ((:elevation_body_rad __elevation_body_rad) 0.0)
    ((:range_m __range_m) 0.0)
    ((:confidence __confidence) 0.0)
    ((:lon_deg __lon_deg) 0.0)
    ((:lat_deg __lat_deg) 0.0)
    ((:alt_m __alt_m) 0.0)
    ((:ve_mps __ve_mps) 0.0)
    ((:vn_mps __vn_mps) 0.0)
    ((:vd_mps __vd_mps) 0.0)
    ((:data_timestamp_ms __data_timestamp_ms) 0.0)
    )
   (send-super :init)
   (setq _header __header)
   (setq _valid __valid)
   (setq _track_id (round __track_id))
   (setq _source (round __source))
   (setq _azimuth_body_rad (float __azimuth_body_rad))
   (setq _elevation_body_rad (float __elevation_body_rad))
   (setq _range_m (float __range_m))
   (setq _confidence (float __confidence))
   (setq _lon_deg (float __lon_deg))
   (setq _lat_deg (float __lat_deg))
   (setq _alt_m (float __alt_m))
   (setq _ve_mps (float __ve_mps))
   (setq _vn_mps (float __vn_mps))
   (setq _vd_mps (float __vd_mps))
   (setq _data_timestamp_ms (float __data_timestamp_ms))
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:valid
   (&optional (__valid :null))
   (if (not (eq __valid :null)) (setq _valid __valid)) _valid)
  (:track_id
   (&optional __track_id)
   (if __track_id (setq _track_id __track_id)) _track_id)
  (:source
   (&optional __source)
   (if __source (setq _source __source)) _source)
  (:azimuth_body_rad
   (&optional __azimuth_body_rad)
   (if __azimuth_body_rad (setq _azimuth_body_rad __azimuth_body_rad)) _azimuth_body_rad)
  (:elevation_body_rad
   (&optional __elevation_body_rad)
   (if __elevation_body_rad (setq _elevation_body_rad __elevation_body_rad)) _elevation_body_rad)
  (:range_m
   (&optional __range_m)
   (if __range_m (setq _range_m __range_m)) _range_m)
  (:confidence
   (&optional __confidence)
   (if __confidence (setq _confidence __confidence)) _confidence)
  (:lon_deg
   (&optional __lon_deg)
   (if __lon_deg (setq _lon_deg __lon_deg)) _lon_deg)
  (:lat_deg
   (&optional __lat_deg)
   (if __lat_deg (setq _lat_deg __lat_deg)) _lat_deg)
  (:alt_m
   (&optional __alt_m)
   (if __alt_m (setq _alt_m __alt_m)) _alt_m)
  (:ve_mps
   (&optional __ve_mps)
   (if __ve_mps (setq _ve_mps __ve_mps)) _ve_mps)
  (:vn_mps
   (&optional __vn_mps)
   (if __vn_mps (setq _vn_mps __vn_mps)) _vn_mps)
  (:vd_mps
   (&optional __vd_mps)
   (if __vd_mps (setq _vd_mps __vd_mps)) _vd_mps)
  (:data_timestamp_ms
   (&optional __data_timestamp_ms)
   (if __data_timestamp_ms (setq _data_timestamp_ms __data_timestamp_ms)) _data_timestamp_ms)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; bool _valid
    1
    ;; uint32 _track_id
    4
    ;; uint8 _source
    1
    ;; float32 _azimuth_body_rad
    4
    ;; float32 _elevation_body_rad
    4
    ;; float32 _range_m
    4
    ;; float32 _confidence
    4
    ;; float64 _lon_deg
    8
    ;; float64 _lat_deg
    8
    ;; float32 _alt_m
    4
    ;; float32 _ve_mps
    4
    ;; float32 _vn_mps
    4
    ;; float32 _vd_mps
    4
    ;; float64 _data_timestamp_ms
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; bool _valid
       (if _valid (write-byte -1 s) (write-byte 0 s))
     ;; uint32 _track_id
       (write-long _track_id s)
     ;; uint8 _source
       (write-byte _source s)
     ;; float32 _azimuth_body_rad
       (sys::poke _azimuth_body_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _elevation_body_rad
       (sys::poke _elevation_body_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _range_m
       (sys::poke _range_m (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _confidence
       (sys::poke _confidence (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float64 _lon_deg
       (sys::poke _lon_deg (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _lat_deg
       (sys::poke _lat_deg (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float32 _alt_m
       (sys::poke _alt_m (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _ve_mps
       (sys::poke _ve_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _vn_mps
       (sys::poke _vn_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _vd_mps
       (sys::poke _vd_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float64 _data_timestamp_ms
       (sys::poke _data_timestamp_ms (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; bool _valid
     (setq _valid (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; uint32 _track_id
     (setq _track_id (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; uint8 _source
     (setq _source (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; float32 _azimuth_body_rad
     (setq _azimuth_body_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _elevation_body_rad
     (setq _elevation_body_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _range_m
     (setq _range_m (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _confidence
     (setq _confidence (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float64 _lon_deg
     (setq _lon_deg (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _lat_deg
     (setq _lat_deg (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float32 _alt_m
     (setq _alt_m (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _ve_mps
     (setq _ve_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _vn_mps
     (setq _vn_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _vd_mps
     (setq _vd_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float64 _data_timestamp_ms
     (setq _data_timestamp_ms (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;;
   self)
  )

(setf (get uav_interfaces::TargetState :md5sum-) "1dbd23c33702b4c2d4f985935fff41f6")
(setf (get uav_interfaces::TargetState :datatype-) "uav_interfaces/TargetState")
(setf (get uav_interfaces::TargetState :definition-)
      "std_msgs/Header header
bool valid

uint32 track_id

# 1=vision 2=radar 3=fusion
uint8 source

# ── 视觉字段（source=1/3 时有效）──────────────────────────────
# Line-of-sight angles in body frame (rad)
float32 azimuth_body_rad
float32 elevation_body_rad
float32 range_m
float32 confidence

# ── 雷达/融合字段（source=2/3 时有效）────────────────────────
# 目标全球坐标位置
float64 lon_deg
float64 lat_deg
float32 alt_m

# 目标NED速度 (m/s)
float32 ve_mps
float32 vn_mps
float32 vd_mps

# 雷达原始数据时戳 (ms)，视觉来源填 0
float64 data_timestamp_ms

================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

")



(provide :uav_interfaces/TargetState "1dbd23c33702b4c2d4f985935fff41f6")


