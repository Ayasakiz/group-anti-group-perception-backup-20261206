;; Auto-generated. Do not edit!


(when (boundp 'uav_interfaces::EgoState)
  (if (not (find-package "UAV_INTERFACES"))
    (make-package "UAV_INTERFACES"))
  (shadow 'EgoState (find-package "UAV_INTERFACES")))
(unless (find-package "UAV_INTERFACES::EGOSTATE")
  (make-package "UAV_INTERFACES::EGOSTATE"))

(in-package "ROS")
;;//! \htmlinclude EgoState.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass uav_interfaces::EgoState
  :super ros::object
  :slots (_header _valid _roll_rad _pitch_rad _yaw_rad _vn_mps _ve_mps _vd_mps _airspeed_mps _pos_n_m _pos_e_m _pos_d_m ))

(defmethod uav_interfaces::EgoState
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:valid __valid) nil)
    ((:roll_rad __roll_rad) 0.0)
    ((:pitch_rad __pitch_rad) 0.0)
    ((:yaw_rad __yaw_rad) 0.0)
    ((:vn_mps __vn_mps) 0.0)
    ((:ve_mps __ve_mps) 0.0)
    ((:vd_mps __vd_mps) 0.0)
    ((:airspeed_mps __airspeed_mps) 0.0)
    ((:pos_n_m __pos_n_m) 0.0)
    ((:pos_e_m __pos_e_m) 0.0)
    ((:pos_d_m __pos_d_m) 0.0)
    )
   (send-super :init)
   (setq _header __header)
   (setq _valid __valid)
   (setq _roll_rad (float __roll_rad))
   (setq _pitch_rad (float __pitch_rad))
   (setq _yaw_rad (float __yaw_rad))
   (setq _vn_mps (float __vn_mps))
   (setq _ve_mps (float __ve_mps))
   (setq _vd_mps (float __vd_mps))
   (setq _airspeed_mps (float __airspeed_mps))
   (setq _pos_n_m (float __pos_n_m))
   (setq _pos_e_m (float __pos_e_m))
   (setq _pos_d_m (float __pos_d_m))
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
  (:roll_rad
   (&optional __roll_rad)
   (if __roll_rad (setq _roll_rad __roll_rad)) _roll_rad)
  (:pitch_rad
   (&optional __pitch_rad)
   (if __pitch_rad (setq _pitch_rad __pitch_rad)) _pitch_rad)
  (:yaw_rad
   (&optional __yaw_rad)
   (if __yaw_rad (setq _yaw_rad __yaw_rad)) _yaw_rad)
  (:vn_mps
   (&optional __vn_mps)
   (if __vn_mps (setq _vn_mps __vn_mps)) _vn_mps)
  (:ve_mps
   (&optional __ve_mps)
   (if __ve_mps (setq _ve_mps __ve_mps)) _ve_mps)
  (:vd_mps
   (&optional __vd_mps)
   (if __vd_mps (setq _vd_mps __vd_mps)) _vd_mps)
  (:airspeed_mps
   (&optional __airspeed_mps)
   (if __airspeed_mps (setq _airspeed_mps __airspeed_mps)) _airspeed_mps)
  (:pos_n_m
   (&optional __pos_n_m)
   (if __pos_n_m (setq _pos_n_m __pos_n_m)) _pos_n_m)
  (:pos_e_m
   (&optional __pos_e_m)
   (if __pos_e_m (setq _pos_e_m __pos_e_m)) _pos_e_m)
  (:pos_d_m
   (&optional __pos_d_m)
   (if __pos_d_m (setq _pos_d_m __pos_d_m)) _pos_d_m)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; bool _valid
    1
    ;; float32 _roll_rad
    4
    ;; float32 _pitch_rad
    4
    ;; float32 _yaw_rad
    4
    ;; float32 _vn_mps
    4
    ;; float32 _ve_mps
    4
    ;; float32 _vd_mps
    4
    ;; float32 _airspeed_mps
    4
    ;; float32 _pos_n_m
    4
    ;; float32 _pos_e_m
    4
    ;; float32 _pos_d_m
    4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; bool _valid
       (if _valid (write-byte -1 s) (write-byte 0 s))
     ;; float32 _roll_rad
       (sys::poke _roll_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _pitch_rad
       (sys::poke _pitch_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _yaw_rad
       (sys::poke _yaw_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _vn_mps
       (sys::poke _vn_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _ve_mps
       (sys::poke _ve_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _vd_mps
       (sys::poke _vd_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _airspeed_mps
       (sys::poke _airspeed_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _pos_n_m
       (sys::poke _pos_n_m (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _pos_e_m
       (sys::poke _pos_e_m (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _pos_d_m
       (sys::poke _pos_d_m (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; bool _valid
     (setq _valid (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; float32 _roll_rad
     (setq _roll_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _pitch_rad
     (setq _pitch_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _yaw_rad
     (setq _yaw_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _vn_mps
     (setq _vn_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _ve_mps
     (setq _ve_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _vd_mps
     (setq _vd_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _airspeed_mps
     (setq _airspeed_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _pos_n_m
     (setq _pos_n_m (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _pos_e_m
     (setq _pos_e_m (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _pos_d_m
     (setq _pos_d_m (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get uav_interfaces::EgoState :md5sum-) "9e81f0ce890b0d0687f6dca8736bdf27")
(setf (get uav_interfaces::EgoState :datatype-) "uav_interfaces/EgoState")
(setf (get uav_interfaces::EgoState :definition-)
      "std_msgs/Header header
bool valid

# Aircraft attitude in body frame (rad)
float32 roll_rad
float32 pitch_rad
float32 yaw_rad

# Velocity in NED (m/s)
float32 vn_mps
float32 ve_mps
float32 vd_mps

float32 airspeed_mps

# Local NED position provided directly by flight controller (m)
# x=North, y=East, z=Down
float32 pos_n_m
float32 pos_e_m
float32 pos_d_m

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



(provide :uav_interfaces/EgoState "9e81f0ce890b0d0687f6dca8736bdf27")


