;; Auto-generated. Do not edit!


(when (boundp 'uav_interfaces::Setpoint)
  (if (not (find-package "UAV_INTERFACES"))
    (make-package "UAV_INTERFACES"))
  (shadow 'Setpoint (find-package "UAV_INTERFACES")))
(unless (find-package "UAV_INTERFACES::SETPOINT")
  (make-package "UAV_INTERFACES::SETPOINT"))

(in-package "ROS")
;;//! \htmlinclude Setpoint.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass uav_interfaces::Setpoint
  :super ros::object
  :slots (_header _enable _speed_mps _pitch_rad _roll_rad _stage _control_mode ))

(defmethod uav_interfaces::Setpoint
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:enable __enable) nil)
    ((:speed_mps __speed_mps) 0.0)
    ((:pitch_rad __pitch_rad) 0.0)
    ((:roll_rad __roll_rad) 0.0)
    ((:stage __stage) 0)
    ((:control_mode __control_mode) 0)
    )
   (send-super :init)
   (setq _header __header)
   (setq _enable __enable)
   (setq _speed_mps (float __speed_mps))
   (setq _pitch_rad (float __pitch_rad))
   (setq _roll_rad (float __roll_rad))
   (setq _stage (round __stage))
   (setq _control_mode (round __control_mode))
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:enable
   (&optional (__enable :null))
   (if (not (eq __enable :null)) (setq _enable __enable)) _enable)
  (:speed_mps
   (&optional __speed_mps)
   (if __speed_mps (setq _speed_mps __speed_mps)) _speed_mps)
  (:pitch_rad
   (&optional __pitch_rad)
   (if __pitch_rad (setq _pitch_rad __pitch_rad)) _pitch_rad)
  (:roll_rad
   (&optional __roll_rad)
   (if __roll_rad (setq _roll_rad __roll_rad)) _roll_rad)
  (:stage
   (&optional __stage)
   (if __stage (setq _stage __stage)) _stage)
  (:control_mode
   (&optional __control_mode)
   (if __control_mode (setq _control_mode __control_mode)) _control_mode)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; bool _enable
    1
    ;; float32 _speed_mps
    4
    ;; float32 _pitch_rad
    4
    ;; float32 _roll_rad
    4
    ;; uint8 _stage
    1
    ;; uint8 _control_mode
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; bool _enable
       (if _enable (write-byte -1 s) (write-byte 0 s))
     ;; float32 _speed_mps
       (sys::poke _speed_mps (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _pitch_rad
       (sys::poke _pitch_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _roll_rad
       (sys::poke _roll_rad (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; uint8 _stage
       (write-byte _stage s)
     ;; uint8 _control_mode
       (write-byte _control_mode s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; bool _enable
     (setq _enable (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; float32 _speed_mps
     (setq _speed_mps (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _pitch_rad
     (setq _pitch_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _roll_rad
     (setq _roll_rad (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; uint8 _stage
     (setq _stage (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; uint8 _control_mode
     (setq _control_mode (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;;
   self)
  )

(setf (get uav_interfaces::Setpoint :md5sum-) "ca09fea3f50076388f8e4079351d3c75")
(setf (get uav_interfaces::Setpoint :datatype-) "uav_interfaces/Setpoint")
(setf (get uav_interfaces::Setpoint :definition-)
      "std_msgs/Header header
bool enable

float32 speed_mps
float32 pitch_rad
float32 roll_rad

uint8 stage
uint8 control_mode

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



(provide :uav_interfaces/Setpoint "ca09fea3f50076388f8e4079351d3c75")


