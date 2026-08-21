;; Auto-generated. Do not edit!


(when (boundp 'uav_interfaces::MissionMode)
  (if (not (find-package "UAV_INTERFACES"))
    (make-package "UAV_INTERFACES"))
  (shadow 'MissionMode (find-package "UAV_INTERFACES")))
(unless (find-package "UAV_INTERFACES::MISSIONMODE")
  (make-package "UAV_INTERFACES::MISSIONMODE"))

(in-package "ROS")
;;//! \htmlinclude MissionMode.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass uav_interfaces::MissionMode
  :super ros::object
  :slots (_header _mode _formation_id _target_id _command _engage_enabled ))

(defmethod uav_interfaces::MissionMode
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:mode __mode) 0)
    ((:formation_id __formation_id) 0)
    ((:target_id __target_id) 0)
    ((:command __command) 0)
    ((:engage_enabled __engage_enabled) nil)
    )
   (send-super :init)
   (setq _header __header)
   (setq _mode (round __mode))
   (setq _formation_id (round __formation_id))
   (setq _target_id (round __target_id))
   (setq _command (round __command))
   (setq _engage_enabled __engage_enabled)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:mode
   (&optional __mode)
   (if __mode (setq _mode __mode)) _mode)
  (:formation_id
   (&optional __formation_id)
   (if __formation_id (setq _formation_id __formation_id)) _formation_id)
  (:target_id
   (&optional __target_id)
   (if __target_id (setq _target_id __target_id)) _target_id)
  (:command
   (&optional __command)
   (if __command (setq _command __command)) _command)
  (:engage_enabled
   (&optional (__engage_enabled :null))
   (if (not (eq __engage_enabled :null)) (setq _engage_enabled __engage_enabled)) _engage_enabled)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; uint8 _mode
    1
    ;; uint8 _formation_id
    1
    ;; int32 _target_id
    4
    ;; uint8 _command
    1
    ;; bool _engage_enabled
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; uint8 _mode
       (write-byte _mode s)
     ;; uint8 _formation_id
       (write-byte _formation_id s)
     ;; int32 _target_id
       (write-long _target_id s)
     ;; uint8 _command
       (write-byte _command s)
     ;; bool _engage_enabled
       (if _engage_enabled (write-byte -1 s) (write-byte 0 s))
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; uint8 _mode
     (setq _mode (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; uint8 _formation_id
     (setq _formation_id (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; int32 _target_id
     (setq _target_id (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; uint8 _command
     (setq _command (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; bool _engage_enabled
     (setq _engage_enabled (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;;
   self)
  )

(setf (get uav_interfaces::MissionMode :md5sum-) "698eda3b87f2652e026ffd5c15b9fc0e")
(setf (get uav_interfaces::MissionMode :datatype-) "uav_interfaces/MissionMode")
(setf (get uav_interfaces::MissionMode :definition-)
      "std_msgs/Header header

uint8 mode
uint8 formation_id
int32 target_id
uint8 command

bool engage_enabled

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



(provide :uav_interfaces/MissionMode "698eda3b87f2652e026ffd5c15b9fc0e")


