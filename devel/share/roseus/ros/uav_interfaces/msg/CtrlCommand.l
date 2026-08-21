;; Auto-generated. Do not edit!


(when (boundp 'uav_interfaces::CtrlCommand)
  (if (not (find-package "UAV_INTERFACES"))
    (make-package "UAV_INTERFACES"))
  (shadow 'CtrlCommand (find-package "UAV_INTERFACES")))
(unless (find-package "UAV_INTERFACES::CTRLCOMMAND")
  (make-package "UAV_INTERFACES::CTRLCOMMAND"))

(in-package "ROS")
;;//! \htmlinclude CtrlCommand.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass uav_interfaces::CtrlCommand
  :super ros::object
  :slots (_header _command _params ))

(defmethod uav_interfaces::CtrlCommand
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:command __command) 0)
    ((:params __params) (make-array 14 :initial-element 0 :element-type :char))
    )
   (send-super :init)
   (setq _header __header)
   (setq _command (round __command))
   (setq _params __params)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:command
   (&optional __command)
   (if __command (setq _command __command)) _command)
  (:params
   (&optional __params)
   (if __params (setq _params __params)) _params)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; uint8 _command
    1
    ;; uint8[14] _params
    (* 1    14)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; uint8 _command
       (write-byte _command s)
     ;; uint8[14] _params
     (princ _params s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; uint8 _command
     (setq _command (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; uint8[14] _params
   (setq _params (make-array 14 :element-type :char))
   (replace _params buf :start2 ptr-) (incf ptr- 14)
   ;;
   self)
  )

(setf (get uav_interfaces::CtrlCommand :md5sum-) "507dc274b5fb96c89cfe2523df70ddc5")
(setf (get uav_interfaces::CtrlCommand :datatype-) "uav_interfaces/CtrlCommand")
(setf (get uav_interfaces::CtrlCommand :definition-)
      "std_msgs/Header header

uint8 command
uint8[14] params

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



(provide :uav_interfaces/CtrlCommand "507dc274b5fb96c89cfe2523df70ddc5")


