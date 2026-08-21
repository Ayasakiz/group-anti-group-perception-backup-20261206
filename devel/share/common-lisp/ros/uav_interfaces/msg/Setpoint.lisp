; Auto-generated. Do not edit!


(cl:in-package uav_interfaces-msg)


;//! \htmlinclude Setpoint.msg.html

(cl:defclass <Setpoint> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (enable
    :reader enable
    :initarg :enable
    :type cl:boolean
    :initform cl:nil)
   (speed_mps
    :reader speed_mps
    :initarg :speed_mps
    :type cl:float
    :initform 0.0)
   (pitch_rad
    :reader pitch_rad
    :initarg :pitch_rad
    :type cl:float
    :initform 0.0)
   (roll_rad
    :reader roll_rad
    :initarg :roll_rad
    :type cl:float
    :initform 0.0)
   (stage
    :reader stage
    :initarg :stage
    :type cl:fixnum
    :initform 0)
   (control_mode
    :reader control_mode
    :initarg :control_mode
    :type cl:fixnum
    :initform 0))
)

(cl:defclass Setpoint (<Setpoint>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <Setpoint>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'Setpoint)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name uav_interfaces-msg:<Setpoint> is deprecated: use uav_interfaces-msg:Setpoint instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:header-val is deprecated.  Use uav_interfaces-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'enable-val :lambda-list '(m))
(cl:defmethod enable-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:enable-val is deprecated.  Use uav_interfaces-msg:enable instead.")
  (enable m))

(cl:ensure-generic-function 'speed_mps-val :lambda-list '(m))
(cl:defmethod speed_mps-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:speed_mps-val is deprecated.  Use uav_interfaces-msg:speed_mps instead.")
  (speed_mps m))

(cl:ensure-generic-function 'pitch_rad-val :lambda-list '(m))
(cl:defmethod pitch_rad-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:pitch_rad-val is deprecated.  Use uav_interfaces-msg:pitch_rad instead.")
  (pitch_rad m))

(cl:ensure-generic-function 'roll_rad-val :lambda-list '(m))
(cl:defmethod roll_rad-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:roll_rad-val is deprecated.  Use uav_interfaces-msg:roll_rad instead.")
  (roll_rad m))

(cl:ensure-generic-function 'stage-val :lambda-list '(m))
(cl:defmethod stage-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:stage-val is deprecated.  Use uav_interfaces-msg:stage instead.")
  (stage m))

(cl:ensure-generic-function 'control_mode-val :lambda-list '(m))
(cl:defmethod control_mode-val ((m <Setpoint>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:control_mode-val is deprecated.  Use uav_interfaces-msg:control_mode instead.")
  (control_mode m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <Setpoint>) ostream)
  "Serializes a message object of type '<Setpoint>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'enable) 1 0)) ostream)
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'speed_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'pitch_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'roll_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'stage)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'control_mode)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <Setpoint>) istream)
  "Deserializes a message object of type '<Setpoint>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
    (cl:setf (cl:slot-value msg 'enable) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'speed_mps) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'pitch_rad) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'roll_rad) (roslisp-utils:decode-single-float-bits bits)))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'stage)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'control_mode)) (cl:read-byte istream))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<Setpoint>)))
  "Returns string type for a message object of type '<Setpoint>"
  "uav_interfaces/Setpoint")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'Setpoint)))
  "Returns string type for a message object of type 'Setpoint"
  "uav_interfaces/Setpoint")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<Setpoint>)))
  "Returns md5sum for a message object of type '<Setpoint>"
  "ca09fea3f50076388f8e4079351d3c75")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'Setpoint)))
  "Returns md5sum for a message object of type 'Setpoint"
  "ca09fea3f50076388f8e4079351d3c75")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<Setpoint>)))
  "Returns full string definition for message of type '<Setpoint>"
  (cl:format cl:nil "std_msgs/Header header~%bool enable~%~%float32 speed_mps~%float32 pitch_rad~%float32 roll_rad~%~%uint8 stage~%uint8 control_mode~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'Setpoint)))
  "Returns full string definition for message of type 'Setpoint"
  (cl:format cl:nil "std_msgs/Header header~%bool enable~%~%float32 speed_mps~%float32 pitch_rad~%float32 roll_rad~%~%uint8 stage~%uint8 control_mode~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <Setpoint>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     1
     4
     4
     4
     1
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <Setpoint>))
  "Converts a ROS message object to a list"
  (cl:list 'Setpoint
    (cl:cons ':header (header msg))
    (cl:cons ':enable (enable msg))
    (cl:cons ':speed_mps (speed_mps msg))
    (cl:cons ':pitch_rad (pitch_rad msg))
    (cl:cons ':roll_rad (roll_rad msg))
    (cl:cons ':stage (stage msg))
    (cl:cons ':control_mode (control_mode msg))
))
