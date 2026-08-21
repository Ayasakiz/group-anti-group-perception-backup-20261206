; Auto-generated. Do not edit!


(cl:in-package uav_interfaces-msg)


;//! \htmlinclude EgoState.msg.html

(cl:defclass <EgoState> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (valid
    :reader valid
    :initarg :valid
    :type cl:boolean
    :initform cl:nil)
   (roll_rad
    :reader roll_rad
    :initarg :roll_rad
    :type cl:float
    :initform 0.0)
   (pitch_rad
    :reader pitch_rad
    :initarg :pitch_rad
    :type cl:float
    :initform 0.0)
   (yaw_rad
    :reader yaw_rad
    :initarg :yaw_rad
    :type cl:float
    :initform 0.0)
   (vn_mps
    :reader vn_mps
    :initarg :vn_mps
    :type cl:float
    :initform 0.0)
   (ve_mps
    :reader ve_mps
    :initarg :ve_mps
    :type cl:float
    :initform 0.0)
   (vd_mps
    :reader vd_mps
    :initarg :vd_mps
    :type cl:float
    :initform 0.0)
   (airspeed_mps
    :reader airspeed_mps
    :initarg :airspeed_mps
    :type cl:float
    :initform 0.0)
   (pos_n_m
    :reader pos_n_m
    :initarg :pos_n_m
    :type cl:float
    :initform 0.0)
   (pos_e_m
    :reader pos_e_m
    :initarg :pos_e_m
    :type cl:float
    :initform 0.0)
   (pos_d_m
    :reader pos_d_m
    :initarg :pos_d_m
    :type cl:float
    :initform 0.0))
)

(cl:defclass EgoState (<EgoState>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <EgoState>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'EgoState)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name uav_interfaces-msg:<EgoState> is deprecated: use uav_interfaces-msg:EgoState instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:header-val is deprecated.  Use uav_interfaces-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'valid-val :lambda-list '(m))
(cl:defmethod valid-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:valid-val is deprecated.  Use uav_interfaces-msg:valid instead.")
  (valid m))

(cl:ensure-generic-function 'roll_rad-val :lambda-list '(m))
(cl:defmethod roll_rad-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:roll_rad-val is deprecated.  Use uav_interfaces-msg:roll_rad instead.")
  (roll_rad m))

(cl:ensure-generic-function 'pitch_rad-val :lambda-list '(m))
(cl:defmethod pitch_rad-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:pitch_rad-val is deprecated.  Use uav_interfaces-msg:pitch_rad instead.")
  (pitch_rad m))

(cl:ensure-generic-function 'yaw_rad-val :lambda-list '(m))
(cl:defmethod yaw_rad-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:yaw_rad-val is deprecated.  Use uav_interfaces-msg:yaw_rad instead.")
  (yaw_rad m))

(cl:ensure-generic-function 'vn_mps-val :lambda-list '(m))
(cl:defmethod vn_mps-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:vn_mps-val is deprecated.  Use uav_interfaces-msg:vn_mps instead.")
  (vn_mps m))

(cl:ensure-generic-function 've_mps-val :lambda-list '(m))
(cl:defmethod ve_mps-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:ve_mps-val is deprecated.  Use uav_interfaces-msg:ve_mps instead.")
  (ve_mps m))

(cl:ensure-generic-function 'vd_mps-val :lambda-list '(m))
(cl:defmethod vd_mps-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:vd_mps-val is deprecated.  Use uav_interfaces-msg:vd_mps instead.")
  (vd_mps m))

(cl:ensure-generic-function 'airspeed_mps-val :lambda-list '(m))
(cl:defmethod airspeed_mps-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:airspeed_mps-val is deprecated.  Use uav_interfaces-msg:airspeed_mps instead.")
  (airspeed_mps m))

(cl:ensure-generic-function 'pos_n_m-val :lambda-list '(m))
(cl:defmethod pos_n_m-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:pos_n_m-val is deprecated.  Use uav_interfaces-msg:pos_n_m instead.")
  (pos_n_m m))

(cl:ensure-generic-function 'pos_e_m-val :lambda-list '(m))
(cl:defmethod pos_e_m-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:pos_e_m-val is deprecated.  Use uav_interfaces-msg:pos_e_m instead.")
  (pos_e_m m))

(cl:ensure-generic-function 'pos_d_m-val :lambda-list '(m))
(cl:defmethod pos_d_m-val ((m <EgoState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:pos_d_m-val is deprecated.  Use uav_interfaces-msg:pos_d_m instead.")
  (pos_d_m m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <EgoState>) ostream)
  "Serializes a message object of type '<EgoState>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'valid) 1 0)) ostream)
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'roll_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'pitch_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'yaw_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'vn_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 've_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'vd_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'airspeed_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'pos_n_m))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'pos_e_m))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'pos_d_m))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <EgoState>) istream)
  "Deserializes a message object of type '<EgoState>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
    (cl:setf (cl:slot-value msg 'valid) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'roll_rad) (roslisp-utils:decode-single-float-bits bits)))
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
    (cl:setf (cl:slot-value msg 'yaw_rad) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'vn_mps) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 've_mps) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'vd_mps) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'airspeed_mps) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'pos_n_m) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'pos_e_m) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'pos_d_m) (roslisp-utils:decode-single-float-bits bits)))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<EgoState>)))
  "Returns string type for a message object of type '<EgoState>"
  "uav_interfaces/EgoState")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'EgoState)))
  "Returns string type for a message object of type 'EgoState"
  "uav_interfaces/EgoState")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<EgoState>)))
  "Returns md5sum for a message object of type '<EgoState>"
  "9e81f0ce890b0d0687f6dca8736bdf27")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'EgoState)))
  "Returns md5sum for a message object of type 'EgoState"
  "9e81f0ce890b0d0687f6dca8736bdf27")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<EgoState>)))
  "Returns full string definition for message of type '<EgoState>"
  (cl:format cl:nil "std_msgs/Header header~%bool valid~%~%# Aircraft attitude in body frame (rad)~%float32 roll_rad~%float32 pitch_rad~%float32 yaw_rad~%~%# Velocity in NED (m/s)~%float32 vn_mps~%float32 ve_mps~%float32 vd_mps~%~%float32 airspeed_mps~%~%# Local NED position provided directly by flight controller (m)~%# x=North, y=East, z=Down~%float32 pos_n_m~%float32 pos_e_m~%float32 pos_d_m~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'EgoState)))
  "Returns full string definition for message of type 'EgoState"
  (cl:format cl:nil "std_msgs/Header header~%bool valid~%~%# Aircraft attitude in body frame (rad)~%float32 roll_rad~%float32 pitch_rad~%float32 yaw_rad~%~%# Velocity in NED (m/s)~%float32 vn_mps~%float32 ve_mps~%float32 vd_mps~%~%float32 airspeed_mps~%~%# Local NED position provided directly by flight controller (m)~%# x=North, y=East, z=Down~%float32 pos_n_m~%float32 pos_e_m~%float32 pos_d_m~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <EgoState>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     1
     4
     4
     4
     4
     4
     4
     4
     4
     4
     4
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <EgoState>))
  "Converts a ROS message object to a list"
  (cl:list 'EgoState
    (cl:cons ':header (header msg))
    (cl:cons ':valid (valid msg))
    (cl:cons ':roll_rad (roll_rad msg))
    (cl:cons ':pitch_rad (pitch_rad msg))
    (cl:cons ':yaw_rad (yaw_rad msg))
    (cl:cons ':vn_mps (vn_mps msg))
    (cl:cons ':ve_mps (ve_mps msg))
    (cl:cons ':vd_mps (vd_mps msg))
    (cl:cons ':airspeed_mps (airspeed_mps msg))
    (cl:cons ':pos_n_m (pos_n_m msg))
    (cl:cons ':pos_e_m (pos_e_m msg))
    (cl:cons ':pos_d_m (pos_d_m msg))
))
