; Auto-generated. Do not edit!


(cl:in-package uav_interfaces-msg)


;//! \htmlinclude MissionMode.msg.html

(cl:defclass <MissionMode> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (mode
    :reader mode
    :initarg :mode
    :type cl:fixnum
    :initform 0)
   (formation_id
    :reader formation_id
    :initarg :formation_id
    :type cl:fixnum
    :initform 0)
   (target_id
    :reader target_id
    :initarg :target_id
    :type cl:integer
    :initform 0)
   (command
    :reader command
    :initarg :command
    :type cl:fixnum
    :initform 0)
   (engage_enabled
    :reader engage_enabled
    :initarg :engage_enabled
    :type cl:boolean
    :initform cl:nil))
)

(cl:defclass MissionMode (<MissionMode>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MissionMode>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MissionMode)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name uav_interfaces-msg:<MissionMode> is deprecated: use uav_interfaces-msg:MissionMode instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:header-val is deprecated.  Use uav_interfaces-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'mode-val :lambda-list '(m))
(cl:defmethod mode-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:mode-val is deprecated.  Use uav_interfaces-msg:mode instead.")
  (mode m))

(cl:ensure-generic-function 'formation_id-val :lambda-list '(m))
(cl:defmethod formation_id-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:formation_id-val is deprecated.  Use uav_interfaces-msg:formation_id instead.")
  (formation_id m))

(cl:ensure-generic-function 'target_id-val :lambda-list '(m))
(cl:defmethod target_id-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:target_id-val is deprecated.  Use uav_interfaces-msg:target_id instead.")
  (target_id m))

(cl:ensure-generic-function 'command-val :lambda-list '(m))
(cl:defmethod command-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:command-val is deprecated.  Use uav_interfaces-msg:command instead.")
  (command m))

(cl:ensure-generic-function 'engage_enabled-val :lambda-list '(m))
(cl:defmethod engage_enabled-val ((m <MissionMode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:engage_enabled-val is deprecated.  Use uav_interfaces-msg:engage_enabled instead.")
  (engage_enabled m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MissionMode>) ostream)
  "Serializes a message object of type '<MissionMode>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'mode)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'formation_id)) ostream)
  (cl:let* ((signed (cl:slot-value msg 'target_id)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'command)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'engage_enabled) 1 0)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MissionMode>) istream)
  "Deserializes a message object of type '<MissionMode>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'mode)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'formation_id)) (cl:read-byte istream))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'target_id) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'command)) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'engage_enabled) (cl:not (cl:zerop (cl:read-byte istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MissionMode>)))
  "Returns string type for a message object of type '<MissionMode>"
  "uav_interfaces/MissionMode")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MissionMode)))
  "Returns string type for a message object of type 'MissionMode"
  "uav_interfaces/MissionMode")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MissionMode>)))
  "Returns md5sum for a message object of type '<MissionMode>"
  "698eda3b87f2652e026ffd5c15b9fc0e")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MissionMode)))
  "Returns md5sum for a message object of type 'MissionMode"
  "698eda3b87f2652e026ffd5c15b9fc0e")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MissionMode>)))
  "Returns full string definition for message of type '<MissionMode>"
  (cl:format cl:nil "std_msgs/Header header~%~%uint8 mode~%uint8 formation_id~%int32 target_id~%uint8 command~%~%bool engage_enabled~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MissionMode)))
  "Returns full string definition for message of type 'MissionMode"
  (cl:format cl:nil "std_msgs/Header header~%~%uint8 mode~%uint8 formation_id~%int32 target_id~%uint8 command~%~%bool engage_enabled~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MissionMode>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     1
     1
     4
     1
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MissionMode>))
  "Converts a ROS message object to a list"
  (cl:list 'MissionMode
    (cl:cons ':header (header msg))
    (cl:cons ':mode (mode msg))
    (cl:cons ':formation_id (formation_id msg))
    (cl:cons ':target_id (target_id msg))
    (cl:cons ':command (command msg))
    (cl:cons ':engage_enabled (engage_enabled msg))
))
