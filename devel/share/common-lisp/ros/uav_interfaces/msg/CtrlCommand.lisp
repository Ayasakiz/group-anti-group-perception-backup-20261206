; Auto-generated. Do not edit!


(cl:in-package uav_interfaces-msg)


;//! \htmlinclude CtrlCommand.msg.html

(cl:defclass <CtrlCommand> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (command
    :reader command
    :initarg :command
    :type cl:fixnum
    :initform 0)
   (params
    :reader params
    :initarg :params
    :type (cl:vector cl:fixnum)
   :initform (cl:make-array 14 :element-type 'cl:fixnum :initial-element 0)))
)

(cl:defclass CtrlCommand (<CtrlCommand>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <CtrlCommand>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'CtrlCommand)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name uav_interfaces-msg:<CtrlCommand> is deprecated: use uav_interfaces-msg:CtrlCommand instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <CtrlCommand>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:header-val is deprecated.  Use uav_interfaces-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'command-val :lambda-list '(m))
(cl:defmethod command-val ((m <CtrlCommand>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:command-val is deprecated.  Use uav_interfaces-msg:command instead.")
  (command m))

(cl:ensure-generic-function 'params-val :lambda-list '(m))
(cl:defmethod params-val ((m <CtrlCommand>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:params-val is deprecated.  Use uav_interfaces-msg:params instead.")
  (params m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <CtrlCommand>) ostream)
  "Serializes a message object of type '<CtrlCommand>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'command)) ostream)
  (cl:map cl:nil #'(cl:lambda (ele) (cl:write-byte (cl:ldb (cl:byte 8 0) ele) ostream))
   (cl:slot-value msg 'params))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <CtrlCommand>) istream)
  "Deserializes a message object of type '<CtrlCommand>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'command)) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'params) (cl:make-array 14))
  (cl:let ((vals (cl:slot-value msg 'params)))
    (cl:dotimes (i 14)
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:aref vals i)) (cl:read-byte istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<CtrlCommand>)))
  "Returns string type for a message object of type '<CtrlCommand>"
  "uav_interfaces/CtrlCommand")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'CtrlCommand)))
  "Returns string type for a message object of type 'CtrlCommand"
  "uav_interfaces/CtrlCommand")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<CtrlCommand>)))
  "Returns md5sum for a message object of type '<CtrlCommand>"
  "507dc274b5fb96c89cfe2523df70ddc5")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'CtrlCommand)))
  "Returns md5sum for a message object of type 'CtrlCommand"
  "507dc274b5fb96c89cfe2523df70ddc5")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<CtrlCommand>)))
  "Returns full string definition for message of type '<CtrlCommand>"
  (cl:format cl:nil "std_msgs/Header header~%~%uint8 command~%uint8[14] params~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'CtrlCommand)))
  "Returns full string definition for message of type 'CtrlCommand"
  (cl:format cl:nil "std_msgs/Header header~%~%uint8 command~%uint8[14] params~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <CtrlCommand>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     1
     0 (cl:reduce #'cl:+ (cl:slot-value msg 'params) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 1)))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <CtrlCommand>))
  "Converts a ROS message object to a list"
  (cl:list 'CtrlCommand
    (cl:cons ':header (header msg))
    (cl:cons ':command (command msg))
    (cl:cons ':params (params msg))
))
