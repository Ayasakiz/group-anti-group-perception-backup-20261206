; Auto-generated. Do not edit!


(cl:in-package uav_interfaces-msg)


;//! \htmlinclude TargetState.msg.html

(cl:defclass <TargetState> (roslisp-msg-protocol:ros-message)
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
   (track_id
    :reader track_id
    :initarg :track_id
    :type cl:integer
    :initform 0)
   (source
    :reader source
    :initarg :source
    :type cl:fixnum
    :initform 0)
   (azimuth_body_rad
    :reader azimuth_body_rad
    :initarg :azimuth_body_rad
    :type cl:float
    :initform 0.0)
   (elevation_body_rad
    :reader elevation_body_rad
    :initarg :elevation_body_rad
    :type cl:float
    :initform 0.0)
   (range_m
    :reader range_m
    :initarg :range_m
    :type cl:float
    :initform 0.0)
   (confidence
    :reader confidence
    :initarg :confidence
    :type cl:float
    :initform 0.0)
   (lon_deg
    :reader lon_deg
    :initarg :lon_deg
    :type cl:float
    :initform 0.0)
   (lat_deg
    :reader lat_deg
    :initarg :lat_deg
    :type cl:float
    :initform 0.0)
   (alt_m
    :reader alt_m
    :initarg :alt_m
    :type cl:float
    :initform 0.0)
   (ve_mps
    :reader ve_mps
    :initarg :ve_mps
    :type cl:float
    :initform 0.0)
   (vn_mps
    :reader vn_mps
    :initarg :vn_mps
    :type cl:float
    :initform 0.0)
   (vd_mps
    :reader vd_mps
    :initarg :vd_mps
    :type cl:float
    :initform 0.0)
   (data_timestamp_ms
    :reader data_timestamp_ms
    :initarg :data_timestamp_ms
    :type cl:float
    :initform 0.0))
)

(cl:defclass TargetState (<TargetState>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <TargetState>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'TargetState)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name uav_interfaces-msg:<TargetState> is deprecated: use uav_interfaces-msg:TargetState instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:header-val is deprecated.  Use uav_interfaces-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'valid-val :lambda-list '(m))
(cl:defmethod valid-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:valid-val is deprecated.  Use uav_interfaces-msg:valid instead.")
  (valid m))

(cl:ensure-generic-function 'track_id-val :lambda-list '(m))
(cl:defmethod track_id-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:track_id-val is deprecated.  Use uav_interfaces-msg:track_id instead.")
  (track_id m))

(cl:ensure-generic-function 'source-val :lambda-list '(m))
(cl:defmethod source-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:source-val is deprecated.  Use uav_interfaces-msg:source instead.")
  (source m))

(cl:ensure-generic-function 'azimuth_body_rad-val :lambda-list '(m))
(cl:defmethod azimuth_body_rad-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:azimuth_body_rad-val is deprecated.  Use uav_interfaces-msg:azimuth_body_rad instead.")
  (azimuth_body_rad m))

(cl:ensure-generic-function 'elevation_body_rad-val :lambda-list '(m))
(cl:defmethod elevation_body_rad-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:elevation_body_rad-val is deprecated.  Use uav_interfaces-msg:elevation_body_rad instead.")
  (elevation_body_rad m))

(cl:ensure-generic-function 'range_m-val :lambda-list '(m))
(cl:defmethod range_m-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:range_m-val is deprecated.  Use uav_interfaces-msg:range_m instead.")
  (range_m m))

(cl:ensure-generic-function 'confidence-val :lambda-list '(m))
(cl:defmethod confidence-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:confidence-val is deprecated.  Use uav_interfaces-msg:confidence instead.")
  (confidence m))

(cl:ensure-generic-function 'lon_deg-val :lambda-list '(m))
(cl:defmethod lon_deg-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:lon_deg-val is deprecated.  Use uav_interfaces-msg:lon_deg instead.")
  (lon_deg m))

(cl:ensure-generic-function 'lat_deg-val :lambda-list '(m))
(cl:defmethod lat_deg-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:lat_deg-val is deprecated.  Use uav_interfaces-msg:lat_deg instead.")
  (lat_deg m))

(cl:ensure-generic-function 'alt_m-val :lambda-list '(m))
(cl:defmethod alt_m-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:alt_m-val is deprecated.  Use uav_interfaces-msg:alt_m instead.")
  (alt_m m))

(cl:ensure-generic-function 've_mps-val :lambda-list '(m))
(cl:defmethod ve_mps-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:ve_mps-val is deprecated.  Use uav_interfaces-msg:ve_mps instead.")
  (ve_mps m))

(cl:ensure-generic-function 'vn_mps-val :lambda-list '(m))
(cl:defmethod vn_mps-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:vn_mps-val is deprecated.  Use uav_interfaces-msg:vn_mps instead.")
  (vn_mps m))

(cl:ensure-generic-function 'vd_mps-val :lambda-list '(m))
(cl:defmethod vd_mps-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:vd_mps-val is deprecated.  Use uav_interfaces-msg:vd_mps instead.")
  (vd_mps m))

(cl:ensure-generic-function 'data_timestamp_ms-val :lambda-list '(m))
(cl:defmethod data_timestamp_ms-val ((m <TargetState>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader uav_interfaces-msg:data_timestamp_ms-val is deprecated.  Use uav_interfaces-msg:data_timestamp_ms instead.")
  (data_timestamp_ms m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <TargetState>) ostream)
  "Serializes a message object of type '<TargetState>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'valid) 1 0)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'track_id)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 8) (cl:slot-value msg 'track_id)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 16) (cl:slot-value msg 'track_id)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 24) (cl:slot-value msg 'track_id)) ostream)
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'source)) ostream)
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'azimuth_body_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'elevation_body_rad))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'range_m))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'confidence))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-double-float-bits (cl:slot-value msg 'lon_deg))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 32) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 40) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 48) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 56) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-double-float-bits (cl:slot-value msg 'lat_deg))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 32) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 40) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 48) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 56) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'alt_m))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 've_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'vn_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'vd_mps))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-double-float-bits (cl:slot-value msg 'data_timestamp_ms))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 32) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 40) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 48) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 56) bits) ostream))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <TargetState>) istream)
  "Deserializes a message object of type '<TargetState>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
    (cl:setf (cl:slot-value msg 'valid) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'track_id)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) (cl:slot-value msg 'track_id)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) (cl:slot-value msg 'track_id)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) (cl:slot-value msg 'track_id)) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'source)) (cl:read-byte istream))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'azimuth_body_rad) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'elevation_body_rad) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'range_m) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'confidence) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 32) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 40) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 48) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 56) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'lon_deg) (roslisp-utils:decode-double-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 32) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 40) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 48) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 56) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'lat_deg) (roslisp-utils:decode-double-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'alt_m) (roslisp-utils:decode-single-float-bits bits)))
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
    (cl:setf (cl:slot-value msg 'vn_mps) (roslisp-utils:decode-single-float-bits bits)))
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
      (cl:setf (cl:ldb (cl:byte 8 32) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 40) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 48) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 56) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'data_timestamp_ms) (roslisp-utils:decode-double-float-bits bits)))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<TargetState>)))
  "Returns string type for a message object of type '<TargetState>"
  "uav_interfaces/TargetState")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'TargetState)))
  "Returns string type for a message object of type 'TargetState"
  "uav_interfaces/TargetState")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<TargetState>)))
  "Returns md5sum for a message object of type '<TargetState>"
  "1dbd23c33702b4c2d4f985935fff41f6")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'TargetState)))
  "Returns md5sum for a message object of type 'TargetState"
  "1dbd23c33702b4c2d4f985935fff41f6")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<TargetState>)))
  "Returns full string definition for message of type '<TargetState>"
  (cl:format cl:nil "std_msgs/Header header~%bool valid~%~%uint32 track_id~%~%# 1=vision 2=radar 3=fusion~%uint8 source~%~%# ── 视觉字段（source=1/3 时有效）──────────────────────────────~%# Line-of-sight angles in body frame (rad)~%float32 azimuth_body_rad~%float32 elevation_body_rad~%float32 range_m~%float32 confidence~%~%# ── 雷达/融合字段（source=2/3 时有效）────────────────────────~%# 目标全球坐标位置~%float64 lon_deg~%float64 lat_deg~%float32 alt_m~%~%# 目标NED速度 (m/s)~%float32 ve_mps~%float32 vn_mps~%float32 vd_mps~%~%# 雷达原始数据时戳 (ms)，视觉来源填 0~%float64 data_timestamp_ms~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'TargetState)))
  "Returns full string definition for message of type 'TargetState"
  (cl:format cl:nil "std_msgs/Header header~%bool valid~%~%uint32 track_id~%~%# 1=vision 2=radar 3=fusion~%uint8 source~%~%# ── 视觉字段（source=1/3 时有效）──────────────────────────────~%# Line-of-sight angles in body frame (rad)~%float32 azimuth_body_rad~%float32 elevation_body_rad~%float32 range_m~%float32 confidence~%~%# ── 雷达/融合字段（source=2/3 时有效）────────────────────────~%# 目标全球坐标位置~%float64 lon_deg~%float64 lat_deg~%float32 alt_m~%~%# 目标NED速度 (m/s)~%float32 ve_mps~%float32 vn_mps~%float32 vd_mps~%~%# 雷达原始数据时戳 (ms)，视觉来源填 0~%float64 data_timestamp_ms~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <TargetState>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     1
     4
     1
     4
     4
     4
     4
     8
     8
     4
     4
     4
     4
     8
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <TargetState>))
  "Converts a ROS message object to a list"
  (cl:list 'TargetState
    (cl:cons ':header (header msg))
    (cl:cons ':valid (valid msg))
    (cl:cons ':track_id (track_id msg))
    (cl:cons ':source (source msg))
    (cl:cons ':azimuth_body_rad (azimuth_body_rad msg))
    (cl:cons ':elevation_body_rad (elevation_body_rad msg))
    (cl:cons ':range_m (range_m msg))
    (cl:cons ':confidence (confidence msg))
    (cl:cons ':lon_deg (lon_deg msg))
    (cl:cons ':lat_deg (lat_deg msg))
    (cl:cons ':alt_m (alt_m msg))
    (cl:cons ':ve_mps (ve_mps msg))
    (cl:cons ':vn_mps (vn_mps msg))
    (cl:cons ':vd_mps (vd_mps msg))
    (cl:cons ':data_timestamp_ms (data_timestamp_ms msg))
))
