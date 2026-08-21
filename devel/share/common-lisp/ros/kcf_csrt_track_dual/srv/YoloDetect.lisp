; Auto-generated. Do not edit!


(cl:in-package kcf_csrt_track_dual-srv)


;//! \htmlinclude YoloDetect-request.msg.html

(cl:defclass <YoloDetect-request> (roslisp-msg-protocol:ros-message)
  ((image_input
    :reader image_input
    :initarg :image_input
    :type sensor_msgs-msg:Image
    :initform (cl:make-instance 'sensor_msgs-msg:Image)))
)

(cl:defclass YoloDetect-request (<YoloDetect-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <YoloDetect-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'YoloDetect-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name kcf_csrt_track_dual-srv:<YoloDetect-request> is deprecated: use kcf_csrt_track_dual-srv:YoloDetect-request instead.")))

(cl:ensure-generic-function 'image_input-val :lambda-list '(m))
(cl:defmethod image_input-val ((m <YoloDetect-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader kcf_csrt_track_dual-srv:image_input-val is deprecated.  Use kcf_csrt_track_dual-srv:image_input instead.")
  (image_input m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <YoloDetect-request>) ostream)
  "Serializes a message object of type '<YoloDetect-request>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'image_input) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <YoloDetect-request>) istream)
  "Deserializes a message object of type '<YoloDetect-request>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'image_input) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<YoloDetect-request>)))
  "Returns string type for a service object of type '<YoloDetect-request>"
  "kcf_csrt_track_dual/YoloDetectRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'YoloDetect-request)))
  "Returns string type for a service object of type 'YoloDetect-request"
  "kcf_csrt_track_dual/YoloDetectRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<YoloDetect-request>)))
  "Returns md5sum for a message object of type '<YoloDetect-request>"
  "4692df7cda3a9a181c0dc11fd63f9d37")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'YoloDetect-request)))
  "Returns md5sum for a message object of type 'YoloDetect-request"
  "4692df7cda3a9a181c0dc11fd63f9d37")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<YoloDetect-request>)))
  "Returns full string definition for message of type '<YoloDetect-request>"
  (cl:format cl:nil "sensor_msgs/Image image_input~%~%================================================================================~%MSG: sensor_msgs/Image~%# This message contains an uncompressed image~%# (0, 0) is at top-left corner of image~%#~%~%Header header        # Header timestamp should be acquisition time of image~%                     # Header frame_id should be optical frame of camera~%                     # origin of frame should be optical center of camera~%                     # +x should point to the right in the image~%                     # +y should point down in the image~%                     # +z should point into to plane of the image~%                     # If the frame_id here and the frame_id of the CameraInfo~%                     # message associated with the image conflict~%                     # the behavior is undefined~%~%uint32 height         # image height, that is, number of rows~%uint32 width          # image width, that is, number of columns~%~%# The legal values for encoding are in file src/image_encodings.cpp~%# If you want to standardize a new string format, join~%# ros-users@lists.sourceforge.net and send an email proposing a new encoding.~%~%string encoding       # Encoding of pixels -- channel meaning, ordering, size~%                      # taken from the list of strings in include/sensor_msgs/image_encodings.h~%~%uint8 is_bigendian    # is this data bigendian?~%uint32 step           # Full row length in bytes~%uint8[] data          # actual matrix data, size is (step * rows)~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'YoloDetect-request)))
  "Returns full string definition for message of type 'YoloDetect-request"
  (cl:format cl:nil "sensor_msgs/Image image_input~%~%================================================================================~%MSG: sensor_msgs/Image~%# This message contains an uncompressed image~%# (0, 0) is at top-left corner of image~%#~%~%Header header        # Header timestamp should be acquisition time of image~%                     # Header frame_id should be optical frame of camera~%                     # origin of frame should be optical center of camera~%                     # +x should point to the right in the image~%                     # +y should point down in the image~%                     # +z should point into to plane of the image~%                     # If the frame_id here and the frame_id of the CameraInfo~%                     # message associated with the image conflict~%                     # the behavior is undefined~%~%uint32 height         # image height, that is, number of rows~%uint32 width          # image width, that is, number of columns~%~%# The legal values for encoding are in file src/image_encodings.cpp~%# If you want to standardize a new string format, join~%# ros-users@lists.sourceforge.net and send an email proposing a new encoding.~%~%string encoding       # Encoding of pixels -- channel meaning, ordering, size~%                      # taken from the list of strings in include/sensor_msgs/image_encodings.h~%~%uint8 is_bigendian    # is this data bigendian?~%uint32 step           # Full row length in bytes~%uint8[] data          # actual matrix data, size is (step * rows)~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <YoloDetect-request>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'image_input))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <YoloDetect-request>))
  "Converts a ROS message object to a list"
  (cl:list 'YoloDetect-request
    (cl:cons ':image_input (image_input msg))
))
;//! \htmlinclude YoloDetect-response.msg.html

(cl:defclass <YoloDetect-response> (roslisp-msg-protocol:ros-message)
  ((result
    :reader result
    :initarg :result
    :type kcf_csrt_track_dual-msg:YoloResult
    :initform (cl:make-instance 'kcf_csrt_track_dual-msg:YoloResult)))
)

(cl:defclass YoloDetect-response (<YoloDetect-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <YoloDetect-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'YoloDetect-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name kcf_csrt_track_dual-srv:<YoloDetect-response> is deprecated: use kcf_csrt_track_dual-srv:YoloDetect-response instead.")))

(cl:ensure-generic-function 'result-val :lambda-list '(m))
(cl:defmethod result-val ((m <YoloDetect-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader kcf_csrt_track_dual-srv:result-val is deprecated.  Use kcf_csrt_track_dual-srv:result instead.")
  (result m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <YoloDetect-response>) ostream)
  "Serializes a message object of type '<YoloDetect-response>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'result) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <YoloDetect-response>) istream)
  "Deserializes a message object of type '<YoloDetect-response>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'result) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<YoloDetect-response>)))
  "Returns string type for a service object of type '<YoloDetect-response>"
  "kcf_csrt_track_dual/YoloDetectResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'YoloDetect-response)))
  "Returns string type for a service object of type 'YoloDetect-response"
  "kcf_csrt_track_dual/YoloDetectResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<YoloDetect-response>)))
  "Returns md5sum for a message object of type '<YoloDetect-response>"
  "4692df7cda3a9a181c0dc11fd63f9d37")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'YoloDetect-response)))
  "Returns md5sum for a message object of type 'YoloDetect-response"
  "4692df7cda3a9a181c0dc11fd63f9d37")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<YoloDetect-response>)))
  "Returns full string definition for message of type '<YoloDetect-response>"
  (cl:format cl:nil "YoloResult result~%~%================================================================================~%MSG: kcf_csrt_track_dual/YoloResult~%Header header~%YoloDetection[] detections~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: kcf_csrt_track_dual/YoloDetection~%int32 id~%int32 x~%int32 y~%int32 w~%int32 h~%float32 confidence~%int32 class_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'YoloDetect-response)))
  "Returns full string definition for message of type 'YoloDetect-response"
  (cl:format cl:nil "YoloResult result~%~%================================================================================~%MSG: kcf_csrt_track_dual/YoloResult~%Header header~%YoloDetection[] detections~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: kcf_csrt_track_dual/YoloDetection~%int32 id~%int32 x~%int32 y~%int32 w~%int32 h~%float32 confidence~%int32 class_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <YoloDetect-response>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'result))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <YoloDetect-response>))
  "Converts a ROS message object to a list"
  (cl:list 'YoloDetect-response
    (cl:cons ':result (result msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'YoloDetect)))
  'YoloDetect-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'YoloDetect)))
  'YoloDetect-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'YoloDetect)))
  "Returns string type for a service object of type '<YoloDetect>"
  "kcf_csrt_track_dual/YoloDetect")