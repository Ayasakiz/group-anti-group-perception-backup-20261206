;; Auto-generated. Do not edit!


(when (boundp 'kcf_csrt_track_dual::YoloDetect)
  (if (not (find-package "KCF_CSRT_TRACK_DUAL"))
    (make-package "KCF_CSRT_TRACK_DUAL"))
  (shadow 'YoloDetect (find-package "KCF_CSRT_TRACK_DUAL")))
(unless (find-package "KCF_CSRT_TRACK_DUAL::YOLODETECT")
  (make-package "KCF_CSRT_TRACK_DUAL::YOLODETECT"))
(unless (find-package "KCF_CSRT_TRACK_DUAL::YOLODETECTREQUEST")
  (make-package "KCF_CSRT_TRACK_DUAL::YOLODETECTREQUEST"))
(unless (find-package "KCF_CSRT_TRACK_DUAL::YOLODETECTRESPONSE")
  (make-package "KCF_CSRT_TRACK_DUAL::YOLODETECTRESPONSE"))

(in-package "ROS")

(if (not (find-package "SENSOR_MSGS"))
  (ros::roseus-add-msgs "sensor_msgs"))




(defclass kcf_csrt_track_dual::YoloDetectRequest
  :super ros::object
  :slots (_image_input ))

(defmethod kcf_csrt_track_dual::YoloDetectRequest
  (:init
   (&key
    ((:image_input __image_input) (instance sensor_msgs::Image :init))
    )
   (send-super :init)
   (setq _image_input __image_input)
   self)
  (:image_input
   (&rest __image_input)
   (if (keywordp (car __image_input))
       (send* _image_input __image_input)
     (progn
       (if __image_input (setq _image_input (car __image_input)))
       _image_input)))
  (:serialization-length
   ()
   (+
    ;; sensor_msgs/Image _image_input
    (send _image_input :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; sensor_msgs/Image _image_input
       (send _image_input :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; sensor_msgs/Image _image_input
     (send _image_input :deserialize buf ptr-) (incf ptr- (send _image_input :serialization-length))
   ;;
   self)
  )

(defclass kcf_csrt_track_dual::YoloDetectResponse
  :super ros::object
  :slots (_result ))

(defmethod kcf_csrt_track_dual::YoloDetectResponse
  (:init
   (&key
    ((:result __result) (instance kcf_csrt_track_dual::YoloResult :init))
    )
   (send-super :init)
   (setq _result __result)
   self)
  (:result
   (&rest __result)
   (if (keywordp (car __result))
       (send* _result __result)
     (progn
       (if __result (setq _result (car __result)))
       _result)))
  (:serialization-length
   ()
   (+
    ;; kcf_csrt_track_dual/YoloResult _result
    (send _result :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; kcf_csrt_track_dual/YoloResult _result
       (send _result :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; kcf_csrt_track_dual/YoloResult _result
     (send _result :deserialize buf ptr-) (incf ptr- (send _result :serialization-length))
   ;;
   self)
  )

(defclass kcf_csrt_track_dual::YoloDetect
  :super ros::object
  :slots ())

(setf (get kcf_csrt_track_dual::YoloDetect :md5sum-) "4692df7cda3a9a181c0dc11fd63f9d37")
(setf (get kcf_csrt_track_dual::YoloDetect :datatype-) "kcf_csrt_track_dual/YoloDetect")
(setf (get kcf_csrt_track_dual::YoloDetect :request) kcf_csrt_track_dual::YoloDetectRequest)
(setf (get kcf_csrt_track_dual::YoloDetect :response) kcf_csrt_track_dual::YoloDetectResponse)

(defmethod kcf_csrt_track_dual::YoloDetectRequest
  (:response () (instance kcf_csrt_track_dual::YoloDetectResponse :init)))

(setf (get kcf_csrt_track_dual::YoloDetectRequest :md5sum-) "4692df7cda3a9a181c0dc11fd63f9d37")
(setf (get kcf_csrt_track_dual::YoloDetectRequest :datatype-) "kcf_csrt_track_dual/YoloDetectRequest")
(setf (get kcf_csrt_track_dual::YoloDetectRequest :definition-)
      "sensor_msgs/Image image_input

================================================================================
MSG: sensor_msgs/Image
# This message contains an uncompressed image
# (0, 0) is at top-left corner of image
#

Header header        # Header timestamp should be acquisition time of image
                     # Header frame_id should be optical frame of camera
                     # origin of frame should be optical center of camera
                     # +x should point to the right in the image
                     # +y should point down in the image
                     # +z should point into to plane of the image
                     # If the frame_id here and the frame_id of the CameraInfo
                     # message associated with the image conflict
                     # the behavior is undefined

uint32 height         # image height, that is, number of rows
uint32 width          # image width, that is, number of columns

# The legal values for encoding are in file src/image_encodings.cpp
# If you want to standardize a new string format, join
# ros-users@lists.sourceforge.net and send an email proposing a new encoding.

string encoding       # Encoding of pixels -- channel meaning, ordering, size
                      # taken from the list of strings in include/sensor_msgs/image_encodings.h

uint8 is_bigendian    # is this data bigendian?
uint32 step           # Full row length in bytes
uint8[] data          # actual matrix data, size is (step * rows)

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
---
YoloResult result

================================================================================
MSG: kcf_csrt_track_dual/YoloResult
Header header
YoloDetection[] detections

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

================================================================================
MSG: kcf_csrt_track_dual/YoloDetection
int32 id
int32 x
int32 y
int32 w
int32 h
float32 confidence
int32 class_id
")

(setf (get kcf_csrt_track_dual::YoloDetectResponse :md5sum-) "4692df7cda3a9a181c0dc11fd63f9d37")
(setf (get kcf_csrt_track_dual::YoloDetectResponse :datatype-) "kcf_csrt_track_dual/YoloDetectResponse")
(setf (get kcf_csrt_track_dual::YoloDetectResponse :definition-)
      "sensor_msgs/Image image_input

================================================================================
MSG: sensor_msgs/Image
# This message contains an uncompressed image
# (0, 0) is at top-left corner of image
#

Header header        # Header timestamp should be acquisition time of image
                     # Header frame_id should be optical frame of camera
                     # origin of frame should be optical center of camera
                     # +x should point to the right in the image
                     # +y should point down in the image
                     # +z should point into to plane of the image
                     # If the frame_id here and the frame_id of the CameraInfo
                     # message associated with the image conflict
                     # the behavior is undefined

uint32 height         # image height, that is, number of rows
uint32 width          # image width, that is, number of columns

# The legal values for encoding are in file src/image_encodings.cpp
# If you want to standardize a new string format, join
# ros-users@lists.sourceforge.net and send an email proposing a new encoding.

string encoding       # Encoding of pixels -- channel meaning, ordering, size
                      # taken from the list of strings in include/sensor_msgs/image_encodings.h

uint8 is_bigendian    # is this data bigendian?
uint32 step           # Full row length in bytes
uint8[] data          # actual matrix data, size is (step * rows)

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
---
YoloResult result

================================================================================
MSG: kcf_csrt_track_dual/YoloResult
Header header
YoloDetection[] detections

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

================================================================================
MSG: kcf_csrt_track_dual/YoloDetection
int32 id
int32 x
int32 y
int32 w
int32 h
float32 confidence
int32 class_id
")



(provide :kcf_csrt_track_dual/YoloDetect "4692df7cda3a9a181c0dc11fd63f9d37")


