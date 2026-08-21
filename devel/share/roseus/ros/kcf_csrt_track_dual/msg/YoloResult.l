;; Auto-generated. Do not edit!


(when (boundp 'kcf_csrt_track_dual::YoloResult)
  (if (not (find-package "KCF_CSRT_TRACK_DUAL"))
    (make-package "KCF_CSRT_TRACK_DUAL"))
  (shadow 'YoloResult (find-package "KCF_CSRT_TRACK_DUAL")))
(unless (find-package "KCF_CSRT_TRACK_DUAL::YOLORESULT")
  (make-package "KCF_CSRT_TRACK_DUAL::YOLORESULT"))

(in-package "ROS")
;;//! \htmlinclude YoloResult.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass kcf_csrt_track_dual::YoloResult
  :super ros::object
  :slots (_header _detections ))

(defmethod kcf_csrt_track_dual::YoloResult
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:detections __detections) ())
    )
   (send-super :init)
   (setq _header __header)
   (setq _detections __detections)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:detections
   (&rest __detections)
   (if (keywordp (car __detections))
       (send* _detections __detections)
     (progn
       (if __detections (setq _detections (car __detections)))
       _detections)))
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; kcf_csrt_track_dual/YoloDetection[] _detections
    (apply #'+ (send-all _detections :serialization-length)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; kcf_csrt_track_dual/YoloDetection[] _detections
     (write-long (length _detections) s)
     (dolist (elem _detections)
       (send elem :serialize s)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; kcf_csrt_track_dual/YoloDetection[] _detections
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _detections (let (r) (dotimes (i n) (push (instance kcf_csrt_track_dual::YoloDetection :init) r)) r))
     (dolist (elem- _detections)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;;
   self)
  )

(setf (get kcf_csrt_track_dual::YoloResult :md5sum-) "d7fc721ed2f3d2349f6b4e828b2365ce")
(setf (get kcf_csrt_track_dual::YoloResult :datatype-) "kcf_csrt_track_dual/YoloResult")
(setf (get kcf_csrt_track_dual::YoloResult :definition-)
      "Header header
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



(provide :kcf_csrt_track_dual/YoloResult "d7fc721ed2f3d2349f6b4e828b2365ce")


