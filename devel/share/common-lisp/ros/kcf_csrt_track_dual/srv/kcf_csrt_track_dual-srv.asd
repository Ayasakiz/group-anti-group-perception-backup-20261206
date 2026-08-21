
(cl:in-package :asdf)

(defsystem "kcf_csrt_track_dual-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :kcf_csrt_track_dual-msg
               :sensor_msgs-msg
)
  :components ((:file "_package")
    (:file "YoloDetect" :depends-on ("_package_YoloDetect"))
    (:file "_package_YoloDetect" :depends-on ("_package"))
  ))