
(cl:in-package :asdf)

(defsystem "uav_interfaces-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :sensor_msgs-msg
               :uav_interfaces-msg
)
  :components ((:file "_package")
    (:file "YoloDetect" :depends-on ("_package_YoloDetect"))
    (:file "_package_YoloDetect" :depends-on ("_package"))
  ))