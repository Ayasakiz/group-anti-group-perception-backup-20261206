
(cl:in-package :asdf)

(defsystem "uav_interfaces-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :std_msgs-msg
)
  :components ((:file "_package")
    (:file "CtrlCommand" :depends-on ("_package_CtrlCommand"))
    (:file "_package_CtrlCommand" :depends-on ("_package"))
    (:file "EgoState" :depends-on ("_package_EgoState"))
    (:file "_package_EgoState" :depends-on ("_package"))
    (:file "MissionMode" :depends-on ("_package_MissionMode"))
    (:file "_package_MissionMode" :depends-on ("_package"))
    (:file "Setpoint" :depends-on ("_package_Setpoint"))
    (:file "_package_Setpoint" :depends-on ("_package"))
    (:file "TargetState" :depends-on ("_package_TargetState"))
    (:file "_package_TargetState" :depends-on ("_package"))
    (:file "YoloDetection" :depends-on ("_package_YoloDetection"))
    (:file "_package_YoloDetection" :depends-on ("_package"))
    (:file "YoloResult" :depends-on ("_package_YoloResult"))
    (:file "_package_YoloResult" :depends-on ("_package"))
  ))