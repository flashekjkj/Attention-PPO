
(cl:in-package :asdf)

(defsystem "zxcar_base-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :geometry_msgs-msg
)
  :components ((:file "_package")
    (:file "ObstacleDetection" :depends-on ("_package_ObstacleDetection"))
    (:file "_package_ObstacleDetection" :depends-on ("_package"))
  ))