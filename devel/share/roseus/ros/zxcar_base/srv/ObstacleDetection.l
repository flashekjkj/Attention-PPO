;; Auto-generated. Do not edit!


(when (boundp 'zxcar_base::ObstacleDetection)
  (if (not (find-package "ZXCAR_BASE"))
    (make-package "ZXCAR_BASE"))
  (shadow 'ObstacleDetection (find-package "ZXCAR_BASE")))
(unless (find-package "ZXCAR_BASE::OBSTACLEDETECTION")
  (make-package "ZXCAR_BASE::OBSTACLEDETECTION"))
(unless (find-package "ZXCAR_BASE::OBSTACLEDETECTIONREQUEST")
  (make-package "ZXCAR_BASE::OBSTACLEDETECTIONREQUEST"))
(unless (find-package "ZXCAR_BASE::OBSTACLEDETECTIONRESPONSE")
  (make-package "ZXCAR_BASE::OBSTACLEDETECTIONRESPONSE"))

(in-package "ROS")

(if (not (find-package "GEOMETRY_MSGS"))
  (ros::roseus-add-msgs "geometry_msgs"))




(defclass zxcar_base::ObstacleDetectionRequest
  :super ros::object
  :slots (_detection_point ))

(defmethod zxcar_base::ObstacleDetectionRequest
  (:init
   (&key
    ((:detection_point __detection_point) (instance geometry_msgs::Point :init))
    )
   (send-super :init)
   (setq _detection_point __detection_point)
   self)
  (:detection_point
   (&rest __detection_point)
   (if (keywordp (car __detection_point))
       (send* _detection_point __detection_point)
     (progn
       (if __detection_point (setq _detection_point (car __detection_point)))
       _detection_point)))
  (:serialization-length
   ()
   (+
    ;; geometry_msgs/Point _detection_point
    (send _detection_point :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; geometry_msgs/Point _detection_point
       (send _detection_point :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; geometry_msgs/Point _detection_point
     (send _detection_point :deserialize buf ptr-) (incf ptr- (send _detection_point :serialization-length))
   ;;
   self)
  )

(defclass zxcar_base::ObstacleDetectionResponse
  :super ros::object
  :slots (_obstacle_detected ))

(defmethod zxcar_base::ObstacleDetectionResponse
  (:init
   (&key
    ((:obstacle_detected __obstacle_detected) nil)
    )
   (send-super :init)
   (setq _obstacle_detected __obstacle_detected)
   self)
  (:obstacle_detected
   (&optional (__obstacle_detected :null))
   (if (not (eq __obstacle_detected :null)) (setq _obstacle_detected __obstacle_detected)) _obstacle_detected)
  (:serialization-length
   ()
   (+
    ;; bool _obstacle_detected
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool _obstacle_detected
       (if _obstacle_detected (write-byte -1 s) (write-byte 0 s))
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool _obstacle_detected
     (setq _obstacle_detected (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;;
   self)
  )

(defclass zxcar_base::ObstacleDetection
  :super ros::object
  :slots ())

(setf (get zxcar_base::ObstacleDetection :md5sum-) "753c1ba8983b6e43f6ef315a5157c918")
(setf (get zxcar_base::ObstacleDetection :datatype-) "zxcar_base/ObstacleDetection")
(setf (get zxcar_base::ObstacleDetection :request) zxcar_base::ObstacleDetectionRequest)
(setf (get zxcar_base::ObstacleDetection :response) zxcar_base::ObstacleDetectionResponse)

(defmethod zxcar_base::ObstacleDetectionRequest
  (:response () (instance zxcar_base::ObstacleDetectionResponse :init)))

(setf (get zxcar_base::ObstacleDetectionRequest :md5sum-) "753c1ba8983b6e43f6ef315a5157c918")
(setf (get zxcar_base::ObstacleDetectionRequest :datatype-) "zxcar_base/ObstacleDetectionRequest")
(setf (get zxcar_base::ObstacleDetectionRequest :definition-)
      "# 请求参数
geometry_msgs/Point detection_point  # 检测中心点坐标

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z
---
# 返回结果
bool obstacle_detected               # 是否检测到障碍物
")

(setf (get zxcar_base::ObstacleDetectionResponse :md5sum-) "753c1ba8983b6e43f6ef315a5157c918")
(setf (get zxcar_base::ObstacleDetectionResponse :datatype-) "zxcar_base/ObstacleDetectionResponse")
(setf (get zxcar_base::ObstacleDetectionResponse :definition-)
      "# 请求参数
geometry_msgs/Point detection_point  # 检测中心点坐标

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z
---
# 返回结果
bool obstacle_detected               # 是否检测到障碍物
")



(provide :zxcar_base/ObstacleDetection "753c1ba8983b6e43f6ef315a5157c918")


