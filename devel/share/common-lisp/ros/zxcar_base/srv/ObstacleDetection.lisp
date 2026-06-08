; Auto-generated. Do not edit!


(cl:in-package zxcar_base-srv)


;//! \htmlinclude ObstacleDetection-request.msg.html

(cl:defclass <ObstacleDetection-request> (roslisp-msg-protocol:ros-message)
  ((detection_point
    :reader detection_point
    :initarg :detection_point
    :type geometry_msgs-msg:Point
    :initform (cl:make-instance 'geometry_msgs-msg:Point)))
)

(cl:defclass ObstacleDetection-request (<ObstacleDetection-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <ObstacleDetection-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'ObstacleDetection-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name zxcar_base-srv:<ObstacleDetection-request> is deprecated: use zxcar_base-srv:ObstacleDetection-request instead.")))

(cl:ensure-generic-function 'detection_point-val :lambda-list '(m))
(cl:defmethod detection_point-val ((m <ObstacleDetection-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader zxcar_base-srv:detection_point-val is deprecated.  Use zxcar_base-srv:detection_point instead.")
  (detection_point m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <ObstacleDetection-request>) ostream)
  "Serializes a message object of type '<ObstacleDetection-request>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'detection_point) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <ObstacleDetection-request>) istream)
  "Deserializes a message object of type '<ObstacleDetection-request>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'detection_point) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<ObstacleDetection-request>)))
  "Returns string type for a service object of type '<ObstacleDetection-request>"
  "zxcar_base/ObstacleDetectionRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ObstacleDetection-request)))
  "Returns string type for a service object of type 'ObstacleDetection-request"
  "zxcar_base/ObstacleDetectionRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<ObstacleDetection-request>)))
  "Returns md5sum for a message object of type '<ObstacleDetection-request>"
  "753c1ba8983b6e43f6ef315a5157c918")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'ObstacleDetection-request)))
  "Returns md5sum for a message object of type 'ObstacleDetection-request"
  "753c1ba8983b6e43f6ef315a5157c918")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<ObstacleDetection-request>)))
  "Returns full string definition for message of type '<ObstacleDetection-request>"
  (cl:format cl:nil "# 请求参数~%geometry_msgs/Point detection_point  # 检测中心点坐标~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'ObstacleDetection-request)))
  "Returns full string definition for message of type 'ObstacleDetection-request"
  (cl:format cl:nil "# 请求参数~%geometry_msgs/Point detection_point  # 检测中心点坐标~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <ObstacleDetection-request>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'detection_point))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <ObstacleDetection-request>))
  "Converts a ROS message object to a list"
  (cl:list 'ObstacleDetection-request
    (cl:cons ':detection_point (detection_point msg))
))
;//! \htmlinclude ObstacleDetection-response.msg.html

(cl:defclass <ObstacleDetection-response> (roslisp-msg-protocol:ros-message)
  ((obstacle_detected
    :reader obstacle_detected
    :initarg :obstacle_detected
    :type cl:boolean
    :initform cl:nil))
)

(cl:defclass ObstacleDetection-response (<ObstacleDetection-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <ObstacleDetection-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'ObstacleDetection-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name zxcar_base-srv:<ObstacleDetection-response> is deprecated: use zxcar_base-srv:ObstacleDetection-response instead.")))

(cl:ensure-generic-function 'obstacle_detected-val :lambda-list '(m))
(cl:defmethod obstacle_detected-val ((m <ObstacleDetection-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader zxcar_base-srv:obstacle_detected-val is deprecated.  Use zxcar_base-srv:obstacle_detected instead.")
  (obstacle_detected m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <ObstacleDetection-response>) ostream)
  "Serializes a message object of type '<ObstacleDetection-response>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'obstacle_detected) 1 0)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <ObstacleDetection-response>) istream)
  "Deserializes a message object of type '<ObstacleDetection-response>"
    (cl:setf (cl:slot-value msg 'obstacle_detected) (cl:not (cl:zerop (cl:read-byte istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<ObstacleDetection-response>)))
  "Returns string type for a service object of type '<ObstacleDetection-response>"
  "zxcar_base/ObstacleDetectionResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ObstacleDetection-response)))
  "Returns string type for a service object of type 'ObstacleDetection-response"
  "zxcar_base/ObstacleDetectionResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<ObstacleDetection-response>)))
  "Returns md5sum for a message object of type '<ObstacleDetection-response>"
  "753c1ba8983b6e43f6ef315a5157c918")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'ObstacleDetection-response)))
  "Returns md5sum for a message object of type 'ObstacleDetection-response"
  "753c1ba8983b6e43f6ef315a5157c918")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<ObstacleDetection-response>)))
  "Returns full string definition for message of type '<ObstacleDetection-response>"
  (cl:format cl:nil "# 返回结果~%bool obstacle_detected               # 是否检测到障碍物~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'ObstacleDetection-response)))
  "Returns full string definition for message of type 'ObstacleDetection-response"
  (cl:format cl:nil "# 返回结果~%bool obstacle_detected               # 是否检测到障碍物~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <ObstacleDetection-response>))
  (cl:+ 0
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <ObstacleDetection-response>))
  "Converts a ROS message object to a list"
  (cl:list 'ObstacleDetection-response
    (cl:cons ':obstacle_detected (obstacle_detected msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'ObstacleDetection)))
  'ObstacleDetection-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'ObstacleDetection)))
  'ObstacleDetection-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ObstacleDetection)))
  "Returns string type for a service object of type '<ObstacleDetection>"
  "zxcar_base/ObstacleDetection")