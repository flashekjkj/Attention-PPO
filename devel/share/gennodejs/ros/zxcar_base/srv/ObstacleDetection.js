// Auto-generated. Do not edit!

// (in-package zxcar_base.srv)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let geometry_msgs = _finder('geometry_msgs');

//-----------------------------------------------------------


//-----------------------------------------------------------

class ObstacleDetectionRequest {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.detection_point = null;
    }
    else {
      if (initObj.hasOwnProperty('detection_point')) {
        this.detection_point = initObj.detection_point
      }
      else {
        this.detection_point = new geometry_msgs.msg.Point();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type ObstacleDetectionRequest
    // Serialize message field [detection_point]
    bufferOffset = geometry_msgs.msg.Point.serialize(obj.detection_point, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type ObstacleDetectionRequest
    let len;
    let data = new ObstacleDetectionRequest(null);
    // Deserialize message field [detection_point]
    data.detection_point = geometry_msgs.msg.Point.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 24;
  }

  static datatype() {
    // Returns string type for a service object
    return 'zxcar_base/ObstacleDetectionRequest';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'b911e38ba6e9228e2a4027b8920ad041';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # 请求参数
    geometry_msgs/Point detection_point  # 检测中心点坐标
    
    ================================================================================
    MSG: geometry_msgs/Point
    # This contains the position of a point in free space
    float64 x
    float64 y
    float64 z
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new ObstacleDetectionRequest(null);
    if (msg.detection_point !== undefined) {
      resolved.detection_point = geometry_msgs.msg.Point.Resolve(msg.detection_point)
    }
    else {
      resolved.detection_point = new geometry_msgs.msg.Point()
    }

    return resolved;
    }
};

class ObstacleDetectionResponse {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.obstacle_detected = null;
    }
    else {
      if (initObj.hasOwnProperty('obstacle_detected')) {
        this.obstacle_detected = initObj.obstacle_detected
      }
      else {
        this.obstacle_detected = false;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type ObstacleDetectionResponse
    // Serialize message field [obstacle_detected]
    bufferOffset = _serializer.bool(obj.obstacle_detected, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type ObstacleDetectionResponse
    let len;
    let data = new ObstacleDetectionResponse(null);
    // Deserialize message field [obstacle_detected]
    data.obstacle_detected = _deserializer.bool(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 1;
  }

  static datatype() {
    // Returns string type for a service object
    return 'zxcar_base/ObstacleDetectionResponse';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '4a2be86336460fd37e8ca329cacdf6dd';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # 返回结果
    bool obstacle_detected               # 是否检测到障碍物
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new ObstacleDetectionResponse(null);
    if (msg.obstacle_detected !== undefined) {
      resolved.obstacle_detected = msg.obstacle_detected;
    }
    else {
      resolved.obstacle_detected = false
    }

    return resolved;
    }
};

module.exports = {
  Request: ObstacleDetectionRequest,
  Response: ObstacleDetectionResponse,
  md5sum() { return '753c1ba8983b6e43f6ef315a5157c918'; },
  datatype() { return 'zxcar_base/ObstacleDetection'; }
};
