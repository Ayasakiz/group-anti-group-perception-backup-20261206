// Auto-generated. Do not edit!

// (in-package kcf_csrt_track_dual.srv)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let sensor_msgs = _finder('sensor_msgs');

//-----------------------------------------------------------

let YoloResult = require('../msg/YoloResult.js');

//-----------------------------------------------------------

class YoloDetectRequest {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.image_input = null;
    }
    else {
      if (initObj.hasOwnProperty('image_input')) {
        this.image_input = initObj.image_input
      }
      else {
        this.image_input = new sensor_msgs.msg.Image();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type YoloDetectRequest
    // Serialize message field [image_input]
    bufferOffset = sensor_msgs.msg.Image.serialize(obj.image_input, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type YoloDetectRequest
    let len;
    let data = new YoloDetectRequest(null);
    // Deserialize message field [image_input]
    data.image_input = sensor_msgs.msg.Image.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += sensor_msgs.msg.Image.getMessageSize(object.image_input);
    return length;
  }

  static datatype() {
    // Returns string type for a service object
    return 'kcf_csrt_track_dual/YoloDetectRequest';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'a0acb816f04c0e50186c5d2f5ed9c9aa';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    sensor_msgs/Image image_input
    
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
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new YoloDetectRequest(null);
    if (msg.image_input !== undefined) {
      resolved.image_input = sensor_msgs.msg.Image.Resolve(msg.image_input)
    }
    else {
      resolved.image_input = new sensor_msgs.msg.Image()
    }

    return resolved;
    }
};

class YoloDetectResponse {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.result = null;
    }
    else {
      if (initObj.hasOwnProperty('result')) {
        this.result = initObj.result
      }
      else {
        this.result = new YoloResult();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type YoloDetectResponse
    // Serialize message field [result]
    bufferOffset = YoloResult.serialize(obj.result, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type YoloDetectResponse
    let len;
    let data = new YoloDetectResponse(null);
    // Deserialize message field [result]
    data.result = YoloResult.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += YoloResult.getMessageSize(object.result);
    return length;
  }

  static datatype() {
    // Returns string type for a service object
    return 'kcf_csrt_track_dual/YoloDetectResponse';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'e076cc937f97e6b21f28648742adba3a';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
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
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new YoloDetectResponse(null);
    if (msg.result !== undefined) {
      resolved.result = YoloResult.Resolve(msg.result)
    }
    else {
      resolved.result = new YoloResult()
    }

    return resolved;
    }
};

module.exports = {
  Request: YoloDetectRequest,
  Response: YoloDetectResponse,
  md5sum() { return '4692df7cda3a9a181c0dc11fd63f9d37'; },
  datatype() { return 'kcf_csrt_track_dual/YoloDetect'; }
};
