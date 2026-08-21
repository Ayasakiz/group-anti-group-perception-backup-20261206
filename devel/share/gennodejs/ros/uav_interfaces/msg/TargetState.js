// Auto-generated. Do not edit!

// (in-package uav_interfaces.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let std_msgs = _finder('std_msgs');

//-----------------------------------------------------------

class TargetState {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.header = null;
      this.valid = null;
      this.track_id = null;
      this.source = null;
      this.azimuth_body_rad = null;
      this.elevation_body_rad = null;
      this.range_m = null;
      this.confidence = null;
      this.lon_deg = null;
      this.lat_deg = null;
      this.alt_m = null;
      this.ve_mps = null;
      this.vn_mps = null;
      this.vd_mps = null;
      this.data_timestamp_ms = null;
    }
    else {
      if (initObj.hasOwnProperty('header')) {
        this.header = initObj.header
      }
      else {
        this.header = new std_msgs.msg.Header();
      }
      if (initObj.hasOwnProperty('valid')) {
        this.valid = initObj.valid
      }
      else {
        this.valid = false;
      }
      if (initObj.hasOwnProperty('track_id')) {
        this.track_id = initObj.track_id
      }
      else {
        this.track_id = 0;
      }
      if (initObj.hasOwnProperty('source')) {
        this.source = initObj.source
      }
      else {
        this.source = 0;
      }
      if (initObj.hasOwnProperty('azimuth_body_rad')) {
        this.azimuth_body_rad = initObj.azimuth_body_rad
      }
      else {
        this.azimuth_body_rad = 0.0;
      }
      if (initObj.hasOwnProperty('elevation_body_rad')) {
        this.elevation_body_rad = initObj.elevation_body_rad
      }
      else {
        this.elevation_body_rad = 0.0;
      }
      if (initObj.hasOwnProperty('range_m')) {
        this.range_m = initObj.range_m
      }
      else {
        this.range_m = 0.0;
      }
      if (initObj.hasOwnProperty('confidence')) {
        this.confidence = initObj.confidence
      }
      else {
        this.confidence = 0.0;
      }
      if (initObj.hasOwnProperty('lon_deg')) {
        this.lon_deg = initObj.lon_deg
      }
      else {
        this.lon_deg = 0.0;
      }
      if (initObj.hasOwnProperty('lat_deg')) {
        this.lat_deg = initObj.lat_deg
      }
      else {
        this.lat_deg = 0.0;
      }
      if (initObj.hasOwnProperty('alt_m')) {
        this.alt_m = initObj.alt_m
      }
      else {
        this.alt_m = 0.0;
      }
      if (initObj.hasOwnProperty('ve_mps')) {
        this.ve_mps = initObj.ve_mps
      }
      else {
        this.ve_mps = 0.0;
      }
      if (initObj.hasOwnProperty('vn_mps')) {
        this.vn_mps = initObj.vn_mps
      }
      else {
        this.vn_mps = 0.0;
      }
      if (initObj.hasOwnProperty('vd_mps')) {
        this.vd_mps = initObj.vd_mps
      }
      else {
        this.vd_mps = 0.0;
      }
      if (initObj.hasOwnProperty('data_timestamp_ms')) {
        this.data_timestamp_ms = initObj.data_timestamp_ms
      }
      else {
        this.data_timestamp_ms = 0.0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type TargetState
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    // Serialize message field [valid]
    bufferOffset = _serializer.bool(obj.valid, buffer, bufferOffset);
    // Serialize message field [track_id]
    bufferOffset = _serializer.uint32(obj.track_id, buffer, bufferOffset);
    // Serialize message field [source]
    bufferOffset = _serializer.uint8(obj.source, buffer, bufferOffset);
    // Serialize message field [azimuth_body_rad]
    bufferOffset = _serializer.float32(obj.azimuth_body_rad, buffer, bufferOffset);
    // Serialize message field [elevation_body_rad]
    bufferOffset = _serializer.float32(obj.elevation_body_rad, buffer, bufferOffset);
    // Serialize message field [range_m]
    bufferOffset = _serializer.float32(obj.range_m, buffer, bufferOffset);
    // Serialize message field [confidence]
    bufferOffset = _serializer.float32(obj.confidence, buffer, bufferOffset);
    // Serialize message field [lon_deg]
    bufferOffset = _serializer.float64(obj.lon_deg, buffer, bufferOffset);
    // Serialize message field [lat_deg]
    bufferOffset = _serializer.float64(obj.lat_deg, buffer, bufferOffset);
    // Serialize message field [alt_m]
    bufferOffset = _serializer.float32(obj.alt_m, buffer, bufferOffset);
    // Serialize message field [ve_mps]
    bufferOffset = _serializer.float32(obj.ve_mps, buffer, bufferOffset);
    // Serialize message field [vn_mps]
    bufferOffset = _serializer.float32(obj.vn_mps, buffer, bufferOffset);
    // Serialize message field [vd_mps]
    bufferOffset = _serializer.float32(obj.vd_mps, buffer, bufferOffset);
    // Serialize message field [data_timestamp_ms]
    bufferOffset = _serializer.float64(obj.data_timestamp_ms, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type TargetState
    let len;
    let data = new TargetState(null);
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    // Deserialize message field [valid]
    data.valid = _deserializer.bool(buffer, bufferOffset);
    // Deserialize message field [track_id]
    data.track_id = _deserializer.uint32(buffer, bufferOffset);
    // Deserialize message field [source]
    data.source = _deserializer.uint8(buffer, bufferOffset);
    // Deserialize message field [azimuth_body_rad]
    data.azimuth_body_rad = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [elevation_body_rad]
    data.elevation_body_rad = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [range_m]
    data.range_m = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [confidence]
    data.confidence = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [lon_deg]
    data.lon_deg = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [lat_deg]
    data.lat_deg = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [alt_m]
    data.alt_m = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [ve_mps]
    data.ve_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [vn_mps]
    data.vn_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [vd_mps]
    data.vd_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [data_timestamp_ms]
    data.data_timestamp_ms = _deserializer.float64(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += std_msgs.msg.Header.getMessageSize(object.header);
    return length + 62;
  }

  static datatype() {
    // Returns string type for a message object
    return 'uav_interfaces/TargetState';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '1dbd23c33702b4c2d4f985935fff41f6';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    std_msgs/Header header
    bool valid
    
    uint32 track_id
    
    # 1=vision 2=radar 3=fusion
    uint8 source
    
    # ── 视觉字段（source=1/3 时有效）──────────────────────────────
    # Line-of-sight angles in body frame (rad)
    float32 azimuth_body_rad
    float32 elevation_body_rad
    float32 range_m
    float32 confidence
    
    # ── 雷达/融合字段（source=2/3 时有效）────────────────────────
    # 目标全球坐标位置
    float64 lon_deg
    float64 lat_deg
    float32 alt_m
    
    # 目标NED速度 (m/s)
    float32 ve_mps
    float32 vn_mps
    float32 vd_mps
    
    # 雷达原始数据时戳 (ms)，视觉来源填 0
    float64 data_timestamp_ms
    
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
    const resolved = new TargetState(null);
    if (msg.header !== undefined) {
      resolved.header = std_msgs.msg.Header.Resolve(msg.header)
    }
    else {
      resolved.header = new std_msgs.msg.Header()
    }

    if (msg.valid !== undefined) {
      resolved.valid = msg.valid;
    }
    else {
      resolved.valid = false
    }

    if (msg.track_id !== undefined) {
      resolved.track_id = msg.track_id;
    }
    else {
      resolved.track_id = 0
    }

    if (msg.source !== undefined) {
      resolved.source = msg.source;
    }
    else {
      resolved.source = 0
    }

    if (msg.azimuth_body_rad !== undefined) {
      resolved.azimuth_body_rad = msg.azimuth_body_rad;
    }
    else {
      resolved.azimuth_body_rad = 0.0
    }

    if (msg.elevation_body_rad !== undefined) {
      resolved.elevation_body_rad = msg.elevation_body_rad;
    }
    else {
      resolved.elevation_body_rad = 0.0
    }

    if (msg.range_m !== undefined) {
      resolved.range_m = msg.range_m;
    }
    else {
      resolved.range_m = 0.0
    }

    if (msg.confidence !== undefined) {
      resolved.confidence = msg.confidence;
    }
    else {
      resolved.confidence = 0.0
    }

    if (msg.lon_deg !== undefined) {
      resolved.lon_deg = msg.lon_deg;
    }
    else {
      resolved.lon_deg = 0.0
    }

    if (msg.lat_deg !== undefined) {
      resolved.lat_deg = msg.lat_deg;
    }
    else {
      resolved.lat_deg = 0.0
    }

    if (msg.alt_m !== undefined) {
      resolved.alt_m = msg.alt_m;
    }
    else {
      resolved.alt_m = 0.0
    }

    if (msg.ve_mps !== undefined) {
      resolved.ve_mps = msg.ve_mps;
    }
    else {
      resolved.ve_mps = 0.0
    }

    if (msg.vn_mps !== undefined) {
      resolved.vn_mps = msg.vn_mps;
    }
    else {
      resolved.vn_mps = 0.0
    }

    if (msg.vd_mps !== undefined) {
      resolved.vd_mps = msg.vd_mps;
    }
    else {
      resolved.vd_mps = 0.0
    }

    if (msg.data_timestamp_ms !== undefined) {
      resolved.data_timestamp_ms = msg.data_timestamp_ms;
    }
    else {
      resolved.data_timestamp_ms = 0.0
    }

    return resolved;
    }
};

module.exports = TargetState;
