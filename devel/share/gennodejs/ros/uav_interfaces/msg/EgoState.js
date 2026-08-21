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

class EgoState {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.header = null;
      this.valid = null;
      this.roll_rad = null;
      this.pitch_rad = null;
      this.yaw_rad = null;
      this.vn_mps = null;
      this.ve_mps = null;
      this.vd_mps = null;
      this.airspeed_mps = null;
      this.pos_n_m = null;
      this.pos_e_m = null;
      this.pos_d_m = null;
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
      if (initObj.hasOwnProperty('roll_rad')) {
        this.roll_rad = initObj.roll_rad
      }
      else {
        this.roll_rad = 0.0;
      }
      if (initObj.hasOwnProperty('pitch_rad')) {
        this.pitch_rad = initObj.pitch_rad
      }
      else {
        this.pitch_rad = 0.0;
      }
      if (initObj.hasOwnProperty('yaw_rad')) {
        this.yaw_rad = initObj.yaw_rad
      }
      else {
        this.yaw_rad = 0.0;
      }
      if (initObj.hasOwnProperty('vn_mps')) {
        this.vn_mps = initObj.vn_mps
      }
      else {
        this.vn_mps = 0.0;
      }
      if (initObj.hasOwnProperty('ve_mps')) {
        this.ve_mps = initObj.ve_mps
      }
      else {
        this.ve_mps = 0.0;
      }
      if (initObj.hasOwnProperty('vd_mps')) {
        this.vd_mps = initObj.vd_mps
      }
      else {
        this.vd_mps = 0.0;
      }
      if (initObj.hasOwnProperty('airspeed_mps')) {
        this.airspeed_mps = initObj.airspeed_mps
      }
      else {
        this.airspeed_mps = 0.0;
      }
      if (initObj.hasOwnProperty('pos_n_m')) {
        this.pos_n_m = initObj.pos_n_m
      }
      else {
        this.pos_n_m = 0.0;
      }
      if (initObj.hasOwnProperty('pos_e_m')) {
        this.pos_e_m = initObj.pos_e_m
      }
      else {
        this.pos_e_m = 0.0;
      }
      if (initObj.hasOwnProperty('pos_d_m')) {
        this.pos_d_m = initObj.pos_d_m
      }
      else {
        this.pos_d_m = 0.0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type EgoState
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    // Serialize message field [valid]
    bufferOffset = _serializer.bool(obj.valid, buffer, bufferOffset);
    // Serialize message field [roll_rad]
    bufferOffset = _serializer.float32(obj.roll_rad, buffer, bufferOffset);
    // Serialize message field [pitch_rad]
    bufferOffset = _serializer.float32(obj.pitch_rad, buffer, bufferOffset);
    // Serialize message field [yaw_rad]
    bufferOffset = _serializer.float32(obj.yaw_rad, buffer, bufferOffset);
    // Serialize message field [vn_mps]
    bufferOffset = _serializer.float32(obj.vn_mps, buffer, bufferOffset);
    // Serialize message field [ve_mps]
    bufferOffset = _serializer.float32(obj.ve_mps, buffer, bufferOffset);
    // Serialize message field [vd_mps]
    bufferOffset = _serializer.float32(obj.vd_mps, buffer, bufferOffset);
    // Serialize message field [airspeed_mps]
    bufferOffset = _serializer.float32(obj.airspeed_mps, buffer, bufferOffset);
    // Serialize message field [pos_n_m]
    bufferOffset = _serializer.float32(obj.pos_n_m, buffer, bufferOffset);
    // Serialize message field [pos_e_m]
    bufferOffset = _serializer.float32(obj.pos_e_m, buffer, bufferOffset);
    // Serialize message field [pos_d_m]
    bufferOffset = _serializer.float32(obj.pos_d_m, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type EgoState
    let len;
    let data = new EgoState(null);
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    // Deserialize message field [valid]
    data.valid = _deserializer.bool(buffer, bufferOffset);
    // Deserialize message field [roll_rad]
    data.roll_rad = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [pitch_rad]
    data.pitch_rad = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [yaw_rad]
    data.yaw_rad = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [vn_mps]
    data.vn_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [ve_mps]
    data.ve_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [vd_mps]
    data.vd_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [airspeed_mps]
    data.airspeed_mps = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [pos_n_m]
    data.pos_n_m = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [pos_e_m]
    data.pos_e_m = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [pos_d_m]
    data.pos_d_m = _deserializer.float32(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += std_msgs.msg.Header.getMessageSize(object.header);
    return length + 41;
  }

  static datatype() {
    // Returns string type for a message object
    return 'uav_interfaces/EgoState';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '9e81f0ce890b0d0687f6dca8736bdf27';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    std_msgs/Header header
    bool valid
    
    # Aircraft attitude in body frame (rad)
    float32 roll_rad
    float32 pitch_rad
    float32 yaw_rad
    
    # Velocity in NED (m/s)
    float32 vn_mps
    float32 ve_mps
    float32 vd_mps
    
    float32 airspeed_mps
    
    # Local NED position provided directly by flight controller (m)
    # x=North, y=East, z=Down
    float32 pos_n_m
    float32 pos_e_m
    float32 pos_d_m
    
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
    const resolved = new EgoState(null);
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

    if (msg.roll_rad !== undefined) {
      resolved.roll_rad = msg.roll_rad;
    }
    else {
      resolved.roll_rad = 0.0
    }

    if (msg.pitch_rad !== undefined) {
      resolved.pitch_rad = msg.pitch_rad;
    }
    else {
      resolved.pitch_rad = 0.0
    }

    if (msg.yaw_rad !== undefined) {
      resolved.yaw_rad = msg.yaw_rad;
    }
    else {
      resolved.yaw_rad = 0.0
    }

    if (msg.vn_mps !== undefined) {
      resolved.vn_mps = msg.vn_mps;
    }
    else {
      resolved.vn_mps = 0.0
    }

    if (msg.ve_mps !== undefined) {
      resolved.ve_mps = msg.ve_mps;
    }
    else {
      resolved.ve_mps = 0.0
    }

    if (msg.vd_mps !== undefined) {
      resolved.vd_mps = msg.vd_mps;
    }
    else {
      resolved.vd_mps = 0.0
    }

    if (msg.airspeed_mps !== undefined) {
      resolved.airspeed_mps = msg.airspeed_mps;
    }
    else {
      resolved.airspeed_mps = 0.0
    }

    if (msg.pos_n_m !== undefined) {
      resolved.pos_n_m = msg.pos_n_m;
    }
    else {
      resolved.pos_n_m = 0.0
    }

    if (msg.pos_e_m !== undefined) {
      resolved.pos_e_m = msg.pos_e_m;
    }
    else {
      resolved.pos_e_m = 0.0
    }

    if (msg.pos_d_m !== undefined) {
      resolved.pos_d_m = msg.pos_d_m;
    }
    else {
      resolved.pos_d_m = 0.0
    }

    return resolved;
    }
};

module.exports = EgoState;
