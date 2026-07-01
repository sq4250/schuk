/// AA 55 frame constants (matching MCU config.h)
const HEADER_0: u8 = 0xAA;
const HEADER_1: u8 = 0x55;

pub const CMD_PARAM_WRITE: u8 = 0x30;
pub const CMD_ATTITUDE: u8 = 0x34;

pub fn build_param_write(id: u8, value: f32) -> Vec<u8> {
    let bytes = value.to_le_bytes();
    let payload = [id, bytes[0], bytes[1], bytes[2], bytes[3]];
    let len = 5u8;
    let mut xor = CMD_PARAM_WRITE ^ len;
    for b in &payload { xor ^= b; }
    vec![HEADER_0, HEADER_1, CMD_PARAM_WRITE, len,
         payload[0], payload[1], payload[2], payload[3], payload[4], xor]
}

pub fn build_attitude_cmd(roll: f32, pitch: f32, yaw_rate: f32, throttle: f32) -> Vec<u8> {
    let mut payload = Vec::with_capacity(16);
    payload.extend_from_slice(&roll.to_le_bytes());
    payload.extend_from_slice(&pitch.to_le_bytes());
    payload.extend_from_slice(&yaw_rate.to_le_bytes());
    payload.extend_from_slice(&throttle.to_le_bytes());
    let len = payload.len() as u8;
    let mut xor = CMD_ATTITUDE ^ len;
    for b in &payload { xor ^= b; }
    let mut frame = vec![HEADER_0, HEADER_1, CMD_ATTITUDE, len];
    frame.extend_from_slice(&payload);
    frame.push(xor);
    frame
}
