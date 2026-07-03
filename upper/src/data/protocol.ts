// AA 55 frame protocol (mirrors Rust protocol.rs + MCU config.h)

const H0 = 0xAA;
const H1 = 0x55;
const CMD_PARAM_WRITE = 0x30;

function toLE(v: number): number[] {
  const buf = new ArrayBuffer(4);
  new DataView(buf).setFloat32(0, v, true);
  return [...new Uint8Array(buf)];
}

export function buildWriteFrame(id: number, value: number): string {
  const payload = [id, ...toLE(value)];
  const len = payload.length;
  const xor = CMD_PARAM_WRITE ^ len ^ payload.reduce((a, b) => a ^ b, 0);
  const frame = [H0, H1, CMD_PARAM_WRITE, len, ...payload, xor];
  return frame.map((b) => b.toString(16).padStart(2, "0").toUpperCase()).join(" ");
}

const CMD_ATTITUDE = 0x34;
export const CMD_TEST = 0x3A;
export const CMD_TEST_STOP = 0x3B;
const CMD_TELEM = 0x40;

export function buildAttCmdBytes(roll: number, pitch: number, yawRate: number, throttle: number): number[] {
  const payload = [...toLE(roll), ...toLE(pitch), ...toLE(yawRate), ...toLE(throttle)];
  const len = payload.length; // 16
  const xor = CMD_ATTITUDE ^ len ^ payload.reduce((a, b) => a ^ b, 0);
  return [H0, H1, CMD_ATTITUDE, len, ...payload, xor & 0xFF];
}

export function buildAttCmdHex(roll: number, pitch: number, yawRate: number, throttle: number): string {
  return buildAttCmdBytes(roll, pitch, yawRate, throttle)
    .map((b) => b.toString(16).padStart(2, "0").toUpperCase()).join(" ");
}

interface TelemData { roll: number; pitch: number; yaw: number; height: number; }

export function parseTelem(hex: string): TelemData | null {
  const bytes = hex.trim().split(/\s+/).map((s) => parseInt(s, 16));
  if (bytes[0] !== H0 || bytes[1] !== H1 || bytes[2] !== CMD_TELEM || bytes[3] !== 16) return null;
  if (bytes.length < 21) return null;
  const buf = new Uint8Array(bytes.slice(4, 20)).buffer;
  const dv = new DataView(buf);
  return {
    roll:   dv.getFloat32(0, true),
    pitch:  dv.getFloat32(4, true),
    yaw:    dv.getFloat32(8, true),
    height: dv.getFloat32(12, true),
  };
}

