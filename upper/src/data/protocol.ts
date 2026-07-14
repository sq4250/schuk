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
const CMD_LOOP_ENABLE = 0x3C;
const CMD_TELEM = 0x40;

/** 构建环使能帧 hex: AA 55 3C 02 <lo> <hi> <xor> (16b LE) */
export function buildLoopEnableFrame(mask: number): string {
  const lo = mask & 0xFF, hi = (mask >> 8) & 0xFF;
  const len = 2;
  const xor = CMD_LOOP_ENABLE ^ len ^ lo ^ hi;
  const frame = [H0, H1, CMD_LOOP_ENABLE, len, lo, hi, xor & 0xFF];
  return frame.map((b) => b.toString(16).padStart(2, "0").toUpperCase()).join(" ");
}

export function buildLoopEnableBytes(mask: number): number[] {
  const lo = mask & 0xFF, hi = (mask >> 8) & 0xFF;
  const len = 2;
  const xor = CMD_LOOP_ENABLE ^ len ^ lo ^ hi;
  return [H0, H1, CMD_LOOP_ENABLE, len, lo, hi, xor & 0xFF];
}

/** 环位掩码定义 (与 MCU gcs_comm.h 同步, 16b) */
export const LOOP_BAL_RATE       = 0x0001;
export const LOOP_BAL_ANG        = 0x0002;
export const LOOP_BAL_SPD_PITCH  = 0x0004;
export const LOOP_BAL_SPD_ROLL   = 0x0200;
export const LOOP_BAL_SPD        = LOOP_BAL_SPD_PITCH | LOOP_BAL_SPD_ROLL;
export const LOOP_BAL_POS_PITCH  = 0x0008;
export const LOOP_BAL_POS_ROLL   = 0x0010;
export const LOOP_BAL_POS        = LOOP_BAL_POS_PITCH | LOOP_BAL_POS_ROLL;
export const LOOP_HGT_HGT        = 0x0020;
export const LOOP_HGT_VEL        = 0x0040;
export const LOOP_TRN_ANG        = 0x0080;
export const LOOP_TRN_RATE       = 0x0100;
export const LOOP_FF             = 0x0400;   /* 前馈 */

/** 环定义列表 (UI 渲染用) */
export interface LoopDef { mask: number; group: string; label: string; }
export const LOOP_DEFS: LoopDef[] = [
  { mask: LOOP_BAL_RATE,       group: "平衡", label: "角速度环" },
  { mask: LOOP_BAL_ANG,        group: "平衡", label: "角度环" },
  { mask: LOOP_BAL_SPD_PITCH,  group: "平衡", label: "速度环P" },
  { mask: LOOP_BAL_SPD_ROLL,   group: "平衡", label: "速度环R" },
  { mask: LOOP_BAL_POS_PITCH,  group: "平衡", label: "位置环P" },
  { mask: LOOP_BAL_POS_ROLL,   group: "平衡", label: "位置环R" },
  { mask: LOOP_HGT_HGT,       group: "高度", label: "高度环" },
  { mask: LOOP_HGT_VEL,       group: "高度", label: "速度环" },
  { mask: LOOP_TRN_ANG,       group: "转向", label: "角度环" },
  { mask: LOOP_TRN_RATE,      group: "转向", label: "角速度环" },
  { mask: LOOP_FF,            group: "前馈", label: "前馈" },
];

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

const CMD_TOF_TELEM = 0x41;
export interface TofTelem { tof_cm: number; vel: number; pos: number; fz: number; }

export function parseTofTelem(hex: string): TofTelem | null {
  const bytes = hex.trim().split(/\s+/).map((s) => parseInt(s, 16));
  if (bytes[0] !== H0 || bytes[1] !== H1 || bytes[2] !== CMD_TOF_TELEM || bytes[3] !== 16) return null;
  if (bytes.length < 21) return null;
  const buf = new Uint8Array(bytes.slice(4, 20)).buffer;
  const dv = new DataView(buf);
  return {
    tof_cm: dv.getFloat32(0, true),
    vel:    dv.getFloat32(4, true),
    pos:    dv.getFloat32(8, true),
    fz:     dv.getFloat32(12, true),
  };
}

const CMD_ATT_TELEM = 0x42;

export interface AttTelem {
  roll: number; pitch: number; yaw: number;  /* 3D 视图用 */
  data: Record<string, number>;              /* 数据面板用 */
}

export function parseAttTelem(hex: string): AttTelem | null {
  const bytes = hex.trim().split(/\s+/).map((s) => parseInt(s, 16));
  if (bytes[0] !== H0 || bytes[1] !== H1 || bytes[2] !== CMD_ATT_TELEM || bytes[3] !== 36) return null;
  if (bytes.length < 41) return null;
  const buf = new Uint8Array(bytes.slice(4, 40)).buffer;
  const dv = new DataView(buf);
  return {
    roll:  dv.getFloat32(0, true),
    pitch: dv.getFloat32(4, true),
    yaw:   dv.getFloat32(8, true),
    data: {
      acc_x:  dv.getFloat32(12, true),
      acc_y:  dv.getFloat32(16, true),
      acc_z:  dv.getFloat32(20, true),
      gyro_x: dv.getFloat32(24, true),
      gyro_y: dv.getFloat32(28, true),
      gyro_z: dv.getFloat32(32, true),
    },
  };
}

const CMD_IMGB_TELEM = 0x43;

export interface ImgbTelem { online_a: number; online_b: number; }

export function parseImgbTelem(hex: string): ImgbTelem | null {
  const bytes = hex.trim().split(/\s+/).map((s) => parseInt(s, 16));
  if (bytes[0] !== H0 || bytes[1] !== H1 || bytes[2] !== CMD_IMGB_TELEM || bytes[3] !== 2) return null;
  if (bytes.length < 7) return null;
  return { online_a: bytes[4], online_b: bytes[5] };
}

/** 统一遥测解析: 返回 { fields } 或 null */
export function parseTestTelem(hex: string): Record<string, number> | null {
  const tf = parseTofTelem(hex);
  if (tf) return { tof_cm: tf.tof_cm, vel: tf.vel, pos: tf.pos, fz: tf.fz };
  const at = parseAttTelem(hex);
  if (at) return at.data;
  const im = parseImgbTelem(hex);
  return im ? { online_a: im.online_a, online_b: im.online_b } : null;
}

