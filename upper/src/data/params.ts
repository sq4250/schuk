/* 与 refactor_part config.h + gcs_comm.h 严格对齐 */

import { LOOP_BAL_RATE, LOOP_BAL_ANG, LOOP_BAL_SPD, LOOP_BAL_POS, LOOP_HGT_HGT, LOOP_HGT_VEL, LOOP_TRN_ANG, LOOP_TRN_RATE } from "./protocol";

export interface ParamDef {
  key: string; label: string; value: number; unit: string; desc: string;
  step?: number; id: number;
}
export interface ParamGroup {
  id: string; icon: string; title: string; subtitle: string; params: ParamDef[];
  loopMask?: number;  /* 对应环使能位掩码, 有则显示开关 */
}

function idx(): Record<string, number> {
  const m: Record<string, number> = {};
  for (const g of paramGroups) for (const p of g.params) m[p.key] = p.id;
  return m;
}

export const paramGroups: ParamGroup[] = [

  { id: "hover", icon: "\u{1F3AF}", title: "悬停油门", subtitle: "基础油门 0~1", params: [
    { id:47, key:"HOVER_DUTY",   label:"悬停基础油门",    value:0.15, unit:"", desc:"电机基础占空比", step:0.01 },
  ]},

  { id: "bal-gyro", icon: "⚖️", title: "平衡 · 角速度环", subtitle: "Nyquist=500Hz", loopMask: LOOP_BAL_RATE, params: [
    { id: 0, key:"BAL_GYRO_BW2_FC",       label:"角速度 Bw2 fc",    value:500, unit:"Hz", desc:"Nyquist(全通)", step:10 },
    { id: 1, key:"BAL_GYRO_D_ERR_BW2_FC", label:"D 误差 fc",        value:500, unit:"Hz", desc:"Nyquist(全通)", step:2 },
    { id: 2, key:"BAL_GYRO_KP",           label:"Kp",               value:0,   unit:"",   desc:"角速率 P", step:0.5 },
    { id: 3, key:"BAL_GYRO_KI",           label:"Ki",               value:0,   unit:"",   desc:"角速率 I", step:0.05 },
    { id: 4, key:"BAL_GYRO_KD",           label:"Kd",               value:0,   unit:"",   desc:"角速率 D", step:0.005 },
    { id: 5, key:"BAL_GYRO_PERIOD",       label:"Period",           value:1,   unit:"ms", desc:"1kHz/N" },
  ]},
  { id: "bal-angle", icon: "⚖️", title: "平衡 · 角度环", subtitle: "Nyquist=100Hz", loopMask: LOOP_BAL_ANG, params: [
    { id: 6, key:"BAL_ANGLE_D_BW2_FC",    label:"D 项 fc",          value:100,  unit:"Hz", desc:"Nyquist(全通)", step:2 },
    { id: 7, key:"BAL_ANGLE_KP",          label:"Kp",               value:0,   unit:"",   desc:"角度 P", step:0.5 },
    { id: 8, key:"BAL_ANGLE_KI",          label:"Ki",               value:0,   unit:"",   desc:"角度 I" },
    { id: 9, key:"BAL_ANGLE_KD",          label:"Kd",               value:0,   unit:"",   desc:"角度 D", step:0.01 },
    { id:10, key:"BAL_ANGLE_PERIOD",      label:"Period",           value:5,   unit:"ms", desc:"200Hz" },
  ]},
  { id: "bal-speed", icon: "⚖️", title: "平衡 · 速度环", subtitle: "Nyquist=25Hz", loopMask: LOOP_BAL_SPD, params: [
    { id:11, key:"BAL_SPEED_BW2_FC",      label:"速度 Bw2 fc",      value:25,  unit:"Hz", desc:"Nyquist(全通)", step:5 },
    { id:12, key:"BAL_SPEED_D_ERR_BW2_FC",label:"D 误差 fc",        value:25,  unit:"Hz", desc:"Nyquist(全通)", step:1 },
    { id:13, key:"BAL_SPEED_KP",          label:"Kp",               value:0,   unit:"",   desc:"速度 P", step:0.1 },
    { id:14, key:"BAL_SPEED_KI",          label:"Ki",               value:0,   unit:"",   desc:"速度 I" },
    { id:15, key:"BAL_SPEED_KD",          label:"Kd",               value:0,   unit:"",   desc:"速度 D", step:0.001 },
    { id:16, key:"BAL_SPEED_PERIOD",      label:"Period",           value:20,  unit:"ms", desc:"50Hz" },
    { id:17, key:"BAL_SPEED_LIMIT",       label:"输出限幅",         value:20,  unit:"°",  desc:"最大倾角指令", step:1 },
  ]},
  { id: "bal-pos", icon: "⚖️", title: "平衡 · 位置环", subtitle: "Nyquist=12.5Hz", loopMask: LOOP_BAL_POS, params: [
    { id:18, key:"BAL_POS_BW2_FC",        label:"位置 Bw2 fc",      value:12.5,  unit:"Hz", desc:"Nyquist(全通)", step:1 },
    { id:19, key:"BAL_POS_D_BW2_FC",      label:"D 项 fc",          value:12.5,  unit:"Hz", desc:"Nyquist(全通)", step:1 },
    { id:20, key:"BAL_POS_KP",            label:"Kp",               value:0,   unit:"",   desc:"位置 P", step:0.1 },
    { id:21, key:"BAL_POS_KI",            label:"Ki",               value:0,   unit:"",   desc:"位置 I" },
    { id:22, key:"BAL_POS_KD",            label:"Kd",               value:0,   unit:"",   desc:"位置 D" },
    { id:23, key:"BAL_POS_PERIOD",        label:"Period",           value:40,  unit:"ms", desc:"25Hz" },
  ]},
  { id: "hgt-height", icon: "\u{1F4D0}", title: "高度 · 高度环", subtitle: "Nyquist≈15.2Hz", loopMask: LOOP_HGT_HGT, params: [
    { id:24, key:"HGT_HEIGHT_BW2_FC",     label:"高度 Bw2 fc",      value:15.2,  unit:"Hz", desc:"Nyquist(全通)", step:5 },
    { id:25, key:"HGT_HEIGHT_D_BW2_FC",   label:"D 项 fc",          value:15.2,  unit:"Hz", desc:"Nyquist(全通)", step:1 },
    { id:26, key:"HGT_HEIGHT_KP",         label:"Kp",               value:0,   unit:"",   desc:"高度 P", step:0.0005 },
    { id:27, key:"HGT_HEIGHT_KI",         label:"Ki",               value:0,   unit:"",   desc:"高度 I", step:0.0001 },
    { id:28, key:"HGT_HEIGHT_KD",         label:"Kd",               value:0,   unit:"",   desc:"高度 D", step:0.0005 },
    { id:29, key:"HGT_HEIGHT_PERIOD",   label:"Period",           value:33,  unit:"ms", desc:"1kHz/N" },
  ]},
  { id: "hgt-vel", icon: "\u{1F4D0}", title: "高度 · 速度环", subtitle: "Nyquist=100Hz", loopMask: LOOP_HGT_VEL, params: [
    { id:30, key:"HGT_VEL_BW2_FC",        label:"速度 Bw2 fc",      value:100,  unit:"Hz", desc:"Nyquist(全通)", step:2 },
    { id:31, key:"HGT_VEL_D_BW2_FC",      label:"D 项 fc",          value:100,  unit:"Hz", desc:"Nyquist(全通)", step:5 },
    { id:32, key:"HGT_VEL_KP",            label:"Kp",               value:0,   unit:"",   desc:"速度 P", step:0.1 },
    { id:33, key:"HGT_VEL_KI",            label:"Ki",               value:0,   unit:"",   desc:"速度 I" },
    { id:34, key:"HGT_VEL_KD",            label:"Kd",               value:0,   unit:"",   desc:"速度 D", step:0.001 },
    { id:35, key:"HGT_VEL_PERIOD",        label:"Period",           value:5,   unit:"ms", desc:"1kHz/N" },
  ]},
  { id: "turn-angle", icon: "\u{1F9ED}", title: "转向 · 角度环", subtitle: "Nyquist=100Hz", loopMask: LOOP_TRN_ANG, params: [
    { id:36, key:"TURN_ANGLE_D_BW2_FC",   label:"D 项 fc",          value:100,  unit:"Hz", desc:"Nyquist(全通)", step:5 },
    { id:37, key:"TURN_ANGLE_KP",         label:"Kp",               value:0,   unit:"",   desc:"角度 P", step:0.5 },
    { id:38, key:"TURN_ANGLE_KI",         label:"Ki",               value:0,   unit:"",   desc:"角度 I" },
    { id:39, key:"TURN_ANGLE_KD",         label:"Kd",               value:0,   unit:"",   desc:"角度 D", step:0.01 },
    { id:40, key:"TURN_ANGLE_PERIOD",     label:"Period",           value:5,   unit:"ms", desc:"1kHz/N" },
  ]},
  { id: "turn-gyro", icon: "\u{1F9ED}", title: "转向 · 角速度环", subtitle: "Nyquist=500Hz", loopMask: LOOP_TRN_RATE, params: [
    { id:41, key:"TURN_GYRO_BW2_FC",      label:"角速度 Bw2 fc",    value:500, unit:"Hz", desc:"Nyquist(全通)", step:5 },
    { id:42, key:"TURN_GYRO_D_ERR_BW2_FC",label:"D 误差 fc",        value:500, unit:"Hz", desc:"Nyquist(全通)", step:4 },
    { id:43, key:"TURN_GYRO_KP",          label:"Kp",               value:0,   unit:"",   desc:"角速率 P", step:0.5 },
    { id:44, key:"TURN_GYRO_KI",          label:"Ki",               value:0,   unit:"",   desc:"角速率 I", step:0.05 },
    { id:45, key:"TURN_GYRO_KD",          label:"Kd",               value:0,   unit:"",   desc:"角速率 D", step:0.005 },
    { id:46, key:"TURN_GYRO_PERIOD",      label:"Period",           value:1,   unit:"ms", desc:"1kHz/N" },
  ]},
  { id: "imu-cal", icon: "\u{1F4D0}", title: "IMU 安装校准", subtitle: "传感器→机体 NWU", params: [
    { id:48, key:"IMU_MOUNT_ROLL_DEG",    label:"Roll 校准",        value:0.0,    unit:"°",   desc:"传感器→机体 Roll", step:0.1 },
    { id:49, key:"IMU_MOUNT_PITCH_DEG",   label:"Pitch 校准",       value:0.0,    unit:"°",   desc:"传感器→机体 Pitch", step:0.1 },
    { id:50, key:"IMU_MOUNT_YAW_DEG",     label:"Yaw 校准",         value:0.0,    unit:"°",   desc:"传感器→机体 Yaw", step:0.1 },
  ]},
  { id: "yaw-est", icon: "\u{1F9F2}", title: "航向估计", subtitle: "陀螺积分 + 视觉校准", params: [
    { id:51, key:"YAW_P",                 label:"Yaw P 增益",       value:0.5,   unit:"rad/s/rad", desc:"航向误差到角速率 P" },
    { id:52, key:"BEARING_FILT_ALPHA",    label:"偏置 EMA 系数",    value:0.02,  unit:"",          desc:"摄像头 yaw 观测 EMA" },
  ]},
  { id: "target", icon: "\u{1F4D0}", title: "目标高度", subtitle: "高度环设定值", params: [
    { id:53, key:"TARGET_HEIGHT", label:"目标高度", value:100, unit:"cm", desc:"高度环目标值", step:5 },
  ]},
  { id: "td-vel", icon: "\u{1F4E1}", title: "TD 速度估计", subtitle: "fhan 跟踪微分器", params: [
    { id:54, key:"TD_R",     label:"最大加速度 r",  value:250,  unit:"cm/s²", desc:"加速度上限 (越大越快)", step:10 },
    { id:55, key:"TD_H0",    label:"滤波因子 h0",   value:0.06, unit:"s",     desc:"滤波强度 (越大越滑)", step:0.01 },
    { id:56, key:"TD_EMA",   label:"速度 EMA",      value:0.2,  unit:"",      desc:"速度平滑系数", step:0.05 },
  ]},
  { id: "cam-mount", icon: "\u{1F4F7}", title: "相机安装", subtitle: "光轴角度校准", params: [
    { id:57, key:"CAM_A_ALPHA", label:"Cam A α角", value:135, unit:"°", desc:"bodyZ→光轴角度", step:1 },
    { id:58, key:"CAM_B_ALPHA", label:"Cam B α角", value:135, unit:"°", desc:"bodyZ→光轴角度", step:1 },
  ]},
];

export const paramIndex = idx();
