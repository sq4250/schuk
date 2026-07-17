import "./TestPanel.css";

/* ── 测试定义 ── */
export interface TestDef {
  id: string;
  label: string;
  desc: string;
  icon: string;
}

export const TESTS: TestDef[] = [
  { id: "motor-seq", label: "电机依次", desc: "FL→FR→BR→BL 循环", icon: "⚡" },
  { id: "motor-all", label: "电机齐转", desc: "四颗电机同时转",     icon: "⚡" },
  { id: "att",       label: "姿态回传", desc: "回传 IMU 原始数据",  icon: "✈" },
  { id: "tof",       label: "TOF 测试", desc: "回传 TOF + KF 状态", icon: "📡" },
  { id: "accel-cmd", label: "加速度直驱", desc: "梯形剖面 → CMD 0x10 驱车", icon: "🚗" },
  { id: "wp-patrol", label: "固定巡点", desc: "6点序列 → 滑动窗口 → CMD 0x30", icon: "📍" },
];

/* ── 数据字段: 测试类型 → 显示字段 ── */
export const DATA_FIELDS: Record<string, { key: string; label: string; unit: string; digits?: number }[]> = {
  att: [
    { key: "acc_x",  label: "acc X",   unit: "g",    digits: 3 },
    { key: "acc_y",  label: "acc Y",   unit: "g",    digits: 3 },
    { key: "acc_z",  label: "acc Z",   unit: "g",    digits: 3 },
    { key: "gyro_x", label: "gyro X",  unit: "°/s",  digits: 2 },
    { key: "gyro_y", label: "gyro Y",  unit: "°/s",  digits: 2 },
    { key: "gyro_z", label: "gyro Z",  unit: "°/s",  digits: 2 },
  ],
  tof: [
    { key: "tof_cm", label: "TOF 原始", unit: "cm",   digits: 1 },
    { key: "pos",    label: "KF 高度",  unit: "cm",   digits: 1 },
    { key: "vel",    label: "KF 速度",  unit: "cm/s", digits: 1 },
    { key: "fz",     label: "比力 Z",   unit: "g",    digits: 3 },
  ],
  imgb: [
    { key: "online_a", label: "图像板 A", unit: "", digits: 0 },
    { key: "online_b", label: "图像板 B", unit: "", digits: 0 },
  ],
};

interface Props {
  connected: boolean;
  active: string | null;
  onToggle: (id: string) => void;
  data: Record<string, number> | null;
}

export default function TestPanel({ connected, active, onToggle, data }: Props) {
  const fields = active ? DATA_FIELDS[active] : null;

  return (
    <div className="test-panel">
      <div className="test-buttons">
        {TESTS.map((t) => {
          const on = active === t.id;
          return (
            <button
              key={t.id}
              className={`test-btn${on ? " test-on" : ""}`}
              disabled={!connected}
              onClick={() => onToggle(t.id)}
            >
              <span className="test-icon">{t.icon}</span>
              <div className="test-btn-text">
                <span className="test-label">{on ? "⏹ 停止" : t.label}</span>
                <span className="test-desc">{t.desc}</span>
              </div>
            </button>
          );
        })}
      </div>

      {fields && data && (
        <div className="test-data">
          {fields.map((f) => {
            const isImgb = active === "imgb";
            if (isImgb) {
              const online = data[f.key] === 1;
              return (
                <div key={f.key} className="test-field">
                  <span className="test-field-label">{f.label}</span>
                  <span className={`imgb-status ${online ? "online" : "offline"}`}>
                    <span className="imgb-dot" />
                    {online ? "在线" : "离线"}
                  </span>
                </div>
              );
            }
            return (
              <div key={f.key} className="test-field">
                <span className="test-field-label">{f.label}</span>
                <span className="test-field-value">
                  {data[f.key]?.toFixed(f.digits ?? 1)}
                  <span className="test-field-unit">{f.unit}</span>
                </span>
              </div>
            );
          })}
        </div>
      )}
    </div>
  );
}
