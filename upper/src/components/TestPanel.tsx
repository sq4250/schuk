import { useState } from "react";
import { CMD_TEST, CMD_TEST_STOP } from "../data/protocol";
import "./TestPanel.css";

const tests = [
  { type: 0, label: "电机测试", desc: "依次转 FL→FR→BR→BL (悬停油门, 各0.8s)", icon: "⚡" },
];

interface Props {
  connected: boolean;
  sendRaw: (data: number[]) => Promise<void>;
  addLog: (dir: "rx" | "tx", text: string) => void;
}

export default function TestPanel({ connected, sendRaw, addLog }: Props) {
  /* 记录每个测试的运行状态 (本地点击切换, MCU 侧也有防重入) */
  const [running, setRunning] = useState<Record<number, boolean>>({});

  const toggle = (type: number) => {
    const on = !running[type];
    setRunning((prev) => ({ ...prev, [type]: on }));

    const cmd = on ? CMD_TEST : CMD_TEST_STOP;
    const payload = on ? [type] : [type];  /* STOP 也带类型, MCU 可忽略 */
    const len = payload.length;
    const xor = cmd ^ len ^ payload.reduce((a, b) => a ^ b, 0);
    const bytes = [0xAA, 0x55, cmd, len, ...payload, xor];
    const hex = bytes.map((b) => b.toString(16).padStart(2, "0").toUpperCase()).join(" ");
    addLog("tx", hex);
    sendRaw(bytes).catch((e) => addLog("rx", `发送失败: ${e}`));
  };

  return (
    <div id="group-test" data-group-id="test" className="fc-card" style={{ marginBottom: 16 }}>
      <div className="fc-card-header"><span>测试</span></div>
      <div className="test-grid">
        {tests.map((t) => {
          const on = !!running[t.type];
          return (
            <button
              key={t.type}
              className={`test-btn${on ? " test-on" : ""}`}
              disabled={!connected}
              onClick={() => toggle(t.type)}
            >
              <span className="test-icon">{t.icon}</span>
              <span className="test-label">{on ? "⏹ 停止" : t.label}</span>
              <span className="test-desc">{t.desc}</span>
            </button>
          );
        })}
      </div>
    </div>
  );
}
