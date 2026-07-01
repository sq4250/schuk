import "./StatusBar.css";

interface Props {
  connected: boolean;
  port: string;
}

export default function StatusBar({ connected, port }: Props) {
  return (
    <footer className="statusbar">
      <div className="statusbar-left">
        <span className={`status-indicator ${connected ? "on" : "off"}`} />
        <span>{connected ? "串口已连接" : "未连接 — 点击顶栏连接按钮"}</span>
        <span className="status-sep">|</span>
        <span>串口: {port}</span>
        <span className="status-sep">|</span>
        <span>波特率: 115200</span>
      </div>
    </footer>
  );
}
