import { useState, useEffect, useCallback } from "react";
import "./Header.css";

interface Props {
  connected: boolean;
  ports: string[];
  onListPorts: () => Promise<string[]>;
  onConnect: (port: string, baudrate: number) => Promise<void>;
  onDisconnect: () => Promise<void>;
  search: string;
  onSearchChange: (v: string) => void;
  armed: boolean;
  patrolling: boolean;
  wpPatrolling: boolean;
  onArm: () => void;
  onPatrol: () => void;
  onWpPatrol: () => void;
  onSendAll: () => void;
  theme: string;
  onToggleTheme: () => void;
  onSave: () => void;
  onLoad: () => void;
}

export default function Header({
  connected, ports, onListPorts, onConnect, onDisconnect,
  search, onSearchChange, armed, patrolling, wpPatrolling, onArm, onPatrol, onWpPatrol, onSendAll,
  theme, onToggleTheme, onSave, onLoad,
}: Props) {
  const [showPorts, setShowPorts] = useState(false);
  const [selectedPort, setSelectedPort] = useState("");
  const [refreshing, setRefreshing] = useState(false);

  const refreshPorts = useCallback(async () => {
    setRefreshing(true);
    const t0 = Date.now();
    const list = await onListPorts();
    if (list.length > 0 && !selectedPort) {
      setSelectedPort(list[0]);
    }
    const elapsed = Date.now() - t0;
    if (elapsed < 400) {
      await new Promise((r) => setTimeout(r, 400 - elapsed));
    }
    setRefreshing(false);
  }, [onListPorts, selectedPort]);

  useEffect(() => { refreshPorts(); }, []); // eslint-disable-line

  const handleConnect = async () => {
    if (connected) {
      await onDisconnect();
    } else if (selectedPort) {
      await onConnect(selectedPort, 115200);
    }
  };

  return (
    <header className="app-header">
      <div className="header-left">
        <span className="header-logo">&#9650;</span>
        <span className="header-title">Schuker GCS</span>
        <span className="header-version">v0.1.0</span>
      </div>

      <div className="header-center">
        <div className="search-box">
          <span className="search-icon">&#8981;</span>
          <input type="text" placeholder="搜索参数名称、宏名、描述..." value={search} onChange={(e) => onSearchChange(e.target.value)} />
          {search && <span className="search-clear" onClick={() => onSearchChange("")}>&#10005;</span>}
        </div>
      </div>

      <div className="header-right">
        <button className={`cmd-btn ${armed ? "danger" : "primary"}`} onClick={onArm} disabled={!connected}>
          {armed ? "关闭飞机" : "开启飞机"}
        </button>
        <button className="cmd-btn accent" onClick={onPatrol} disabled={!connected}>{patrolling ? "停车" : "开车"}</button>
        <button className="cmd-btn" onClick={onWpPatrol} disabled={!connected} style={{background: wpPatrolling ? "#e7512c" : "#00b4d8"}}>{wpPatrolling ? "停止巡点" : "巡点"}</button>
        <button className="cmd-btn send-all" onClick={onSendAll} disabled={!connected}>发送全部</button>
        <button className="icon-btn" onClick={onSave} title="保存">
          <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2"><path d="M19 21H5a2 2 0 01-2-2V5a2 2 0 012-2h11l5 5v11a2 2 0 01-2 2z"/><polyline points="17 21 17 13 7 13 7 21"/><polyline points="7 3 7 8 15 8"/></svg>
        </button>
        <button className="icon-btn" onClick={onLoad} title="加载">
          <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2"><path d="M14 2H6a2 2 0 00-2 2v16a2 2 0 002 2h12a2 2 0 002-2V8z"/><polyline points="14 2 14 8 20 8"/><line x1="12" y1="18" x2="12" y2="12"/><polyline points="9 15 12 12 15 15"/></svg>
        </button>
        <button className="icon-btn" onClick={onToggleTheme} title="切换主题">{theme === "dark" ? "☀" : "☾"}</button>

        <span className="header-sep" />

        {/* port selector */}
        <div className="port-select-wrap">
          <button className="port-select-btn" onClick={() => setShowPorts(!showPorts)} disabled={connected}>
            {selectedPort || "无串口"}
            <span className="port-arrow">▼</span>
          </button>
          {showPorts && (
            <div className="port-dropdown">
              {ports.length === 0 ? (
                <div className="port-empty">未找到串口</div>
              ) : (
                ports.map((p) => (
                  <button
                    key={p}
                    className={`port-item ${p === selectedPort ? "active" : ""}`}
                    onClick={() => { setSelectedPort(p); setShowPorts(false); }}
                  >
                    {p}
                  </button>
                ))
              )}
            </div>
          )}
        </div>

        {/* refresh button */}
        <button className={`icon-btn${refreshing ? " spinning" : ""}`} onClick={refreshPorts} title="刷新串口列表">
          <span className="refresh-icon" />
        </button>

        {/* connect button */}
        <button className={`connect-btn ${connected ? "connected" : ""}`} onClick={handleConnect} disabled={!selectedPort && !connected}>
          <span className="connect-dot" />
          {connected ? "断开" : "连接"}
        </button>
      </div>
    </header>
  );
}
