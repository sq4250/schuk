import type { ParamGroup as ParamGroupType } from "../data/params";
import "./Sidebar.css";

interface Props {
  groups: ParamGroupType[];
  activeId: string;
  onScrollTo: (id: string) => void;
}

export default function Sidebar({ groups, activeId, onScrollTo }: Props) {
  return (
    <aside className="sidebar">
      <div className="sidebar-label">导航</div>
      <nav className="sidebar-nav">
        <button
          className={`sidebar-item att-item ${activeId === "joystick" ? "active" : ""}`}
          onClick={() => onScrollTo("joystick")}
        >
          <span className="sidebar-item-icon">🕹</span>
          <div className="sidebar-item-text">
            <span className="sidebar-item-title">遥控</span>
            <span className="sidebar-item-sub">摇杆 / 高度</span>
          </div>
        </button>
        <button
          className={`sidebar-item att-item ${activeId === "attitude" ? "active" : ""}`}
          onClick={() => onScrollTo("attitude")}
        >
          <span className="sidebar-item-icon">✈</span>
          <div className="sidebar-item-text">
            <span className="sidebar-item-title">姿态</span>
            <span className="sidebar-item-sub">实时遥测</span>
          </div>
        </button>
        <button
          className={`sidebar-item test-item ${activeId === "test" ? "active" : ""}`}
          onClick={() => onScrollTo("test")}
        >
          <span className="sidebar-item-icon">🧪</span>
          <div className="sidebar-item-text">
            <span className="sidebar-item-title">测试</span>
            <span className="sidebar-item-sub">电机 / 传感器</span>
          </div>
        </button>
        {groups.map((g) => (
          <button
            key={g.id}
            className={`sidebar-item ${g.id === activeId ? "active" : ""}`}
            onClick={() => onScrollTo(g.id)}
            title={g.subtitle}
          >
            <span className="sidebar-item-icon">{g.icon}</span>
            <div className="sidebar-item-text">
              <span className="sidebar-item-title">{g.title}</span>
              <span className="sidebar-item-sub">{g.subtitle}</span>
            </div>
          </button>
        ))}
      </nav>
    </aside>
  );
}
