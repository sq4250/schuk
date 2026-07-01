import { useState, useRef } from "react";
import type { ConsoleEntry } from "../App";
import "./Console.css";

interface Props {
  logs: ConsoleEntry[];
  onClear: () => void;
}

export default function Console({ logs, onClear }: Props) {
  const consoleRef = useRef<HTMLDivElement>(null);
  const [showTs, setShowTs] = useState(true);
  const [showRaw, setShowRaw] = useState(false);


  return (
    <div className="fc-card console-card">
      <div className="fc-card-header">
        <span>控制台</span>
        <div className="console-actions">
          <label className="console-ts-toggle">
            <input type="checkbox" checked={showTs} onChange={(e) => setShowTs(e.target.checked)} />
            时间戳
          </label>
          <label className="console-ts-toggle">
            <input type="checkbox" checked={showRaw} onChange={(e) => setShowRaw(e.target.checked)} />
            原始数据
          </label>
          <span className="console-count">{logs.length} 条</span>
          <button className="console-clear" onClick={onClear}>清空</button>
        </div>
      </div>
      <div className="console-body" ref={consoleRef}>
        {logs.length === 0 ? (
          <div className="console-empty">等待数据...</div>
        ) : [...logs].reverse().map((entry) => {
            const display = showRaw ? entry.text : entry.text
              .split(/\s+/)
              .map((h) => {
                const b = parseInt(h, 16);
                if (isNaN(b)) return h;
                return (b >= 32 && b <= 126) ? String.fromCharCode(b) : ".";
              })
              .join("");
            return (
              <div key={entry.id} className={`console-line ${entry.dir}`}>
                {showTs && <span className="console-time">[{entry.time}]</span>}
                <span className="console-dir">{entry.dir === "rx" ? "←" : "→"}</span>
                <span className="console-text">{display}</span>
              </div>
            );
          })}
      </div>
    </div>
  );
}
