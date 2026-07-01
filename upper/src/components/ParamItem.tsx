import { useState, useEffect } from "react";
import type { ParamDef } from "../data/params";
import "./ParamItem.css";

interface Props {
  param: ParamDef;
  value: number;
  synced: number;
  onChange: (key: string, value: number) => void;
  onSend: (key: string, value: number) => void;
  connected: boolean;
}

export default function ParamItem({ param, value, synced, onChange, onSend, connected }: Props) {
  const [text, setText] = useState(String(value));
  useEffect(() => { setText(String(value)); }, [value]);
  const isModified = value !== synced;
  const isValid = text.trim() !== "" && !isNaN(parseFloat(text));
  const cls = `param-row${isModified ? " modified" : ""}`;

  const commit = (raw: string) => {
    const v = parseFloat(raw);
    if (!isNaN(v)) {
      onChange(param.key, v);
      return v;
    }
    return value;
  };

  return (
    <div className={cls} id={`param-${param.key}`}>
      <span className="param-key">{param.key}</span>
      <span className="param-label">{param.label}</span>
      <div className="param-control">
        <input
          type="text"
          inputMode="decimal"
          value={text}
          onChange={(e) => setText(e.target.value)}
          onBlur={() => {
            if (!isValid) { setText(String(value)); return; }
            const v = commit(text);
            setText(String(v));
          }}
          onKeyDown={(e) => {
            if (e.key !== "Enter") return;
            const v = commit(text);
            onSend(param.key, v);
            setText(String(v));
          }}
        />
      </div>
      <span className="param-unit">{param.unit}</span>
      <button
        className="param-send-btn"
        title={`发送 ${param.key}`}
        onClick={() => {
          const v = commit(text);
          onSend(param.key, v);
          setText(String(v));
        }}
        disabled={!connected || !isValid}
      >
        发送
      </button>
      <span className="param-desc" title={param.desc}>
        {param.desc}
      </span>
    </div>
  );
}
