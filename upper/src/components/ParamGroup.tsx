import type { ParamGroup as ParamGroupType, ParamDef } from "../data/params";
import ParamItem from "./ParamItem";
import "./ParamItem.css";

interface Props {
  group: ParamGroupType;
  values: Record<string, number>;
  syncedValues: Record<string, number>;
  onChange: (key: string, value: number) => void;
  onSend: (key: string, value: number) => void;
  onSendGroup: () => void;
  connected: boolean;
}

function groupKeys(g: ParamGroupType): string[] {
  return g.params.map((p) => p.key);
}

export default function ParamGroup({ group, values, syncedValues, onChange, onSend, onSendGroup, connected }: Props) {
  const keys = groupKeys(group);
  const modified = keys.filter((k) => values[k] !== syncedValues[k]).length;

  return (
    <div className="param-group-card">
      <div className="param-group-titlebar">
        <span className="param-group-icon">{group.icon}</span>
        <div style={{ flex: 1 }}>
          <div className="param-group-name">{group.title}</div>
          <div className="param-group-desc">{group.subtitle}</div>
        </div>
        <button className="param-send-group-btn" onClick={onSendGroup} disabled={!connected}>
          发送本页{modified > 0 ? ` (${modified})` : ""}
        </button>
      </div>

      <div className="param-rows">
        {group.params.map((p) => (
          <ParamItem
            key={p.key}
            param={p}
            value={values[p.key] ?? p.value}
            synced={syncedValues[p.key] ?? p.value}
            onChange={onChange}
            onSend={onSend}
            connected={connected}
          />
        ))}
      </div>
    </div>
  );
}
