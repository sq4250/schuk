import { useState, useCallback, useRef, useEffect } from "react";
import { invoke } from "@tauri-apps/api/core";
import { listen } from "@tauri-apps/api/event";
import { save, open } from "@tauri-apps/plugin-dialog";
import { paramGroups, paramIndex } from "./data/params";
import { parseTelem, parseTestTelem, buildLoopEnableBytes, parseAttTelem, buildWriteFrame } from "./data/protocol";
import { useParams } from "./hooks/useParams";
import { useSearch } from "./hooks/useSearch";
import { useSerial } from "./hooks/useSerial";
import Sidebar from "./components/Sidebar";
import ParamGroup from "./components/ParamGroup";
import AttitudeView from "./components/AttitudeView";
import TestPanel from "./components/TestPanel";
import JoystickPanel from "./components/JoystickPanel";
import Console from "./components/Console";
import StatusBar from "./components/StatusBar";
import Header from "./components/Header";
import "./App.css";

export interface ConsoleEntry {
  id: number;
  time: string;
  dir: "rx" | "tx";
  text: string;
}

const MAX_LOGS = 1000;

function App() {
  const [activeGroup, setActiveGroup] = useState("");
  const [armed, setArmed] = useState(false);
  const [mode, setMode] = useState("手动");
  const [wpPatrolling, setWpPatrolling] = useState(false);
  const [telem, setTelem] = useState({ roll: 0, pitch: 0, yaw: 0, height: 0 });
  const [targetAtt, setTargetAtt] = useState({ roll: 0, pitch: 0, yaw: 0 });
  const [joyHeight, setJoyHeight] = useState(100);
  const joyHgtRef = useRef(100);
  const LOOP_STORAGE_KEY = "schuker-loop-mask";
  const [loopMask, setLoopMask] = useState(() => {
    const raw = localStorage.getItem(LOOP_STORAGE_KEY);
    return raw ? parseInt(raw, 10) : 0x7FF;  /* 0x3FF + LOOP_FF(0x0400) */
  });
  const loopMaskRef = useRef(loopMask);
  loopMaskRef.current = loopMask;
  const [testActive, setTestActive] = useState<string | null>(null);
  const [testData, setTestData] = useState<Record<string, number> | null>(null);
  const [theme, setTheme] = useState<"dark" | "light">(
    () => (localStorage.getItem("theme") as "dark" | "light") || "dark",
  );

  // ---- shared console log ----
  const [logs, setLogs] = useState<ConsoleEntry[]>([]);
  const logId = useRef(0);
  const scrollingRef = useRef(false);
  const addLog = useCallback((dir: "rx" | "tx", text: string) => {
    const now = new Date();
    const time = now.toLocaleTimeString("zh-CN", { hour12: false }) + "." + String(now.getMilliseconds()).padStart(3, "0");
    setLogs((prev) => {
      const next = [...prev, { id: logId.current++, time, dir, text }];
      return next.length > MAX_LOGS ? next.slice(next.length - MAX_LOGS) : next;
    });
  }, []);
  const clearLogs = useCallback(() => setLogs([]), []);

  // ---- listen for raw serial traffic from Rust backend ----
  useEffect(() => {
    const unlistenTx = listen<string>("serial-tx", (e) => addLog("tx", e.payload));
    const unlistenRx = listen<string>("serial-rx", (e) => {
      addLog("rx", e.payload);
      const t = parseTelem(e.payload);
      if (t) setTelem(t);
      const at = parseAttTelem(e.payload);
      if (at) { setTelem({ roll: at.roll, pitch: at.pitch, yaw: at.yaw, height: 0 }); setTestData(at.data); }
      const td = parseTestTelem(e.payload);
      if (td) setTestData(td);
    });
    return () => { unlistenTx.then((f) => f()); unlistenRx.then((f) => f()); };
  }, [addLog]);

  useEffect(() => {
    document.documentElement.setAttribute("data-theme", theme);
    localStorage.setItem("theme", theme);
  }, [theme]);

  useEffect(() => {
    localStorage.setItem(LOOP_STORAGE_KEY, String(loopMask));
  }, [loopMask]);

  const { params, synced, change, load, send, sendAll, sendGroup } = useParams(addLog);
  const { search, setSearch, results } = useSearch();
  const { connected, ports, currentPort, listPorts, connect, disconnect } = useSerial();

  const handleArmRef = useRef<() => void>(() => {});
  handleArmRef.current = () => {
    const arm = !armed;
    if (arm && testActive) {
      testStop(TEST_TYPE[testActive]);
      setTestActive(null);
      setTestData(null);
    }
    const cmd = arm ? 0x35 : 0x38;
    const bytes = [0xAA, 0x55, cmd, 0x00, cmd];
    const hex = bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
    addLog("tx", hex);
    invoke("send_raw", { data: bytes }).catch((e) => addLog("rx", `发送失败: ${e}`));
    setArmed((prev) => {
      const next = !prev;
      setMode(next ? "待命" : "手动");
      return next;
    });
  };
  const handleArm = useCallback(() => handleArmRef.current(), []);

  const handleSave = useCallback(async () => {
    const path = await save({ filters: [{ name: "JSON", extensions: ["json"] }] });
    if (!path) return;
    const json = JSON.stringify({ ...params, __loopMask: loopMask }, null, 2);
    await invoke("write_file", { path, content: json });
  }, [params, loopMask]);

  const handleLoad = useCallback(async () => {
    const path = await open({ filters: [{ name: "JSON", extensions: ["json"] }] });
    if (!path) return;
    const content = await invoke<string>("read_file", { path });
    try {
      const data = JSON.parse(content);
      const { __loopMask, ...rest } = data;

      /* 1. 更新 UI 状态 */
      load(rest);
      const mask = typeof __loopMask === "number" ? __loopMask : loopMaskRef.current;
      setLoopMask(mask);
      localStorage.setItem(LOOP_STORAGE_KEY, String(mask));

      /* 2. 全量下发参数到 MCU */
      const items: [number, number][] = [];
      for (const [key, val] of Object.entries(rest)) {
        const id = paramIndex[key];
        if (id !== undefined && typeof val === "number") items.push([id, val]);
      }
      for (const [id, val] of items) addLog("tx", buildWriteFrame(id, val));
      await invoke("write_params", { params: items }).catch(() => {});

      /* 3. 下发环使能到 MCU */
      const bytes = buildLoopEnableBytes(mask);
      const hex = bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
      addLog("tx", hex);
      invoke("send_raw", { data: bytes }).catch(() => {});
    } catch (_) {}
  }, [load, addLog]);

  const sendRaw = useCallback(async (data: number[]) => {
    await invoke("send_raw", { data });
  }, []);

  const handlePatrolRef = useRef<() => void>(() => {});
  handlePatrolRef.current = () => {
    const on = mode !== "跟踪中";
    setMode(on ? "跟踪中" : "待命");
    const cmd = on ? 0x36 : 0x39;
    const bytes = [0xAA, 0x55, cmd, 0x00, cmd];
    const hex = bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
    addLog("tx", hex);
    invoke("send_raw", { data: bytes }).catch((e) => addLog("rx", `发送失败: ${e}`));
  };
  const handlePatrol = useCallback(() => handlePatrolRef.current(), []);

  const handleWpPatrolRef = useRef<() => void>(() => {});
  handleWpPatrolRef.current = () => {
    const on = !wpPatrolling;
    setWpPatrolling(on);
    const cmd = on ? 0x3E : 0x3F;
    const bytes = [0xAA, 0x55, cmd, 0x00, cmd];
    const hex = bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
    addLog("tx", hex);
    invoke("send_raw", { data: bytes }).catch((e) => addLog("rx", `发送失败: ${e}`));
  };
  const handleWpPatrol = useCallback(() => handleWpPatrolRef.current(), []);

  const toggleLoop = useCallback((mask: number) => {
    setLoopMask((prev) => {
      const next = prev ^ mask;
      const bytes = buildLoopEnableBytes(next);
      const hex = bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
      addLog("tx", hex);
      invoke("send_raw", { data: bytes }).catch((e) => addLog("rx", `环使能发送失败: ${e}`));
      return next;
    });
  }, [addLog]);

  const handleSendAll = useCallback(async () => {
    await sendAll();
    const bytes = buildLoopEnableBytes(loopMask);
    addLog("tx", bytes.map(b => b.toString(16).padStart(2, '0').toUpperCase()).join(' '));
    invoke("send_raw", { data: bytes }).catch(() => {});
  }, [sendAll, loopMask, addLog]);

  /* 测试类型 → CMD_TEST payload (与 MCU test.h enum 对齐) */
  const TEST_TYPE: Record<string, number> = { "motor-seq":0, "tof":1, "att":2, "motor-all":3, "accel-cmd":4, "wp-patrol":5 };
  const testStop = (t: number) => sendRaw([0xAA, 0x55, 0x3B, 0x01, t, 0x3B ^ 0x01 ^ t]);
  const testStart = (t: number) => sendRaw([0xAA, 0x55, 0x3A, 0x01, t, 0x3A ^ 0x01 ^ t]);

  const handleTest = useCallback((id: string) => {
    setTestActive((prev) => {
      const next = prev === id ? null : id;
      if (prev) testStop(TEST_TYPE[prev]);
      if (next) testStart(TEST_TYPE[next]);
      else setTestData(null);
      return next;
    });
  }, [sendRaw]);

  return (
    <div className="app-shell">
      <Header
        connected={connected}
        ports={ports}
        onListPorts={listPorts}
        onConnect={connect}
        onDisconnect={disconnect}
        search={search}
        onSearchChange={setSearch}
        armed={armed}
        patrolling={mode === "跟踪中"}
        wpPatrolling={wpPatrolling}
        onArm={handleArm}
        onPatrol={handlePatrol}
        onWpPatrol={handleWpPatrol}
        onSendAll={handleSendAll}
        theme={theme}
        onToggleTheme={() => setTheme((t) => t === "dark" ? "light" : "dark")}
        onSave={handleSave}
        onLoad={handleLoad}
      />
      <div className="app-body">
        <div className="body-top">
          <Sidebar
            groups={paramGroups}
            activeId={activeGroup}
            onScrollTo={(id) => {
              setActiveGroup(id);
              scrollingRef.current = true;
              document.getElementById(`group-${id}`)?.scrollIntoView({ behavior: "smooth" });
            }}
          />
          <div className="main-top"
            ref={(el) => {
              if (el) el.onscrollend = () => { scrollingRef.current = false; };
            }}
            onScroll={(e) => {
            if (scrollingRef.current) return;
            const el = e.currentTarget;
            const line = el.scrollTop + 60;
            let best: string | null = null;
            el.querySelectorAll("[data-group-id]").forEach((s) => {
              const top = (s as HTMLElement).offsetTop;
              if (top <= line) best = (s as HTMLElement).dataset.groupId!;
            });
            if (best) setActiveGroup(best);
          }}>
            {search.trim() ? (
              <SearchResults search={search} results={results!} onJump={(id) => { setActiveGroup(id); setSearch(""); }} />
            ) : (
              <>
                <div id="group-joystick" data-group-id="joystick" className="fc-card flight-inline" style={{ marginBottom: 12 }}>
                  <div className="fc-card-header">
                    <span>遥控</span>
                    <div style={{ display: "flex", gap: 20, alignItems: "center" }}>
                      <span style={{ fontSize: 13, color: "var(--text-primary)", fontFamily: "'SF Mono','Consolas',monospace" }}>
                        Roll: {targetAtt.roll.toFixed(1)}°&emsp;Pitch: {targetAtt.pitch.toFixed(1)}°
                      </span>
                      <span className={`fc-mode-badge ${armed ? "armed" : ""}`}>{mode}</span>
                    </div>
                  </div>
                  <div style={{ display: "flex", justifyContent: "center", padding: "20px 24px" }}>
                    <JoystickPanel connected={connected} sendRaw={sendRaw} addLog={addLog} onTarget={setTargetAtt} height={joyHeight} heightRef={joyHgtRef} onHeightChange={setJoyHeight} />
                  </div>
                </div>
                <div id="group-attitude" data-group-id="attitude" className="fc-card flight-inline" style={{ marginBottom: 16 }}>
                  <div className="fc-card-header">
                    <span>姿态 · 测试</span>
                    <span style={{ fontSize: 12, color: "var(--text-muted)", fontFamily: "'SF Mono','Consolas',monospace" }}>
                      R {telem.roll.toFixed(1)}°&emsp;P {telem.pitch.toFixed(1)}°&emsp;Y {telem.yaw.toFixed(1)}°
                    </span>
                  </div>
                  <div style={{ display: "flex", padding: "20px 24px", gap: 32 }}>
                    <AttitudeView roll={telem.roll} pitch={telem.pitch} yaw={telem.yaw} label="" accent="#00b4d8" />
                    <div style={{ flex: 1, display: "flex", flexDirection: "column", gap: 12 }}>
                      <TestPanel connected={connected} active={testActive} onToggle={handleTest} data={testData} />
                    </div>
                  </div>
                </div>
                {paramGroups.map((g) => (
                  <div key={g.id} id={`group-${g.id}`} data-group-id={g.id}>
                    <ParamGroup
                      group={g}
                      values={params}
                      syncedValues={synced}
                      onChange={change}
                      onSend={send}
                      onSendGroup={() => sendGroup(g.id)}
                      connected={connected}
                      loopMask={loopMask}
                      onToggleLoop={toggleLoop}
                    />
                  </div>
                ))}
              </>
            )}
          </div>
        </div>
        <div className="body-bottom">
          <Console logs={logs} onClear={clearLogs} />
        </div>
      </div>
      <StatusBar connected={connected} port={currentPort} />
    </div>
  );
}

function SearchResults({ search, results, onJump }: {
  search: string;
  results: { groupId: string; groupTitle: string; param: import("./data/params").ParamDef }[];
  onJump: (id: string) => void;
}) {
  return (
    <div className="search-results">
      <div className="search-header">搜索 "{search}" — {results.length} 个结果</div>
      {results.length === 0 ? (
        <div className="search-empty">无匹配参数</div>
      ) : (
        results.map((r) => (
          <div key={r.param.key} className="search-result-item" onClick={() => {
            onJump(r.groupId);
            setTimeout(() => {
              document.getElementById(`param-${r.param.key}`)?.scrollIntoView({ behavior: "smooth", block: "center" });
            }, 100);
          }}>
            <span className="search-result-key">{r.param.key}</span>
            <span className="search-result-label">{r.param.label}</span>
            <span className="search-result-group">{r.groupTitle}</span>
          </div>
        ))
      )}
    </div>
  );
}

export default App;
