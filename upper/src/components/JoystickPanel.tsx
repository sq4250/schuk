import { useState, useRef, useCallback, useEffect } from "react";
import { buildAttCmdBytes, buildAttCmdHex } from "../data/protocol";
import "./JoystickPanel.css";

interface JoyState { x: number; y: number; }
interface Props {
  connected: boolean;
  sendRaw: (data: number[]) => Promise<void>;
  addLog: (dir: "rx" | "tx", text: string) => void;
  onTarget?: (v: { roll: number; pitch: number; yaw: number }) => void;
  height: number;
  heightRef: React.MutableRefObject<number>;
  onHeightChange: (v: number) => void;
}

const MAX_ROLL = 30;
const MAX_PITCH = 30;
const HGT_MIN = 10;
const HGT_MAX = 500;
const HGT_DFL = 100;
const SEND_MS = 50;

function clamp(v: number, lo: number, hi: number) { return Math.max(lo, Math.min(hi, v)); }

export default function JoystickPanel({ connected, sendRaw, addLog, onTarget, height, heightRef, onHeightChange }: Props) {
  const [joy, setJoy] = useState<JoyState>({ x: 0, y: 0 });
  const [active, setActive] = useState(false);

  const joyRef = useRef<JoyState>({ x: 0, y: 0 });
  const timerRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const activeCount = useRef(0);

  const sendFrame = useCallback(() => {
    const j = joyRef.current;
    const roll = j.x * MAX_ROLL;
    const pitch = j.y * MAX_PITCH;
    const h = heightRef.current;
    const bytes = buildAttCmdBytes(roll, pitch, 0, h);
    const hex = buildAttCmdHex(roll, pitch, 0, h);
    addLog("tx", hex);
    sendRaw(bytes).catch(() => {});
  }, [addLog, sendRaw, heightRef]);

  const ctrlStart = useCallback(() => {
    activeCount.current++;
    if (timerRef.current) clearInterval(timerRef.current);
    if (activeCount.current === 1) {
      setActive(true);
      sendFrame();
      timerRef.current = setInterval(sendFrame, SEND_MS);
    }
  }, [sendFrame]);

  const ctrlEnd = useCallback(() => {
    activeCount.current--;
    if (activeCount.current <= 0) {
      activeCount.current = 0;
      setActive(false);
      if (timerRef.current) { clearInterval(timerRef.current); timerRef.current = null; }
      setTimeout(() => {
        const h = heightRef.current;
        const bytes = buildAttCmdBytes(0, 0, 0, h);
        const hex = buildAttCmdHex(0, 0, 0, h);
        addLog("tx", hex);
        sendRaw(bytes).catch(() => {});
      }, 10);
    }
  }, [addLog, sendRaw, heightRef]);

  const stickEnd = useCallback(() => {
    setJoy({ x: 0, y: 0 });
    joyRef.current = { x: 0, y: 0 };
    ctrlEnd();
  }, [ctrlEnd]);

  useEffect(() => () => { if (timerRef.current) clearInterval(timerRef.current); }, []);

  const roll = joy.x * MAX_ROLL;
  const pitch = joy.y * MAX_PITCH;

  useEffect(() => { onTarget?.({ roll, pitch, yaw: 0 }); }, [roll, pitch, onTarget]);

  return (
    <div className={`joystick-body${connected ? "" : " disabled"}`}>
      <Stick2D
        value={joy}
        active={active}
        connected={connected}
        onChange={(v) => { setJoy(v); joyRef.current = v; }}
        onStart={ctrlStart}
        onEnd={stickEnd}
      />
      <HeightSlider
        value={height}
        connected={connected}
        onChange={(v) => { onHeightChange(v); heightRef.current = v; }}
        onDragStart={ctrlStart}
        onDragEnd={ctrlEnd}
      />
    </div>
  );
}

/* ===== 2-axis virtual joystick ===== */

function Stick2D({ value, active, connected, onChange, onStart, onEnd }: {
  value: JoyState; active: boolean; connected: boolean;
  onChange: (v: JoyState) => void; onStart: () => void; onEnd: () => void;
}) {
  const baseRef = useRef<HTMLDivElement>(null);
  const dragging = useRef(false);
  const SIZE = 400;
  const KNOB_R = 36;
  const MAX_R = SIZE / 2 - KNOB_R;
  const DEAD = 0.04;

  const posFromEvent = (e: PointerEvent | React.PointerEvent) => {
    const rect = baseRef.current!.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    const dx = e.clientX - cx;
    const dy = e.clientY - cy;
    const dist = Math.sqrt(dx * dx + dy * dy);
    if (dist < MAX_R * DEAD) return { x: 0, y: 0 };
    const clamped = Math.min(dist, MAX_R);
    const scale = clamped / dist;
    return {
      x: clamp(dx * scale / MAX_R, -1, 1),
      y: clamp(-dy * scale / MAX_R, -1, 1),
    };
  };

  const handleDown = (e: React.PointerEvent) => {
    if (!connected) return;
    dragging.current = true;
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    const p = posFromEvent(e);
    onChange(p);
    onStart();
  };

  const handleMove = (e: React.PointerEvent) => {
    if (!dragging.current) return;
    const p = posFromEvent(e);
    onChange(p);
  };

  const handleUp = (e: React.PointerEvent) => {
    if (!dragging.current) return;
    dragging.current = false;
    (e.target as HTMLElement).releasePointerCapture(e.pointerId);
    onChange({ x: 0, y: 0 });
    onEnd();
  };

  const kx = value.x * MAX_R;
  const ky = -value.y * MAX_R;

  return (
    <div
      ref={baseRef}
      className={`stick-2d ${active ? "active" : ""} ${connected ? "" : "inactive"}`}
      style={{ width: SIZE, height: SIZE }}
      onPointerDown={handleDown}
      onPointerMove={handleMove}
      onPointerUp={handleUp}
      onPointerCancel={handleUp}
    >
      <div className="stick-ring" />
      <div className="stick-cross-h" />
      <div className="stick-cross-v" />
      <div
        className={`stick-knob ${active ? "dragging" : ""}`}
        style={{ transform: `translate(${kx}px, ${ky}px)` }}
      />
    </div>
  );
}

/* ===== height slider ===== */

function HeightSlider({ value, connected, onChange, onDragStart, onDragEnd }: {
  value: number; connected: boolean;
  onChange: (v: number) => void; onDragStart: () => void; onDragEnd: () => void;
}) {
  const trackRef = useRef<HTMLDivElement>(null);
  const dragging = useRef(false);
  const H = 400;
  const THUMB = 26;

  const valFromEvent = (e: PointerEvent | React.PointerEvent) => {
    const rect = trackRef.current!.getBoundingClientRect();
    const frac = clamp(1 - (e.clientY - rect.top) / rect.height, 0, 1);
    return Math.round(HGT_MIN + frac * (HGT_MAX - HGT_MIN));
  };

  const handleDown = (e: React.PointerEvent) => {
    if (!connected) return;
    dragging.current = true;
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    onChange(valFromEvent(e));
    onDragStart();
  };

  const handleMove = (e: React.PointerEvent) => {
    if (!dragging.current) return;
    onChange(valFromEvent(e));
  };

  const handleUp = (e: React.PointerEvent) => {
    if (!dragging.current) return;
    dragging.current = false;
    (e.target as HTMLElement).releasePointerCapture(e.pointerId);
    onDragEnd();
  };

  const frac = (value - HGT_MIN) / (HGT_MAX - HGT_MIN);
  const thumbY = (1 - frac) * (H - THUMB);

  return (
    <div className="hgt-slider-wrap">
      <span className="hgt-slider-label">高度</span>
      <div
        ref={trackRef}
        className={`hgt-slider-track ${connected ? "" : "inactive"}`}
        style={{ height: H }}
        onPointerDown={handleDown}
        onPointerMove={handleMove}
        onPointerUp={handleUp}
        onPointerCancel={handleUp}
      >
        <div className="hgt-slider-fill" style={{ height: `${frac * 100}%` }} />
        <div className="hgt-slider-thumb" style={{ top: thumbY }} />
      </div>
      <span className="hgt-slider-value">{value}</span>
      <span className="hgt-slider-unit">cm</span>
    </div>
  );
}
