import { useState, useCallback } from "react";
import { invoke } from "@tauri-apps/api/core";

export function useSerial() {
  const [connected, setConnected] = useState(false);
  const [ports, setPorts] = useState<string[]>([]);
  const [currentPort, setCurrentPort] = useState("--");

  const listPorts = useCallback(async () => {
    try {
      const list = await invoke<string[]>("list_ports");
      setPorts(list);
      return list;
    } catch (_) {
      return [];
    }
  }, []);

  const connect = useCallback(async (portName: string, baudrate: number) => {
    try {
      await invoke("connect_device", { portName, baudrate });
      setConnected(true);
      setCurrentPort(portName);
    } catch (_) {}
  }, []);

  const disconnect = useCallback(async () => {
    try {
      await invoke("disconnect_device");
    } catch (_) {}
    setConnected(false);
    setCurrentPort("--");
  }, []);

  return { connected, ports, currentPort, listPorts, connect, disconnect } as const;
}
