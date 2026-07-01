import { useState, useCallback, useEffect, useRef } from "react";
import { invoke } from "@tauri-apps/api/core";
import { paramGroups, paramIndex, type ParamDef } from "../data/params";
import { buildWriteFrame } from "../data/protocol";

const STORAGE_KEY = "schuker-params-v2";

const defaultValues: Record<string, number> = {};
for (const g of paramGroups) {
  for (const p of g.params) {
    defaultValues[p.key] = p.value;
  }
}

function loadFromStorage(): Record<string, number> {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (raw) return JSON.parse(raw);
  } catch (_) {}
  return { ...defaultValues };
}

function saveToStorage(v: Record<string, number>) {
  try { localStorage.setItem(STORAGE_KEY, JSON.stringify(v)); } catch (_) {}
}

function groupKeys(groupId: string): string[] {
  const group = paramGroups.find((g) => g.id === groupId);
  if (!group) return [];
  return group.params.map((p) => p.key);
}

function buildItems(keys: string[], values: Record<string, number>): [number, number][] {
  const items: [number, number][] = [];
  for (const k of keys) {
    const id = paramIndex[k];
    if (id !== undefined) items.push([id, values[k]]);
  }
  return items;
}

export function useParams(addLog: (dir: "rx" | "tx", text: string) => void) {
  const [params, setParams] = useState<Record<string, number>>(loadFromStorage);
  const [synced, setSynced] = useState<Record<string, number>>(loadFromStorage);
  const dirtyRef = useRef(false);

  /* auto-save to localStorage (debounced) */
  useEffect(() => {
    if (!dirtyRef.current) { dirtyRef.current = true; return; }
    const t = setTimeout(() => saveToStorage(params), 500);
    return () => clearTimeout(t);
  }, [params]);

  const load = useCallback((data: Record<string, number>) => {
    setParams((prev) => ({ ...prev, ...data }));
    setSynced((prev) => ({ ...prev, ...data }));
  }, []);

  const change = useCallback((key: string, value: number) => {
    setParams((prev) => ({ ...prev, [key]: value }));
  }, []);

  const send = useCallback(async (key: string, value: number) => {
    const id = paramIndex[key];
    if (id === undefined) return;
    addLog("tx", buildWriteFrame(id, value));
    try { await invoke("write_param", { id, value }); } catch (_) {}
    setSynced((prev) => ({ ...prev, [key]: value }));
  }, [addLog]);

  const sendAll = useCallback(async () => {
    const items = buildItems(Object.keys(params), params);
    for (const [id, value] of items) addLog("tx", buildWriteFrame(id, value));
    try { await invoke("write_params", { params: items }); } catch (_) {}
    setSynced({ ...params });
  }, [params, addLog]);

  const sendGroup = useCallback(async (groupId: string) => {
    const keys = groupKeys(groupId);
    const items = buildItems(keys, params);
    for (const [id, value] of items) addLog("tx", buildWriteFrame(id, value));
    try { await invoke("write_params", { params: items }); } catch (_) {}
    setSynced((prev) => {
      const next = { ...prev };
      for (const k of keys) next[k] = params[k];
      return next;
    });
  }, [params, addLog]);

  return { params, synced, change, load, send, sendAll, sendGroup } as const;
}
