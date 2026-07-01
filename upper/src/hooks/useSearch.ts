import { useState, useMemo } from "react";
import { paramGroups, type ParamDef } from "../data/params";

export interface SearchResult {
  groupId: string;
  groupTitle: string;
  param: ParamDef;
}

export function useSearch() {
  const [search, setSearch] = useState("");

  const results = useMemo((): SearchResult[] | null => {
    if (!search.trim()) return null;
    const q = search.toLowerCase();
    const found: SearchResult[] = [];
    for (const g of paramGroups) {
      for (const p of g.params) {
        if (
          p.label.toLowerCase().includes(q) ||
          p.key.toLowerCase().includes(q) ||
          p.desc.toLowerCase().includes(q)
        ) {
          found.push({ groupId: g.id, groupTitle: g.title, param: p });
        }
      }
    }
    return found;
  }, [search]);

  return { search, setSearch, results } as const;
}
