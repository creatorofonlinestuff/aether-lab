import { describe, expect, it } from 'vitest';
import { SCHEMA_VERSION, VAULT_KEY, defaultVault, loadVault, saveVault, type VaultStorage } from '../vault';

class MemoryStorage implements VaultStorage {
  map = new Map<string, string>();
  failWrites = false;
  getItem(key: string): string | null {
    return this.map.has(key) ? (this.map.get(key) as string) : null;
  }
  setItem(key: string, value: string): void {
    if (this.failWrites) throw new Error('QuotaExceededError');
    this.map.set(key, value);
  }
  removeItem(key: string): void {
    this.map.delete(key);
  }
}

describe('Mission Vault (self-healing localStorage)', () => {
  it('returns defaults for an empty store', () => {
    expect(loadVault(new MemoryStorage())).toEqual(defaultVault());
  });

  it('round-trips saved patches', () => {
    const storage = new MemoryStorage();
    saveVault({ theme: 'parchment', mode: 'gnc', burnScripts: ['AT T+00:00:10 BURN PROGRADE 10 m/s'] }, storage);
    const loaded = loadVault(storage);
    expect(loaded.theme).toBe('parchment');
    expect(loaded.mode).toBe('gnc');
    expect(loaded.burnScripts).toHaveLength(1);
    expect(loaded.schemaVersion).toBe(SCHEMA_VERSION);
  });

  it('recovers from corrupt JSON', () => {
    const storage = new MemoryStorage();
    storage.setItem(VAULT_KEY, '{not valid json');
    expect(loadVault(storage)).toEqual(defaultVault());
  });

  it('migrates an older schema version and persists the upgrade', () => {
    const storage = new MemoryStorage();
    storage.setItem(VAULT_KEY, JSON.stringify({ schemaVersion: 1, theme: 'parchment', savedAt: 123 }));
    const migrated = loadVault(storage);
    expect(migrated.schemaVersion).toBe(SCHEMA_VERSION);
    expect(migrated.theme).toBe('parchment');
    expect(migrated.dockingScores).toEqual([]);
    const persisted = JSON.parse(storage.getItem(VAULT_KEY) as string);
    expect(persisted.schemaVersion).toBe(SCHEMA_VERSION);
  });

  it('sanitizes malformed fields', () => {
    const storage = new MemoryStorage();
    storage.setItem(
      VAULT_KEY,
      JSON.stringify({ schemaVersion: SCHEMA_VERSION, theme: 'neon', mode: 'hacker', burnScripts: [1, 'ok'], dockingScores: [{ score: 'x' }, { score: 88, at: 5, note: 'n' }] }),
    );
    const loaded = loadVault(storage);
    expect(loaded.theme).toBe('midnight');
    expect(loaded.mode).toBe('planner');
    expect(loaded.burnScripts).toEqual(['ok']);
    expect(loaded.dockingScores).toEqual([{ score: 88, at: 5, note: 'n' }]);
  });

  it('survives storage quota failures', () => {
    const storage = new MemoryStorage();
    storage.failWrites = true;
    expect(() => saveVault({ theme: 'parchment' }, storage)).not.toThrow();
    expect(loadVault(storage)).toEqual(defaultVault());
  });
});
