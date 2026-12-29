// Run the wasm build under Node without a display: node run-node.mjs <rom.bin> [insns]
// Boots the stock-K10D configuration for <insns> guest instructions (default 50M), then exits.
// Speed check: 50M takes ~21 s here vs 3.7 s native, and the exit step fires at the same ic as native.
import fs from 'node:fs';
import Module from '../../build-wasm/qemu-system-frn.js';
const t0 = Date.now(), log = (m) => process.stderr.write(`[${((Date.now() - t0) / 1000).toFixed(1)}s] ${m}\n`);
const [rom, insns = '50000000'] = process.argv.slice(2);
if (!rom) { console.error('usage: node run-node.mjs <rom.bin> [insns]'); process.exit(2); }
await Module({
  arguments: ['-M', 'k10d', '-display', 'none', '-audiodev', 'none,id=nosnd', '-bios', '/fw.bin'],
  print: log,
  printErr: (s) => {
    if (s.includes('unsupported syscall')) return;
    log(s);
    /* exit() from the emulator thread does not end Node (the PROXY_TO_PTHREAD runtime stays alive) */
    if (s.includes('[input] step 0')) setTimeout(() => process.exit(0), 100);
  },
  preRun: [(M) => {
    M.FS.writeFile('/fw.bin', fs.readFileSync(rom));
    Object.assign(M.ENV, { FRN_ENTRY: '100F0000', FRN_COMPANION: '1', FRN_CAP_MODEL: '1', FRN_INPUT: `insns=${insns}:exit` });
  }],
});
