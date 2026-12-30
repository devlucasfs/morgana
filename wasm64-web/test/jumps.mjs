// node jumps.mjs program.wasm: a loop that starts in the middle, as no language with blocks makes it
import { readFileSync } from "node:fs";
const { instance } = await WebAssembly.instantiate(readFileSync(process.argv[2]), {});
const want = (n, k) => { let i = 0n, s = 0n, mid = k !== 0n; for (;;) { if (!mid) s += 3n; mid = false; i++; s += i; if (i % 3n === 0n) s *= 2n; if (!(i < n)) return s; } };
let bad = 0;
for (let n = 0n; n < 12n; n++) for (const k of [0n, 1n]) { const got = instance.exports.go(n, k); if (got !== want(n, k)) { bad++; console.log(`go(${n}, ${k}) = ${got}, and not ${want(n, k)}`); } }
console.log(bad ? "FAIL" : "jumps: all right");
process.exit(bad);
