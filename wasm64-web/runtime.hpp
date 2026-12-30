#pragma once
// Made by gen.sh
inline const char* const WASM64_WEB_RUNTIME =
R"CARLA(// What a program of Carla imports from the machine, in a browser and in Node. Made by Morgana (wasm64-web).
//
//     node carla.js program.wasm [arguments]
//
// In a page: `carla.start(bytes)`. A library gives more functions with `carla.give({ name(...) { ... } })`. An `int`
// and a pointer are a BigInt here, and the smaller integers and the floats a number.
"use strict";
const carla = (() => {
    const node = typeof process !== "undefined" && !!process.versions?.node && typeof document === "undefined";
    const decoder = new TextDecoder(), encoder = new TextEncoder();
    let wasm = null, memory = null, bytes = null, view = null;

    class Exit extends Error { constructor(code) { super("exit " + code); this.code = code; } }
    class Unwind extends Error {}                // `main` stops here, and the page goes on with its events

    // the memory can grow in any call, and then these are of nobody
    const mem = () => { if (!bytes || bytes.buffer !== memory.buffer) { bytes = new Uint8Array(memory.buffer); view = new DataView(memory.buffer); } return bytes; };
    const look = () => { mem(); return view; };
    const read = (at, size) => decoder.decode(mem().subarray(Number(at), Number(at) + Number(size)));
    const text = at => { const m = mem(), from = Number(at); return from ? decoder.decode(m.subarray(from, m.indexOf(0, from))) : ""; };

    // a text for the program, valid until the next one
    let lent = 0, room = 0;
    const lend = string => {
        const data = encoder.encode(string);
        if (data.length + 1 > room) {
            if (!wasm.carla_web_alloc) throw new Error("the program has no `export ... carla_web_alloc`");
            room = Math.max(256, data.length * 2 + 1);
            lent = Number(wasm.carla_web_alloc(BigInt(room)));
        }
        const m = mem();
        m.set(data, lent); m[lent + data.length] = 0;
        return BigInt(lent);
    };

    // a function of the program, by its pointer. All of them take only i64
    const call = (pointer, ...given) => {
        const f = wasm.table.get(Number(pointer));
        while (given.length < f.length) given.push(0n);
        return f(...given.map(v => typeof v === "bigint" ? v : BigInt(v)));
    };

    // ------------------------------------------------------------ the console
    const lines = ["", "", ""];
    const print = (fd, data) => {
        if (node) { require("fs").writeSync(fd, data); return; }
        const parts = (lines[fd] + decoder.decode(data)).split("\n");
        lines[fd] = parts.pop();
        for (const line of parts) {
            (fd === 2 ? console.error : console.log)(line);
            const list = document.getElementById("carla-lines");
            if (list) { list.hidden = false; list.append(line + "\n"); }
        }
    };

    // ------------------------------------------------------------ the files: the ones of the disk in Node, and in a page the ones of localStorage
    const files = (() => {
        if (node) {
            const fs = require("fs");
            const safe = f => { try { return f(); } catch (e) { return -(e.errno ? Math.abs(e.errno) : 5); } };
            // Node has no `seek`: where each file is stays here. The ones without a place are of the console, or a pipe
            const places = new Map();
            const move = (id, n) => { if (places.has(id)) places.set(id, places.get(id) + n); return n; };
            return {
                open: (name, how) => safe(() => {
                    const id = fs.openSync(name, [fs.constants.O_RDONLY, "w", "a", fs.constants.O_RDWR | fs.constants.O_CREAT][how], 0o644);
                    if (fs.fstatSync(id).isFile()) places.set(id, 0);
                    return id;
                }),
                read: (id, to) => safe(() => move(id, fs.readSync(id, to, 0, to.length, places.get(id) ?? null))),
                write: (id, from) => safe(() => move(id, fs.writeSync(id, from, 0, from.length, places.get(id) ?? null))),
                seek: (id, where, from) => safe(() => {
                    if (!places.has(id)) return -29;
                    const at = where + [0, places.get(id), fs.fstatSync(id).size][from];
                    if (at < 0) return -22;
                    places.set(id, at);
                    return at;
                }),
                size: id => safe(() => fs.fstatSync(id).size),
                close: id => safe(() => (places.delete(id), fs.closeSync(id), 0)),
                remove: (name, folder) => safe(() => (folder ? fs.rmdirSync(name) : fs.unlinkSync(name), 0)),
                rename: (from, to) => safe(() => (fs.renameSync(from, to), 0)),
                folder: name => safe(() => (fs.mkdirSync(name), 0)),
            };
        }
        const open = new Map();
        let next = 3;
        const key = name => "carla:" + name;
        const pack = data => { let s = ""; for (let i = 0; i < data.length; i += 8192) s += String.fromCharCode(...data.subarray(i, i + 8192)); return btoa(s); };
        const has = name => { try { return localStorage.getItem(key(name)); } catch { return null; } };
        const save = f => { try { localStorage.setItem(key(f.name), pack(f.data)); return 0; } catch { return -28; } };
        return {
            open(name, how) {
                const known = has(name);
                if (how === 0 && known === null) return -2;
                const data = how !== 1 && known ? Uint8Array.from(atob(known), c => c.charCodeAt(0)) : new Uint8Array();
                const f = { name, data, at: how === 2 ? data.length : 0, writes: how !== 0 };
                if (f.writes && save(f) < 0) return -28;
                open.set(next, f);
                return next++;
            },
            read(id, to) { const f = open.get(id); if (!f) return -9; const part = f.data.subarray(f.at, f.at + to.length); to.set(part); f.at += part.length; return part.length; },
            write(id, from) {
                const f = open.get(id);
                if (!f || !f.writes) return -9;
                if (f.at + from.length > f.data.length) { const more = new Uint8Array(f.at + from.length); more.set(f.data); f.data = more; }
                f.data.set(from, f.at); f.at += from.length;
                return from.length;
            },
            seek(id, where, from) { const f = open.get(id); if (!f) return -9; const at = where + [0, f.at, f.data.length][from]; if (at < 0) return -22; f.at = at; return at; },
            size: id => open.get(id)?.data.length ?? -9,
            close(id) { const f = open.get(id); if (!f) return -9; open.delete(id); return f.writes ? save(f) : 0; },
            remove(name) { if (has(name) === null) return -2; localStorage.removeItem(key(name)); return 0; },
            rename(from, to) { const data = has(from); if (data === null) return -2; localStorage.setItem(key(to), data); if (from !== to) localStorage.removeItem(key(from)); return 0; },
            folder: () => 0,
        };
    })();
    const part = (at, size) => mem().subarray(Number(at), Number(at) + Number(size));

    const start = performance.now(), zero = performance.timeOrigin;
    const env = {
        carla_web_write(fd, at, size) { print(Number(fd), part(at, size)); },
        carla_web_read(fd, at, size) { return node ? BigInt(Math.max(0, files.read(Number(fd), part(at, size)))) : 0n; },
        carla_web_exit(code) { throw new Exit(Number(code)); },
        carla_web_clock: () => BigInt(Math.round((performance.now() - start) * 1e6)),
        carla_web_unix: () => BigInt(Math.round((zero + performance.now()) * 1000)) * 1000n,
        // Nobody can sleep in the thread of a page: it waits with its eyes open
        carla_web_sleep(ns) {
            const ms = Number(ns) / 1e6;
            if (node) { Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms); return; }
            for (const end = performance.now() + ms; performance.now() < end;);
        },
)CARLA"
R"CARLA(        carla_web_random(at, size) { const to = part(at, size); for (let i = 0; i < to.length; i += 65536) crypto.getRandomValues(to.subarray(i, i + 65536)); },
        carla_web_open: (name, how) => BigInt(files.open(text(name), Number(how))),
        carla_web_file_read: (id, at, size) => BigInt(files.read(Number(id), part(at, size))),
        carla_web_file_write: (id, at, size) => BigInt(files.write(Number(id), part(at, size))),
        carla_web_seek: (id, where, from) => BigInt(files.seek(Number(id), Number(where), Number(from))),
        carla_web_close: id => BigInt(files.close(Number(id))),
        carla_web_remove: (name, folder) => BigInt(files.remove(text(name), Number(folder))),
        carla_web_rename: (from, to) => BigInt(files.rename(text(from), text(to))),
        carla_web_folder: name => BigInt(files.folder(text(name))),
    };

    const fail = why => { if (node) return; const p = document.createElement("p"); p.style.margin = "24px"; p.textContent = why; document.body.append(p); };
    const ended = code => { for (const fd of [1, 2]) if (lines[fd]) { print(fd, encoder.encode("\n")); } return code; };
    const guarded = run => {
        try { return run(); }
        catch (e) {
            if (e instanceof Unwind) return undefined;
            if (e instanceof Exit) return ended(e.code);
            throw e;
        }
    };
    return {
        env, mem, look, read, text, lend, call, guarded, node, Exit, Unwind,
        get wasm() { return wasm; },
        give(functions) { Object.assign(env, functions); },
        bytes: base64 => Uint8Array.from(atob(base64), c => c.charCodeAt(0)),
        // gives the code of the end, or undefined when the program goes on with the events of the page
        async start(source) {
            let made;
            try { made = await WebAssembly.compile(source); }
            catch (e) { fail("This browser can't run the program: it needs WebAssembly with memory64 (Chrome 133, Firefox 134). " + e.message); throw e; }
            for (const { name } of WebAssembly.Module.imports(made)) if (!env[name]) {
                env[name] = () => { throw new Error("nobody gives the `extern` " + name + ": it needs a library for the web"); };
            }
            const instance = await WebAssembly.instantiate(made, { env });
            wasm = instance.exports;
            memory = wasm.memory;
            return guarded(() => ended(Number(wasm._start())));
        },
    };
})();
if (carla.node && require.main === module) {
    carla.start(require("fs").readFileSync(process.argv[2] ?? __dirname + "/program.wasm")).then(code => { if (code !== undefined) process.exitCode = code & 255; }, e => { console.error(e); process.exitCode = 134; });
} else if (carla.node) module.exports = carla;
)CARLA"
;
inline const char* const WASM64_WEB_PAGE =
R"CARLA(<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>carla</title>
<style>
    :root { color-scheme: light dark }
    body { margin: 0; font: 14px system-ui, sans-serif }
    #carla-lines { margin: 16px; font: 13px ui-monospace, monospace; white-space: pre-wrap }
</style>
<body>
<pre id="carla-lines" hidden></pre>
<!-- carla -->
</body>
</html>
)CARLA"
;
