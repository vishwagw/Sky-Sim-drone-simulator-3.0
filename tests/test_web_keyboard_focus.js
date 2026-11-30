// Part of SkySim — see repository LICENSE (non-commercial).
// Regression test for web/index.html keyboard handling (issue #51):
// keys typed in a text field must not reach the flight controls, arrow keys
// must not be swallowed in editors, and held keys must clear on focus loss.
//
// Run: node tests/test_web_keyboard_focus.js

const fs = require("fs");
const path = require("path");

const html = fs.readFileSync(path.join(__dirname, "..", "web", "index.html"), "utf8");

// Pull out the `keys` declaration and the UI keyboard handlers verbatim.
const keysDecl = html.match(/^const keys = \{\};.*$/m);
const start = html.indexOf("// ---------- UI ----------");
const end = html.indexOf("const $ = id =>");
if (!keysDecl || start < 0 || end < 0 || end <= start) {
  console.log("FAIL: could not locate keyboard handlers in web/index.html");
  process.exit(1);
}
const handlerSrc = html.slice(start, end);

const listeners = { window: {}, document: {} };
const windowApi = {
  addEventListener(type, fn) { listeners.window[type] = fn; },
};
const documentApi = {
  hidden: false,
  addEventListener(type, fn) { listeners.document[type] = fn; },
};

const keys = new Function(
  "addEventListener", "document",
  keysDecl[0] + "\n" + handlerSrc + "\nreturn keys;"
)(windowApi.addEventListener, documentApi);

// `field` is the kind of text field the event originates from; the stub only
// matches a selector that names that kind, so each branch of TEXT_FIELD is exercised.
function makeEvent(key, { field = null } = {}) {
  const ev = {
    key,
    defaultPrevented: false,
    target: { closest: sel => (field && sel.includes(field) ? {} : null) },
    preventDefault() { this.defaultPrevented = true; },
  };
  return ev;
}
function down(key, opts) { const ev = makeEvent(key, opts); listeners.window.keydown(ev); return ev; }
function up(key, opts) { const ev = makeEvent(key, opts); listeners.window.keyup(ev); return ev; }

const failures = [];
function check(cond, msg) { if (!cond) failures.push(msg); }

// 1. Arrow keys inside any text field must not be prevented (cursor movement).
for (const field of ["textarea", "input", "select", "[contenteditable]"]) {
  const ev = down("ArrowRight", { field });
  check(!ev.defaultPrevented, `FAIL: arrow key in ${field} was preventDefault()-ed`);
  check(!keys["arrowright"], `FAIL: arrow key in ${field} set keys.arrowright`);
  up("ArrowRight", { field });
}

// 2. Typing w/a/s/d in any text field must not drive the drone.
for (const field of ["textarea", "input", "select", "[contenteditable]"]) {
  down("w", { field });
  check(!keys["w"], `FAIL: typing w in a text field set keys.w (throttle) [${field}]`);
  up("w", { field });
}

// 3. Keyboard flight still works when the 3D view has focus.
{
  down("w");
  check(keys["w"] === true, "FAIL: w outside a text field did not set keys.w");
  const ev = down("ArrowUp");
  check(ev.defaultPrevented, "FAIL: arrow key outside a text field was not prevented");
  up("ArrowUp");
  up("w");
  check(keys["w"] === false, "FAIL: keyup did not clear keys.w");
}

// 4. Window blur clears every pressed key.
{
  down("w");
  check(typeof listeners.window.blur === "function", "FAIL: no window blur handler clears keys");
  if (listeners.window.blur) listeners.window.blur();
  check(keys["w"] === false, "FAIL: window blur left keys.w pressed");
}

// 5. Hiding the page clears every pressed key.
{
  down("d");
  documentApi.hidden = true;
  check(typeof listeners.document.visibilitychange === "function", "FAIL: no visibilitychange handler clears keys");
  if (listeners.document.visibilitychange) listeners.document.visibilitychange();
  check(keys["d"] === false, "FAIL: visibilitychange (hidden) left keys.d pressed");
  documentApi.hidden = false;
}

if (failures.length) {
  failures.forEach(f => console.log(f));
  process.exit(1);
}
console.log("ok: keyboard focus handling");
