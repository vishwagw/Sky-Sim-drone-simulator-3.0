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
// Panel buttons record their pointerup listeners and blur calls (Issue #69).
const panelButtons = ["armBtn", "resetBtn", "kbBtn", "scriptBtn", "pyBtn"].map(id => {
  const b = { id, blurred: 0, pointerup: null, blur() { this.blurred++; } };
  b.addEventListener = (type, fn) => { if (type === "pointerup") b.pointerup = fn; };
  return b;
});
const documentApi = {
  hidden: false,
  addEventListener(type, fn) { listeners.document[type] = fn; },
  querySelectorAll(sel) { return sel === "#ctrl button" ? panelButtons : []; },
};

// Stub buttons record their clicks; the handler reaches them through `$`.
const clicks = [];
const buttons = {
  armBtn: { click() { clicks.push("armBtn"); } },
  resetBtn: { click() { clicks.push("resetBtn"); } },
};

const sandbox = new Function(
  "addEventListener", "document", "$",
  keysDecl[0] + "\nlet armed = false;\n" + handlerSrc +
  "\nreturn { keys, setArmed: v => { armed = v; } };"
)(windowApi.addEventListener, documentApi, id => buttons[id]);
const keys = sandbox.keys;

// `field` is the kind of text field the event originates from; the stub only
// matches a selector that names that kind, so each branch of TEXT_FIELD is exercised.
// `inButton` makes closest("button") match, as when a button has keyboard focus.
function makeEvent(key, { field = null, inButton = false, repeat = false, ctrlKey = false } = {}) {
  const ev = {
    key,
    repeat,
    ctrlKey,
    metaKey: false,
    altKey: false,
    defaultPrevented: false,
    target: { closest: sel => ((field && sel.includes(field)) || (inButton && sel === "button") ? {} : null) },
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

// 6. Arm/disarm/reset shortcuts click the existing buttons (Issue #63).
function press(key, opts) {
  clicks.length = 0;
  const ev = down(key, opts);
  up(key, opts);
  return { ev, clicked: clicks.slice() };
}
{
  sandbox.setArmed(false);
  let r = press("Enter");
  check(JSON.stringify(r.clicked) === '["armBtn"]', `FAIL: Enter while disarmed did not click armBtn (clicked ${JSON.stringify(r.clicked)})`);
  check(r.ev.defaultPrevented, "FAIL: Enter shortcut was not preventDefault()-ed");

  sandbox.setArmed(true);
  r = press("Enter");
  check(r.clicked.length === 0, `FAIL: Enter while armed clicked ${JSON.stringify(r.clicked)}`);

  r = press("Backspace");
  check(JSON.stringify(r.clicked) === '["armBtn"]', `FAIL: Backspace while armed did not click armBtn (clicked ${JSON.stringify(r.clicked)})`);
  check(r.ev.defaultPrevented, "FAIL: Backspace shortcut was not preventDefault()-ed");

  sandbox.setArmed(false);
  r = press("Backspace");
  check(r.clicked.length === 0, `FAIL: Backspace while disarmed clicked ${JSON.stringify(r.clicked)}`);

  r = press("r");
  check(JSON.stringify(r.clicked) === '["resetBtn"]', `FAIL: r did not click resetBtn (clicked ${JSON.stringify(r.clicked)})`);
  check(r.ev.defaultPrevented, "FAIL: r shortcut was not preventDefault()-ed");

  r = press("R", { ctrlKey: true });
  check(r.clicked.length === 0, "FAIL: Ctrl+R triggered the reset shortcut");

  clicks.length = 0;
  const rep = down("Enter", { repeat: true });
  up("Enter", { repeat: true });
  check(clicks.length === 0 && !rep.defaultPrevented, "FAIL: auto-repeated Enter triggered the arm shortcut");

  // Focused button: Enter is left to the browser's own click (no double toggle).
  sandbox.setArmed(false);
  r = press("Enter", { inButton: true });
  check(r.clicked.length === 0 && !r.ev.defaultPrevented, "FAIL: Enter on a focused button was also handled by the shortcut (double toggle)");

  // Text fields keep their keys, including Enter, Backspace and r.
  for (const field of ["textarea", "input", "select", "[contenteditable]"]) {
    for (const key of ["Enter", "Backspace", "r"]) {
      r = press(key, { field });
      check(r.clicked.length === 0 && !r.ev.defaultPrevented, `FAIL: ${key} in ${field} triggered a shortcut`);
    }
  }
  sandbox.setArmed(false);
}

// 7. A mouse click on a panel button drops focus so Enter arms again (Issue #69);
//    keyboard focus is untouched until a pointer is used.
for (const b of panelButtons) {
  check(typeof b.pointerup === "function", `FAIL: panel button ${b.id} has no pointerup blur handler`);
  if (typeof b.pointerup === "function") {
    b.pointerup({});
    check(b.blurred === 1, `FAIL: pointerup did not blur panel button ${b.id} (blur calls ${b.blurred})`);
  }
}

if (failures.length) {
  failures.forEach(f => console.log(f));
  process.exit(1);
}
console.log("ok: keyboard focus handling");
