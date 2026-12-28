/** Connects the live data to the view, the pictures and the screens. */

import { ArmView } from "./armView";
import { connect } from "./connection";
import { button } from "./elements";
import { ConnectPanel } from "./panels/connect";
import { DrivePanel } from "./panels/drive";
import { LearnPanel } from "./panels/learn";
import { ModelPanel } from "./panels/model";
import type { MainAction, Panel } from "./panels/panel";
import { SequencePanel } from "./panels/sequence";
import { Pictures } from "./pictures";
import type { ArmState, Command, Hello } from "./protocol";
import { describeState } from "./words";

const element = (id: string) => document.getElementById(id)!;
const status = element("status");
const notice = element("notice");
const action = element("action") as HTMLButtonElement;
let hello: Hello | null = null;
let state: ArmState | null = null;
let refusal = "";
let next: MainAction | null = null;

// A new command makes the last refusal old.
const send = (command: Command) => {
  refusal = "";
  transmit(command);
};
const drive = new DrivePanel(send);
const panels: Panel[] = [
  new ConnectPanel(show),
  new LearnPanel(send, show),
  drive,
  new ModelPanel(send),
  new SequencePanel(send),
];
let panel = panels[0]!;

const view = new ArmView(element("view"), {
  drag(joint, position) {
    if (state?.mode === "guiding") send({ type: "simulated_hand", joint, position });
    else send({ type: "set_joint", joint, position });
  },
  hold(joint, before) {
    drive.hold(joint);
    if (joint === null && before !== null && state?.mode === "guiding") {
      send({ type: "simulated_hand", joint: before, position: null });
    }
  },
  tip: (place) => send({ type: "move_tip", place }),
});
const pictures = new Pictures(element("pictures"), (camera, at) => {
  send({ type: "click", camera, at });
});
const tabs = panels.map(({ name }) => button(name, () => show(name)));
element("screens").append(...tabs);

const transmit = connect({
  hello(message) {
    hello = message;
    view.hello(message);
    pictures.setCameras(message.cameras);
    for (const each of panels) each.hello(message);
    refresh();
  },
  state(message) {
    state = message;
    view.update(message);
    pictures.setSkeletons(message.skeletons);
    for (const each of panels) each.state(message);
    refresh();
  },
  preview: (message) => view.play(message),
  refused({ reason }) {
    refusal = reason;
    refresh();
  },
  picture: (picture) => pictures.show(picture),
  lost() {
    view.release();
    state = null;
    action.hidden = true;
    status.textContent = "Not connected. Start the workbench program.";
  },
});
show(panel.name);

function show(name: string): void {
  panel = panels.find((each) => each.name === name) ?? panel;
  element("panel").replaceChildren(panel.element);
  element("hint").textContent = panel.hint;
  tabs.forEach((tab, index) => {
    const isOpen = panels[index] === panel;
    if (isOpen) tab.setAttribute("aria-current", "page");
    else tab.removeAttribute("aria-current");
  });
  refresh();
}

function refresh(): void {
  if (!state || !hello) return;
  const words = describeState(state);
  setText(status, words.status);
  setText(notice, refusal || words.notice);
  next = words.first ?? panel.action(state, hello);
  action.hidden = next === null;
  if (next) setText(action, next.label);
  const free = state.mode === "ready" && state.learning === null && !state.busy;
  pictures.setClickable(hello.learned && free);
}

function setText(place: HTMLElement, text: string): void {
  if (place.textContent !== text) place.textContent = text;
}

function stop(): void {
  view.release();
  send({ type: "stop" });
}

element("stop").addEventListener("click", stop);
action.addEventListener("click", () => {
  if (next?.command) send(next.command);
  next?.act?.();
});

// The space bar only ever stops, also when a button has the focus. In a text field
// it is a space.
for (const type of ["keydown", "keyup"] as const) {
  addEventListener(
    type,
    (event) => {
      const { target } = event;
      const writes = target instanceof HTMLInputElement && target.type === "text";
      if (event.code !== "Space" || writes) return;
      event.preventDefault();
      if (type === "keydown" && !event.repeat) stop();
    },
    { capture: true },
  );
}
