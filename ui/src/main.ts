/** Connects the live data to the views and the screens. */

import { ArmView } from "./armView";
import { deviceNotes } from "./deviceNotes";
import { connect } from "./connection";
import { Lead, write } from "./lead";
import { MotorList } from "./motorList";
import { ConnectPanel } from "./panels/connect";
import { DrivePanel } from "./panels/drive";
import { LearnPanel } from "./panels/learn";
import { ModelPanel } from "./panels/model";
import type { MainAction, Panel } from "./panels/panel";
import { SequencePanel } from "./panels/sequence";
import { Pictures } from "./pictures";
import { prompt } from "./prompt";
import type { ArmState, Command, Hello, Mechanism } from "./protocol";
import { RestWatch } from "./restWatch";
import { ScreenTabs } from "./screenTabs";
import { Stage } from "./stage";
import { TipChoice } from "./tipChoice";
import { connectStop } from "./stopControl";
import { describeState, NO_CONNECTION } from "./words";

const element = (id: string) => document.getElementById(id)!;
let hello: Hello | null = null;
let state: ArmState | null = null;
let refusal = "";
let isLost = false;
let drafted: Mechanism | null = null;

// A new command makes the last refusal old.
const send = (command: Command) => {
  refusal = "";
  transmit(command);
};
const choice = new TipChoice();
const drive = new DrivePanel(send, choice);
const panels: Panel[] = [
  new ConnectPanel(show),
  new LearnPanel(send, show),
  drive,
  new ModelPanel(send),
  new SequencePanel(send, refresh),
];
let panel = panels[0]!;

const lead = new Lead((action: MainAction) => {
  if (action.command) send(action.command);
  action.act?.();
});
element("side").prepend(lead.element);

const view = new ArmView(element("model"), {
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
  tip: (place, tip) => send({ type: "move_tip", place, tip: choice.named(tipCount(), tip) }),
}, choice);
const pictures = new Pictures(
  (camera, at) => send({ type: "click", camera, at, tip: choice.named(tipCount()) }),
  choice,
);
const tipCount = () => state?.tips.length ?? 0;
const motors = new MotorList();
const rest = new RestWatch();
const stage = new Stage(element("views"), element("model"), motors.element);
const tabs = new ScreenTabs(element("screens"), panels.map(({ name }) => name), show);

const transmit = connect({
  hello(message) {
    hello = message;
    stage.setModel(message.model !== null);
    view.hello(message);
    const fresh = pictures.setCameras(message.cameras);
    if (fresh) stage.setCameras(fresh);
    element("simulated").hidden = !message.simulated;
    for (const each of panels) each.hello(message);
    showNotes();
    refresh();
  },
  state(report) {
    isLost = false;
    const message = { ...report, busy: rest.isBusy(report, performance.now()) };
    state = message;
    view.update(message);
    motors.update(message.motors, performance.now());
    pictures.setTips(message.tips);
    pictures.setSkeletons(message.skeletons);
    pictures.setDraft(message.draft?.skeletons ?? null);
    for (const each of panels) each.state(message);
    refresh();
  },
  preview: (message) => view.play(message),
  draft({ model }) {
    view.draft(model);
    stage.setDraft(model !== null);
    drafted = model;
    showNotes();
  },
  refused({ reason }) {
    refusal = reason;
    refresh();
  },
  picture: (picture) => pictures.show(picture),
  lost() {
    view.release();
    // The program sends the draft again when there still is one.
    view.draft(null);
    drafted = null;
    stage.setDraft(false);
    pictures.setDraft(null);
    state = null;
    isLost = true;
    refresh();
  },
});
show(panel.name);

/** Names beside the picture what the 3D view cannot draw. */
function showNotes(): void {
  motors.setNotes(deviceNotes(drafted ?? hello?.model ?? null, hello?.outputs ?? [], hello?.inputs ?? []));
}

function show(name: string): void {
  panel = panels.find((each) => each.name === name) ?? panel;
  element("panel").replaceChildren(panel.element);
  element("panel").scrollTop = 0;
  element("hint").textContent = panel.hint;
  view.setShowsRanges(panel.showsRanges);
  tabs.open(panel.name);
  refresh();
}

function refresh(): void {
  const isLive = state !== null && hello !== null;
  element("workspace").classList.toggle("is-lost", !isLive);
  element("panel").hidden = !isLive || (panel.needsModel && !hello?.model);
  if (!state || !hello) {
    const title = isLost ? "No connection" : "Connecting";
    write(element("status"), title);
    element("tone").dataset.tone = isLost ? "stopped" : "off";
    const notice = { text: isLost ? NO_CONNECTION : "", tone: "problem" } as const;
    lead.show({ title, lead: "", notice, action: null });
    return;
  }
  const { status, tone } = describeState(state);
  write(element("status"), status);
  element("tone").dataset.tone = tone;
  tabs.setDone("Learn", hello.learned && state.learning === null);
  lead.show(prompt(state, hello, panel, refusal, show));
  const isFree = state.mode === "ready" && state.learning === null && !state.busy;
  pictures.setClickable(hello.learned && isFree && !state.draft);
}

function stop(): void {
  view.release();
  send({ type: "stop" });
}

connectStop(element("stop"), stop);
