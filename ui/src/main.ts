/** Connects the live data to the views and the screens. */

import { ArmView } from "./armView";
import { hasUnseen } from "./bodyData";
import { deviceNotes } from "./deviceNotes";
import { connect } from "./connection";
import { Lead, write } from "./lead";
import { LookWatch } from "./lookWatch";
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
import { describeState, NO_CONNECTION, UNSEEN_SIDES } from "./words";

/** Returns the page element with this id. The page is known to have it. */
const element = (id: string) => document.getElementById(id)!;
/** The newest hello message: model, cameras, sequence and so on. Null before the first one. */
let hello: Hello | null = null;
/** The newest state report. Null without a connection. */
let state: ArmState | null = null;
/** Why the program refused the last command, or an empty string. */
let refusal = "";
/** Whether the connection broke and no state report has come since. */
let isLost = false;
/** The draft model of a learning run, while there is one. */
let drafted: Mechanism | null = null;

// A new command makes the last refusal old.
const send = (command: Command) => {
  refusal = "";
  transmit(command);
};
const choice = new TipChoice();
const drive = new DrivePanel(send, choice);
const look = new LookWatch();
const panels: Panel[] = [
  new ConnectPanel(show),
  new LearnPanel(send, show, look),
  drive,
  new ModelPanel(send, look, {
    redraw: refresh,
    confirm() {
      refresh();
      lead.focus();
    },
  }),
  new SequencePanel(send, refresh),
];
/** The screen that is open now. */
let panel = panels[0]!;

const lead = new Lead((action: MainAction) => {
  if (action.command) send(action.command);
  action.act?.();
});
element("side").prepend(lead.element);

const view = new ArmView(element("model"), {
  /** While a hand guides a simulated arm, a drag acts as that hand; else it commands the joint. */
  drag(joint, position) {
    if (state?.mode === "guiding") send({ type: "simulated_hand", joint, position });
    else send({ type: "set_joint", joint, position });
  },
  /** Marks the held joint on the Drive screen, and ends the pull of the simulated hand on
   * release. */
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
/** The number of tips: the free ends of the machine that a user can move. */
const tipCount = () => state?.tips.length ?? 0;
const motors = new MotorList();
const rest = new RestWatch();
const stage = new Stage(element("views"), element("model"), motors.element);
const tabs = new ScreenTabs(element("screens"), panels.map(({ name }) => name), show);

/** The connection to the program. It hands each message to the views and screens, and gives back
 * the function that sends a command. */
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
    for (const each of panels) each.refused?.();
    refresh();
  },
  picture: (picture) => pictures.show(picture),
  lost() {
    view.release();
    // The program sends the draft again when there still is one.
    view.draft(null);
    drafted = null;
    showNotes();
    stage.setDraft(false);
    pictures.setDraft(null);
    state = null;
    isLost = true;
    refresh();
  },
});
show(panel.name);

/** Names beside the picture what the 3D view cannot draw, and explains its pale sides. */
function showNotes(): void {
  const model = drafted ?? hello?.model ?? null;
  motors.setNotes(deviceNotes(model, hello?.outputs ?? [], hello?.inputs ?? []));
  element("body-note").textContent = hasUnseen(model) ? UNSEEN_SIDES : "";
}

/** Opens the screen with this name in the side column. */
function show(name: string): void {
  panel = panels.find((each) => each.name === name) ?? panel;
  element("panel").replaceChildren(panel.element);
  element("panel").scrollTop = 0;
  element("hint").textContent = panel.hint;
  view.setShowsRanges(panel.showsRanges);
  tabs.open(panel.name);
  refresh();
}

/** Draws the status, the head of the side column and the clickable state again from the newest
 * data. Without a connection it says so and hides the screen. */
function refresh(): void {
  const isLive = state !== null && hello !== null;
  element("workspace").classList.toggle("is-lost", !isLive);
  element("panel").hidden = !isLive || (panel.needsModel && !hello?.model);
  view.mark(isLive ? (panel.marks?.() ?? []) : []);
  if (!state || !hello) {
    const title = isLost ? "No connection" : "Connecting";
    write(element("status"), title);
    element("tone").dataset.tone = isLost ? "stopped" : "off";
    const notice = { text: isLost ? NO_CONNECTION : "", tone: "problem" } as const;
    lead.show({ title, lead: "", notice, action: null });
    return;
  }
  const { status, tone } = describeState(state);
  // A second look reports its progress as learning does.
  const isLooking = look.phase === "looking" && state.learning !== null;
  write(element("status"), isLooking ? status.replace("Learning", "Looking") : status);
  element("tone").dataset.tone = tone;
  tabs.setDone("Learn", hello.learned && (state.learning === null || isLooking));
  lead.show(prompt(state, hello, panel, refusal, show));
  const isFree = state.mode === "ready" && state.learning === null && !state.busy;
  pictures.setClickable(hello.learned && isFree && !state.draft);
}

/** Stops the machine, after it lets go of anything that the pointer holds. */
function stop(): void {
  view.release();
  send({ type: "stop" });
}

connectStop(element("stop"), stop);
