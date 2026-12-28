/** Connects the live data to the view, the joint list and the buttons. */

import { ArmView } from "./armView";
import { connect } from "./connection";
import { JointList } from "./jointList";
import { Pictures } from "./pictures";
import type { ArmState, Command } from "./protocol";
import { describeState } from "./words";

const element = (id: string) => document.getElementById(id)!;
const status = element("status");
const notice = element("notice");
const action = element("action") as HTMLButtonElement;
let learned = false;
let next: Command | null = null;

const setJoint = (joint: number, position: number) => {
  send({ type: "set_joint", joint, position });
};
const joints = new JointList(element("joints"), setJoint);
const view = new ArmView(element("view"), setJoint, (joint) => joints.hold(joint));
const pictures = new Pictures(element("pictures"), (camera, at) => {
  send({ type: "click", camera, at });
});

const send = connect({
  hello(message) {
    learned = message.learned;
    view.setModel(message.model);
    joints.setModel(message.model);
    pictures.setCameras(message.cameras);
  },
  state: showState,
  picture: (picture) => pictures.show(picture),
  lost() {
    view.release();
    action.hidden = true;
    status.textContent = "Not connected. Start the workbench program.";
  },
});

function showState(state: ArmState): void {
  view.update(
    state.joints.map((position) => position ?? 0),
    state.goals,
  );
  joints.update(state.joints, state.goals);
  pictures.setSkeletons(state.skeletons);

  const words = describeState(state, learned);
  if (status.textContent !== words.status) status.textContent = words.status;
  if (notice.textContent !== words.notice) notice.textContent = words.notice;
  next = words.action?.command ?? null;
  action.hidden = !words.action;
  if (words.action) action.textContent = words.action.label;
  pictures.setClickable(learned && state.mode === "ready" && state.learning === null);
}

function stop(): void {
  view.release();
  send({ type: "stop" });
}

element("stop").addEventListener("click", stop);
action.addEventListener("click", () => {
  if (next) send(next);
});

// The space bar only ever stops, also when a button has the focus.
for (const type of ["keydown", "keyup"] as const) {
  addEventListener(
    type,
    (event) => {
      if (event.code !== "Space") return;
      event.preventDefault();
      if (type === "keydown" && !event.repeat) stop();
    },
    { capture: true },
  );
}
