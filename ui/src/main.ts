/** Connects the live data to the view, the joint list and the Stop button. */

import { ArmView } from "./armView";
import { connect } from "./connection";
import { JointList } from "./jointList";
import { Pictures } from "./pictures";
import type { ArmState } from "./protocol";

const element = (id: string) => document.getElementById(id)!;
const status = element("status");
const stopButton = element("stop");
let stopped = false;

const setJoint = (joint: number, position: number) => {
  send({ type: "set_joint", joint, position });
};
const joints = new JointList(element("joints"), setJoint);
const view = new ArmView(element("view"), setJoint, (joint) => joints.hold(joint));
const pictures = new Pictures(element("pictures"));

const send = connect({
  hello({ model, cameras }) {
    view.setModel(model);
    joints.setModel(model);
    pictures.setCameras(cameras);
  },
  state: showState,
  picture: (picture) => pictures.show(picture),
  lost() {
    view.release();
    status.textContent = "Not connected. Start the workbench program.";
  },
});

function showState(state: ArmState): void {
  const { goals } = state;
  view.update(
    state.joints.map((position) => position ?? 0),
    goals,
  );
  joints.update(state.joints, goals);
  if (state.stopped !== stopped) {
    stopped = state.stopped;
    stopButton.classList.toggle("resume", stopped);
    stopButton.firstChild!.textContent = stopped ? "Resume " : "Stop ";
    stopButton.querySelector("kbd")!.hidden = stopped;
  }
  const moving = state.joints.some(
    (position, joint) => Math.abs((goals[joint] ?? position ?? 0) - (position ?? 0)) > 0.01,
  );
  const words = stopped ? "Stopped. The arm holds still." : moving ? "Moving" : "Ready";
  status.textContent = state.fault ? `Stopped: ${state.fault}` : words;
}

function stop(): void {
  view.release();
  send({ type: "stop" });
}

stopButton.addEventListener("click", () => {
  if (stopped) send({ type: "resume" });
  else stop();
});

// The space bar only ever stops. It never resumes, not even on the button.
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
