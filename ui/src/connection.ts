/** The live connection to the workbench. It reconnects by itself. */

import {
  unpackPicture,
  type ArmState,
  type Draft,
  type Hello,
  type Picture,
  type Preview,
  type Refused,
  type Send,
} from "./protocol";

interface Listeners {
  hello(message: Hello): void;
  state(message: ArmState): void;
  preview(message: Preview): void;
  draft(message: Draft): void;
  refused(message: Refused): void;
  picture(picture: Picture): void;
  lost(): void;
}

const RETRY_MS = 1000;

export function connect(listeners: Listeners): Send {
  let socket: WebSocket;

  const open = () => {
    socket = new WebSocket(`ws://${location.host}/live`);
    socket.binaryType = "arraybuffer";
    socket.onmessage = ({ data }: MessageEvent<string | ArrayBuffer>) => {
      if (typeof data !== "string") {
        listeners.picture(unpackPicture(data));
        return;
      }
      const message = JSON.parse(data) as Hello | ArmState | Preview | Draft | Refused;
      switch (message.type) {
        case "hello":
          return listeners.hello(message);
        case "state":
          return listeners.state(message);
        case "draft":
          return listeners.draft(message);
        case "preview":
          return listeners.preview(message);
        case "refused":
          return listeners.refused(message);
      }
    };
    socket.onclose = () => {
      listeners.lost();
      setTimeout(open, RETRY_MS);
    };
  };
  open();

  return (command) => {
    if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(command));
  };
}
