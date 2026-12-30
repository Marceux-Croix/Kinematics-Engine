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

/** One callback for each kind of message from the program. */
interface Listeners {
  hello(message: Hello): void;
  state(message: ArmState): void;
  preview(message: Preview): void;
  draft(message: Draft): void;
  refused(message: Refused): void;
  picture(picture: Picture): void;
  /** Called when the connection closes. */
  lost(): void;
}

/** Wait before the next try to connect, in milliseconds. */
const RETRY_MS = 1000;

/** Opens the live connection (a WebSocket) to the program and returns the function that sends a
 * command. A command sent while there is no connection is dropped. */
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
