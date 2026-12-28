/** The live connection to the workbench. It reconnects by itself. */

import { unpackPicture, type ArmState, type Command, type Hello, type Picture } from "./protocol";

interface Listeners {
  hello(message: Hello): void;
  state(message: ArmState): void;
  picture(picture: Picture): void;
  lost(): void;
}

const RETRY_MS = 1000;

export function connect(listeners: Listeners): (command: Command) => void {
  let socket: WebSocket;

  const open = () => {
    socket = new WebSocket(`ws://${location.host}/live`);
    socket.binaryType = "arraybuffer";
    socket.onmessage = ({ data }: MessageEvent<string | ArrayBuffer>) => {
      if (typeof data !== "string") {
        listeners.picture(unpackPicture(data));
        return;
      }
      const message = JSON.parse(data) as Hello | ArmState;
      if (message.type === "hello") listeners.hello(message);
      else listeners.state(message);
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
