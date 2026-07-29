const net = require("net");

const hosts = Array.from({ length: 254 }, (_, index) => `10.21.33.${index + 1}`);

Promise.all(
  hosts.map(
    (host) =>
      new Promise((resolve) => {
        const socket = new net.Socket();
        let finished = false;
        const finish = (open) => {
          if (finished) return;
          finished = true;
          socket.destroy();
          resolve(open ? host : null);
        };
        socket.setTimeout(500, () => finish(false));
        socket.once("error", () => finish(false));
        socket.connect(22, host, () => finish(true));
      }),
  ),
).then((results) => {
  console.log(`SSH_HOSTS=${results.filter(Boolean).join(",")}`);
});
