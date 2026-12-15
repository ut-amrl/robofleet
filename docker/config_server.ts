// robofleet_server configuration for the replication demo: no TLS, no Google
// sign-in, full access for clients on the container's loopback interface.
import { AuthConfig } from "./access";

const config: AuthConfig = {
    serverPort: 8080,
    useSecure: false,
    certPath: "example.pem",
    keyPath: "example.key",
    clientId: null,
    robotDbPath: process.env.ROBOFLEET_DB_PATH || "robofleet-robots",
    permissions: [
        {ip: "127.0.0.1", allow: ["send", "receive"]},
        {ip: "::1", allow: ["send", "receive"]},
        {ip: "::ffff:127.0.0.1", allow: ["send", "receive"]},
    ],
};

export default config;
