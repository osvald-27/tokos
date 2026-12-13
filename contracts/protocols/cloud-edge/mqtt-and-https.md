# Cloud to edge protocol (proposed)

Status: PROPOSED, waiting for decision D22. Control over MQTT, bulk gcode over HTTPS.
The message body is always the Envelope from contracts/schemas/envelope.schema.json.

## Control plane: MQTT over TLS

| Topic | Direction | QoS | Retained | Body |
|-|-|-|-|-|
| `tokos/<device_id>/cmd` | cloud to printer | 1 | no | command.schema.json |
| `tokos/<device_id>/ack` | printer to cloud | 1 | no | acknowledgement.schema.json |
| `tokos/<device_id>/event` | printer to cloud | 1 | no | fault-event.schema.json and job progress reports |
| `tokos/<device_id>/telemetry` | printer to cloud | 0 | no | telemetry.schema.json |
| `tokos/<device_id>/presence` | printer to cloud | 1 | yes | `online` or `offline` |

Rules:

1. The MQTT client id is the device_id. The printer connects with TLS and its own device credential, never the pairing password.
2. The broker access list lets a printer publish only below its own topic and subscribe only to its own `cmd` topic.
3. On connect the printer publishes `online` to `presence`. It registers `offline` as its Last Will.
4. Keep alive is 30 seconds. The server also marks a printer OFFLINE when no message arrived within the stale time, because a half open connection can hide a lost printer.
5. The session is persistent, so a command published while the printer was briefly away is delivered when it returns. The printer drops any command whose ttl_ms has passed and answers EXPIRED.
6. The printer keeps the last 32 msg_id values and answers DUPLICATE for a repeat. Every command is therefore safe to deliver twice.
7. `seq` must grow per direction. A gap is logged. A lower value is ignored.
8. Progress report on `event`: payload `{job_id, lines_acked, lines_total}` sent at least every 1 percent. The server turns it into steps of 3 percent for the client.

## Data plane: HTTPS

The gcode file does not travel over MQTT.

1. PRINT_START carries `file_url` (short lived address in the object store), `size_bytes`, `sha256`, `chunk_bytes` and `lines_total`.
2. The printer fetches the file in pieces with HTTP Range requests of `chunk_bytes`. It asks only when it has room, which gives flow control.
3. It checks the SHA-256 of the complete file as it goes. A mismatch fails the job with reason MALFORMED.
4. A print never starts from a chunk that failed its check. The printer retries the chunk with backoff.
5. If the network drops mid file, the printer pauses through the controller instead of starving it. It resumes when the file is available again.

## Open choices

| Id | Question | Default if not decided |
|-|-|-|
| D22 | MQTT for control and HTTPS for the file | As written above |
| D23 | Store the file on an SD card first, or stream it straight through a small buffer | Stream through, because it needs no extra hardware |

## Update

For the first iterations the ESP32 uses plain HTTP, described in lan-http.md. MQTT stays here as a possible later choice. Decision D22 now reads: HTTP now, MQTT only if a real need appears.
